"""손 따라 건네기 설정: 환경이 바뀌면 이것 하나만 다시 돌린다.

  ros2 run vicpinky_mission give_setup

하는 일
  ① pan 경계 정리  저장된 모든 경로에서 |관절| > SAFE_EDGE(97.5) 인 점을 찾아 보여 주고, 확인하면 SAFE_SET(97.0) 으로
                   저장값 자체를 고친다 (실행 중에 몰래 자르지 않음). 원래 파일은 ~/tray_seq.json.bak-날짜
  ② 최대·최소     건넴 자세에서 키보드로 연속 이동: w = 위로 계속, s = 멈춤, x = 아래로 계속 (팔꿈치 + 손목 반대 보정 →
                   그리퍼 각도 유지). 팔 서버 따라가기 루프라 꾹 눌러도 부드럽고, 닿으면 멈춤.
                   최대: 손바닥을 그리퍼 앞에 대고 Enter → 팔 자세 + 손 y.  최소: Enter (손이 안 보이면 화면 아래 끝을 그 높이로)
  ③ 확인           최대 → 최소 → 가운데로 천천히 훑어서 중간 자세가 어디 닿지 않는지 보고 저장
  저장  tray_seq.json 의 give_grid = [위 자세, 아래 자세]  (팔 서버 범위·임무가 그대로 씀)
        ~/give_grid.json = {u_ref, points: [{i:1, v:최대 손 y}, {i:2, v:최소 손 y}]}
        → 실행 중: 손 y 가 그 사이면 두 자세를 직선으로 섞은 높이, 바깥이면 끝 자세에 고정, 안 보이면 그 자리에서 기다림

준비: robot hand_give:=true, 공구는 빼 둠, 팔은 home.  Ctrl+C: 그 자리에서 멈춤(힘 유지) → "핑키야, 제자리로 가"
"""
import argparse
import json
import os
import shutil
import statistics
import sys
import threading
import time

from . import handover as ho

SEQ_FILE = os.path.expanduser('~/tray_seq.json')
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
SAFE_EDGE = 97.5        # 이보다 경계(±100) 쪽인 저장 자세는 고칠 대상
SAFE_SET = 97.0         # 고칠 때 이 값으로
STEP = 1.0              # 높이 찾기 한 칸 [단위] (≈1.8°)
STEP_SEC = 0.35         # 한 칸마다 쉬는 시간
MAX_REACH = 25.0        # 건넴 자세에서 최대 이만큼만 (위·아래 각각)
FREE = 1.0              # 물러날 때 차이가 이보다 작아지면 '안 닿음'
CONTACT = 3.0           # 한 칸 움직인 뒤 '목표와 실제 차이'가 출발점보다 이만큼 넘게 커지면 닿은 것 → 두 칸 물러남
JOINT_SOFT = 95.0       # 어떤 관절도 이 값을 넘지 않게
MIN_SPAN_PX = 60.0      # 손 y 범위가 이보다 좁으면 다시


# ---------- 계산 (테스트 가능) ----------
def edge_points(d, edge=SAFE_EDGE):
    """[(경로, 번호, 관절, 값)] |값| > edge 인 저장 자세."""
    out = []
    for name, pts in d.items():
        if not isinstance(pts, list):
            continue
        for i, w in enumerate(pts, 1):
            q = w.get('q', {}) if isinstance(w, dict) else {}
            for m in ARM:
                if m in q and abs(q[m]) > edge:
                    out.append((name, i, m, q[m]))
    return out


def fix_edges(d, edge=SAFE_EDGE, to=SAFE_SET):
    """경계 쪽 값을 ±to 로. 고친 개수."""
    n = 0
    for name, i, m, v in edge_points(d, edge):
        d[name][i - 1]['q'][m] = to if v > 0 else -to
        n += 1
    return n


def shifted(give_q, joint, dv, comp=1.0):
    """건넴 자세에서 joint 를 dv 만큼 (손목 반대 보정으로 그리퍼 각도 유지)."""
    q = dict(give_q)
    q[joint] = give_q[joint] + dv
    q['wrist_flex'] = give_q['wrist_flex'] - dv * comp
    return q


def within_soft(q, moving=('elbow_flex', 'shoulder_lift', 'wrist_flex')):
    """움직이는 관절만 ±JOINT_SOFT 안인지 (pan 은 그대로라 검사하지 않음 — ①에서 97.0 으로 정리됨)."""
    return all(abs(q[m]) <= JOINT_SOFT for m in moving if m in q)


def y_range(vs, lo_pct=5, hi_pct=95):
    """손 y 표본 → (위 끝, 아래 끝). 튀는 값은 백분위로 버림."""
    s = sorted(vs)
    if len(s) < 10:
        return None
    pick = lambda p: s[min(len(s) - 1, max(0, int(round(p / 100 * (len(s) - 1)))))]
    return pick(lo_pct), pick(hi_pct)


def calib_out(y_top, y_bottom, u_ref, w, h, joint, up_q, down_q):
    return {'u_ref': round(u_ref, 1), 'w': w, 'h': h, 'kind': 'range', 'joint': joint,
            'points': [{'i': 1, 'v': round(y_top, 1)}, {'i': 2, 'v': round(y_bottom, 1)}],
            'up': {m: round(up_q[m], 2) for m in ARM}, 'down': {m: round(down_q[m], 2) for m in ARM},
            'made': time.strftime('%Y-%m-%d %H:%M')}


# ---------- 키보드 (한 글자씩) ----------
class Keys:
    """터미널에서 한 글자씩 (w/s 를 누르는 즉시). 터미널이 아니면 줄 단위로."""

    def __init__(self):
        import queue
        self.q = queue.Queue()
        self.fd, self.old = None, None
        if sys.stdin.isatty():
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while True:
            c = os.read(self.fd, 1).decode(errors='ignore') if self.fd is not None else sys.stdin.read(1)
            if not c:
                return
            self.q.put('\n' if c == '\r' else c)

    def restore(self):
        if self.old is not None:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None

    def clear(self):
        while not self.q.empty():
            self.q.get_nowait()

    def get(self, timeout=None):
        import queue
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            return None

    def line(self, msg):
        self.clear()
        print(msg, end='', flush=True)
        buf = ''
        while True:
            c = self.get()
            if c == '\n':
                print()
                return buf.strip().lower()
            if c in ('\x7f', '\b'):
                buf = buf[:-1]
                continue
            buf += c
            print(c, end='', flush=True)


JOG_SPEED = 5.0         # w/x 를 누르고 있는 동안 팔꿈치 속도 [단위/s] (팔 서버가 가속을 부드럽게 제한)
EDGE_V = 8.0            # 최소 자세에서 손이 안 보이면 화면 아래 끝(h − EDGE_V)을 그 높이로


HOLD_SEC = 0.7          # w/x 를 꾹 누르고 있다고 보는 시간: 마지막 키 입력 후 이 시간이 지나면 멈춤
                        # (터미널 키 반복은 처음 ~0.5초 뒤 시작 → 그보다 길게 잡아 처음 누를 때 끊기지 않게)


class Jogger:
    """w 를 꾹 누르고 있는 동안 위로, x 를 꾹 누르는 동안 아래로, 손을 떼거나 s 면 멈춤 (손 떼면 서는 안전 방식).
    목표는 매 틱(20Hz) 조금씩 움직여 팔 서버 따라가기 루프로 보냄 → 속도·가속 제한으로 부드럽게 출발·정지."""

    def __init__(self, send, kb, give_q, joint, comp, up_sign, hand=None, now=time.time, sleep=time.sleep):
        self.send, self.kb, self.give, self.joint, self.comp = send, kb, give_q, joint, comp
        self.up, self.hand, self.now, self.sleep = up_sign, hand, now, sleep
        self.dv, self.mode, self.t_key = 0.0, 0, 0.0
        self.shown = None

    def q(self, dv=None):
        return shifted(self.give, self.joint, self.dv if dv is None else dv, self.comp)

    def start(self):
        r = self.send('track_start', setup=True)
        if not r.get('ok'):
            raise SystemExit(f'팔이 따라가기를 시작하지 못함: {r.get("msg")}')

    def resync(self):
        """닿아서 팔 서버가 멈췄으면: 실제 자세로 맞추고 다시 시작."""
        got = (self.send('sense').get('q') or {}).get(self.joint)
        if got is not None:
            self.dv = got - self.give[self.joint]
        self.mode = 0
        self.start()

    def hold_send(self):
        self.send('track', q={m: v for m, v in self.q().items()})

    def show(self, hv, note=''):
        """상태 한 줄: 바뀔 때만, 짧게(터미널 폭 안), 같은 줄을 지우고 다시 씀. 알림은 따로 한 줄."""
        arrow = {1: '▲위로', -1: '▼아래로', 0: '■멈춤'}[self.mode]
        hand = '손 없음' if hv is None else f'손 y={hv:.0f}'
        line = f'   팔꿈치 {self.give[self.joint] + self.dv:6.1f}  {arrow}  {hand}'
        if note:
            print('\r\x1b[2K   ' + note, flush=True)
            self.shown = None
        if line != self.shown:
            print('\r\x1b[2K' + line, end='', flush=True)
            self.shown = line

    def tick(self, dt):
        """한 틱: 방향대로 목표 이동 + 보내기 + 상태 확인. 반환: 알림 문자열 또는 ''."""
        note = ''
        if self.mode:
            nd = self.dv + self.mode * self.up * JOG_SPEED * dt
            if within_soft(self.q(nd)) and abs(nd) <= SETUP_REACH_DV:
                self.dv = nd
            else:
                self.mode, note = 0, '더 못 갑니다 (관절 한계)'
        self.hold_send()
        st = self.send('status')
        if st.get('state') != 'tracking':
            note = f'멈춤: {st.get("msg") or st.get("state")} → 실제 자세에서 다시 시작'
            self.resync()
        return note, st

    def settle(self, timeout=2.0):
        """멈추고 팔이 설 때까지 (목표는 계속 보냄)."""
        self.mode = 0
        t_end = self.now() + timeout
        while self.now() < t_end:
            _, st = self.tick(0.05)
            if (st.get('track') or {}).get('settled'):
                return
            self.sleep(0.05)

    def run(self, label, want_hand, measure):
        """w/s/x 로 움직이다 Enter → (dv, 손 측정 또는 None). measure(): 1.5초 손 재기 (그동안도 목표 유지)."""
        print(f'   [{label}]  w 꾹 = 위로, x 꾹 = 아래로, 떼면 멈춤  (r = 방향 반대, q = 그만)\n'
              f'   원하는 곳에서 {"손바닥을 그리퍼 바로 앞에 대고 " if want_hand else ""}Enter')
        self.kb.clear()
        t = self.now()
        while True:
            c = self.kb.get(timeout=0.05)
            if c in ('w', 'x'):
                self.mode = 1 if c == 'w' else -1
                self.t_key = self.now()
            if self.mode and self.now() - self.t_key > HOLD_SEC:   # 키를 뗌
                self.mode = 0
            elif c == 'r':
                self.up = -self.up
                print('\n   방향을 바꿨습니다')
            elif c == 'q':
                raise SystemExit('그만')
            elif c == '\n':
                self.settle()
                m = measure(self)
                if want_hand and m is None:
                    print('\n   손이 안 잡혔습니다. 반대 손은 내리고 손바닥을 그리퍼 앞에 대고 다시 Enter')
                    continue
                print()
                return self.dv, m
            n = self.now()
            note, _ = self.tick(n - t)
            t = n
            hv = self.hand() if self.hand else None
            self.show(hv, note)


SETUP_REACH_DV = 58.0   # give 자세에서 팔꿈치를 최대 이만큼 (팔 서버 SETUP_REACH 60 보다 조금 안쪽)


def end_points(v_max, v_min, h):
    """(위 손 y, 아래 손 y). 최소에서 손이 안 보였으면 화면 아래 끝."""
    return v_max, (v_min if v_min is not None else h - EDGE_V)


# ---------- 실행 ----------
def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from vicpinky_arm.arm_client import send
    from .give_calib import Calib, run, wait_arm

    ap = argparse.ArgumentParser()
    ap.add_argument('--joint', default='elbow_flex', choices=['elbow_flex', 'shoulder_lift'])
    ap.add_argument('--wrist-comp', type=float, default=1.0)
    ap.add_argument('--up-sign', type=float, default=-1.0, help='팔꿈치를 이 부호로 움직이면 위 (실측: 값이 작을수록 위)')
    ap.add_argument('--skip-edges', action='store_true')
    a = ap.parse_args()

    rclpy.init()
    node = Calib()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    def spin():
        try:
            ex.spin()
        except Exception:                              # 끝낼 때(Ctrl+C) ROS 가 먼저 닫혀도 조용히
            pass
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    kb = Keys()
    ask = kb.line

    d = None
    moved = False
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        if not d.get('give') or not d.get('release'):
            raise SystemExit('give·release 경로가 필요합니다')
        if send('status')['state'] != 'idle':
            raise SystemExit('팔이 home(idle)이 아닙니다. "핑키야, 제자리로 가" 뒤 다시')

        # ① pan 경계 정리
        bad = edge_points(d)
        if bad and not a.skip_edges:
            print(f'① 경계(±100) 가까운 저장 자세 {len(bad)}개 (기준 {SAFE_EDGE}):')
            for name, i, m, v in bad:
                print(f'   {name} {i}번 {m} = {v:.2f}')
            if not ask(f'   모두 {SAFE_SET} 로 고칠까요? (≈{(abs(bad[0][3]) - SAFE_SET) * 1.8:.0f}° 안쪽, 원본은 백업) [Y/n] ').startswith('n'):
                bak = SEQ_FILE + '.bak-' + time.strftime('%Y%m%d-%H%M%S')
                shutil.copy(SEQ_FILE, bak)
                n = fix_edges(d)
                with open(SEQ_FILE, 'w') as f:
                    json.dump(d, f, indent=1)
                print(f'   {n}개 고침. 백업 → {bak}')
        else:
            print('① 경계 가까운 저장 자세 없음')

        # ② 최대·최소: w/s/x 로 연속 이동, Enter 로 저장
        t_wait = time.time() + 15
        while not node.msg and time.time() < t_wait:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        ask('② 공구를 빼고 팔 주변을 비워 주세요. 시작하려면 Enter (건넴 자세로 갑니다) ')
        run(seq='release', reverse=True, after='holding')
        moved = True
        give_q = {m: d['give'][0]['q'][m] for m in ARM}
        ref = [w / 2, h / 2]
        disp = ho.OneEuro()

        def hand_now():
            if node.msg and time.time() - node.t < 0.3:
                hd = ho.offered_hand(node.msg, tuple(ref))
                if hd:
                    ref[:] = [hd['u'], hd['v']]
                    return disp(time.time(), hd['v'])        # 화면 표시도 실행 때와 같은 필터로
            return None

        def measure(jg):                               # 1.5초 손바닥 재기 (그동안 팔은 그 자리 유지)
            us, vs, shs = [], [], []
            t_end = time.time() + 1.5
            while time.time() < t_end:
                jg.hold_send()
                if node.msg and time.time() - node.t < 0.3:
                    hd = ho.offered_hand(node.msg, tuple(ref))
                    if hd:
                        us.append(hd['u'])
                        vs.append(hd['v'])
                        if hd['sh_w']:
                            shs.append(hd['sh_w'])
                time.sleep(0.05)
            if len(vs) < 8:
                return None
            return {'u': statistics.median(us), 'v': statistics.median(vs),
                    'sh_w': statistics.median(shs) if shs else None, 'n': len(vs)}

        jg = Jogger(send, kb, give_q, a.joint, a.wrist_comp, a.up_sign, hand=hand_now)
        jg.start()
        dv_max, m_max = jg.run('최대 (팔을 가장 높이)', True, measure)
        print(f'   최대 저장: {a.joint} {give_q[a.joint] + dv_max:.1f}, 손 y={m_max["v"]:.0f}')
        dv_min, m_min = jg.run('최소 (팔을 가장 낮게. 손이 안 보이면 그냥 Enter)', False, measure)
        v_max, v_min = end_points(m_max['v'], m_min['v'] if m_min else None, h)
        print(f'   최소 저장: {a.joint} {give_q[a.joint] + dv_min:.1f}, 손 y={v_min:.0f}'
              + ('' if m_min else ' (안 보여서 화면 아래 끝으로)'))
        if v_min - v_max < MIN_SPAN_PX:
            raise SystemExit(f'최대·최소의 손 높이 차이가 {v_min - v_max:.0f}px 로 작습니다 (최대는 손을 위로, 최소는 아래로)')
        if abs(dv_max - dv_min) < 5:
            raise SystemExit('최대·최소 팔 높이 차이가 너무 작습니다')

        # ③ 확인: 최대 → 최소 → 가운데로 천천히 훑어보기 (중간 자세가 어디 닿지 않는지)
        ask('③ 확인: 팔이 최대 → 최소로 천천히 훑습니다. 팔 주변을 비우고 Enter (멈추려면 Ctrl+C) ')
        for a_dv, b_dv in ((jg.dv, dv_max), (dv_max, dv_min), (dv_min, (dv_max + dv_min) / 2)):
            n = max(1, int(abs(b_dv - a_dv) / (JOG_SPEED * 0.6) / 0.05))
            for k in range(1, n + 1):
                jg.dv = a_dv + (b_dv - a_dv) * k / n
                note, _ = jg.tick(0.05)
                if note:
                    raise SystemExit('훑는 중 ' + note)
                time.sleep(0.05)
        jg.settle()
        if ask('   중간에 어디 닿거나 이상한 곳이 없었나요? 저장할까요? [Y/n] ').startswith('n'):
            raise SystemExit('저장 안 함')
        send('track_stop')
        wait_arm()

        up_q, down_q = jg.q(dv_max), jg.q(dv_min)
        out = calib_out(v_max, v_min, m_max['u'], w, h, a.joint, up_q, down_q)
        out['sh_w'] = m_max['sh_w']
        d['give_grid'] = [{'q': {**up_q, 'gripper': 47.0}, 'slow': True},
                          {'q': {**down_q, 'gripper': 47.0}, 'slow': True}]
        with open(SEQ_FILE, 'w') as f:
            json.dump(d, f, indent=1)
        with open(ho.CALIB_FILE, 'w') as f:
            json.dump(out, f, indent=1)
        print(f'저장 → 손 y {v_max:.0f}(최대) ~ {v_min:.0f}(최소)  ↔  {a.joint} {up_q[a.joint]:.1f} ~ '
              f'{down_q[a.joint]:.1f},  가로 기준 u={m_max["u"]:.0f}')
        run(seq='', qs=[{'q': give_q, 'slow': True}], after='holding', setup=True)
        print('home 으로 돌아갑니다')
        run(seq='release', after='idle')
    except KeyboardInterrupt:
        send('stop')
        print('\n멈춤: 팔은 그 자리에서 힘 유지 → "핑키야, 제자리로 가"')
    except SystemExit as e:
        if moved:                                      # 건넴 자세 쪽에 나가 있으면 찍어 둔 길로 home
            print('home 으로 돌아갑니다')
            try:
                send('track_stop')
                wait_arm()
                send('run', seq='', qs=[{'q': {m: d['give'][0]['q'][m] for m in ARM}, 'slow': True}],
                     after='holding', setup=True)
                wait_arm()
                send('run', seq='release', after='idle')
                wait_arm()
            except Exception as e2:
                print('home 으로 못 감:', e2, '→ "핑키야, 제자리로 가"')
        raise
    finally:
        kb.restore()
        ex.shutdown()
        th.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
