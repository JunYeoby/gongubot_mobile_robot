"""손 따라 건네기 설정: 환경이 바뀌면 이것 하나만 다시 돌린다.

  ros2 run vicpinky_mission give_setup

하는 일
  ① pan 경계 정리  저장된 모든 경로에서 |관절| > SAFE_EDGE(97.5) 인 점을 찾아 보여 주고, 확인하면 SAFE_SET(97.0) 으로
                   저장값 자체를 고친다 (실행 중에 몰래 자르지 않음). 원래 파일은 ~/tray_seq.json.bak-날짜
  ② 팔 높이 범위   건넴 자세(give)에서 키보드로 직접: w = 위로 한 칸, s = 아래로 한 칸 (팔꿈치 + 손목 반대 보정 →
                   그리퍼 각도 유지). 위 끝에서 Enter, 아래 끝에서 Enter. w 를 눌렀는데 내려가면 r.
                   무언가에 닿으면(목표와 실제 차이가 출발점보다 3 넘게 커짐) 안 닿는 곳까지 한 칸씩 물러남.
  ③ 화면 y 범위    그리퍼 앞에 서서 손바닥을 위아래로 끝까지 천천히 몇 번 → 손이 보인 위·아래 끝(y)을 저장.
                   좌우 기준 u_ref (빅핑키가 몸을 돌려 맞출 가로 위치)도 이때 잰다.
  저장  tray_seq.json 의 give_grid = [위 자세, 아래 자세]  (팔 서버 범위·임무가 그대로 씀)
        ~/give_grid.json = {u_ref, points: [{i:1, v:y_top}, {i:2, v:y_bottom}]}
        → 실행 중: 손 y 가 y_top..y_bottom 사이에서 위·아래 자세를 직선으로 섞은 높이로 부드럽게 따라감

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


def jog_range(send, wait_arm, kb, give_q, joint, comp, up_sign):
    """w/s 로 팔 높이를 한 칸씩 움직여 위 끝·아래 끝을 Enter 로 정함. 반환: (위 dv, 아래 dv) = give 자세 기준 변화량.
    닿음 감지: 출발점에서 잰 '목표와 실제의 차이'에서 CONTACT 넘게 달라지면 두 칸 물러남 (자세마다 처짐은 그대로 두고 변화만 봄)."""
    moving = (joint, 'wrist_flex')

    def go(dv):
        q = shifted(give_q, joint, dv, comp)
        r = send('run', seq='', qs=[{'q': q, 'slow': True}], after='holding', setup=True)
        if not r.get('ok'):
            return None, f'팔 거절: {r.get("msg")}'
        if wait_arm() != 'holding':
            return None, '팔이 멈춤'
        time.sleep(STEP_SEC)
        got = send('sense').get('q') or {}
        return {m: got.get(m, q[m]) - q[m] for m in moving}, ''

    base, why = go(0.0)
    if base is None:
        raise SystemExit(why)
    print('   ┌ w = 위로 한 칸 (≈2°)   s = 아래로 한 칸   (꾹 누르면 계속)\n'
          '   │ Enter = 지금 높이 저장  →  먼저 "위 끝", 그다음 "아래 끝"\n'
          '   │ r = w/s 방향 바꾸기 (w 를 눌렀는데 내려가면)   q = 그만\n'
          '   └ 무언가에 닿으면 두 칸 물러나 멈춥니다')
    dv, top, up = 0.0, None, up_sign
    kb.clear()
    while True:
        print(f'   {joint} {give_q[joint] + dv:6.1f} (건넴 자세 {dv:+.0f}칸)  '
              f'위 끝: {"-" if top is None else f"{give_q[joint] + top:.1f}"}   '
              f'{"지금 위 끝을 정하는 중" if top is None else "지금 아래 끝을 정하는 중"}      ', end='\r', flush=True)
        c = kb.get()
        if c in ('w', 's'):
            step = (up if c == 'w' else -up) * STEP
            nd = dv + step
            q = shifted(give_q, joint, nd, comp)
            if abs(nd) > MAX_REACH or not within_soft(q):
                print('\n   더 못 갑니다 (범위 한계)')
                continue
            err, why = go(nd)
            kb.clear()                                   # 꾹 누른 동안 쌓인 키는 버림 (한 칸 끝나고 다음 칸)
            if err is None:
                print('\n   ' + why)
                continue
            change = max(abs(err[m] - base[m]) for m in moving)
            if change > CONTACT:
                print(f'\n   닿은 것 같습니다 (차이 {change:.1f}) → 안 닿는 곳까지 물러납니다')
                dv = nd
                for _ in range(8):                       # 차이가 거의 없어질 때까지 한 칸씩 되돌아감
                    dv -= step
                    err, _ = go(dv)
                    if err is None or max(abs(err[m] - base[m]) for m in moving) < FREE:
                        break
                kb.clear()
                continue
            dv = nd
        elif c == 'r':
            up = -up
            print('\n   w/s 방향을 바꿨습니다')
        elif c == '\n':
            if top is None:
                top = dv
                print(f'\n   위 끝 저장: {joint} {give_q[joint] + top:.1f}. 이제 s 로 내려가서 아래 끝에서 Enter')
            else:
                if abs(dv - top) < 3 * STEP:
                    print('\n   위 끝과 너무 가깝습니다. 더 내려가서 Enter')
                    continue
                print(f'\n   아래 끝 저장: {joint} {give_q[joint] + dv:.1f}')
                return top, dv
        elif c == 'q':
            raise SystemExit('그만')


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
    th = threading.Thread(target=ex.spin, daemon=True)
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

        # ② 팔 높이 범위: 키보드로 직접 (w 위 / s 아래 / Enter 저장)
        t_wait = time.time() + 15
        while not node.msg and time.time() < t_wait:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        ask('② 팔 높이 범위. 공구를 빼고 팔 주변을 비워 주세요. 시작하려면 Enter (건넴 자세로 갑니다) ')
        run(seq='release', reverse=True, after='holding')
        moved = True
        give_q = {m: d['give'][0]['q'][m] for m in ARM}
        top, bottom = jog_range(send, wait_arm, kb, give_q, a.joint, a.wrist_comp, a.up_sign)
        ends = {'위': shifted(give_q, a.joint, top, a.wrist_comp), '아래': shifted(give_q, a.joint, bottom, a.wrist_comp)}
        run(seq='', qs=[{'q': give_q, 'slow': True}], after='holding', setup=True)

        # ③ 화면 y 범위
        ask('③ 그리퍼 앞에 서서, 반대 손은 내리고, 손바닥을 위아래로 끝까지 천천히 3번 움직여 주세요. 준비되면 Enter ')
        us, vs = [], []
        t_end = time.time() + 8.0
        ref = (node.msg.get('w', 640) / 2, node.msg.get('h', 480) / 2)
        while time.time() < t_end:
            if node.msg and time.time() - node.t < 0.3:
                hnd = ho.offered_hand(node.msg, ref)
                if hnd:
                    us.append(hnd['u'])
                    vs.append(hnd['v'])
                    ref = (hnd['u'], hnd['v'])
            print(f'   재는 중 {t_end - time.time():.0f}초 (손 {len(vs)}번 잡힘)   ', end='\r')
            time.sleep(0.05)
        print()
        yr = y_range(vs)
        if not yr or yr[1] - yr[0] < MIN_SPAN_PX:
            raise SystemExit(f'손이 충분히 안 잡혔거나 범위가 좁습니다 ({len(vs)}번, '
                             f'{(yr[1] - yr[0]) if yr else 0:.0f}px). 손을 더 크게 움직여 다시')
        u_ref = statistics.median(us)
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        out = calib_out(yr[0], yr[1], u_ref, w, h, a.joint, ends['위'], ends['아래'])
        d['give_grid'] = [{'q': {**ends['위'], 'gripper': 47.0}, 'slow': True},
                          {'q': {**ends['아래'], 'gripper': 47.0}, 'slow': True}]
        with open(SEQ_FILE, 'w') as f:
            json.dump(d, f, indent=1)
        with open(ho.CALIB_FILE, 'w') as f:
            json.dump(out, f, indent=1)
        print(f'저장 → 손 y {yr[0]:.0f}(위) ~ {yr[1]:.0f}(아래)  ↔  {a.joint} {ends["위"][a.joint]:.1f} ~ '
              f'{ends["아래"][a.joint]:.1f},  가로 기준 u={u_ref:.0f}')
        print('home 으로 돌아갑니다')
        run(seq='release', after='idle')
    except KeyboardInterrupt:
        send('stop')
        print('\n멈춤: 팔은 그 자리에서 힘 유지 → "핑키야, 제자리로 가"')
    except SystemExit as e:
        print(e)
        if moved:                                      # 건넴 자세 쪽에 나가 있으면 찍어 둔 길로 home
            print('home 으로 돌아갑니다')
            try:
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
