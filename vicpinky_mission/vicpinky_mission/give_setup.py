"""건네기 보정: 손목이 화면 어디에 보일 때 팔을 어느 높이로 둘지 정한다.  환경(노트북 위치·각도)이 바뀌면 다시.

  ros2 run vicpinky_mission give_setup          # robot hand_give:=true 가 켜져 있고, 팔은 home, 공구는 빼 둠

조작 (팔이 건넴 자세로 간 뒤)
  w 꾹  위로      x 꾹  아래로      떼면  멈춤      Enter  저장      r  위아래 반대      q  그만
  1) 위 끝에서 손바닥을 그리퍼 바로 앞에 대고 Enter  → 팔 자세 + 손목 y (+ 가로 위치·어깨 폭, 그 손으로 고정)
  2) 아래 끝에서 Enter                               → 팔 자세 + 손목 y (안 보이면 화면 아래 끝)

움직이는 방식
  키를 누르고 있는 동안 팔 서버에 jog(방향)을 0.05초마다 보낸다. 속도·가속 제한과 '0.5초 안 오면 멈춤'(데드맨)은
  팔 서버가 한다 → 키를 떼거나 이 프로그램이 죽어도 팔은 스스로 감속해서 선다.
  팔꿈치를 움직이고 손목은 반대로 돌려 그리퍼 각도를 유지한다.

저장
  tray_seq.json 의 give_grid = [위 자세, 아래 자세] (원본 → tray_seq.json.bak-setup),
  ~/give_grid.json = {u_ref, sh_w, points: [위 y, 아래 y]}
  기록: ~/handover_logs/setup-날짜/ (setup.log: 키 입력·팔 응답 / 녹화 노드가 켜져 있으면 video.mp4·frames.csv)
"""
import json
import math
import os
import statistics
import sys
import threading
import time

from . import handover as ho

SEQ_FILE = os.path.expanduser('~/tray_seq.json')
LOG_ROOT = os.path.expanduser('~/handover_logs')
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
JOINT = 'elbow_flex'
UP = -1                 # 팔꿈치 값이 작아지는 쪽이 위 (2026-11-30 실측). 반대면 실행 중 r
HOLD_SEC = 0.7          # 마지막 w/x 입력 후 이 시간까지는 '누르고 있음' (터미널 키 반복이 ~0.5초 뒤 시작)
TICK = 0.05             # jog 를 보내는 간격 (팔 서버 데드맨 0.5초보다 훨씬 짧게)
MEASURE_SEC = 1.5       # Enter 때 손목 y 를 재는 시간
MIN_SPAN_PX = 40.0      # 위·아래 손목 y 차이가 이보다 작으면 저장 안 함
EDGE_V = 8.0            # 아래 끝에서 손이 안 보이면 화면 아래 끝(h − EDGE_V)


# ---------- 키보드 (한 글자씩) ----------
# 한글 입력 상태(한/영)여도 같은 자리 키로 동작: w=ㅈ x=ㅌ r=ㄱ q=ㅂ (2026-12-01: 한글 상태라 w/x 가 안 먹었음)
KO_KEYS = {'ㅈ': 'w', 'ㅉ': 'w', 'ㅌ': 'x', 'ㄱ': 'r', 'ㄲ': 'r', 'ㅂ': 'q', 'ㅃ': 'q'}


def normalize_key(c):
    return KO_KEYS.get(c, c.lower() if c in 'WXRQ' else c)


class Keys:
    def __init__(self):
        import queue
        self.q = queue.Queue()
        self.fd = self.old = None
        if sys.stdin.isatty():
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        import codecs
        dec = codecs.getincrementaldecoder('utf-8')(errors='ignore')   # 한글(3바이트)도 한 글자로
        while True:
            if self.fd is not None:
                b = os.read(self.fd, 1)
                if not b:
                    return
                c = dec.decode(b)
                if not c:
                    continue
            else:
                c = sys.stdin.read(1)
                if not c:
                    return
            self.q.put('\n' if c == '\r' else normalize_key(c))

    def get(self):
        import queue
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None

    def wait_enter(self, msg):
        print(msg, end='', flush=True)
        while self.get() is not None:
            pass
        while self.q.get() != '\n':
            pass
        print()

    def restore(self):
        if self.old is not None:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None


# ---------- 계산 (테스트 가능) ----------
def key_dir(last_key, t_key, now, up=UP):
    """마지막 w/x 와 그 시각 → 보낼 방향 (+1/-1/0). HOLD_SEC 지나면 뗀 것."""
    if last_key not in ('w', 'x') or now - t_key > HOLD_SEC:
        return 0
    return up if last_key == 'w' else -up


def save_result(d, top, bottom, w, h):
    """top/bottom = {'q': 팔 자세, 'v': 손목 y 또는 None, 'u', 'sh_w'} → (tray_seq dict, calib dict).
    문제가 있으면 ValueError."""
    if top['v'] is None:
        raise ValueError('위 끝에서 손이 안 잡혔습니다')
    v_top = top['v']
    v_bot = bottom['v'] if bottom['v'] is not None else h - EDGE_V
    if v_bot - v_top < MIN_SPAN_PX:
        raise ValueError(f'위·아래 손 높이 차이가 {v_bot - v_top:.0f}px 로 작습니다 '
                         f'(위 끝은 손을 위로, 아래 끝은 아래로. 위·아래가 바뀌었으면 r)')
    if abs(top['q'][JOINT] - bottom['q'][JOINT]) < 3:
        raise ValueError('위·아래 팔 높이 차이가 너무 작습니다')
    d = dict(d)
    d['give_grid'] = [{'q': {**{m: round(top['q'][m], 2) for m in ARM}, 'gripper': 47.0}, 'slow': True},
                      {'q': {**{m: round(bottom['q'][m], 2) for m in ARM}, 'gripper': 47.0}, 'slow': True}]
    calib = {'u_ref': round(top['u'], 1), 'sh_w': top.get('sh_w'), 'w': w, 'h': h, 'kind': 'range', 'joint': JOINT,
             'points': [{'i': 1, 'v': round(v_top, 1)}, {'i': 2, 'v': round(v_bot, 1)}],
             'made': time.strftime('%Y-%m-%d %H:%M')}
    return d, calib


def status_line(elbow, dr, up, hv):
    arrow = '▲위' if dr and dr == up else '▼아래' if dr else '■'
    e = '  -  ' if elbow is None or (isinstance(elbow, float) and math.isnan(elbow)) else f'{elbow:6.1f}'
    return f'  팔꿈치 {e}  {arrow}  ' + ('손 없음' if hv is None else f'손 y={hv:.0f}')


# ---------- 실행 ----------
def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from vicpinky_arm.arm_client import send

    stamp = time.strftime('%Y%m%d-%H%M%S')
    log_dir = os.path.join(LOG_ROOT, f'setup-{stamp}')
    os.makedirs(log_dir, exist_ok=True)
    logf = open(os.path.join(log_dir, 'setup.log'), 'w')

    def log(*a):
        logf.write(f'{time.time():.3f} ' + ' '.join(str(x) for x in a) + '\n')
        logf.flush()

    class N(Node):
        def __init__(self):
            super().__init__('give_setup')
            self.msg, self.t = None, 0.0
            self.create_subscription(String, '/person/wrists', self.on_w, 10)
            self.rec = self.create_publisher(String, '/handover/record', 10)

        def on_w(self, m):
            try:
                self.msg, self.t = json.loads(m.data), time.time()
            except ValueError:
                pass

        def hand(self, ref, side):
            if self.msg and time.time() - self.t < 0.3:
                return ho.offered_hand(self.msg, ref, side=side)
            return None

    rclpy.init()
    node = N()
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    def spin():
        try:
            ex.spin()
        except Exception:
            pass
    threading.Thread(target=spin, daemon=True).start()
    kb = Keys()

    def call(cmd, **kw):
        try:
            r = send(cmd, **kw)
        except Exception as e:
            r = {'ok': False, 'msg': f'팔 서버 연결 안 됨: {e}'}
        if cmd not in ('jog', 'status', 'sense'):
            log('send', cmd, kw, '→', r)
        return r

    def wait_state(goal, timeout=20.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            st = call('status').get('state')
            if st in goal:
                return st
            time.sleep(0.1)
        return call('status').get('state')

    def arm_pose():
        st = call('status')
        sp = (st.get('track') or {}).get('sp')
        return dict(sp) if sp else dict(call('sense').get('q') or {})

    d, moved = None, False
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        if not d.get('give') or not d.get('release'):
            raise SystemExit('give·release 경로가 필요합니다 (tray_teach.py 로 찍기)')
        st = call('status').get('state')
        if st != 'idle':
            raise SystemExit(f'팔이 home(idle)이 아닙니다({st}). "핑키야, 제자리로 가" 뒤 다시')
        t_end = time.time() + 15
        while not node.msg and time.time() < t_end:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        node.rec.publish(String(data=f'start setup-{stamp}'))
        log('start', 'w', w, 'h', h)

        kb.wait_enter('공구를 빼고 팔 주변을 비워 주세요. 시작하려면 Enter (건넴 자세로 갑니다) ')
        r = call('run', seq='release', reverse=True, after='holding')   # home → 물러난 자세 → 건넴 자세 (찍어 둔 길)
        if not r.get('ok'):
            raise SystemExit(f'팔 거절: {r.get("msg")}')
        moved = True
        if wait_state(('holding',)) != 'holding':
            raise SystemExit('건넴 자세로 못 갔습니다')

        print('\n  w 꾹 = 위로   x 꾹 = 아래로   떼면 멈춤   Enter = 저장   r = 위아래 반대   q = 그만')
        labels = ['위 끝에서 손바닥을 그리퍼 바로 앞에 대고 Enter', '아래 끝에서 Enter (손이 안 보여도 됨)']
        print('  [1/2] ' + labels[0])
        up, side, ref = UP, None, (w / 2, h / 2)
        disp = ho.OneEuro()
        saved = []
        last_key, t_key, last_dir, shown = None, 0.0, 0, ''
        elbow = arm_pose().get(JOINT)
        while len(saved) < 2:
            enter = False
            c = kb.get()
            while c is not None:                       # 쌓인 키를 다 읽음 (꾹 누르면 반복 입력이 들어옴)
                if c in ('w', 'x'):
                    last_key, t_key = c, time.time()
                elif c == 'r':
                    up = -up
                    print('\n  위아래를 바꿨습니다')
                    shown = ''
                elif c == 'q':
                    raise SystemExit('\n그만')
                elif c == '\n':
                    enter = True
                    last_key = None
                c = kb.get()
            dr = 0 if enter else key_dir(last_key, t_key, time.time(), up)
            if dr or last_dir:                         # 움직이는 중이거나 막 멈출 때 (멈춤 0 은 꼭 한 번)
                r = call('jog', dir=dr, joint=JOINT, comp=1.0)
                if dr != last_dir:
                    log('jog', dr, '→', r)
                if not r.get('ok'):
                    print(f'\n  팔: {r.get("msg")}')
                    shown = ''
            last_dir = dr
            st = call('status')
            if st.get('state') not in ('tracking', 'holding'):
                raise SystemExit(f'\n팔이 멈춤: {st.get("state")} {st.get("msg", "")}')
            sp = (st.get('track') or {}).get('sp')
            if sp:
                elbow = sp.get(JOINT, elbow)
            hd = node.hand(ref, side)
            hv = None
            if hd:
                ref = (hd['u'], hd['v'])
                hv = disp(time.time(), hd['v'])
            line = status_line(elbow, dr, up, hv)
            if line != shown:
                print('\r\x1b[2K' + line, end='', flush=True)
                shown = line

            if enter:                                  # 저장: 설 때까지 기다리고 손목 재기 (그동안 jog 0 → 그 자리)
                t_end = time.time() + 2.0
                while time.time() < t_end and not (call('status').get('track') or {}).get('settled', True):
                    time.sleep(0.05)
                pose = arm_pose()
                us, vs, shs, sides = [], [], [], []
                t_end = time.time() + MEASURE_SEC
                while time.time() < t_end:
                    hd = node.hand(ref, side)
                    if hd:
                        us.append(hd['u'])
                        vs.append(hd['v'])
                        sides.append(hd['side'])
                        if hd['sh_w']:
                            shs.append(hd['sh_w'])
                    time.sleep(0.05)
                got = {'q': pose, 'v': statistics.median(vs) if len(vs) >= 8 else None,
                       'u': statistics.median(us) if us else w / 2,
                       'sh_w': statistics.median(shs) if shs else None}
                print()
                log('save', len(saved) + 1, got, 'frames', len(vs), 'sides', sides[:5])
                if not saved and got['v'] is None:
                    print('  손이 안 잡혔습니다. 반대 손은 내리고, 손바닥을 그리퍼 바로 앞에 대고 다시 Enter')
                    shown = ''
                    continue
                if not saved and sides:
                    side = max(set(sides), key=sides.count)     # 위 끝에서 댄 손으로 고정
                saved.append(got)
                print(f'  저장 {len(saved)}/2: 팔꿈치 {pose.get(JOINT, 0):.1f}, 손 y='
                      + (f'{got["v"]:.0f}' if got['v'] is not None else '안 보임 → 화면 아래 끝'))
                if len(saved) < 2:
                    print('  [2/2] ' + labels[1])
                shown = ''
            time.sleep(TICK)

        call('jog', dir=0, joint=JOINT)
        try:
            d2, calib = save_result(d, saved[0], saved[1], w, h)
        except ValueError as e:
            raise SystemExit(f'저장 안 함: {e}')
        with open(SEQ_FILE + '.bak-setup', 'w') as f:
            json.dump(d, f, indent=1)
        with open(SEQ_FILE, 'w') as f:
            json.dump(d2, f, indent=1)
        with open(ho.CALIB_FILE, 'w') as f:
            json.dump(calib, f, indent=1)
        print(f'저장 → 손 y {calib["points"][0]["v"]:.0f}(위) ~ {calib["points"][1]["v"]:.0f}(아래)  ↔  '
              f'팔꿈치 {d2["give_grid"][0]["q"][JOINT]:.1f} ~ {d2["give_grid"][1]["q"][JOINT]:.1f}')
        log('saved', calib)
    except KeyboardInterrupt:
        print('\n멈춤')
    except SystemExit as e:
        if str(e):
            print(e)
    finally:
        kb.restore()
        try:
            if moved:                                  # 어디서 끝나든: 멈추고 → 건넴 자세 → 찍어 둔 길로 home
                call('jog', dir=0, joint=JOINT)
                call('track_stop')
                wait_state(('holding', 'idle', 'stopped'))
                print('home 으로 돌아갑니다')
                call('run', seq='', qs=[{'q': {m: d['give'][0]['q'][m] for m in ARM}, 'slow': True}],
                     after='holding', setup=True)
                wait_state(('holding',))
                call('run', seq='release', after='idle')
                wait_state(('idle',))
        except Exception as e:
            print('home 으로 못 감:', e, '→ "핑키야, 제자리로 가"')
        node.rec.publish(String(data='stop'))
        time.sleep(0.3)
        print(f'기록: {log_dir}')
        logf.close()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
