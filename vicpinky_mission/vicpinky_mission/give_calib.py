"""손 따라 건네기 보정: give_grid 자세마다 "그리퍼가 화면 어디에 있나"를 사람 손으로 잰다.

준비
  1. tray_teach.py teach give_grid 로 건넴 자세 3개를 찍어 둠 (높게 → 가운데 → 낮게, pan 은 give 와 같게)
  2. robot hand_give:=true 실행 중 (카메라 + 손 인식 + 팔 서버). 공구는 빼 둠

실행 [노트북, 다른 터미널]
  ros2 run vicpinky_mission give_calib

순서: home → (release 를 거꾸로) 건넴 자세 → give_grid 1, 2, 3 번 자세마다
      손바닥을 그리퍼 바로 앞에 대고 Enter → 1.5초 동안 손목 위치를 잼 → 다음
      끝나면 release 로 home. 결과 ~/give_grid.json
Ctrl+C: 팔을 그 자리에 멈춤 (힘 유지)
"""
import json
import statistics
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from vicpinky_arm.arm_client import send

from . import handover as ho

SEQ_FILE = __import__('os').path.expanduser('~/tray_seq.json')


class Calib(Node):
    def __init__(self):
        super().__init__('give_calib')
        self.msg, self.t = None, 0.0
        self.create_subscription(String, '/person/wrists', self.on_wrists, 10)

    def on_wrists(self, m):
        try:
            self.msg, self.t = json.loads(m.data), time.time()
        except ValueError:
            pass


def wait_arm(port=5577):
    time.sleep(0.3)
    while True:
        st = send('status', port=port)['state']
        if st != 'moving_run':
            return st
        time.sleep(0.2)


def run(home_on_fail=False, **kw):
    r = send('run', **kw)
    if not r.get('ok'):
        if home_on_fail:                              # 건넴 자세에서 거절되면 찍어 둔 길로 home 에 돌려놓고 끝냄
            print(f'팔 거절: {r.get("msg")} → home 으로 돌아갑니다')
            send('run', seq='release', after='idle')
            wait_arm()
        raise SystemExit(f'팔 거절: {r.get("msg")}')
    st = wait_arm()
    if st not in ('holding', 'idle'):
        raise SystemExit(f'팔이 {st} 상태로 멈춤: 확인 후 다시')


def measure(node, ref, sec=1.5):
    us, vs, shs = [], [], []
    t_end = time.time() + sec
    while time.time() < t_end:
        if node.msg and time.time() - node.t < 0.3:
            h = ho.offered_hand(node.msg, ref)
            if h:
                us.append(h['u'])
                vs.append(h['v'])
                if h['sh_w']:
                    shs.append(h['sh_w'])
        time.sleep(0.05)
    if len(us) < 5:
        return None
    return statistics.median(us), statistics.median(vs), (statistics.median(shs) if shs else None), len(us)


def main():
    rclpy.init()
    node = Calib()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        grid = d.get('give_grid', [])
        if len(grid) < 2 or not d.get('give') or not d.get('release'):
            raise SystemExit('give_grid(2개 이상)·give·release 경로가 필요합니다')
        pan = d['give'][0]['q']['shoulder_pan']
        off = [i + 1 for i, w in enumerate(grid) if abs(w['q']['shoulder_pan'] - pan) > 3.0]
        if off:
            print(f'⚠ give_grid {off}번의 pan 이 give({pan:.1f})와 3 넘게 다릅니다. 좌우는 바퀴가 맞추니 pan 은 같게 찍는 게 좋습니다')
        hard = [(i + 1, m, w['q'][m]) for i, w in enumerate(grid) for m in ho_arm(w['q']) if abs(w['q'][m]) > 99.7]
        if hard:
            raise SystemExit('팔을 움직이기 전에 멈춤: give_grid 자세가 경계(±100)에 너무 가까움 → '
                             + ', '.join(f'{i}번 {m}={v:.1f}' for i, m, v in hard)
                             + '\n  python tray_teach.py retake give_grid <번호> 로 안쪽(pan 97 근처)으로 다시 찍으세요')
        st = send('status')['state']
        if st != 'idle':
            raise SystemExit(f'팔이 idle(home)이 아닙니다: {st}. robot 을 켜고 home 에서 시작하세요')
        time.sleep(1.0)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')

        input('공구를 빼고, 팔 앞에 서 주세요. 시작하려면 Enter (팔이 건넴 자세로 갑니다) ')
        run(seq='release', reverse=True, after='holding')          # home → 물러난 자세 → 건넴 자세 (찍어 둔 길)
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        ref = (w / 2, h / 2)
        points = []
        for i, wq in enumerate(grid, 1):
            run(home_on_fail=True, seq='', qs=[{'q': {m: wq['q'][m] for m in ho_arm(wq['q'])}, 'slow': True}], after='holding')
            while True:
                input(f'[{i}/{len(grid)}] 손바닥을 그리퍼 바로 앞에 대고 Enter ')
                r = measure(node, ref)
                if r:
                    print(f'   손목 u={r[0]:.0f} v={r[1]:.0f} (어깨 폭 {r[2] or 0:.0f}px, {r[3]}프레임)')
                    points.append({'i': i, 'u': round(r[0], 1), 'v': round(r[1], 1),
                                   'sh_w': round(r[2], 1) if r[2] else None})
                    ref = (r[0], r[1])
                    break
                print('   손을 못 찾았습니다. 손목이 카메라에 보이게 해서 다시')
        u_ref = statistics.mean(p['u'] for p in points)
        out = {'u_ref': round(u_ref, 1), 'w': w, 'h': h, 'points': points,
               'made': time.strftime('%Y-%m-%d %H:%M')}
        with open(ho.CALIB_FILE, 'w') as f:
            json.dump(out, f, indent=1)
        vs = [p['v'] for p in points]
        print(f'저장 → {ho.CALIB_FILE}  u_ref={u_ref:.0f}, 높이 v {min(vs):.0f}~{max(vs):.0f}')
        if len(set(round(v / 20) for v in vs)) < len(vs):
            print('⚠ 자세끼리 손 높이(v) 차이가 작습니다. 높이를 더 벌려 다시 찍으면 좋습니다')
        print('home 으로 돌아갑니다')
        run(seq='release', after='idle')
    except KeyboardInterrupt:
        send('stop')
        print('\n멈춤: 팔은 그 자리에서 힘 유지. robot 쪽에서 "됐어" 또는 tray_teach 로 정리')
    finally:
        ex.shutdown()                                 # spin 스레드를 먼저 멈춰야 끝날 때 'terminate called' 로 죽지 않음
        th.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def ho_arm(q):
    return [m for m in q if m != 'gripper']


if __name__ == '__main__':
    main()
