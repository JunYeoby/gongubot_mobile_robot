"""손 따라 건네기 보정: 높이(y)만. 건넴 자세(give)에서 관절 하나를 단계별로 바꿔 가며
"그 높이일 때 그리퍼가 화면 어디에 있나"를 잰다. 좌우(x, pan)는 그대로 (+쪽은 ±100 경계).

기본(자가 보정, 사람 필요 없음): 자세마다 집게를 열었다 닫아서, 두 사진의 차이로 집게 위치를 찾는다
  (gripper_locate.py). 마커 없음. 카메라와 팔이 같은 로봇에 붙어 있어서 결과가 매번 같다.
  → 화면에 사람이 없어야 함 (비켜 서기). 노트북 각도를 바꾸면 다시 돌리면 됨 (약 30초)
--palm: 예전처럼 사람이 손바닥을 그리퍼 앞에 댐 (재현성 낮음, 비상용)

자세는 찍지 않고 만든다: give 자세에서 shoulder_lift += d, wrist_flex -= d × wrist_comp
  (wrist_comp 1 = 손목을 반대로 돌려 그리퍼 각도 유지. 찍은 자세들에서 lift+elbow+wrist 합이 일정했음)
  만든 자세는 tray_seq.json 의 give_grid 로 저장 (예전 것은 give_grid_taught 로 보관) → 팔 서버 범위·임무가 그대로 씀

준비: robot hand_give:=true 실행 중, 공구는 빼 둠, 팔은 home
실행 [노트북, 다른 터미널]
  ros2 run vicpinky_mission give_calib --joint elbow_flex    # 자가 보정 (권장)
  ros2 run vicpinky_mission give_calib                       # joint2 범위 -10 ~ +10, 5단계
  ros2 run vicpinky_mission give_calib --lo -15 --hi 12 --steps 6 --wrist-comp 1
  ros2 run vicpinky_mission give_calib --taught              # 예전처럼 찍어 둔 give_grid 로

순서: home → (release 거꾸로) 건넴 자세 → 가운데부터 위로, 다시 아래로 한 단계씩 (천천히)
      자세마다 손바닥을 그리퍼 바로 앞에 대고 Enter. 끝나면 release 로 home. 결과 ~/give_grid.json
Ctrl+C: 팔을 그 자리에 멈춤 (힘 유지) → "핑키야, 제자리로 가"
"""
import argparse
import json
import statistics
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from vicpinky_arm.arm_client import send

from . import gripper_locate as gl
from . import handover as ho

SETTLE = 0.8            # 자세·집게가 움직인 뒤 흔들림이 가라앉을 때까지 [s]
CLOSE_TO = 25.0         # 자가 보정 때 집게를 이만큼 닫음 (빈손, 꽉 쥐기 아님)

SEQ_FILE = __import__('os').path.expanduser('~/tray_seq.json')


class Calib(Node):
    def __init__(self):
        super().__init__('give_calib')
        self.msg, self.t = None, 0.0
        self.frames, self.lock = [], threading.Lock()   # (시각, BGR) 최근 몇 장
        self.create_subscription(String, '/person/wrists', self.on_wrists, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, m):
        try:
            img = gl.image_to_bgr(m)
        except ValueError:
            return
        with self.lock:
            self.frames = (self.frames + [(time.time(), img)])[-15:]

    def grab(self, n=5, timeout=3.0):
        """지금부터 새로 들어온 n 장의 중앙값 (잡음·깜빡임 제거)."""
        t0, t_end = time.time(), time.time() + timeout
        while time.time() < t_end:
            with self.lock:
                new = [f for t, f in self.frames if t > t0]
            if len(new) >= n:
                return gl.median_frame(new[:n])
            time.sleep(0.03)
        return None

    def people(self):
        """지금 화면에 사람이 있나 (자가 보정은 배경이 가만있어야 함)."""
        return bool(self.msg and time.time() - self.t < 0.5 and self.msg.get('people'))

    def on_wrists(self, m):
        try:
            self.msg, self.t = json.loads(m.data), time.time()
        except ValueError:
            pass


def wait_arm(port=5577):
    time.sleep(0.3)
    while True:
        st = send('status', port=port)['state']
        if st not in ('moving_run', 'tracking'):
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
    mu, mv = statistics.median(us), statistics.median(vs)
    mad = max(statistics.median(abs(x - mu) for x in us), statistics.median(abs(x - mv) for x in vs))
    return mu, mv, (statistics.median(shs) if shs else None), len(us), mad


MIN_FRAMES = 10        # 한 점을 잴 때 이만큼은 손이 잡혀야
MAX_MAD = 12.0         # 1.5초 동안 손목 위치 흔들림(중앙값 절대편차)이 이 픽셀 넘으면 다시
U_JUMP = 60.0          # 앞 점들과 가로 위치가 이만큼 다르면 다른 손을 잡았을 수 있음


def single_outlier(points):
    """한 점만 빼면 순서가 맞는 경우 그 점의 번호(i), 아니면 None."""
    for j in range(len(points)):
        rest = points[:j] + points[j + 1:]
        if len(rest) >= 2 and not check_points(rest):
            return points[j]['i']
    return None


def make_grid(give_q, lo, hi, steps, comp, joint='shoulder_lift'):
    """give 자세에서 joint(joint2 shoulder_lift 또는 joint3 elbow_flex) 만 lo~hi 로 바꾼 자세들
    (손목 반대 보정: lift+elbow+wrist 합 = 그리퍼 각도 유지). d 오름차순."""
    out = []
    for k in range(steps):
        d = lo + (hi - lo) * k / (steps - 1)
        q = dict(give_q)
        q[joint] = give_q[joint] + d
        q['wrist_flex'] = give_q['wrist_flex'] - d * comp
        out.append({'q': {m: round(v, 2) for m, v in q.items()}, 'slow': True, 'd': round(d, 2)})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lo', type=float, default=-10.0, help='joint2 를 give 에서 이만큼 (단위, 1≈1.8°)')
    ap.add_argument('--hi', type=float, default=10.0)
    ap.add_argument('--steps', type=int, default=5)
    ap.add_argument('--wrist-comp', type=float, default=1.0, help='1: 손목 반대 보정, 0: 끔, -1: 방향 반대')
    ap.add_argument('--taught', action='store_true', help='만들지 않고 찍어 둔 give_grid 사용')
    ap.add_argument('--palm', action='store_true', help='사람 손바닥으로 재기 (예전 방식, 재현성 낮음)')
    ap.add_argument('--joint', default='shoulder_lift', choices=['shoulder_lift', 'elbow_flex'],
                    help='높이에 쓸 관절. 위팔이 세워진 자세면 joint2 는 앞뒤로 움직임 → elbow_flex(joint3)')
    a = ap.parse_args()
    rclpy.init()
    node = Calib()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        if not d.get('give') or not d.get('release'):
            raise SystemExit('give·release 경로가 필요합니다')
        if a.taught:
            grid = d.get('give_grid', [])
            if len(grid) < 2:
                raise SystemExit('찍어 둔 give_grid(2개 이상)가 없습니다')
        else:
            if a.steps < 2 or a.lo >= a.hi:
                raise SystemExit('--steps 2 이상, --lo < --hi')
            grid = make_grid(d['give'][0]['q'], a.lo, a.hi, a.steps, a.wrist_comp, a.joint)
            print(f'{a.joint} / wrist_flex:  '
                  + '  '.join(f"{w['q'][a.joint]:.1f}/{w['q']['wrist_flex']:.1f}" for w in grid))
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
            raise SystemExit(f'팔이 idle(home)이 아닙니다: {st}. "핑키야, 제자리로 가" 뒤 다시')
        prev = d.get('give_grid')                      # 저장 안 하고 끝내면 되돌릴 것 (지금 보정 파일과 짝)
        if not a.taught:                               # 팔 서버 범위·임무가 쓰도록 저장 (예전 것은 보관)
            if d.get('give_grid') and 'give_grid_taught' not in d:
                d['give_grid_taught'] = d['give_grid']
            d['give_grid'] = [{'q': w['q'], 'slow': True} for w in grid]
            with open(SEQ_FILE, 'w') as f:
                json.dump(d, f, indent=1)
        t_wait = time.time() + 15.0                    # 카메라·YOLO 가 막 켜졌으면 몇 초 걸림
        while not node.msg and time.time() < t_wait:
            if int(time.time() * 2) % 6 == 0:
                print('   /person/wrists 기다리는 중...', end='\r')
            time.sleep(0.5)
        if not node.msg:
            raise SystemExit('/person/wrists 가 15초 동안 안 옵니다. robot hand_give:=true 로 켰는지, '
                             'robot 로그에 raised_hand_node "준비 완료" 와 카메라 에러가 없는지 확인하세요')

        if a.palm:
            input('공구를 빼고, 팔 앞에 서 주세요. 시작하려면 Enter (팔이 건넴 자세로 갑니다) ')
        else:
            input('공구를 빼고, 카메라 앞에서 비켜 주세요 (화면에 사람이 없어야 함). '
                  '팔이 혼자 움직이며 집게를 열었다 닫습니다. 시작하려면 Enter ')
        run(seq='release', reverse=True, after='holding')          # home → 물러난 자세 → 건넴 자세 (찍어 둔 길)
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        ref = (w / 2, h / 2)
        points = []
        # 가운데(give 와 가장 가까운 것)부터 위로, 다시 아래로: 한 번에 한 단계씩만 움직이게
        jn = 'shoulder_lift' if a.taught else a.joint
        mid = min(range(len(grid)), key=lambda k: abs(grid[k]['q'][jn] - d['give'][0]['q'][jn]))
        order = list(range(mid, len(grid))) + list(range(mid - 1, -1, -1))
        asked = a.taught or not a.palm                 # 자가 보정은 각도 질문 없이 (끝나고 한 번 확인)
        for n, k in enumerate(order, 1):
            i, wq = k + 1, grid[k]
            run(home_on_fail=True, seq='', qs=[{'q': {m: wq['q'][m] for m in ho_arm(wq['q'])}, 'slow': True}], after='holding')
            if not asked and k != mid:                 # 처음으로 높이가 바뀐 자세에서 손목 보정 방향 확인
                asked = True
                ans = input('   (손 위치 말고) 그리퍼 끝이 향하는 방향이 처음과 같나요? 위·아래로 꺾였으면 n [Y/n] ').strip().lower()
                if ans.startswith('n'):
                    print('   손목 보정 방향이 반대인 것 같습니다 → 저장하지 않고 home 으로.\n'
                          f'   다시: ros2 run vicpinky_mission give_calib --wrist-comp {-a.wrist_comp:g}  (끄려면 0)')
                    restore_(d, a, prev)
                    run(seq='release', after='idle')
                    return
            if a.palm:
                p_new, ref = take_point(node, ref, points, i, f'[{n}/{len(grid)}] {jn} {wq["q"][jn]:.1f}')
            else:
                p_new = auto_point(node, wq['q'], i, f'[{n}/{len(grid)}] {jn} {wq["q"][jn]:.1f}')
            points.append(p_new)
        points.sort(key=lambda p: p['i'])
        bad = check_points(points)
        for _ in range(2):                             # 한 점만 튀었으면 그 점만 다시 잰다
            j = single_outlier(points) if bad else None
            if j is None:
                break
            print(f'⚠ {bad}\n   {j}번 한 점만 튀었습니다. 그 자세로 가서 다시 잽니다')
            wq = grid[j - 1]
            run(home_on_fail=True, seq='', qs=[{'q': {m: wq['q'][m] for m in ho_arm(wq['q'])}, 'slow': True}], after='holding')
            others = [p for p in points if p['i'] != j]
            if a.palm:
                p_new, _ = take_point(node, (statistics.median(p['u'] for p in others), wq_v_guess(others, j)),
                                      others, j, f'[다시 {j}번] {jn} {wq["q"][jn]:.1f}')
            else:
                p_new = auto_point(node, wq['q'], j, f'[다시 {j}번] {jn} {wq["q"][jn]:.1f}')
            points = sorted(others + [p_new], key=lambda p: p['i'])
            bad = check_points(points)
        if bad:
            print('⚠ 보정이 이상해서 저장하지 않았습니다 (예전 보정 그대로): ' + bad)
            restore_(d, a, prev)
            print('home 으로 돌아갑니다')
            run(seq='release', after='idle')
            return
        u_ref = statistics.mean(p['u'] for p in points)
        out = {'u_ref': round(u_ref, 1), 'w': w, 'h': h, 'points': points,
               'kind': 'palm' if a.palm else 'gripper', 'joint': jn,
               'made': time.strftime('%Y-%m-%d %H:%M')}
        with open(ho.CALIB_FILE, 'w') as f:
            json.dump(out, f, indent=1)
        vs = [p['v'] for p in points]
        print(f'저장 → {ho.CALIB_FILE}  u_ref={u_ref:.0f}, 높이 v {min(vs):.0f}~{max(vs):.0f}')
        print('home 으로 돌아갑니다')
        run(seq='release', after='idle')
    except (KeyboardInterrupt, SystemExit) as e:
        if isinstance(e, KeyboardInterrupt):
            send('stop')
            print('\n멈춤: 팔은 그 자리에서 힘 유지 → "핑키야, 제자리로 가"')
        if 'prev' in locals():                         # 끝까지 못 했으면 give_grid 를 예전 것으로 (보정 파일과 짝)
            restore_(d, a, prev)
        if isinstance(e, SystemExit):
            raise
    finally:
        ex.shutdown()                                 # spin 스레드를 먼저 멈춰야 끝날 때 'terminate called' 로 죽지 않음
        th.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


MIN_SPAN_PX = 40.0     # 끝과 끝 손 높이 차이가 이보다 작으면 높이 구분이 안 됨
EDGE_PX = 8.0          # 화면 끝에서 이만큼 안쪽이어야 (끝에 걸친 손목은 위치가 부정확)


def check_points(points, w=640, h=480):
    """보정점 검사. 문제가 있으면 이유 문자열, 괜찮으면 ''.
    - 자세 순서대로 v 가 한 방향으로만 바뀌어야 함 (섞기가 뒤집히지 않게)
    - 끝과 끝 차이 ≥ MIN_SPAN_PX, 화면 끝에 걸치지 않을 것"""
    vs = [p['v'] for p in points]
    d = [b - a for a, b in zip(vs, vs[1:])]
    if not (all(x > 0 for x in d) or all(x < 0 for x in d)):
        return f'자세 순서와 손 높이 순서가 안 맞음 (v {", ".join(f"{v:.0f}" for v in vs)})'
    if abs(vs[-1] - vs[0]) < MIN_SPAN_PX:
        return f'높이 차이가 {abs(vs[-1] - vs[0]):.0f}px 로 작음 (--lo/--hi 를 넓혀서 다시)'
    edge = [p['i'] for p in points if p['u'] < EDGE_PX or p['u'] > w - EDGE_PX or p['v'] < EDGE_PX or p['v'] > h - EDGE_PX]
    if edge:
        return f'{edge}번에서 손이 화면 끝에 걸침 (노트북 각도를 고치거나 범위를 줄여서 다시)'
    return ''


def auto_point(node, q, i, label, tries=3):
    """자가 보정 한 점: (팔은 이미 이 자세) 열린 사진 → 집게 닫기 → 닫힌 사진 → 차이로 집게 위치 → 다시 열기.
    사람이 화면에 있으면 비킬 때까지 기다림."""
    arm_q = {m: q[m] for m in ho_arm(q)}
    for t in range(tries):
        while node.people():
            print('   화면에 사람이 보입니다. 비켜 주세요...', end='\r')
            time.sleep(0.5)
        time.sleep(SETTLE)
        img_open = node.grab()
        run(home_on_fail=True, seq='', qs=[{'q': arm_q, 'slow': True}], grip=CLOSE_TO, after='holding')
        time.sleep(SETTLE)
        img_closed = node.grab()
        run(home_on_fail=True, seq='', qs=[{'q': arm_q, 'slow': True}], grip='open', after='holding')
        if img_open is None or img_closed is None:
            print(f'{label}: 카메라 사진을 못 받음, 다시')
            continue
        if node.people():
            print(f'{label}: 재는 동안 사람이 들어옴, 다시')
            continue
        r, why = gl.locate_jaws(img_open, img_closed)
        save_debug(i, img_open, img_closed, r)
        if r:
            print(f'{label}: 집게 u={r["u"]:.0f} v={r["v"]:.0f} (바뀐 곳 {r["area"]}px²)')
            return {'i': i, 'u': round(r['u'], 1), 'v': round(r['v'], 1), 'area': r['area']}
        print(f'{label}: {why}, 다시 ({t + 1}/{tries})')
    raise SystemExit(f'{label}: 집게를 못 찾았습니다. 그리퍼가 카메라에 보이는지, 조명이 깜빡이지 않는지 확인하세요\n'
                     f'  사진: {DEBUG_DIR}/{i}_open.jpg (열림) / {i}_closed.jpg (닫힘) / {i}_diff.jpg (차이)')


DEBUG_DIR = __import__('os').path.expanduser('~/give_calib_debug')


def save_debug(i, img_open, img_closed, r):
    """자세마다 열림·닫힘·차이 사진을 저장 (그리퍼가 화면에 보이는지 사람이 확인). 찾은 곳은 초록 상자."""
    import os
    import cv2
    os.makedirs(DEBUG_DIR, exist_ok=True)
    diff = cv2.absdiff(img_open, img_closed)
    diff = cv2.normalize(diff, None, 0, 255, cv2.NORM_MINMAX)
    show = img_open.copy()
    if r:
        x, y, w, h = r['box']
        cv2.rectangle(show, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.circle(show, (int(r['u']), int(r['v'])), 4, (0, 0, 255), -1)
    cv2.imwrite(os.path.join(DEBUG_DIR, f'{i}_open.jpg'), show)
    cv2.imwrite(os.path.join(DEBUG_DIR, f'{i}_closed.jpg'), img_closed)
    cv2.imwrite(os.path.join(DEBUG_DIR, f'{i}_diff.jpg'), diff)


def wq_v_guess(points, i):
    """다시 잴 점의 v 를 이웃 점으로 짐작 (손목 고를 때 기준)."""
    near = sorted(points, key=lambda p: abs(p['i'] - i))[:2]
    return statistics.mean(p['v'] for p in near)


def take_point(node, ref, points, i, label):
    """한 점 재기: 손이 충분히 잡히고(MIN_FRAMES) 덜 흔들리고(MAX_MAD) 앞 점들과 가로 위치가 비슷해야 받음.
    아니면 이유를 말하고 다시 (k = 그래도 이 값으로)."""
    while True:
        input(f'{label}: 손바닥을 그리퍼 바로 앞에 대고 Enter ')
        r = measure(node, ref)
        if not r:
            print('   손을 못 찾았습니다. 손목이 카메라에 보이게 해서 다시')
            continue
        u, v, sh, n, mad = r
        print(f'   손목 u={u:.0f} v={v:.0f} (흔들림 {mad:.0f}px, {n}프레임, 어깨 폭 {sh or 0:.0f}px)')
        why = ''
        if n < MIN_FRAMES:
            why = f'손이 잡힌 프레임이 적음({n})'
        elif mad > MAX_MAD:
            why = f'손이 흔들림({mad:.0f}px)'
        elif len(points) >= 2 and abs(u - statistics.median(p['u'] for p in points)) > U_JUMP:
            why = f'앞 점들과 가로 위치가 많이 다름 (다른 손을 잡았을 수 있음, 반대 손은 내려 주세요)'
        if why:
            ans = input(f'   ⚠ {why}. 다시 잴까요? [Y / k=이 값 그대로] ').strip().lower()
            if not ans.startswith('k'):
                continue
        p = {'i': i, 'u': round(u, 1), 'v': round(v, 1), 'sh_w': round(sh, 1) if sh else None}
        return p, (u, v)


def restore_(d, a, prev):
    """만든 give_grid 를 원래대로 (저장 안 하고 끝낼 때 → 예전 보정 파일과 다시 짝이 맞게)."""
    if a.taught:
        return
    if prev is None:
        d.pop('give_grid', None)
    else:
        d['give_grid'] = prev
    with open(SEQ_FILE, 'w') as f:
        json.dump(d, f, indent=1)


def ho_arm(q):
    return [m for m in q if m != 'gripper']


if __name__ == '__main__':
    main()
