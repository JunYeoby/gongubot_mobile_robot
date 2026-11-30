"""손 따라 건네기 설정: 환경이 바뀌면 이것 하나만 다시 돌린다.

  ros2 run vicpinky_mission give_setup

하는 일
  ① pan 경계 정리  저장된 모든 경로에서 |관절| > SAFE_EDGE(97.5) 인 점을 찾아 보여 주고, 확인하면 SAFE_SET(97.0) 으로
                   저장값 자체를 고친다 (실행 중에 몰래 자르지 않음). 원래 파일은 ~/tray_seq.json.bak-날짜
  ② 팔 높이 범위   건넴 자세(give)에서 팔꿈치(+손목 반대 보정 → 그리퍼 각도 유지)를 한 칸씩 움직인다.
                   원하는 높이에서 Enter → 저장. 무언가에 닿거나(관절이 목표를 못 따라감) 한계에 닿으면 자동으로 멈춤.
                   위 → 아래 순서. 처음 몇 칸 뒤 "올라가고 있나요?" 로 방향을 확인한다.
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
CONTACT = 2.5           # 한 칸 움직인 뒤 관절이 목표와 이만큼 넘게 다르면 닿은 것 → 두 칸 물러나 멈춤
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
    keys = []
    threading.Thread(target=lambda: [keys.append(l) for l in sys.stdin], daemon=True).start()

    def ask(msg):
        keys.clear()
        print(msg, end='', flush=True)
        while not keys:
            time.sleep(0.05)
        return keys.pop(0).strip().lower()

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

        # ② 팔 높이 범위
        t_wait = time.time() + 15
        while not node.msg and time.time() < t_wait:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        ask('② 팔 높이 범위. 공구를 빼고 팔 주변을 비워 주세요. 시작하려면 Enter (건넴 자세로 갑니다) ')
        run(seq='release', reverse=True, after='holding')
        moved = True
        give_q = {m: d['give'][0]['q'][m] for m in ARM}
        sign = a.up_sign
        ends = {}
        for direction in ('위', '아래'):
            s = sign if direction == '위' else -sign
            print(f'   {direction}로 한 칸씩 갑니다. 원하는 높이에서 Enter (닿거나 한계면 자동으로 멈춤)')
            keys.clear()
            dv, last_ok, end_dv, why = 0.0, 0.0, None, '최대 범위'
            while abs(dv) < MAX_REACH:
                dv += s * STEP
                q = shifted(give_q, a.joint, dv, a.wrist_comp)
                if not within_soft(q):
                    why = '관절 한계'
                    break
                r = send('run', seq='', qs=[{'q': q, 'slow': True}], after='holding', setup=True)
                if not r.get('ok'):
                    why = f'팔 거절: {r.get("msg")}'
                    break
                if wait_arm() != 'holding':
                    why = '팔이 멈춤'
                    break
                time.sleep(STEP_SEC)
                got = send('sense').get('q') or {}
                dev = max((abs(got[m] - q[m]) for m in ARM if m in got), default=0)
                if dev > CONTACT:
                    why = f'닿은 것 같음 (차이 {dev:.1f})'
                    end_dv = last_ok - s * STEP             # 닿은 곳에서 두 칸 물러난 곳
                    break
                last_ok = dv
                if direction == '위' and abs(dv) == 3 * STEP:   # 방향 확인 (한 번)
                    if ask('   팔(그리퍼)이 올라가고 있나요? [Y/n] ').startswith('n'):
                        sign = -sign
                        s = sign
                        dv, last_ok = 0.0, 0.0
                        print('   반대로 갑니다')
                        keys.clear()
                if keys:
                    keys.clear()
                    why = 'Enter'
                    break
            end_q = shifted(give_q, a.joint, last_ok if end_dv is None else end_dv, a.wrist_comp)
            ends[direction] = end_q
            print(f'   {direction} 끝: {a.joint} {end_q[a.joint]:.1f} ({why})')
            run(seq='', qs=[{'q': give_q, 'slow': True}], after='holding', setup=True)
        if abs(ends['위'][a.joint] - ends['아래'][a.joint]) < 3:
            raise SystemExit('위·아래 범위가 너무 좁습니다. 다시')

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
        ex.shutdown()
        th.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
