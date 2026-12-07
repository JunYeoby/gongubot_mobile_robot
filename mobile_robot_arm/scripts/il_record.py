#!/usr/bin/env python3
"""모방학습 녹화: 칸 위(3번)에서 시작하는 '잡기' 구간만 (D29). LeRobot v0.4.4, robot(ROS) 은 끈 상태.

  [노트북, il venv]  python -I il_record.py              # 2번 칸(스패너), 50번
                     python -I il_record.py --slot 1 -n 30
                     python -I il_record.py --test       # 저장 없이 흐름만 (처음 한 번)

사람이 하는 일 (한 번에 20초쯤):
  ① 화면이 말한 대로 공구를 칸에 놓고 Enter
  ② 리더 팔을 들어 화면의 관절 표시가 전부 ✅ 가 되게 맞춤 → 저절로 녹화 시작
  ③ 리더로 내려가 손잡이를 쥐고 살짝 들기 → 쥔 뒤 1초에 저절로 끝
  ④ "잡혔나요?" Enter = 저장 / r = 버리기
나머지(칸 위로 옮기기, 공구 내려놓기, 다음 준비, 끝나고 home)는 이 도구가 함.

안전 (D29 교차 검증):
  - 팔로워는 home 에서만 연결 (LeRobot 은 연결 순간 힘을 잠깐 뺌). 끊을 때 힘을 빼지 않음 → 끝은 home 에서 힘 빼기.
  - 팔로워는 ② 의 관절이 다 맞은 뒤 ③ 동안에만 리더를 따라감. 나머지 시간엔 리더를 무시(제자리 유지).
  - 그리퍼는 두 값만: 리더를 닫으면 꽉(10), 한 번 쥐면 이번 녹화 끝까지 꽉 (저장되는 값 = 팔로워가 받은 값).
  - 업로드 안 함 (데이터는 ~/il_data/ 에만).
"""
import argparse
import glob
import os
import queue
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I 에서도 tray_teach 를 찾게
import tray_teach as tt                                          # noqa: E402

FPS = 15                     # 로보티즈 OMX 녹화 권장
CAMS = {'top': 'HCAM01N', 'wrist': 'Innomaker-U20CAM'}          # 이름으로 찾음 (/dev/video 번호는 바뀔 수 있음)
START_I, LIFT_I = 3, 6       # pick_slot<N> 의 칸 위(시작) / 들어 올린 점 (1부터)
MATCH_TOL = 4.0              # 리더-팔로워 관절 차이 [단위] 가 전부 이 안이면 시작
MATCH_HOLD = 0.6             # 그 상태로 이만큼 [s]
AFTER_GRIP = 1.0             # 쥔 뒤 이만큼 [s] 더 녹화 (살짝 들기)
EP_MAX = 25.0                # 녹화 한 번 최대 [s]
SLOW = tt.VEL_FINE * 1.5     # 도구가 혼자 움직일 때 속도 [단위/s]
VARIATIONS = [               # 돌아가며 안내 (배치를 고르게 섞기)
    '기본 자리 (자연스럽게 놓기)',
    '왼쪽으로 30° 정도 돌려 놓기',
    '오른쪽으로 30° 정도 돌려 놓기',
    '앞뒤 뒤집기 (손잡이가 반대쪽)',
    '칸 안에서 조금 밀어 놓기 (앞/뒤/옆 중 하나)',
]
TOOL = {1: 'driver', 2: 'wrench'}
LINE = '━' * 52


def say(msg=''):
    print(msg, flush=True)


def cam_path(name):
    """이름에 name 이 들어간 카메라의 영상 장치(index 0) → /dev/videoN. 없으면 None."""
    for d in sorted(glob.glob('/sys/class/video4linux/video*'), key=lambda p: int(p.rsplit('video', 1)[1])):
        try:
            nm = open(os.path.join(d, 'name')).read()
            idx = open(os.path.join(d, 'index')).read().strip()
        except OSError:
            continue
        if name in nm and idx == '0':
            return '/dev/' + os.path.basename(d)
    return None


class Keys:
    """Enter 로 끝나는 입력을 따로 받아 둠 (녹화 루프를 막지 않게)."""
    def __init__(self):
        self.q = queue.Queue()
        threading.Thread(target=lambda: [self.q.put(s.strip().lower()) for s in sys.stdin], daemon=True).start()

    def get(self):
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None

    def wait(self):
        return self.q.get()

    def clear(self):
        while self.get() is not None:
            pass


def go(r, target, vel=SLOW):
    """도구가 혼자 움직임 (리더 무시). 경계 넘음 위험이면 멈춤. tray_teach.move 와 같고 출력만 없음."""
    import math
    cur = tt.now(r)
    bad = tt.wrap_risk(cur, target)
    if bad:
        raise SystemExit('이동 거부 (한 바퀴 돌 위험): ' + ' / '.join(bad))
    d = max(abs(target[m] - cur[m]) for m in tt.ARM)
    n = max(1, int(max(0.6, d / vel) * tt.HZ))
    for i in range(1, n + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * i / n)
        r.send_action({f'{m}.pos': v for m, v in tt.blend(cur, target, s).items()})
        time.sleep(1.0 / tt.HZ)
    tt.settle(r, target)


def hold(r, q):
    r.send_action({f'{m}.pos': v for m, v in q.items()})


def up_from(q, p3, p4):
    """q 에서 '위로 빼기': 찍어 둔 3→4(내려가기)의 반대만큼 들기·팔꿈치·손목을 되돌림. 좌우(pan·회전)는 그대로."""
    out = dict(q)
    for m in ('shoulder_lift', 'elbow_flex', 'wrist_flex'):
        out[m] = q[m] + (p3[m] - p4[m])
    return out


def leader_q(t):
    a = t.get_action()
    return {m: float(a[f'{m}.pos']) for m in tt.MOTORS}


def bar(diff):
    names = {'shoulder_pan': '좌우', 'shoulder_lift': '어깨', 'elbow_flex': '팔꿈치', 'wrist_flex': '손목', 'wrist_roll': '회전'}
    out = []
    for m in tt.ARM:
        dv = diff[m]
        out.append(f'{names[m]} ' + ('✅' if abs(dv) < MATCH_TOL else f'{abs(dv):2.0f}'))
    return '  '.join(out) + '   (숫자가 줄어드는 쪽으로)'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--slot', type=int, default=2)
    ap.add_argument('-n', '--episodes', type=int, default=50)
    ap.add_argument('--test', action='store_true', help='저장 없이 흐름만 시험')
    ap.add_argument('--root', default=os.path.expanduser('~/il_data'))
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    ap.add_argument('--leader-port', default='/dev/omx_leader')
    ap.add_argument('--leader-id', default='omx_leader_arm')
    a = ap.parse_args()

    d = tt.load()
    name = f'pick_slot{a.slot}'
    if name not in d or len(d[name]) < LIFT_I:
        sys.exit(f'{name} 경로가 없거나 짧습니다 (tray_teach.py teach {name})')
    pts = [w['q'] for w in d[name]]
    home, p2, p3, p4 = pts[0], pts[1], pts[2], pts[3]
    p3o = dict(p3, gripper=tt.GRIP_OPEN)
    tool = TOOL.get(a.slot, f'slot{a.slot}')
    task = f'grasp the {tool} in slot {a.slot}'

    say(LINE)
    say(f'  모방학습 녹화: {a.slot}번 칸 ({tool}) {"[시험: 저장 안 함]" if a.test else ""}')
    say(LINE)
    paths = {k: cam_path(v) for k, v in CAMS.items()}
    for k, p in paths.items():
        say(f'  카메라 {k:5s}: {p or "❌ 못 찾음"}')
    if not all(paths.values()):
        sys.exit('카메라를 못 찾았습니다. USB 연결 확인 (v4l2-ctl --list-devices)')
    keys = Keys()
    say('\n  팔로워 팔이 home(접힌 자세)에 있나요? 연결하는 순간 힘이 잠깐 빠집니다.  [Enter = 예]')
    keys.wait()

    from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
    from lerobot.robots.omx_follower import OmxFollower, OmxFollowerConfig
    from lerobot.teleoperators.omx_leader import OmxLeader, OmxLeaderConfig

    t = OmxLeader(OmxLeaderConfig(port=a.leader_port, id=a.leader_id))
    try:
        t.connect()                                            # 리더 먼저: 없으면 팔로워는 건드리지 않음
    except Exception as e:
        sys.exit(f'리더 팔 연결 안 됨 ({a.leader_port}): USB·전원 확인. 팔로워는 건드리지 않았습니다.\n  {e}')
    cams = {k: OpenCVCameraConfig(index_or_path=p, fps=30, width=640, height=480) for k, p in paths.items()}
    r = OmxFollower(OmxFollowerConfig(port=a.follower_port, id=a.follower_id, cameras=cams,
                                      disable_torque_on_disconnect=False))
    r.connect()
    tt.apply_profile(r)
    if not tt.at_home(tt.now(r), d):
        tt.safe_end(r, d)
        t.disconnect()
        sys.exit('팔로워가 home 이 아닙니다. tray_teach.py go/off 로 home 에 둔 뒤 다시 실행하세요.')

    # 리더 그리퍼 열림·닫힘 값 재기 (쥐었는지 판단 기준)
    say('\n  리더 그리퍼를 활짝 연 채로 Enter')
    keys.wait()
    g_open = leader_q(t)['gripper']
    say('  리더 그리퍼를 꽉 닫은 채로 Enter')
    keys.wait()
    g_closed = leader_q(t)['gripper']
    if abs(g_open - g_closed) < 5:
        tt.safe_end(r, d)
        t.disconnect()
        sys.exit(f'리더 그리퍼 열림({g_open:.0f})과 닫힘({g_closed:.0f})이 거의 같습니다. 다시 실행하세요.')
    close_at = g_closed + (g_open - g_closed) * 0.35         # 이만큼 닫으면 '쥠'
    sign = 1 if g_open > g_closed else -1

    def leader_closed(g):
        return sign * (g - close_at) < 0

    dataset = None
    if not a.test:
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        from lerobot.datasets.pipeline_features import aggregate_pipeline_dataset_features, create_initial_features
        from lerobot.datasets.utils import combine_feature_dicts
        from lerobot.processor import make_default_processors
        tap, _, rop = make_default_processors()
        feats = combine_feature_dicts(
            aggregate_pipeline_dataset_features(pipeline=tap, initial_features=create_initial_features(
                action=r.action_features), use_videos=True),
            aggregate_pipeline_dataset_features(pipeline=rop, initial_features=create_initial_features(
                observation=r.observation_features), use_videos=True))
        root = os.path.join(a.root, f'slot{a.slot}_grasp')
        repo = f'local/gongubot_slot{a.slot}_grasp'
        if os.path.isdir(root):
            dataset = LeRobotDataset(repo, root=root)
            dataset.start_image_writer(num_processes=0, num_threads=4 * len(cams))
        else:
            dataset = LeRobotDataset.create(repo, FPS, root=root, robot_type=r.name, features=feats,
                                            use_videos=True, image_writer_threads=4 * len(cams))
        say(f'\n  저장 위치: {root}  (지금 {dataset.num_episodes}개)')

    from lerobot.datasets.utils import build_dataset_frame
    from lerobot.utils.constants import ACTION, OBS_STR

    saved = dataset.num_episodes if dataset else 0
    ep = 0
    grip_hold = None
    try:
        say('\n  팔이 칸 위로 갑니다...')
        go(r, dict(p2, gripper=tt.GRIP_OPEN))
        go(r, p3o)
        while saved < a.episodes:
            var = VARIATIONS[ep % len(VARIATIONS)]
            say(f'\n{LINE}\n  {saved + 1} / {a.episodes}   이번 배치: {var}\n{LINE}')
            say('  ① 공구를 그렇게 놓고 Enter   (s = 이 배치 건너뛰기, q = 그만)')
            keys.clear()
            while True:
                hold(r, p3o)
                k = keys.get()
                if k is not None:
                    break
                time.sleep(0.05)
            if k == 'q':
                break
            if k == 's':
                ep += 1
                continue

            # ② 맞추기: 팔로워는 3번에 서 있고, 리더가 다 맞으면 시작
            say('  ② 리더 팔을 칸 위 자세로 맞추세요 (그리퍼는 연 채로)')
            ok_since, last = None, 0.0
            while True:
                hold(r, p3o)
                lq = leader_q(t)
                diff = {m: p3[m] - lq[m] for m in tt.ARM}
                good = all(abs(v) < MATCH_TOL for v in diff.values()) and not leader_closed(lq['gripper'])
                if time.time() - last > 0.2:
                    print('\r     ' + bar(diff) + ('   그리퍼를 여세요' if leader_closed(lq['gripper']) else '') + ' ' * 8,
                          end='', flush=True)
                    last = time.time()
                if good:
                    ok_since = ok_since or time.time()
                    if time.time() - ok_since > MATCH_HOLD:
                        break
                else:
                    ok_since = None
                if keys.get() == 'q':
                    raise KeyboardInterrupt
                time.sleep(0.03)

            # ③ 녹화: 팔로워가 리더를 따라감
            say('\n  ③ ● 녹화 중 — 내려가서 손잡이를 쥐고 살짝 드세요 (r = 다시)')
            t0, latched, q_grasp, redo = time.time(), None, None, False
            while time.time() - t0 < EP_MAX:
                tic = time.time()
                lq = leader_q(t)
                if latched is None and leader_closed(lq['gripper']):
                    latched = time.time()
                    q_grasp = tt.now(r)
                    say('     쥠 ✊ (1초 뒤 끝)')
                act = {f'{m}.pos': lq[m] for m in tt.ARM}
                act['gripper.pos'] = tt.GRIP_FIRM if latched else tt.GRIP_OPEN
                obs = r.get_observation()
                r.send_action(act)
                if dataset is not None:
                    frame = {**build_dataset_frame(dataset.features, obs, prefix=OBS_STR),
                             **build_dataset_frame(dataset.features, act, prefix=ACTION), 'task': task}
                    dataset.add_frame(frame)
                if keys.get() == 'r':
                    redo = True
                    break
                if latched and time.time() - latched > AFTER_GRIP:
                    break
                time.sleep(max(0.0, 1.0 / FPS - (time.time() - tic)))
            cur = tt.now(r)
            grip_hold = cur['gripper']
            hold(r, dict(cur, gripper=tt.GRIP_FIRM if latched else tt.GRIP_OPEN))   # 이제 리더 무시

            # ④ 저장할지
            if latched is None and not redo:
                say('  ⏱ 시간 초과 (안 쥠) → 버림')
                redo = True
            if not redo:
                missed = cur['gripper'] < tt.GRIP_FIRM + 3           # 끝까지 닫힘 = 헛잡음 (SR-20)
                say('  ④ 잡혔나요?  Enter = 저장   r = 버리기' + ('   (그리퍼가 끝까지 닫혔어요: 헛잡은 듯)' if missed else ''))
                keys.clear()
                redo = keys.wait() == 'r'
            if dataset is not None:
                if redo:
                    dataset.clear_episode_buffer()
                else:
                    say('     저장 중...')
                    dataset.save_episode()
            if not redo:
                saved += 1
                ep += 1
                say(f'  ✅ 저장 {saved} / {a.episodes}' if dataset is not None else '  ✅ (시험이라 저장 안 함)')
            else:
                say('  ↩️ 버림, 같은 배치로 다시')

            # 정리: 쥔 자리에 내려놓고 칸 위로 (사람은 다음 배치로 다시 놓으면 됨)
            if latched and q_grasp is not None:
                go(r, dict(q_grasp, gripper=tt.GRIP_FIRM))
                tt.open_ramp(r, dict(q_grasp, gripper=tt.GRIP_OPEN), tt.GRIP_FIRM)
                go(r, dict(up_from(q_grasp, p3, p4), gripper=tt.GRIP_OPEN))
            else:
                go(r, dict(up_from(cur, p3, p4), gripper=tt.GRIP_OPEN))
            go(r, p3o)
            grip_hold = None
        say(f'\n  끝: 저장 {saved}개. 팔이 home 으로 갑니다...')
        go(r, dict(p2, gripper=tt.GRIP_OPEN))
        go(r, dict(home, gripper=tt.GRIP_OPEN))
    except KeyboardInterrupt:
        say('\n  멈춤 (Ctrl+C / q). 팔은 그 자리에서 힘 유지')
    finally:
        try:
            if dataset is not None:
                if dataset.episode_buffer and dataset.episode_buffer.get('size'):
                    dataset.clear_episode_buffer()
                dataset.finalize()
        except Exception as e:
            say(f'  (데이터 정리 중 문제: {e})')
        tt.safe_end(r, d, tt.GRIP_FIRM if grip_hold is not None and grip_hold < tt.GRIP_OPEN - 4 else None)
        try:
            t.disconnect()
        except Exception:
            pass


if __name__ == '__main__':
    main()
