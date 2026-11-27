#!/usr/bin/env python3
"""grip_probe.py - 그리퍼·손목 전류 재기 ("잡았나 확인", "당기면 놓기" 기준값 정하기용)

LeRobot venv(~/venv/il)에서 실행. robot / lerobot-teleoperate / tray_teach 는 꺼 둘 것 (같은 포트).
리더 팔은 필요 없다. 팔로워는 지금 자세(또는 --pose 로 지정한 저장 자세)에서 힘을 유지한 채 값을 찍는다.

  python grip_probe.py                    # 지금 자세 그대로 힘 주고 재기
  python grip_probe.py --pose give_test   # tray_teach 로 저장한 경로 give_test 의 1번 점으로 가서 재기

실행 중 입력 (글자 + Enter)
  <이름>    지금부터 찍히는 값에 이름표 붙이기. 예: empty / tool / pull / touch
  g <값>    그리퍼 목표값 바꾸기 (0~100, 저장 자세의 그리퍼 값을 참고). 예: g 30
  q         끝내기 → 이름표별 요약 출력 + ~/grip_probe.csv 저장 (팔 힘 OFF, 손으로 받칠 것)
Ctrl+C 도 끝내기와 같음.

재는 값 (XL330: 그리퍼·손목. 전류 단위 mA)
  gripper 위치(0~100), gripper 전류, wrist_flex 전류, wrist_roll 전류, 그리고 힘 줄 때 자세에서 밀린 정도
"""
import argparse
import csv
import os
import queue
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tray_teach as tt  # noqa: E402

CUR_MOTORS = ['gripper', 'wrist_flex', 'wrist_roll']     # 셋 다 XL330 (Present_Current 있음)
CSV = os.path.expanduser('~/grip_probe.csv')
HZ = 20


def signed16(v):
    v = int(v)
    return v - 65536 if v > 32767 else v


def read_current(r):
    try:
        raw = r.bus.sync_read('Present_Current', CUR_MOTORS, normalize=False)
    except TypeError:                                    # LeRobot 버전에 따라 normalize 인자가 없을 수 있음
        raw = r.bus.sync_read('Present_Current', CUR_MOTORS)
    return {m: signed16(raw[m]) for m in CUR_MOTORS}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose', default='', help='tray_teach 경로 이름. 그 1번 점으로 먼저 이동')
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    a = ap.parse_args()

    r = tt.follower(a)
    try:
        if a.pose:
            d = tt.load()
            if a.pose not in d:
                sys.exit(f'저장된 경로 없음: {a.pose}')
            tt.move(r, d[a.pose][0]['q'], tt.VEL_NORMAL, 1.0)
        hold = tt.now(r)                                  # 이 자세를 기준으로 '밀린 정도'를 잰다
        r.send_action({f'{m}.pos': v for m, v in hold.items()})
        target = dict(hold)

        q = queue.Queue()
        threading.Thread(target=lambda: [q.put(l.strip()) for l in sys.stdin], daemon=True).start()
        print('이름표를 입력하고 Enter (예: empty, tool, pull). g <값> = 그리퍼 목표, q = 끝')
        label, rows = 'start', []
        t0 = time.time()
        last_print = 0.0
        while True:
            try:
                k = q.get_nowait()
            except queue.Empty:
                k = None
            if k == 'q':
                break
            if k and k.startswith('g '):
                try:
                    target['gripper'] = float(k.split()[1])
                    r.send_action({f'{m}.pos': v for m, v in target.items()})
                    print(f'  그리퍼 목표 → {target["gripper"]}')
                except (ValueError, IndexError):
                    print('  형식: g 30')
            elif k:
                label = k
                print(f'  이름표: {label}')

            pos = tt.now(r)
            cur = read_current(r)
            dev = max(abs(pos[m] - target[m]) for m in tt.ARM)          # 팔 관절이 밀린 최대 정도
            row = {'t': round(time.time() - t0, 2), 'label': label, 'grip_pos': pos['gripper'],
                   'grip_mA': cur['gripper'], 'wflex_mA': cur['wrist_flex'], 'wroll_mA': cur['wrist_roll'],
                   'grip_dev': round(pos['gripper'] - target['gripper'], 2), 'arm_dev': round(dev, 2)}
            rows.append(row)
            if time.time() - last_print > 0.25:
                last_print = time.time()
                print(f'[{label:>6}] 그리퍼 위치 {row["grip_pos"]:6.1f} (목표와 {row["grip_dev"]:+5.1f}) '
                      f'전류 {row["grip_mA"]:5d} mA | 손목 굽힘 {row["wflex_mA"]:5d} 회전 {row["wroll_mA"]:5d} mA '
                      f'| 팔 밀림 {row["arm_dev"]:4.1f}')
            time.sleep(1.0 / HZ)
    except KeyboardInterrupt:
        print()
    finally:
        tt.release(r)

    if not rows:
        return
    with open(CSV, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f'\n저장: {CSV} ({len(rows)}줄)\n')
    print(f'{"이름표":>8} {"개수":>4} | {"그리퍼 위치 평균":>14} | {"그리퍼 mA 평균/최대":>18} | '
          f'{"손목굽힘 mA 최대":>14} | {"손목회전 mA 최대":>14} | {"팔 밀림 최대":>10}')
    for lab in dict.fromkeys(r_['label'] for r_ in rows):
        g = [x for x in rows if x['label'] == lab]
        avg = lambda k: sum(x[k] for x in g) / len(g)          # noqa: E731
        mx = lambda k: max(abs(x[k]) for x in g)               # noqa: E731
        print(f'{lab:>8} {len(g):>4} | {avg("grip_pos"):14.1f} | {avg("grip_mA"):8.0f} / {mx("grip_mA"):6.0f}  | '
              f'{mx("wflex_mA"):14.0f} | {mx("wroll_mA"):14.0f} | {mx("arm_dev"):10.1f}')


if __name__ == '__main__':
    main()
