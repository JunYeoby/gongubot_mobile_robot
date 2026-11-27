#!/usr/bin/env python3
"""grip_probe.py - 그리퍼·손목 전류 재기 ("잡았나 확인", "당기면 놓기" 기준값 정하기용)

LeRobot venv(~/venv/il)에서 실행. robot / lerobot-teleoperate / tray_teach 는 꺼 둘 것 (같은 포트). 리더 팔은 필요 없다.

  python grip_probe.py --pose give_test     # 저장한 건넴 자세로 가서 단계별 안내대로 재기
  python grip_probe.py --pose give_test --open 60 --close 10   # 그리퍼 열림/닫힘 값 지정

화면이 흐르지 않는다: 단계마다 안내가 나오면 Enter 만 누르면 되고, 재는 동안은 한 줄만 바뀐다.
  1. 빈손으로 닫기          (empty)
  2. 공구를 끼우고 닫기     (tool)
  3. 공구를 손으로 잡기만   (touch)
  4. 받아 가듯 당기기       (pull)
끝나면 요약표 + ~/grip_probe.csv. 마지막에 팔 힘이 빠지니 손으로 받칠 것. Ctrl+C 로 언제든 중단 (힘 OFF).

재는 값 (XL330: 그리퍼·손목. 전류 단위 mA): 그리퍼 위치(0~100)·전류, 손목 굽힘·회전 전류, 팔 관절이 밀린 정도
"""
import argparse
import csv
import os
import sys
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


class Probe:
    def __init__(self, r, hold):
        self.r, self.target, self.rows, self.t0 = r, dict(hold), [], time.time()

    def grip(self, v):
        self.target['gripper'] = float(v)
        self.r.send_action({f'{m}.pos': x for m, x in self.target.items()})
        time.sleep(1.0)                                   # 그리퍼가 다 움직일 시간

    def record(self, label, sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            pos = tt.now(self.r)
            cur = read_current(self.r)
            row = {'t': round(time.time() - self.t0, 2), 'label': label, 'grip_pos': pos['gripper'],
                   'grip_mA': cur['gripper'], 'wflex_mA': cur['wrist_flex'], 'wroll_mA': cur['wrist_roll'],
                   'grip_dev': round(pos['gripper'] - self.target['gripper'], 2),
                   'arm_dev': round(max(abs(pos[m] - self.target[m]) for m in tt.ARM), 2)}
            self.rows.append(row)
            left = t_end - time.time()
            sys.stdout.write(f'\r  [{label}] 남은 {left:3.1f}s | 그리퍼 위치 {row["grip_pos"]:6.1f} '
                             f'전류 {row["grip_mA"]:5d} mA | 손목 {row["wflex_mA"]:5d}/{row["wroll_mA"]:5d} mA '
                             f'| 팔 밀림 {row["arm_dev"]:4.1f}   ')
            sys.stdout.flush()
            time.sleep(1.0 / HZ)
        print()


def ask(msg):
    input(f'\n▶ {msg}  [Enter] ')


def summary(rows):
    with open(CSV, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f'\n저장: {CSV} ({len(rows)}줄)\n')
    print(f'{"단계":>6} | {"그리퍼 위치 평균":>12} | {"그리퍼 mA 평균/최대":>16} | {"손목굽힘 mA 최대":>12} | '
          f'{"손목회전 mA 최대":>12} | {"팔 밀림 최대":>8}')
    for lab in dict.fromkeys(x['label'] for x in rows):
        g = [x for x in rows if x['label'] == lab]
        avg = lambda k: sum(x[k] for x in g) / len(g)          # noqa: E731
        mx = lambda k: max(abs(x[k]) for x in g)               # noqa: E731
        print(f'{lab:>6} | {avg("grip_pos"):12.1f} | {avg("grip_mA"):7.0f} / {mx("grip_mA"):6.0f} | '
              f'{mx("wflex_mA"):12.0f} | {mx("wroll_mA"):12.0f} | {mx("arm_dev"):8.1f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose', default='', help='tray_teach 경로 이름. 그 1번 점으로 먼저 이동')
    ap.add_argument('--open', type=float, default=60.0, help='그리퍼 열림 값')
    ap.add_argument('--close', type=float, default=10.0, help='그리퍼 닫힘 값')
    ap.add_argument('--sec', type=float, default=3.0, help='단계마다 재는 시간 (당기기는 +2초)')
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    a = ap.parse_args()

    r = tt.follower(a)
    p = None
    try:
        if a.pose:
            d = tt.load()
            if a.pose not in d:
                sys.exit(f'저장된 경로 없음: {a.pose}')
            tt.move(r, d[a.pose][0]['q'], tt.VEL_NORMAL, 1.0)      # 경계 넘음 위험이면 여기서 거부됨
        hold = tt.now(r)
        r.send_action({f'{m}.pos': v for m, v in hold.items()})
        p = Probe(r, hold)
        print(f'팔이 지금 자세에서 힘을 유지합니다. 그리퍼 열림 {a.open:g} / 닫힘 {a.close:g}'
              f' (반대면 --open/--close 를 바꿔서 다시)')

        ask('0. 그리퍼를 열었다 닫아 봅니다 (손가락 넣지 마세요)')
        p.grip(a.open)
        p.grip(a.close)
        ask('1. 빈손으로 닫힌 상태를 잽니다')
        p.record('empty', a.sec)
        ask('2. 그리퍼를 엽니다')
        p.grip(a.open)
        ask('   공구를 손가락 사이에 넣고 받치고 계세요. Enter 를 누르면 닫습니다')
        p.grip(a.close)
        ask('   손을 떼세요. 공구를 쥔 상태를 잽니다')
        p.record('tool', a.sec)
        ask('3. 공구를 손으로 "잡기만" 하세요 (당기지 말기). 잡았으면')
        p.record('touch', a.sec)
        ask('4. Enter 를 누르고 받아 가듯 공구를 살짝 → 세게 당기세요')
        p.record('pull', a.sec + 2)
        ask('끝. 팔을 손으로 받치세요. 힘을 뺍니다')
    except KeyboardInterrupt:
        print('\n중단')
    finally:
        tt.release(r)
    if p and p.rows:
        summary(p.rows)


if __name__ == '__main__':
    main()
