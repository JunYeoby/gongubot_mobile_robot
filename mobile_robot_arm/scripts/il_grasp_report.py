#!/usr/bin/env python3
"""정책 잡기 기록(il_grasp.jsonl) 한눈에 보기 (12-09). 읽기만 함, 로봇·ROS 필요 없음.

  python3 il_grasp_report.py              # 오늘
  python3 il_grasp_report.py 20261209     # 그날
  python3 il_grasp_report.py all          # 전부

열: 시각, 결과, 배속, start→grip(초), 추론 횟수·최대(ms), 멈춤 수,
    쥐는 순간 좌우(joint1)·회전(joint5) 각도 = 놓임새 짐작용,
    그리퍼 위치(held/lifted, LeRobot 단위), 그리퍼 전류(held/lifted, 원시값) = 빈손 기준용, 가장 깊이(칸 위 0 → 4번 점 1, 기준 넘으면 too_deep)
멈춤이 있었던 판은 아래에 멈춤마다 한 줄 (종류·시간·음성 인식·GC·GPU)
"""
import glob
import json
import math
import os
import sys
import time

ROOT = os.path.expanduser('~/robot_logs')


def files(arg):
    if arg == 'all':
        return sorted(glob.glob(os.path.join(ROOT, '*', 'il_grasp.jsonl')))
    return [os.path.join(ROOT, arg or time.strftime('%Y%m%d'), 'il_grasp.jsonl')]


def deg(rec, phase, j):
    q = (rec.get(phase) or {}).get('q', {})
    return f'{math.degrees(q[j]):6.1f}' if j in q else '     -'


def jump(r, p6):
    """들어 올린 자세 → 6번 점: 가장 많이 도는 관절과 각도 (미션이 이 한 구간에서 돌림 = '팍' 튀는 원인 후보)."""
    q, p = (r.get('lifted') or {}).get('q'), p6.get(r.get('slot'))
    if not q or not p:
        return '-'
    m = max((j for j in p if j in q and j.startswith('joint')), key=lambda j: abs(q[j] - p[j]))
    names = {'joint1': '좌우', 'joint2': '어깨', 'joint3': '팔꿈치', 'joint4': '손목', 'joint5': '회전'}
    return f'{names.get(m, m)} {math.degrees(p[m] - q[m]):+.0f}°'


def num(v, f='{:5.1f}'):
    return f.format(v) if isinstance(v, (int, float)) else '    -'


def to_p6():
    """칸별 경로 6번 점(정책 뒤 미션이 이어 가는 점) 자세 [rad]. 못 읽으면 {} (PYTHONPATH 에 mobile_robot_arm 필요)."""
    try:
        from mobile_robot_arm import arm_core as core
        from mobile_robot_arm import il_core as c
        d = core.load()
        return {s: c.to_rad(d[f'pick_slot{s}'][5]['q']) for s in (1, 2) if len(d.get(f'pick_slot{s}', [])) >= 6}
    except Exception:
        return {}


def main():
    p6 = to_p6()
    arg = sys.argv[1] if len(sys.argv) > 1 else ''
    rows = []
    for p in files(arg):
        if not os.path.exists(p):
            print(f'기록 없음: {p}')
            continue
        for line in open(p, encoding='utf-8'):
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    if not rows:
        return
    print('시각      결과       배속 start→grip 추론(번/최대ms) 멈춤 | 쥘때 좌우°  회전° | 그리퍼위치 held lifted | 그리퍼전류 held lifted | 깊이 | 들어올린 뒤→6번 점 가장 큰 차이')
    for r in rows:
        t = lambda k: (r.get(k) or {}).get('t')
        sg = t('grip') - t('start') if t('grip') and t('start') else None
        inf = r.get('infer', {})
        cur = lambda k: (r.get(k) or {}).get('cur', {}).get('gripper')
        gp = lambda k: (r.get(k) or {}).get('grip_pos')
        print(f'{r.get("time", "")[-8:]}  {r.get("reason", "?"):10s} {num(r.get("speed"), "{:4.2f}")} '
              f'{num(sg, "{:8.1f}s")}   {inf.get("n", 0):3d}/{inf.get("max_ms", 0):5.0f}   {len(r.get("stalls", [])):3d}  |'
              f'   {deg(r, "grip", "joint1")} {deg(r, "grip", "joint5")} |'
              f'           {num(gp("held"))} {num(gp("lifted"))} |'
              f'          {num(cur("held"), "{:5}")} {num(cur("lifted"), "{:5}")} | '
              f'{num(inf.get("depth_stop", inf.get("depth_max")), "{:4.2f}")} | {jump(r, p6)}')
        for x in r.get('stalls', []):
            print(f'    ⏸️ {x.get("kind")} {x.get("sec", 0) * 1000:.0f}ms {x.get("detail", "")} | 음성 {"중" if x.get("voice_busy") else "-"} '
                  f'GC {x.get("gc_ms_2s")}ms 부하 {" ".join(x.get("loadavg", []))} | GPU {x.get("gpu", "?")} {x.get("gpu_apps", "")}')
    ok = [r for r in rows if r.get('reason') == 'ok']
    sgs = sorted(r['grip']['t'] - r['start']['t'] for r in ok if 't' in (r.get('grip') or {}) and 't' in (r.get('start') or {}))
    if sgs:
        print(f'\n성공 {len(ok)}/{len(rows)}번, start→grip 가장 짧음 {sgs[0]:.1f}s · 가운데 {sgs[len(sgs) // 2]:.1f}s · 가장 김 {sgs[-1]:.1f}s')


if __name__ == '__main__':
    main()
