"""손 위치 따라 건네기: 계산만 (ROS·팔 없음, 테스트 쉽게).

나눈 역할 (팔을 뻗은 채로는 바퀴를 움직이지 않는다)
  좌우: 바퀴로 제자리 회전 → 손이 화면에서 그리퍼 열(u_ref)에 오게
  높이: 팔. tray_teach 로 찍은 give_grid 3자세(높게·가운데·낮게)를 손 높이(v)에 맞게 섞음. pan 은 그대로
  거리: 어깨 폭(픽셀)으로 대략 판단 → 너무 멀면 "조금 더 가까이 와 주세요"

보정 파일 ~/give_grid.json (give_calib 이 만듦)
  {"u_ref": 그리퍼가 화면에 보이는 가로 위치,
   "points": [{"i": 1, "u": .., "v": ..}, ...]}   ← give_grid 의 i번 자세일 때 그리퍼 앞에 댄 손목 위치
"""
import json
import math
import os
import statistics

CALIB_FILE = os.path.expanduser('~/give_grid.json')
MIN_CONF = 0.5
PALM_K = 0.3            # 손바닥 ≈ 손목 + 0.3 × (손목 − 팔꿈치). 손목 키포인트는 손바닥보다 팔 쪽에 있음


def palm(p, side, min_conf=MIN_CONF):
    """(u, v) 손바닥 추정. 팔꿈치가 안 보이면 손목 그대로."""
    w, e = p[side + 'w'], p.get(side + 'e')
    if e and e[2] >= min_conf:
        return w[0] + PALM_K * (w[0] - e[0]), w[1] + PALM_K * (w[1] - e[1])
    return w[0], w[1]


def load_calib(path=CALIB_FILE):
    try:
        with open(path) as f:
            c = json.load(f)
        if c.get('points') and 'u_ref' in c:
            return c
    except (OSError, ValueError):
        pass
    return None


def offered_hand(msg, ref_uv, min_conf=MIN_CONF):
    """/person/wrists 한 프레임 → 건네받으려는 손 {'u','v','sh_w','id'} 또는 None.
    가장 가까운 사람 = 박스가 가장 큰 사람. 그 사람의 손목 중 그리퍼(ref_uv)에 더 가까운 쪽."""
    people = msg.get('people') or []
    if not people:
        return None
    p = max(people, key=lambda x: (x['box'][2] - x['box'][0]) * (x['box'][3] - x['box'][1]))
    best = None
    for side in ('l', 'r'):
        if p[side + 'w'][2] < min_conf:
            continue
        u, v = palm(p, side, min_conf)
        d = math.hypot(u - ref_uv[0], v - ref_uv[1])
        if best is None or d < best[0]:
            best = (d, u, v)
    if best is None:
        return None
    sh_w = None
    if p['ls'][2] >= min_conf and p['rs'][2] >= min_conf:
        sh_w = abs(p['ls'][0] - p['rs'][0])
    return {'u': best[1], 'v': best[2], 'sh_w': sh_w, 'id': p['id']}


class HandFilter:
    """최근 window 초 손 위치. 충분히 모이고 흔들림(중앙값 절대편차)이 tol px 안이면 안정."""

    def __init__(self, window=0.6, tol=20.0, min_n=5):
        self.window, self.tol, self.min_n = window, tol, min_n
        self.buf = []

    def add(self, t, u, v):
        self.buf.append((t, u, v))
        self.buf = [b for b in self.buf if t - b[0] <= self.window]

    def clear(self):
        self.buf = []

    def median(self):
        if not self.buf:
            return None
        return (statistics.median(b[1] for b in self.buf), statistics.median(b[2] for b in self.buf))

    def stable(self):
        """안정이면 (u, v) 중앙값, 아니면 None."""
        if len(self.buf) < self.min_n:
            return None
        mu, mv = self.median()
        mad = max(statistics.median(abs(b[1] - mu) for b in self.buf),
                  statistics.median(abs(b[2] - mv) for b in self.buf))
        return (mu, mv) if mad <= self.tol else None


def yaw_error_deg(u, u_ref, width, hfov_deg):
    """손이 그리퍼 열보다 오른쪽(+)이면 양수 → 로봇은 오른쪽(시계 방향, -z)으로 돌아야 함."""
    return (u - u_ref) / width * hfov_deg


def grid_by_v(calib, grid_q):
    """보정점과 give_grid 자세 짝: [(v, q)] 를 v 오름차순 (화면 위 = 높은 손 먼저)."""
    out = []
    for p in calib['points']:
        i = p['i'] - 1
        if 0 <= i < len(grid_q):
            out.append((p['v'], grid_q[i]))
    return sorted(out, key=lambda x: x[0])


def blend_height(v, pairs):
    """손 높이 v 에 맞는 자세: 이웃한 두 자세를 선형으로 섞음. 범위 밖이면 끝 자세 (그 밖으로는 안 감)."""
    if not pairs:
        return None
    if v <= pairs[0][0]:
        return dict(pairs[0][1])
    if v >= pairs[-1][0]:
        return dict(pairs[-1][1])
    for (v0, q0), (v1, q1) in zip(pairs, pairs[1:]):
        if v0 <= v <= v1:
            s = (v - v0) / (v1 - v0) if v1 > v0 else 0.0
            return {m: q0[m] + (q1[m] - q0[m]) * s for m in q0}
    return dict(pairs[-1][1])


def envelope(qs, margin=2.0):
    """찍어 둔 자세들의 관절별 [최소-margin, 최대+margin]. 섞은 자세가 이 밖이면 거부."""
    keys = qs[0].keys()
    return {m: (min(q[m] for q in qs) - margin, max(q[m] for q in qs) + margin) for m in keys}


def inside(q, env):
    return all(env[m][0] <= q[m] <= env[m][1] for m in env if m in q)


def step_toward(cur, target, max_step):
    """cur → target 을 관절마다 max_step 이하로 (따라가기를 부드럽게)."""
    return {m: cur[m] + max(-max_step, min(max_step, target[m] - cur[m])) for m in target}


def max_diff(a, b):
    return max(abs(a[m] - b[m]) for m in a if m in b)
