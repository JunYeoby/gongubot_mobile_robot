"""도킹 계산 (ROS 없음, 시험용). 2026-12-14 D99·D100·D101.

Nav2 opennav_docking SimpleNonChargingDock (Jazzy 소스) 이 검출 자세를 도킹 자세로 바꾸는 규칙을 그대로 따라 설정값을 만든다:
  dock 회전 = (검출 회전) × (설정 회전) 의 yaw 만,  dock 위치 = 검출 위치 + Rz(dock yaw)·(tx, ty),  z = 0
  설정 회전 = tf2::Quaternion::setEuler(pitch, roll, yaw)  (tf2/Bullet: setEuler(Y축, X축, Z축) = Ry·Rx·Rz)
가르치기: 로봇을 그 자리에 두고 잰 마커 자세(카메라 기준) + 카메라 위치(로봇 기준) → 마커의 로봇 기준 자세 M →
  설정 회전 = M⁻¹ (그러면 그 자리에서 dock 회전 = 로봇 방향), (tx, ty) = −(M 의 x, y).
쿼터니언은 (x, y, z, w). numpy 만 씀 (노트북에 scipy 없어도 됨).
"""
import math

import numpy as np


# ---------- 회전 ----------
def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def q_inv(q):
    return np.array([-q[0], -q[1], -q[2], q[3]]) / float(np.dot(q, q))


def q_axis(axis, ang):
    s = math.sin(ang / 2)
    v = {'x': (s, 0, 0), 'y': (0, s, 0), 'z': (0, 0, s)}[axis]
    return np.array([*v, math.cos(ang / 2)])


def q_rpy(roll, pitch, yaw):
    """ROS 의 roll·pitch·yaw (고정축 x→y→z) = Rz·Ry·Rx."""
    return q_mul(q_axis('z', yaw), q_mul(q_axis('y', pitch), q_axis('x', roll)))


def q_rot(q, v):
    p = np.array([v[0], v[1], v[2], 0.0])
    return q_mul(q_mul(q, p), q_inv(q))[:3]


def q_yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def tf2_set_euler(yaw_y, pitch_x, roll_z):
    """tf2::Quaternion::setEuler(yaw, pitch, roll) 그대로 (Bullet: yaw = Y축, pitch = X축, roll = Z축)."""
    hy, hp, hr = yaw_y / 2, pitch_x / 2, roll_z / 2
    cy, sy, cp, sp, cr, sr = math.cos(hy), math.sin(hy), math.cos(hp), math.sin(hp), math.cos(hr), math.sin(hr)
    return np.array([cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy,
                     sr * cp * cy - cr * sp * sy,
                     cr * cp * cy + sr * sp * sy])


def solve_detection_rotation(q):
    """q 와 같은 회전이 되는 Nav2 설정 (roll, pitch, yaw). Nav2 는 setEuler(pitch, roll, yaw) = Ry(pitch)·Rx(roll)·Rz(yaw)."""
    x, y, z, w = q
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    roll = math.asin(max(-1.0, min(1.0, -r[1, 2])))      # X
    pitch = math.atan2(r[0, 2], r[2, 2])                  # Y
    yaw = math.atan2(r[1, 0], r[1, 1])                    # Z
    return roll, pitch, yaw


# ---------- 카메라 ----------
def camera_quat(pitch_up_deg, upside_down=True):
    """로봇(x 앞, y 왼쪽, z 위) 기준 카메라 광학 프레임(z 앞, x 오른쪽, y 아래)의 회전. 위로 pitch_up, 거꾸로 달면 광축으로 180°."""
    # 로봇 → 몸체(앞을 보는 카메라)를 위로 든 것: y축으로 −pitch
    q_body = q_axis('y', -math.radians(pitch_up_deg))
    # 몸체 → 광학: 광학 x = −몸 y, 광학 y = −몸 z, 광학 z = 몸 x  (= rpy(−90°, 0, −90°))
    q_opt = q_rpy(-math.pi / 2, 0.0, -math.pi / 2)
    q = q_mul(q_body, q_opt)
    if upside_down:
        q = q_mul(q, q_axis('z', math.pi))
    return q


def marker_in_base(rec, cam_xyz, cam_q):
    """가르치기 기록(카메라 기준 마커: x,y,z,roll,pitch,yaw) → 로봇 기준 (위치, 쿼터니언)."""
    qm = q_rpy(rec['roll'], rec['pitch'], rec['yaw'])
    p = q_rot(cam_q, [rec['x'], rec['y'], rec['z']]) + np.asarray(cam_xyz, float)
    return p, q_mul(cam_q, qm)


def dock_params(rec, cam_xyz, cam_q):
    """그 자리를 도킹 자리로 만드는 Nav2 SimpleNonChargingDock 설정."""
    p, qmb = marker_in_base(rec, cam_xyz, cam_q)
    roll, pitch, yaw = solve_detection_rotation(q_inv(qmb))
    return {'external_detection_translation_x': float(-p[0]), 'external_detection_translation_y': float(-p[1]),
            'external_detection_rotation_roll': roll, 'external_detection_rotation_pitch': pitch,
            'external_detection_rotation_yaw': yaw}


def nav2_refined(det_p, det_q, prm):
    """Nav2 getRefinedPose 를 흉내 (고정 프레임의 검출 자세 → 도킹 (x, y, yaw)). 시험·확인용."""
    qc = tf2_set_euler(prm['external_detection_rotation_pitch'], prm['external_detection_rotation_roll'],
                       prm['external_detection_rotation_yaw'])
    yaw = q_yaw(q_mul(det_q, qc))
    tx, ty = prm['external_detection_translation_x'], prm['external_detection_translation_y']
    return (det_p[0] + math.cos(yaw) * tx - math.sin(yaw) * ty, det_p[1] + math.sin(yaw) * tx + math.cos(yaw) * ty, yaw)


def pitch_from_markers(recs, lo=10.0, hi=70.0, step=0.1):
    """바닥과 평행한 마커들의 기울기로 카메라가 위로 든 각도 찾기 (마커 법선이 로봇 기준 아래를 향하게)."""
    best = None
    for k in range(int((hi - lo) / step) + 1):
        p = lo + k * step
        cq = camera_quat(p)
        err = 0.0
        for r in recs:
            _, q = marker_in_base(r, (0, 0, 0), cq)
            n = q_rot(q, [0, 0, 1])
            err += math.degrees(math.acos(max(-1.0, min(1.0, -n[2]))))
        if best is None or err < best[1]:
            best = (p, err)
    return best


# ---------- 단계 ----------
class ForwardGate:
    """2단계 (천장 → 테이블 아래 사이): 곧게 천천히 가다가 테이블 아래 마커가 **새 사진으로 연속 n 번** 잡히면 'found',
    max_dist 를 넘으면 'too_far', 그 밖엔 'go'.
    12-14 실기: 확인 주기(1/15초)마다 새 사진이 아직 안 온 것까지 '놓침'으로 쳐서 0 으로 되돌림 → 사진 간격 0.035~0.070초로
    들쭉날쭉해 5번을 못 채우고 61 cm 끝까지 감. → 새 사진이 왔을 때만 세고, 마지막 검출이 gap 초 넘게 지나면 0."""

    def __init__(self, n_consec=5, max_dist=0.8, gap=0.25):
        self.n, self.max_dist, self.gap = n_consec, max_dist, gap
        self.run, self.last_t = 0, None

    def update(self, now, det_t, travelled):
        """now = 지금 시각, det_t = 테이블 마커가 마지막으로 잡힌 시각(없으면 None), travelled = 간 거리 m."""
        if det_t is not None and det_t != self.last_t:      # 새로 잡힘
            self.run = self.run + 1 if (self.last_t is not None and det_t - self.last_t <= self.gap) else 1
            self.last_t = det_t
        elif self.last_t is not None and now - self.last_t > self.gap:
            self.run = 0                                        # 한동안 안 보임 (테이블 끝에서 깜빡임)
        if self.run >= self.n:
            return 'found'
        if travelled >= self.max_dist:
            return 'too_far'
        return 'go'


def dock_error(marker_now_base, marker_taught_base):
    """지금과 가르친 때의 '로봇 기준 마커' → 가르친 자리가 지금 로봇에서 어디인가 (앞 m, 왼쪽 m, 각도 rad, 평면).
    마커는 고정: 지금 로봇 기준 가르친 로봇 = (Rn·Rt⁻¹, pn − Rn·Rt⁻¹·pt). 0 이면 딱 그 자리."""
    (pn, qn), (pt, qt) = marker_now_base, marker_taught_base
    dyaw = q_yaw(qn) - q_yaw(qt)
    dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
    c, s = math.cos(dyaw), math.sin(dyaw)
    return (float(pn[0] - (c * pt[0] - s * pt[1])), float(pn[1] - (s * pt[0] + c * pt[1])), dyaw)


# ---------- 줄(lane) 도킹: 예전 팀 프로젝트(ros-repo-2 fleet_agent/docking) 방식 (12-14 D103) ----------
# 가르치기: 최종 자리에 손으로 반듯하게 → 로봇이 곧게 후진해 '줄 자리'(중간점) → 거기서 천장 마커를 잼.
# 도킹: 천장으로 줄 자리에 섬 → 멈춰서 재고 → 줄을 따라 곧게 (옆 오차만 살짝, 최대 몇 도) → 멈춰서 재고 마무리.
def se2(x, y, th):
    return (float(x), float(y), math.atan2(math.sin(th), math.cos(th)))


def se2_compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return se2(a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def se2_inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return se2(-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def lane_offset(pose, goal):
    """goal 을 지나고 goal 방향인 직선(줄)에서: (남은 거리 + 앞, 옆 + 왼쪽, 방향 오차 = pose − goal). ros-repo-2 table_dock 과 같음."""
    c, s = math.cos(-goal[2]), math.sin(-goal[2])
    dx, dy = pose[0] - goal[0], pose[1] - goal[1]
    rx, ry = c * dx - s * dy, s * dx + c * dy
    dth = math.atan2(math.sin(pose[2] - goal[2]), math.cos(pose[2] - goal[2]))
    return -rx, ry, dth


def lane_cmd(pose, goal, v, steer_max_deg=6.0, k_lat=3.0, k_head=2.5, w_max=0.25):
    """줄 따라 곧게: 옆으로 벗어난 만큼만 살짝 기울임 (최대 steer_max), 회전 속도 제한. → (v, w).
    ros-repo-2 corridor: LANE_K 3.0, LANE_STEER_DEG 6, LANE_W_MAX 0.25, w = 2.5·(목표 방향 − 지금)."""
    _, lat, dth = lane_offset(pose, goal)
    lim = math.radians(steer_max_deg)
    want = max(-lim, min(lim, -math.atan(k_lat * lat)))       # 왼쪽(+)으로 벗어나면 오른쪽으로 기울임
    if v < 0:
        want = -want                                           # 후진이면 반대로
    err = math.atan2(math.sin(want - dth), math.cos(want - dth))
    return v, max(-w_max, min(w_max, k_head * err))


def median_pose(recs):
    """여러 장의 마커 기록(x,y,z,roll,pitch,yaw) → 중앙값 (각도는 첫 값 기준으로 펼쳐서)."""
    out = {}
    for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        col = [r[k] for r in recs]
        if k in ('roll', 'pitch', 'yaw'):
            col = [c - 2 * math.pi * round((c - col[0]) / (2 * math.pi)) for c in col]
        out[k] = float(np.median(col))
    out['n'] = len(recs)
    return out


# ---------- 중간점 (12-15 D104): 최종에서 곧게 후진하며 멈춰 재고, 데이터로 줄 시작점을 고름 ----------
# 사용자 안 + ros-repo-2 record_all(D3 → 곧게 나와 N15) 와 같은 생각, 독립 검토 2건 같음.
# 넓은 중간점에서 멈춘 채 옆·방향을 다 맞추고, 테이블 아래로는 거의 직진만 (들어가며 고치면 몸을 틀어 테이블에 비빔·마커 놓침, D103).
def marker_px(rec, K, size=0.05, W=1280, H=720):
    """카메라 기준 마커 (x, y, z) → 화면 위 마커 가운데 (u, v) 와 화면 끝까지 남은 px (마커 반쪽만큼 뺌)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    z = max(rec['z'], 1e-3)
    u, v = fx * rec['x'] / z + cx, fy * rec['y'] / z + cy
    half = 0.5 * size * fx / z
    return u, v, float(min(u, W - u, v, H - v) - half)


class RecordGate:
    """후진 기록에서 한 걸음마다: 'go' 계속 / 'done' 정상 끝 / 'abort:이유' 안전 멈춤.
    id10 이 사라지는 건 당연히 오는 순간 (12-15 사용자) → id10 이 끊긴 뒤 id0 만 n_ceiling 걸음 연속 보이면 정상 끝.
    두 마커 사이가 잠깐 비는 곳이 있을 수 있어서, 둘 다 안 보이는 걸음이 n_blind 번 이어질 때만 멈춤. 최대 거리 넘으면 멈춤."""

    def __init__(self, max_back=1.0, n_ceiling=3, n_blind=3, lost_rate=0.5, ok_ceiling=0.6):
        self.max_back, self.n_ceiling, self.n_blind = max_back, n_ceiling, n_blind
        self.lost_rate, self.ok_ceiling = lost_rate, ok_ceiling
        self.table_lost = False
        self.run, self.blind = 0, 0

    def update(self, s, table_rate, ceiling_rate):
        """s = 최종에서 뒤로 간 거리 m, *_rate = 그 걸음에서 멈춰 잰 1초 동안 잡힌 비율 (0~1)."""
        table_ok = table_rate >= self.lost_rate
        ceil_ok = ceiling_rate >= self.ok_ceiling
        if not table_ok:
            self.table_lost = True
        self.blind = 0 if (table_ok or ceil_ok) else self.blind + 1
        if self.blind >= self.n_blind:
            return f'abort:{self.n_blind} 걸음 연속 테이블 마커도 천장 마커도 안 보임'
        if table_ok:
            self.run = 0                                  # 다시 보이면 처음부터 셈 (테이블 끝에서 깜빡임)
        elif self.table_lost:
            self.run = self.run + 1 if ceil_ok else 0
            if self.run >= self.n_ceiling:
                return 'done'
        if s >= self.max_back:
            return f'abort:{self.max_back * 100:.0f} cm 넘게 후진'
        return 'go'


def pick_mid(steps, min_rate=0.95, max_lat_std=0.002, max_yaw_std=math.radians(0.3), min_edge_px=120.0,
             lost_margin=0.10, inward=0.05, min_mid=0.15, max_mid=0.60):
    """후진 기록(걸음마다 멈춰 잰 통계) → 중간점.
    steps: [{s, table_rate, ceiling_rate, lat_std, yaw_std, edge_px, lat_bias, yaw_bias}] (s 오름차순, s = 최종에서 뒤로 m)
    규칙 (검토 2건): 최종에서부터 끊김 없이 조건을 다 만족하는 가장 먼 걸음 → id10 이 사라지는 곳보다 lost_margin 안쪽 → inward 만큼 더 안쪽.
    돌려줌: {'ok', 's_mid', 's_good', 's_lost', 'overlap': (s0, s1) 또는 None, 'why'}"""
    steps = sorted(steps, key=lambda d: d['s'])
    s_lost = next((d['s'] for d in steps if d['table_rate'] < 0.5), steps[-1]['s'] if steps else 0.0)

    def good(d):
        return (d['table_rate'] >= min_rate and d['lat_std'] <= max_lat_std and d['yaw_std'] <= max_yaw_std
                and d['edge_px'] >= min_edge_px)
    s_good, why = None, ''
    for d in steps:
        if not good(d):
            why = (f"{d['s'] * 100:.0f} cm 에서 조건 벗어남 (잡힘 {d['table_rate'] * 100:.0f}%, 옆 흔들림 {d['lat_std'] * 1000:.1f} mm, "
                   f"각도 흔들림 {math.degrees(d['yaw_std']):.2f}°, 화면 끝 {d['edge_px']:.0f} px)")
            break
        s_good = d['s']
    ov = [d['s'] for d in steps if d['table_rate'] >= min_rate and d['ceiling_rate'] >= 0.8]
    out = {'s_good': s_good, 's_lost': s_lost, 'overlap': (min(ov), max(ov)) if ov else None, 'why': why}
    if s_good is None:
        return {**out, 'ok': False, 's_mid': None, 'why': why or '기록 없음'}
    s_mid = min(s_good, s_lost - lost_margin) - inward
    s_mid = min(s_mid, max_mid)
    if s_mid < min_mid:
        return {**out, 'ok': False, 's_mid': s_mid, 'why': f'중간점이 너무 가까움 ({s_mid * 100:.0f} cm < {min_mid * 100:.0f} cm) — {why}'}
    return {**out, 'ok': True, 's_mid': float(s_mid)}


def mid_pose(goal, s_mid):
    """가르친 최종 자리(odom) 에서 곧게 s_mid 뒤 = 중간점 (같은 방향). ros-repo-2: d3 = n15 − s_out 와 같은 줄."""
    return se2_compose(goal, (-float(s_mid), 0.0, 0.0))


def side_fix_plan(lat, remain, alpha_max_deg=8.0, min_straight=0.20):
    """중간점에서 옆 오차 고치기 (차동 바퀴는 옆으로 못 감): 작게 돌고(α) → 비스듬히 d → 원래 방향.
    lat = 줄에서 왼쪽(+) 어긋남, remain = 최종까지 남은 거리. 앞으로 가면 남은 직진이 min_straight 아래가 될 때는 뒤로.
    돌려줌 (줄 방향에 더할 각 rad, 움직일 거리 m: + 앞 / − 뒤)."""
    a = math.radians(alpha_max_deg)
    d = abs(lat) / math.sin(a)
    sgn = 1.0 if lat > 0 else -1.0
    if remain - d * math.cos(a) >= min_straight:
        return -sgn * a, d                     # 앞으로 가며 오른쪽(왼쪽으로 어긋났으면)으로
    return sgn * a, -d                         # 뒤로 가며: 왼쪽으로 어긋났으면 머리를 왼쪽으로 돌려 후진 = 오른쪽으로


def step_stats(s, table_recs, n_ceiling, n_expected, pose, start, final_rec, cam, cam_q, K):
    """후진 기록의 한 걸음 (멈춘 채 1초): 그 자리에서 잰 테이블 마커들로 '최종 자리'를 다시 계산해
    처음(손으로 둔 진짜 최종, odom start) 과 비교 → 흔들림(std)·치우침(median, odom 미끄러짐 포함).
    table_recs = 카메라 기준 마커 기록들, n_ceiling = 천장 마커 잡힌 장수, n_expected = 1초 동안 와야 할 장수."""
    rate = min(1.0, len(table_recs) / max(1.0, n_expected))
    out = {'s': float(s), 'table_rate': rate, 'ceiling_rate': min(1.0, n_ceiling / max(1.0, n_expected)),
           'lat_std': float('inf'), 'yaw_std': float('inf'), 'lat_bias': None, 'yaw_bias': None, 'along_bias': None,
           'edge_px': -1.0, 'n': len(table_recs)}
    if len(table_recs) < 3:
        return out
    fb = marker_in_base(final_rec, cam, cam_q)
    errs = []
    for r in table_recs:
        g = se2_compose(pose, dock_error(marker_in_base(r, cam, cam_q), fb))
        errs.append(se2_compose(se2_inv(start), g))
    e = np.array(errs)
    med = median_pose(table_recs)
    out.update(lat_std=float(np.std(e[:, 1])), yaw_std=float(np.std(e[:, 2])), along_bias=float(np.median(e[:, 0])),
               lat_bias=float(np.median(e[:, 1])), yaw_bias=float(np.median(e[:, 2])), edge_px=marker_px(med, K)[2],
               marker=med)
    return out
