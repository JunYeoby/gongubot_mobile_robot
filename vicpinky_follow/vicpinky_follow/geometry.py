"""카메라 방향 + 라이다 점 → 사람 위치. ROS와 무관한 순수 계산."""
import math

import numpy as np


def scan_to_points(ranges, angle_min, angle_inc, range_min, range_max, tf_xyyaw):
    """LaserScan → base_link 기준 (N,2) 점. tf_xyyaw = 라이다의 base_link 기준 (x, y, yaw)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    r, a = r[ok], a[ok]
    tx, ty, yaw = tf_xyyaw
    a = a + yaw
    return np.stack([tx + r * np.cos(a), ty + r * np.sin(a)], axis=1)


def find_person(points, cam_xy, ray_angle, tol=math.radians(6), max_dist=4.0, depth=0.3):
    """카메라에서 ray_angle 방향(± tol)에 있는 가장 가까운 물체(다리)의 위치.

    points: base_link 기준 (N,2). 반환: (x, y) 또는 None
    """
    if len(points) == 0:
        return None
    d = points - np.asarray(cam_xy)
    ang = np.arctan2(d[:, 1], d[:, 0])
    diff = np.abs((ang - ray_angle + math.pi) % (2 * math.pi) - math.pi)
    dist = np.hypot(d[:, 0], d[:, 1])
    sel = (diff < tol) & (dist < max_dist)
    if not np.any(sel):
        return None
    cand, cd = points[sel], dist[sel]
    near = cd < cd.min() + depth          # 가장 가까운 덩어리만 (뒤쪽 벽 제외)
    x, y = np.median(cand[near], axis=0)
    return float(x), float(y)


def front_clearance(points, half_width=0.30, front_x=0.35):
    """로봇 앞쪽 통로(폭 2*half_width)에서 가장 가까운 점까지의 x 거리. 앞에 아무것도 없으면 inf."""
    if len(points) == 0:
        return math.inf
    m = (points[:, 0] > front_x) & (np.abs(points[:, 1]) < half_width)
    return float(points[m, 0].min() - front_x) if np.any(m) else math.inf
