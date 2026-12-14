"""조립대 도킹 계산 (12-14 D101): Nav2 SimpleNonChargingDock 규칙대로 가르친 자리가 그대로 나오는지."""
import json
import math
import os
import sys

import numpy as np
import pytest
import yaml

ROOT = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, os.path.join(ROOT, 'mobile_robot_docking'))
from mobile_robot_docking import dock_core as dc  # noqa: E402
from mobile_robot_docking import make_config as mc  # noqa: E402

DATA = os.path.join(ROOT, 'mobile_robot_docking', 'data')
START = json.load(open(os.path.join(DATA, 'dock_pose_assembly_start.json')))
FINAL = json.load(open(os.path.join(DATA, 'dock_pose_assembly_final.json')))
CAM = (0.13, 0.0, 0.61)


def same_rot(a, b):
    return abs(abs(float(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b)))) - 1) < 1e-9


def test_tf2_set_euler_is_y_then_x_then_z():
    a, b, c = 0.3, -0.4, 1.1
    ref = dc.q_mul(dc.q_axis('y', a), dc.q_mul(dc.q_axis('x', b), dc.q_axis('z', c)))
    assert same_rot(dc.tf2_set_euler(a, b, c), ref)


def test_solve_rotation_roundtrip():
    q = dc.q_rpy(0.7, -0.3, 2.5)
    r, p, y = dc.solve_detection_rotation(q)
    assert same_rot(dc.tf2_set_euler(p, r, y), q)               # Nav2: setEuler(pitch, roll, yaw)


def test_camera_tilt_from_both_markers_is_36_deg():
    pitch, err = dc.pitch_from_markers([START, FINAL])
    assert abs(pitch - 36.0) < 0.5 and err < 3.0
    pf, _ = dc.marker_in_base(FINAL, CAM, dc.camera_quat(36.0))
    assert abs(pf[2] - 0.706) < 0.01                             # 테이블 아랫면 ≈ 71 cm
    assert 0.2 < pf[0] < 0.3 and abs(pf[1]) < 0.05               # 로봇 앞 25 cm, 거의 가운데


@pytest.mark.parametrize('rec', [START, FINAL], ids=['start', 'final'])
@pytest.mark.parametrize('pose', [(0, 0, 0), (1.0, 2.0, 30), (-0.4, 0.7, -120)])
def test_taught_spot_comes_back_anywhere(rec, pose):
    """가르칠 때 로봇이 odom 의 어디에 있었든, 도킹 서버 규칙으로 계산한 도킹 자리 = 그 로봇 자리."""
    cq = dc.camera_quat(36.0)
    prm = dc.dock_params(rec, CAM, cq)
    p, q = dc.marker_in_base(rec, CAM, cq)
    qw = dc.q_axis('z', math.radians(pose[2]))
    pw = dc.q_rot(qw, p) + np.array([pose[0], pose[1], 0.0])
    x, y, yaw = dc.nav2_refined(pw, dc.q_mul(qw, q), prm)
    assert abs(x - pose[0]) < 1e-6 and abs(y - pose[1]) < 1e-6
    assert abs(math.atan2(math.sin(yaw - math.radians(pose[2])), math.cos(yaw - math.radians(pose[2])))) < 1e-6


def test_dock_error_zero_at_taught_and_sign():
    cq = dc.camera_quat(36.0)
    taught = dc.marker_in_base(FINAL, CAM, cq)
    assert np.allclose(dc.dock_error(taught, taught), (0, 0, 0), atol=1e-9)
    # 로봇이 가르친 자리보다 3 cm 뒤에 있으면 마커가 3 cm 더 멀리 보임 → 가르친 자리는 앞 +3 cm
    p, q = taught
    behind = (p + np.array([0.03, 0, 0]), q)
    fx, fy, fyaw = dc.dock_error(behind, taught)
    assert abs(fx - 0.03) < 1e-9 and abs(fy) < 1e-9 and abs(fyaw) < 1e-9


def test_forward_gate_counts_new_frames_only():
    """12-14 실기 버그: 50 Hz 로 보는데 사진은 15장/초(간격 0.035~0.070초) → 새 사진이 없을 때 0 으로 되돌리면 절대 못 채움."""
    g = dc.ForwardGate(n_consec=5, max_dist=0.8)
    frames = [0.0, 0.07, 0.105, 0.175, 0.21]                     # 들쭉날쭉한 사진 시각 (계속 보임)
    out, t, i = [], 0.0, 0
    while t < 0.3:
        if i < len(frames) and frames[i] <= t:
            i += 1
        out.append(g.update(t, frames[i - 1] if i else None, 0.1))
        t += 0.02
    assert out[-1] == 'found'
    assert 'found' not in out[:10]                               # 5번째 사진(0.21초) 전엔 안 끝남


def test_forward_gate_resets_after_gap_and_has_limit():
    g = dc.ForwardGate(n_consec=3, max_dist=0.8, gap=0.25)
    assert g.update(0.0, 0.0, 0.1) == 'go' and g.update(0.07, 0.07, 0.1) == 'go'
    assert g.update(0.5, 0.07, 0.1) == 'go' and g.run == 0         # 0.43초 안 보임 → 다시 셈 (테이블 끝 깜빡임)
    assert g.update(0.55, 0.55, 0.1) == 'go' and g.run == 1
    assert dc.ForwardGate().update(1.0, None, 0.81) == 'too_far'


def test_made_config_is_what_is_committed():
    text, pitch = mc.build(START, FINAL, 0.13, 0.61, made='2026-12-14 (D101)')
    with open(os.path.join(ROOT, 'mobile_robot_docking', 'config', 'docking_assembly.yaml')) as f:
        assert f.read() == text                                   # 데이터를 바꾸면 dock_make_config 로 다시
    d = yaml.safe_load(text)['docking_server']['ros__parameters']
    assert d['base_frame'] == 'base_local' and d['fixed_frame'] == 'odom_local'   # D102 노트북 시계 TF
    assert d['controller']['v_linear_max'] <= 0.05                # 첫 시험은 느리게
    assert d['table_dock']['docking_threshold'] <= 0.012
    assert d['docks'] == ['assembly_align', 'assembly_dock']


def test_launch_camera_tf_matches_core():
    x = open(os.path.join(ROOT, 'mobile_robot_docking', 'launch', 'docking.launch.xml')).read()
    q = dc.camera_quat(36.0)
    for name, v in zip(('qx', 'qy', 'qz', 'qw'), q):
        assert f'--{name} {v:.8f}' in x, name
    assert '--frame-id base_local' in x and 'hand_cam_optical_frame' in x and 'odom_tf_relay' in x
    assert '<remap from="cmd_vel" to="/cmd_vel_dock"/>' in x



# ---------- 줄 도킹 (D103) ----------
def sim_lane(start, goal, v, steps=4000, dt=0.02, stop_at=0.0):
    p = start
    for _ in range(steps):
        remain, _, _ = dc.lane_offset(p, goal)
        if (v > 0 and remain <= stop_at) or (v < 0 and remain >= stop_at):
            break
        vv, w = dc.lane_cmd(p, goal, v)
        p = dc.se2(p[0] + vv * math.cos(p[2]) * dt, p[1] + vv * math.sin(p[2]) * dt, p[2] + w * dt)
    return p


def test_lane_offset_signs():
    g = (1.0, 0.0, 0.0)
    remain, lat, dth = dc.lane_offset((0.5, 0.02, math.radians(3)), g)
    assert abs(remain - 0.5) < 1e-9 and abs(lat - 0.02) < 1e-9 and abs(math.degrees(dth) - 3) < 1e-9


@pytest.mark.parametrize('lat0,th0', [(0.03, 0.0), (-0.04, 0.0), (0.0, 4.0), (0.02, -3.0)])
def test_lane_forward_fixes_side_error_with_small_steer(lat0, th0):
    """60 cm 줄에서 옆 3~4 cm·방향 4° 를 고치면서 들어감, 최대 6° 넘게 안 틈 (마커가 화면에 남게)."""
    goal = (0.6, 0.0, 0.0)
    p = (0.0, lat0, math.radians(th0))
    worst = 0.0
    for _ in range(4000):
        remain, lat, dth = dc.lane_offset(p, goal)
        if remain <= 0:
            break
        worst = max(worst, abs(math.degrees(dth)))
        v, w = dc.lane_cmd(p, goal, 0.04)
        p = dc.se2(p[0] + v * math.cos(p[2]) * 0.02, p[1] + v * math.sin(p[2]) * 0.02, p[2] + w * 0.02)
    _, lat, dth = dc.lane_offset(p, goal)
    assert abs(lat) < 0.008 and abs(math.degrees(dth)) < 1.5     # 6° 한도라 60 cm 에서 4 cm → 6 mm 남음 (±1 cm 안, 방향은 끝에서 제자리 마무리)
    assert worst <= max(6.5, abs(th0) + 0.5)


def test_lane_backward_keeps_on_line():
    goal = (0.6, 0.0, 0.0)
    p = sim_lane((0.55, 0.015, 0.0), goal, -0.04, stop_at=0.25)
    remain, lat, _ = dc.lane_offset(p, goal)
    assert remain >= 0.25 and abs(lat) < 0.015                    # 후진하면서 옆이 커지지 않음


def test_se2_compose_inverse():
    a = dc.se2(0.3, -0.2, 0.7)
    b = dc.se2(-1.0, 0.5, -2.0)
    c = dc.se2_compose(dc.se2_inv(a), dc.se2_compose(a, b))
    assert np.allclose(c, b, atol=1e-9)


def test_median_pose_unwraps_angles():
    recs = [{'x': 0.1 * i, 'y': 0, 'z': 1, 'roll': math.radians(a), 'pitch': 0, 'yaw': 0}
            for i, a in enumerate([179, -179, 178, -178, 179.5])]
    m = dc.median_pose(recs)
    assert abs(abs(math.degrees(m['roll'])) - 179.5) < 1e-6 and m['n'] == 5
