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


# ---------- 중간점 (12-15 D104) ----------
def rpy_of(q):
    x, y, z, w = q
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def seen_from(pose_rel_final, cam_q):
    """최종 자리에서 본 테이블 마커(FINAL)를, 최종 기준 pose_rel_final 에 선 로봇의 카메라에서 본 기록으로."""
    pb, qb = dc.marker_in_base(FINAL, CAM, cam_q)
    x, y, th = pose_rel_final
    c, s = math.cos(-th), math.sin(-th)
    d = pb[:2] - np.array([x, y])
    pn = np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], pb[2]])
    qn = dc.q_mul(dc.q_axis('z', -th), qb)
    pc = dc.q_rot(dc.q_inv(cam_q), pn - np.array(CAM))
    qc = dc.q_mul(dc.q_inv(cam_q), qn)
    r, p, y_ = rpy_of(qc)
    return {'x': pc[0], 'y': pc[1], 'z': pc[2], 'roll': r, 'pitch': p, 'yaw': y_}


K = [748.0, 0, 618.8, 0, 746.3, 372.1, 0, 0, 1]


def test_step_stats_finds_final_from_backed_spot():
    """곧게 s 뒤에서 잰 마커로 다시 계산한 최종 자리 = 처음 자리 (치우침 0), 흔들림 없으면 std 0."""
    cq = dc.camera_quat(36.0)
    start = dc.se2(1.0, 2.0, 0.5)                             # odom 아무 데나
    for s in (0.0, 0.1, 0.25):
        pose = dc.se2_compose(start, (-s, 0.0, 0.0))
        recs = [seen_from((-s, 0.0, 0.0), cq)] * 15
        st = dc.step_stats(s, recs, 0, 15, pose, start, FINAL, CAM, cq, K)
        assert st['table_rate'] == 1.0 and st['lat_std'] < 1e-9 and st['yaw_std'] < 1e-9
        assert abs(st['lat_bias']) < 1e-9 and abs(st['along_bias']) < 1e-9 and abs(st['yaw_bias']) < 1e-9


def test_step_stats_bias_shows_odom_slip():
    """odom 이 옆으로 1 cm 틀렸으면(미끄러짐) 치우침에 1 cm 가 나옴 = 같은 줄이 아님을 알림."""
    cq = dc.camera_quat(36.0)
    start = dc.se2(0.0, 0.0, 0.0)
    real = (-0.2, 0.01, 0.0)                                   # 실제로는 옆으로 1 cm 밀림
    st = dc.step_stats(0.2, [seen_from(real, cq)] * 10, 0, 10, dc.se2(-0.2, 0.0, 0.0), start, FINAL, CAM, cq, K)
    assert abs(st['lat_bias'] + 0.01) < 1e-6


def test_record_gate_ends_when_only_ceiling_left():
    g = dc.RecordGate(max_back=1.0, n_ceiling=3)
    seq = [(0.03 * i, 1.0, 0.0) for i in range(10)] + [(0.33, 1.0, 1.0), (0.36, 0.3, 1.0), (0.39, 0.0, 1.0), (0.42, 0.0, 0.9)]
    out = [g.update(*x) for x in seq]
    assert out[:-1] == ['go'] * (len(seq) - 1) and out[-1] == 'done'


def test_record_gate_short_blind_gap_is_ok_long_is_abort():
    g = dc.RecordGate(n_blind=3)
    assert g.update(0.3, 0.0, 0.0) == 'go' and g.update(0.33, 0.0, 0.0) == 'go'      # 두 마커 사이 잠깐 빔
    assert g.update(0.36, 0.0, 1.0) == 'go'
    g2 = dc.RecordGate(n_blind=3)
    assert [g2.update(0.3 + 0.03 * i, 0.0, 0.1) for i in range(3)][-1].startswith('abort')


def test_record_gate_table_flicker_then_back_is_not_done_and_max_back():
    g = dc.RecordGate(max_back=0.5, n_ceiling=3)
    assert g.update(0.30, 0.2, 1.0) == 'go'
    assert g.update(0.33, 1.0, 1.0) == 'go'                   # 다시 보임 → 세기 안 함
    assert g.update(0.36, 0.0, 1.0) == 'go' and g.update(0.39, 0.0, 1.0) == 'go'
    assert g.update(0.5, 1.0, 0.0).startswith('abort')


def stp(s, rate=1.0, lat=0.0005, yaw=0.001, edge=300.0, ceil=0.0):
    return {'s': s, 'table_rate': rate, 'ceiling_rate': ceil, 'lat_std': lat, 'yaw_std': yaw, 'edge_px': edge}


def test_pick_mid_farthest_good_minus_margins():
    steps = [stp(0.03 * i) for i in range(15)] + [stp(0.45, edge=80)] + [stp(0.48 + 0.03 * i, rate=0.2) for i in range(3)]
    r = dc.pick_mid(steps)
    assert r['ok'] and abs(r['s_good'] - 0.42) < 1e-9 and abs(r['s_lost'] - 0.48) < 1e-9
    assert abs(r['s_mid'] - (0.38 - 0.05)) < 1e-9             # id10 사라짐 48 − 10 = 38 → 5 cm 안쪽
    assert '화면 끝' in r['why']


def test_pick_mid_stops_at_first_bad_even_if_later_good():
    steps = [stp(0.03 * i) for i in range(8)] + [stp(0.24, lat=0.004)] + [stp(0.27 + 0.03 * i) for i in range(5)]
    r = dc.pick_mid(steps)
    assert abs(r['s_good'] - 0.21) < 1e-9 and r['ok'] and abs(r['s_mid'] - 0.16) < 1e-9


def test_pick_mid_too_close_fails_and_overlap_reported():
    r = dc.pick_mid([stp(0.03 * i) for i in range(5)] + [stp(0.15, rate=0.1)])
    assert not r['ok']
    r2 = dc.pick_mid([stp(0.03 * i, ceil=1.0 if i >= 10 else 0.0) for i in range(20)] + [stp(0.6, rate=0.0, ceil=1.0)])
    assert r2['overlap'] == (0.3, 0.57) and r2['s_mid'] <= 0.60


def test_side_fix_plan_moves_onto_line():
    """작게 돌고 비스듬히 → 원래 방향: 옆이 0 으로 (앞으로 남는 직진이 짧으면 뒤로)."""
    for lat, remain in ((0.02, 0.6), (-0.03, 0.6), (0.02, 0.22), (-0.01, 0.15)):
        dh, d = dc.side_fix_plan(lat, remain)
        y = lat + d * math.sin(dh)
        x_left = remain - d * math.cos(dh)
        assert abs(y) < 1e-9 and abs(math.degrees(dh)) <= 8.0 + 1e-9
        assert x_left >= 0.20 or d < 0                          # 앞으로 갔으면 직진 20 cm 는 남음


def test_mid_pose_is_on_same_line():
    g = dc.se2(1.0, -0.5, 0.3)
    m = dc.mid_pose(g, 0.3)
    remain, lat, dth = dc.lane_offset(m, g)
    assert abs(remain - 0.3) < 1e-9 and abs(lat) < 1e-9 and abs(dth) < 1e-9


def test_entry_straight_with_small_steer_after_mid_fix():
    """중간점에서 옆 2 mm·0.2° 로 맞춘 뒤 조향 1.5° 한도로 들어가면 끝에서 ±1 cm·±1° 안, 1.5° 넘게 안 틈."""
    goal = (0.35, 0.0, 0.0)
    p = (0.0, 0.002, math.radians(0.2))
    worst = 0.0
    for _ in range(3000):
        remain, _, dth = dc.lane_offset(p, goal)
        if remain <= 0:
            break
        worst = max(worst, abs(math.degrees(dth)))
        v, w = dc.lane_cmd(p, goal, 0.04, steer_max_deg=1.5)
        p = dc.se2(p[0] + v * math.cos(p[2]) * 0.02, p[1] + v * math.sin(p[2]) * 0.02, p[2] + w * 0.02)
    _, lat, dth = dc.lane_offset(p, goal)
    assert abs(lat) < 0.003 and abs(math.degrees(dth)) < 1.0 and worst < 1.6
