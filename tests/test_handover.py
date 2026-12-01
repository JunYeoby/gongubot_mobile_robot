"""손 따라 건네기 계산 (vicpinky_mission/handover.py)."""
from vicpinky_mission import handover as ho


def person(lw, rw, box=(100, 50, 400, 470), pid=1, sh=((150, 150, .9), (260, 150, .9))):
    return {'id': pid, 'box': list(box), 'ls': list(sh[0]), 'rs': list(sh[1]), 'lw': list(lw), 'rw': list(rw)}


def Q(lift, wrist=21.0):
    return {'shoulder_pan': 97.7, 'shoulder_lift': lift, 'elbow_flex': -22.0, 'wrist_flex': wrist, 'wrist_roll': 0.5}


def test_offered_hand_picks_biggest_person_and_wrist_nearest_gripper():
    near = person((160, 300, .8), (330, 260, .9))
    far = person((520, 150, .9), (0, 0, .1), box=(500, 100, 560, 200), pid=2)
    h = ho.offered_hand({'people': [far, near]}, (320, 240))
    assert h['id'] == 1 and (h['u'], h['v']) == (330, 260)
    assert h['sh_w'] == 110


def test_offered_hand_ignores_low_confidence():
    assert ho.offered_hand({'people': [person((320, 240, .2), (330, 250, .3))]}, (320, 240)) is None
    assert ho.offered_hand({'people': []}, (320, 240)) is None


def test_filter_stable_only_when_still():
    f = ho.HandFilter(window=0.6, tol=20, min_n=5)
    for i in range(8):
        f.add(i * 0.05, 320 + i % 3, 250)
    assert f.stable() is not None
    f.clear()
    for i in range(8):
        f.add(i * 0.05, 320 + (i % 2) * 80, 250)
    assert f.stable() is None


def test_filter_drops_old_samples():
    f = ho.HandFilter(window=0.5, min_n=1)
    f.add(0.0, 100, 100)
    f.add(1.0, 300, 300)
    assert f.median() == (300, 300)


def test_blend_height_interpolates_and_clamps():
    pairs = ho.grid_by_v({'u_ref': 320, 'points': [{'i': 1, 'v': 350}, {'i': 2, 'v': 250}, {'i': 3, 'v': 150}]},
                         [Q(-30), Q(-11), Q(5)])
    assert [p[0] for p in pairs] == [150, 250, 350]           # v 오름차순으로 정렬
    assert ho.blend_height(300, pairs)['shoulder_lift'] == -20.5
    assert ho.blend_height(50, pairs)['shoulder_lift'] == 5      # 범위 밖 → 끝 자세
    assert ho.blend_height(999, pairs)['shoulder_lift'] == -30


def test_blend_keeps_pitch_sum_when_grid_keeps_it():
    # 손목 반대 보정으로 만든 자세들 사이를 섞어도 lift+elbow+wrist 합(그리퍼 각도)이 유지
    pairs = [(100, Q(-21, 31)), (200, Q(-1, 11))]
    q = ho.blend_height(137, pairs)
    assert abs((q['shoulder_lift'] + q['elbow_flex'] + q['wrist_flex']) - (-21 - 22 + 31)) < 1e-9


def test_yaw_error_sign():
    assert ho.yaw_error_deg(400, 320, 640, 70) > 0             # 손이 오른쪽 → 양수
    assert ho.yaw_error_deg(240, 320, 640, 70) < 0


def test_side_lock_keeps_same_hand():
    # 두 손이 다 보임: 고르지 않으면 그리퍼에 가까운 손, 고정하면 다른 손이 더 가까워도 그 손만
    msg = {'people': [person((300, 250, .9), (340, 240, .9))]}
    assert ho.offered_hand(msg, (345, 240))['side'] == 'r'
    h = ho.offered_hand(msg, (345, 240), side='l')
    assert h['side'] == 'l' and h['u'] == 300
    msg2 = {'people': [person((300, 250, .2), (340, 240, .9))]}
    assert ho.offered_hand(msg2, (345, 240), side='l') is None   # 고른 손이 안 보이면 다른 손으로 안 바꿈
