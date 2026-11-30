"""give_setup 계산: 경계 정리, 자세 만들기, y 범위, 저장 형식."""
from vicpinky_mission import give_setup as gs
from vicpinky_mission import handover as ho


def P(pan, **k):
    return {'q': {'shoulder_pan': pan, 'shoulder_lift': -11.0, 'elbow_flex': -22.0, 'wrist_flex': 21.0,
                  'wrist_roll': 0.5, 'gripper': 47.0, **k}, 'slow': False}


def test_edge_points_and_fix():
    d = {'give': [P(97.66)], 'release': [P(97.7), P(99.71), P(0.6)], 'cycle': [P(99.46)], 'pick': [P(-3)],
         'note': 'x'}
    bad = gs.edge_points(d)
    assert {(n, i) for n, i, _, _ in bad} == {('give', 1), ('release', 1), ('release', 2), ('cycle', 1)}
    assert gs.fix_edges(d) == 4
    assert d['release'][1]['q']['shoulder_pan'] == gs.SAFE_SET and d['pick'][0]['q']['shoulder_pan'] == -3
    assert gs.edge_points(d) == []


def test_shifted_keeps_pitch_and_pan():
    g = P(97.0)['q']
    q = gs.shifted(g, 'elbow_flex', -8.0)
    assert q['shoulder_pan'] == 97.0
    assert abs((q['shoulder_lift'] + q['elbow_flex'] + q['wrist_flex']) -
               (g['shoulder_lift'] + g['elbow_flex'] + g['wrist_flex'])) < 1e-9


def test_y_range_robust_to_outliers():
    vs = [300 + i for i in range(100)] + [5, 470]
    top, bottom = gs.y_range(vs)
    assert 300 <= top < 310 and 390 < bottom <= 400
    assert gs.y_range([1, 2, 3]) is None


def test_calib_out_maps_linearly_in_runtime():
    up, down = P(97.0, elbow_flex=-32.0)['q'], P(97.0, elbow_flex=-12.0)['q']
    c = gs.calib_out(320, 420, 330, 640, 480, 'elbow_flex', up, down)
    pairs = ho.grid_by_v(c, [up, down])
    assert ho.blend_height(370, pairs)['elbow_flex'] == -22.0      # 화면 가운데 → 팔 가운데
    assert ho.blend_height(200, pairs)['elbow_flex'] == -32.0      # 범위 위 → 위 끝
    assert ho.blend_height(479, pairs)['elbow_flex'] == -12.0


def test_within_soft_ignores_pan_at_safe_set():
    q = gs.shifted(P(gs.SAFE_SET)['q'], 'elbow_flex', -5.0)
    assert gs.within_soft(q)                                   # pan 97.0 이어도 높이 찾기는 됨 (실제로 막혔던 버그)
    assert not gs.within_soft(dict(q, elbow_flex=-96.0))
