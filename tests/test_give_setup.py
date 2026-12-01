"""새 give_setup: 키 → 방향, 저장 검사."""
import pytest

from vicpinky_mission import give_setup as gs


def test_key_dir_hold_and_release():
    assert gs.key_dir('w', 10.0, 10.3) == gs.UP              # 누르고 있음 → 위
    assert gs.key_dir('x', 10.0, 10.3) == -gs.UP
    assert gs.key_dir('w', 10.0, 10.0 + gs.HOLD_SEC + 0.01) == 0   # 뗌 → 멈춤
    assert gs.key_dir(None, 10.0, 10.1) == 0
    assert gs.key_dir('w', 10.0, 10.1, up=+1) == 1           # r 로 뒤집으면 반대


def Q(e):
    return {'shoulder_pan': 97.0, 'shoulder_lift': -11.1, 'elbow_flex': e, 'wrist_flex': 21.1, 'wrist_roll': 0.5}


def test_save_result_ok_and_bottom_unseen():
    d = {'give': [{'q': Q(-22.4)}], 'release': [], 'cycle': [1]}
    d2, c = gs.save_result(d, {'q': Q(-35), 'v': 320, 'u': 330, 'sh_w': 200},
                           {'q': Q(-5), 'v': None, 'u': 0, 'sh_w': None}, 640, 480)
    assert [p['v'] for p in c['points']] == [320, 480 - gs.EDGE_V]
    assert c['u_ref'] == 330 and c['sh_w'] == 200
    assert d2['give_grid'][0]['q']['elbow_flex'] == -35 and d2['give_grid'][1]['q']['gripper'] == 47.0
    assert d2['cycle'] == [1] and 'give_grid' not in d                # 다른 경로는 그대로, 원본은 안 바뀜


@pytest.mark.parametrize('top,bot,why', [
    ({'q': Q(-35), 'v': None, 'u': 0}, {'q': Q(-5), 'v': 400, 'u': 0}, '안 잡혔'),
    ({'q': Q(-35), 'v': 390, 'u': 0}, {'q': Q(-5), 'v': 410, 'u': 0}, '작습니다'),
    ({'q': Q(-35), 'v': 300, 'u': 0}, {'q': Q(-34), 'v': 410, 'u': 0}, '팔 높이'),
])
def test_save_result_rejects(top, bot, why):
    with pytest.raises(ValueError, match=why):
        gs.save_result({}, top, bot, 640, 480)


def test_status_line_short():
    assert len(gs.status_line(-28.44, -1, -1, 312.2)) < 40
    assert '-' in gs.status_line(float('nan'), 0, -1, None)


def test_korean_input_mode_keys_work():
    assert [gs.normalize_key(c) for c in 'ㅈㅌㄱㅂWx\n'] == ['w', 'x', 'r', 'q', 'w', 'x', '\n']
