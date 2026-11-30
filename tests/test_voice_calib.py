"""음성 명령 해석, 건네기 보정 검사."""
import sys
import types

import pytest

from vicpinky_voice.command_rules import parse

sys.modules.setdefault('vicpinky_arm.arm_client', types.ModuleType('vicpinky_arm.arm_client')).send = None
from vicpinky_mission import give_calib as gc  # noqa: E402


@pytest.mark.parametrize('text,action', [
    ('핑키야 제자리로 가', 'home'), ('홈으로 가.', 'home'), ('원래 자리로 돌아가', 'home'),
    ('대기 위치로 가', 'go'), ('됐어. 다시 돌아가.', 'done'), ('멈춰 돌아가', 'stop'),
    ('드라이버 가져와줘', 'fetch'), ('스패너 가져다줘', 'fetch'), ('이리 와', 'come'), ('받쳐줘', 'support'),
])
def test_parse(text, action):
    assert parse(text)['action'] == action


def test_make_grid_keeps_gripper_angle():
    give = {'shoulder_pan': 97.66, 'shoulder_lift': -11.11, 'elbow_flex': -22.44, 'wrist_flex': 21.12,
            'wrist_roll': 0.5, 'gripper': 47}
    g = gc.make_grid(give, -10, 10, 5, 1.0)
    sums = {round(w['q']['shoulder_lift'] + w['q']['elbow_flex'] + w['q']['wrist_flex'], 2) for w in g}
    assert len(sums) == 1                                    # 손목 반대 보정 → 각도 합 일정
    assert all(w['q']['shoulder_pan'] == 97.66 for w in g)   # 좌우는 그대로
    assert [w['d'] for w in g] == [-10, -5, 0, 5, 10]


def pts(vs, us=None):
    us = us or [320] * len(vs)
    return [{'i': i + 1, 'u': u, 'v': v} for i, (u, v) in enumerate(zip(us, vs))]


def test_check_points():
    assert gc.check_points(pts([470, 421, 346])) == ''
    assert '순서' in gc.check_points(pts([427, 393, 404]))      # 금요일에 실제로 나온 뒤집힌 값
    assert '작음' in gc.check_points(pts([420, 410, 400]))
    assert '끝' in gc.check_points(pts([470, 421, 346], us=[633, 622, 610]))


def test_single_outlier_found_from_real_run():
    # 2026-11-30 실제 결과 (elbow_flex): 가운데(3번)를 처음 잴 때 다른 손을 잡아 u=442 v=438
    p = [{'i': 1, 'u': 307, 'v': 327}, {'i': 2, 'u': 311, 'v': 359}, {'i': 3, 'u': 442, 'v': 438},
         {'i': 4, 'u': 331, 'v': 365}, {'i': 5, 'u': 328, 'v': 416}]
    assert gc.check_points(p) != ''
    assert gc.single_outlier(p) == 3
    assert gc.single_outlier(pts([427, 393, 404, 380, 450])) is None
