"""vic1 Nav2 설정 = 제조사 원본 + 팀원이 바꾼 3가지뿐인지, launch 기본값이 이 파일인지 (D125)."""
import os
import xml.etree.ElementTree as ET
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')
PARAMS = os.path.join(PKG, 'params', 'nav2_params_vic1.yaml')
# 원본이 있는 컴퓨터(노트북)에서만 원본과 한 줄씩 비교
ORIG = os.path.expanduser('~/vicpinky_ws/src/vic_pinky/vicpinky_navigation/params/nav2_params.yaml')


def _p():
    return yaml.safe_load(open(PARAMS))


def test_three_changes_applied():
    fp = _p()['controller_server']['ros__parameters']
    f = fp['FollowPath']
    assert 'ObstacleFootprint' in f['critics'] and 'BaseObstacle' in f['critics']
    assert f['critics'].count('ObstacleFootprint') == 1
    assert f['ObstacleFootprint.scale'] == 0.02
    assert f['max_vel_x'] == 0.15 and f['max_speed_xy'] == 0.15
    assert f['xy_goal_tolerance'] == 0.10
    assert fp['general_goal_checker']['xy_goal_tolerance'] == 0.10


def test_whole_nav2_config_present():
    p = _p()
    for k in ('amcl', 'bt_navigator', 'controller_server', 'local_costmap', 'global_costmap',
              'map_server', 'planner_server', 'smoother_server', 'behavior_server',
              'waypoint_follower', 'velocity_smoother'):
        assert k in p, k
    # 몸 크기·도메인과 무관한 값은 원본 그대로
    assert p['local_costmap']['local_costmap']['ros__parameters']['footprint'] == \
        '[[0.35, -0.30], [0.35, 0.30], [-0.35, 0.30], [-0.35, -0.30]]'


def test_only_three_changes_vs_original():
    if not os.path.exists(ORIG):
        import pytest
        pytest.skip('제조사 원본 없음 (노트북에서만)')
    o = [l for l in open(ORIG).read().splitlines()]
    n = [l for l in open(PARAMS).read().splitlines() if not l.startswith('# ')]
    n_no_added = [l for l in n if 'ObstacleFootprint.scale' not in l]
    assert len(o) == len(n_no_added)
    diff = [(a, b) for a, b in zip(o, n_no_added) if a != b]
    assert len(diff) == 6, diff  # critics 1 · max_vel_x · max_speed_xy · xy_goal_tolerance 2 + 주석 1
    for a, b in diff:
        assert ('xy_goal_tolerance: 0.25' in a and 'xy_goal_tolerance: 0.10' in b) or \
               ('0.25' in a and '0.15' in b and ('max_vel_x' in a or 'max_speed_xy' in a)) or \
               ('"BaseObstacle", "ObstacleFootprint"' in b), (a, b)


def test_launch_defaults_to_package_params():
    root = ET.parse(os.path.join(PKG, 'launch', 'navigation.launch.xml')).getroot()
    args = {a.get('name'): a.get('default') for a in root.findall('arg')}
    assert args['params_file'] == '$(find-pkg-share mobile_robot_navigation)/params/nav2_params_vic1.yaml'
    cm = open(os.path.join(PKG, 'CMakeLists.txt')).read()
    assert 'params' in cm and 'scripts' not in cm
