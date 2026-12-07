"""팔 ros2_control 전환 (mobile_robot_arm_control, joint_units): 단위 변환과 '하면 안 되는 것' 정적 검사."""
import math
import os
import re

from mobile_robot_arm import joint_units as ju

ROOT = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_arm_control')


def read(*p):
    return open(os.path.join(ROOT, *p)).read()


def test_units_match_motor_info_home():
    # 2026-12-07 motor_info: pan raw 2059 → LeRobot +0.6 → 0.017 rad
    assert abs(ju.raw_to_rad(2048)) < 1e-9
    u = 2059 / 4095 * 200 - 100
    assert abs(ju.lerobot_to_rad('shoulder_pan', u) - ju.raw_to_rad(2059)) < 1e-9
    assert abs(ju.raw_to_rad(2059) - 0.017) < 0.001
    for name, u in [('shoulder_pan', 97.0), ('elbow_flex', -28.3), ('gripper', 58.0)]:
        assert abs(ju.rad_to_lerobot(name, ju.lerobot_to_rad(name, u)) - u) < 1e-9
    assert abs(ju.lerobot_to_rad('shoulder_pan', 100) - math.pi) < 0.002     # ±100 = ±180°


def test_pose_to_rad_uses_robotis_names():
    q = ju.pose_to_rad({'shoulder_pan': 0.0, 'gripper': 50.0})
    assert set(q) == {'joint1', 'gripper_joint_1'}


def test_our_ros2_control_never_writes_motor_eeprom():
    """로보티즈 설정은 켤 때 동작 모드·한계·이동 방식을 모터에 씀 → LeRobot 이 다음에 팔 전체를 공장값으로 되돌림."""
    x = read('urdf', 'mobile_robot_arm.ros2_control.xacro')
    body = re.sub(r'<!--.*?-->', '', x, flags=re.S)
    for item in ('Operating Mode', 'Drive Mode', 'Limit', 'Profile', 'Homing', 'Shutdown', 'Gain'):
        assert item not in body, item
    assert '<param name="disable_torque_at_init">false</param>' in body     # 힘이 들어간 팔을 켤 때 빼지 않음
    assert "${1 if str(torque).lower() == 'true' else 0}" in body                         # 기본은 힘 없음


def test_launch_never_moves_arm_by_itself():
    s = read('launch', 'arm_control.launch.py')
    code = re.sub(r'""".*?"""', '', s, flags=re.S)
    assert 'joint_trajectory_executor' not in code and 'open_manipulator_bringup' not in code
    assert "DeclareLaunchArgument('torque', default_value='false'" in s
    assert "DeclareLaunchArgument('motion', default_value='false'" in s
    assert "condition=IfCondition(LaunchConfiguration('motion'))" in s


def test_arm_torque_off_only_at_home():
    from mobile_robot_arm import arm_torque as at
    seq = {'pick_driver': [{'q': {'shoulder_pan': 0.6, 'shoulder_lift': -57.0, 'elbow_flex': 54.6,
                                  'wrist_flex': 40.8, 'wrist_roll': -0.4, 'gripper': 58.0}}]}
    home = at.home_rad(seq)
    assert set(home) == {'joint1', 'joint2', 'joint3', 'joint4', 'joint5'}
    js = dict(home)
    assert at.at_home(at.home_errors(js, home))
    js['joint1'] += math.radians(30)                         # pan 30° 돌아가 있음 → 힘 빼면 안 됨 (떨어지진 않아도 규칙대로)
    assert not at.at_home(at.home_errors(js, home))
    del js['joint2']                                          # 관절을 못 읽으면 home 아님
    assert not at.at_home(at.home_errors(dict(home, joint2=None) if False else {k: v for k, v in home.items() if k != 'joint2'}, home))


def test_driver_patch_keeps_torque_and_refuses_torque_dropping_services():
    p = read('patches', 'dhi-torque-off-on-stop.patch')
    assert 'torque_off_on_stop' in p and 'keeping torque ON' in p
    assert '[set_dxl_data] refused' in p and '[reboot_dxl] refused' in p
    assert '<param name="torque_off_on_stop">false</param>' in read('urdf', 'mobile_robot_arm.ros2_control.xacro')
