"""OMX 팔 ros2_control (우리 것). 로보티즈 omx_f.launch.py 를 쓰지 않는 이유: 켜자마자 정해진 자세로 팔을 움직이고
(joint_trajectory_executor), 모터 EEPROM(동작 모드·한계·이동 방식)을 로보티즈 값으로 덮어씀 → docs/ENGINEERING_LOG.md D23.

  # 1단계: 읽기만 (힘 없음, 팔 안 움직임). robot·arm_server·tray_teach 는 꺼 둘 것 (포트 겹침)
  ros2 launch mobile_robot_arm_control arm_control.launch.py rviz:=true
  # 가짜 하드웨어 (팔 없이)
  ros2 launch mobile_robot_arm_control arm_control.launch.py mock:=true rviz:=true
  # 2단계 이후 (힘 넣기 / 움직이기): torque:=true / motion:=true  ← 팔이 home 일 때만 끌 것 (꺼지면 힘이 빠짐)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument('port', default_value='/dev/omx_follower'),
        DeclareLaunchArgument('mock', default_value='false', description='가짜 하드웨어 (팔 없이)'),
        DeclareLaunchArgument('torque', default_value='false', description='모터 힘 켜기 (기본 끔 = 읽기만)'),
        DeclareLaunchArgument('motion', default_value='false', description='arm/gripper 컨트롤러 켜기 (움직이기)'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]
    pkg = FindPackageShare('mobile_robot_arm_control')
    description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([pkg, 'urdf', 'mobile_robot_arm.urdf.xacro']),
        ' port_name:=', LaunchConfiguration('port'),
        ' use_mock_hardware:=', LaunchConfiguration('mock'),
        ' torque:=', LaunchConfiguration('torque'),
    ]), value_type=str)
    controllers = PathJoinSubstitution([pkg, 'config', 'controllers.yaml'])

    return LaunchDescription(args + [
        Node(package='controller_manager', executable='ros2_control_node', output='both',
             parameters=[{'robot_description': description}, controllers]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='both',
             parameters=[{'robot_description': description}]),
        Node(package='controller_manager', executable='spawner', output='both',
             arguments=['joint_state_broadcaster']),
        # 움직이는 컨트롤러는 motion:=true 일 때만. 자동으로 자세를 보내는 노드는 없음 (명령이 와야만 움직임)
        Node(package='controller_manager', executable='spawner', output='both',
             arguments=['arm_controller', 'gripper_controller'],
             condition=IfCondition(LaunchConfiguration('motion'))),
        Node(package='rviz2', executable='rviz2', output='both',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'arm.rviz'])],   # 로보티즈 설정, 기준 좌표만 arm_mount
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
