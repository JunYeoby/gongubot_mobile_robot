# mobile_robot_arm_control — OMX 팔을 ros2_control 로 (전환 중, 2026-12-07~)

로보티즈 공식 드라이버(`dynamixel_hardware_interface`)와 팔 모양(`open_manipulator_description`, omx_f)을 쓰되,
**실행·설정은 우리 것**. 이유와 단계: `docs/ENGINEERING_LOG.md` D23, 배경: `docs/WHY_ROS2_CONTROL.md`.

| 로보티즈 omx_f.launch.py | 우리 arm_control.launch.py |
|---|---|
| 켜자마자 정해진 자세로 움직임 (joint_trajectory_executor) | 명령이 와야만 움직임. 움직이는 컨트롤러는 `motion:=true` 일 때만 |
| 모터 EEPROM(동작 모드·위치 한계·이동 방식)을 덮어씀 | 아무것도 안 씀 (LeRobot 이 맞춘 값 그대로 → 둘을 번갈아 써도 됨) |
| 켤 때 힘이 들어간 모터의 힘을 뺌 (`disable_torque_at_init: true`) | 힘이 들어가 있으면 빼지 않고 멈춤 |
| 켜면 힘 ON | 기본 힘 OFF (`torque:=true` 일 때만) |

**주의**: 이 드라이버는 꺼질 때(Ctrl+C) 모든 모터 힘을 뺀다 → `torque:=true` 로 쓸 땐 **팔이 home 일 때만 끈다.**

## 설치 (노트북, 한 번)
```bash
# 로보티즈 저장소는 작업공간 밖에 받고, 필요한 패키지만 src 에 연결 (open_manipulator 의 MoveIt·Gazebo 패키지가 빌드에 끼지 않게)
mkdir -p ~/robotis_src && cd ~/robotis_src
git clone -b jazzy https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/dynamixel_interfaces.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/dynamixel_hardware_interface.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/open_manipulator.git
cd ~/vicpinky_ws/src
ln -s ~/robotis_src/DynamixelSDK/dynamixel_sdk ~/robotis_src/dynamixel_interfaces \
      ~/robotis_src/dynamixel_hardware_interface ~/robotis_src/open_manipulator/open_manipulator_description .
cd ~/vicpinky_ws && source /opt/ros/jazzy/setup.bash
sudo apt install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro
rosdep install --from-paths src/dynamixel_hardware_interface src/open_manipulator_description src/vicpinky_voice/mobile_robot_arm_control --ignore-src -y
colcon build --packages-up-to mobile_robot_arm_control && source install/setup.bash
```

## 단계
| 단계 | 명령 | 팔 힘 |
|---|---|---|
| 0 가짜 하드웨어 | `ros2 launch mobile_robot_arm_control arm_control.launch.py mock:=true rviz:=true` | 없음 |
| 1 읽기만 | `ros2 launch mobile_robot_arm_control arm_control.launch.py rviz:=true` (robot 끔) | OFF |
| 2 home 에서 힘만 | `torque:=true` | ON (home) |
| 3 천천히 움직이기 | `torque:=true motion:=true` | ON |

관절 이름: `joint1`=shoulder_pan … `joint5`=wrist_roll, `gripper_joint_1`=gripper. 단위 변환: `mobile_robot_arm/joint_units.py` (LeRobot ±100 = ±π rad).
