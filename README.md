# 모바일 로봇 (빅핑키 + OMX)

| 패키지 | 내용 |
|---|---|
| [mobile_robot_voice](mobile_robot_voice) | 음성 명령: 한국어 STT(faster-whisper), 호출어 "핑키야" |
| [mobile_robot_perception](mobile_robot_perception) | 손 든 사람 인식 (YOLO-pose) |
| [mobile_robot_approach](mobile_robot_approach) | 손 든 사람에게 다가가기 (카메라 방향 + 라이다 거리) |
| [mobile_robot_arm](mobile_robot_arm) | OMX 받침 트레이 "받쳐줘" / "됐어" (웨이포인트 재생, LeRobot) |
| [mobile_robot_interfaces](mobile_robot_interfaces) | 메시지 정의 (PersonTarget) |
| [mobile_robot_mission](mobile_robot_mission) | 임무층: "○○ 가져와줘" 상태 머신 (집기 → 내밀기 → 됐어 → 놓기) |
| [mobile_robot_safety](mobile_robot_safety) | 바퀴 명령 교통정리: 표준 `twist_mux` + `wheel_guard` (멈춤·팔 잠금, 브레이크, 막힘 알림) |
| [mobile_robot_bringup](mobile_robot_bringup) | 노트북 쪽 전부 한 번에 켜는 launch (`robot.launch.xml`) |

## 공통 환경
- Ubuntu 24.04, ROS 2 Jazzy, ROS_DOMAIN_ID 52
- 전용 venv `~/venvs/mobile_robot` (`--system-site-packages`, `pip install --user` 쓰지 않기)

```bash
python3 -m venv --system-site-packages ~/venvs/mobile_robot
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws/src/vicpinky_voice     # 이 저장소를 받은 폴더
pip install -r mobile_robot_voice/requirements.txt -r mobile_robot_voice/requirements-gpu.txt
pip install -r mobile_robot_perception/requirements.txt
```

## 빌드
venv를 켠 상태에서 `python -m colcon`으로 빌드해야 실행 파일이 venv의 파이썬을 씁니다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws
python -m colcon build --packages-select mobile_robot_interfaces mobile_robot_voice mobile_robot_perception mobile_robot_approach mobile_robot_arm mobile_robot_safety mobile_robot_mission mobile_robot_bringup
source install/setup.bash
```

## 한 번에 실행 [노트북]
빅핑키 bringup(모터·라이다)은 빅핑키에서 따로 켜고 (`[빅핑키] ros2 launch vicpinky_bringup bringup.launch.xml`), 노트북은 이것 하나로 팔 서버(LeRobot venv) + 브리지 + 음성(듣기·해석·말하기)까지 켭니다.
```bash
source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash
robot                                                                              # 기본: 팔·음성·카메라·이리 와·손 건네기 전부, 터미널엔 준비 점검과 사건만
robot dry_run:=true                                                                # 바퀴 명령 없이 시험
ros2 launch mobile_robot_bringup robot.launch.xml verbose:=true                    # 모든 노드 로그를 터미널에
# ~/.bashrc:  alias robot='source /opt/ros/jazzy/setup.bash && source ~/vicpinky_ws/install/setup.bash && ros2 run mobile_robot_tools robot'
# 1초마다 숫자(당김 대기·그리퍼 온도·인식 속도):  tail -f ~/robot_logs/$(date +%Y%m%d)/mission.log
```
- Ctrl+C 한 번이면 전부 꺼집니다. 팔이 home 이면 힘을 빼고, 아니면 그 자리에서 힘을 유지합니다
- 옵션: `arm:=false`(팔 없이), `tts_engine:=espeak`, `stt_device:=cpu stt_model:=small`, `arm_speed:=1.2`, `support_end:=6`
