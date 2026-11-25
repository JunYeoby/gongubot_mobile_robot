# 모바일 로봇 (빅핑키 + OMX)

| 패키지 | 내용 |
|---|---|
| [vicpinky_voice](vicpinky_voice) | 음성 명령: 한국어 STT(faster-whisper), 호출어 "핑키야" |
| [vicpinky_perception](vicpinky_perception) | 손 든 사람 인식 (YOLO-pose) |
| [vicpinky_follow](vicpinky_follow) | 손 든 사람에게 다가가기 (카메라 방향 + 라이다 거리) |
| [vicpinky_arm](vicpinky_arm) | OMX 받침 트레이 "받쳐줘" / "됐어" (웨이포인트 재생, LeRobot) |
| [vicpinky_interfaces](vicpinky_interfaces) | 메시지 정의 (PersonTarget) |

## 공통 환경
- Ubuntu 24.04, ROS 2 Jazzy, ROS_DOMAIN_ID 52
- 전용 venv `~/venvs/mobile_robot` (`--system-site-packages`, `pip install --user` 쓰지 않기)

```bash
python3 -m venv --system-site-packages ~/venvs/mobile_robot
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws/src/vicpinky_voice     # 이 저장소를 받은 폴더
pip install -r vicpinky_voice/requirements.txt -r vicpinky_voice/requirements-gpu.txt
pip install -r vicpinky_perception/requirements.txt
```

## 빌드
venv를 켠 상태에서 `python -m colcon`으로 빌드해야 실행 파일이 venv의 파이썬을 씁니다.
```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/mobile_robot/bin/activate
cd ~/vicpinky_ws
python -m colcon build --packages-select vicpinky_interfaces vicpinky_voice vicpinky_perception vicpinky_follow vicpinky_arm
source install/setup.bash
```
