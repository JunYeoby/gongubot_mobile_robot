# vicpinky_voice

빅핑키 음성 명령 패키지. 작업장 노트북에서 실행합니다 (ROS_DOMAIN_ID 52).

## 1. 설치 (노트북에서 한 번)
```bash
sudo apt install -y libportaudio2
pip install --user --break-system-packages faster-whisper sounddevice "numpy<2"
```
`numpy<2`는 ROS 2 Jazzy(cv_bridge 등)가 깨지지 않게 하려는 것입니다.

## 2. 빌드
```bash
cd ~/vicpinky_ws
colcon build --packages-select vicpinky_voice
source install/setup.bash
```

## 3. STT 단독 테스트 (ROS 없이)
```bash
ros2 run vicpinky_voice stt_test --list          # 마이크 번호 확인
ros2 run vicpinky_voice stt_test --mic 3         # 번호 생략하면 기본 마이크
```
처음 실행 때 Whisper 모델을 내려받습니다 (인터넷 필요, small ≈ 470 MB).
느리면 `--model base`, 인식이 부족하면 `--model medium`.

호출어 테스트: `--wake`를 붙이면 "핑키야"로 시작한 명령만 통과합니다.
```bash
ros2 run vicpinky_voice stt_test --mic 10 --wake
```
- "핑키야, A구역으로 가" → `A구역으로 가`
- "핑키야" 하고 5초 안에 "A구역으로 가" → `A구역으로 가`
- 호출어 없이 한 말 → 무시

## 4. ROS 2 노드
```bash
ros2 launch vicpinky_voice stt.launch.xml mic_device:=3
ros2 topic echo /voice/command   # 다른 터미널에서 확인
```

| 토픽 | 내용 |
|---|---|
| /voice/text | 들린 문장 전부 (디버깅용) |
| /voice/command | 호출어를 들은 명령만, 호출어는 뗀 문장 |

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| model | small | Whisper 모델 크기 |
| device | cpu | cpu 또는 cuda |
| require_wake | true | 호출어가 있어야 /voice/command로 보냄 |
| wake_window | 5.0 | "핑키야"만 말한 뒤 명령을 기다리는 시간(초) |
| mic_device | -1 | 마이크 번호 (-1 = 기본) |
| start_ratio | 3.0 | 주변 소음의 몇 배부터 말로 볼지 |
| silence_sec | 0.8 | 이만큼 조용하면 문장 끝 |
| max_sec | 8.0 | 한 문장 최대 길이 |
| prompt | (이동 명령 예시) | 인식 힌트 문장 |
