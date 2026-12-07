# 다음 세션 인수인계 (모바일 로봇 모듈 전체)

마지막 갱신: 2026-12-07 · 담당: 이준엽 (GitHub `JunYeoby`) · 저장소: `JunYeoby/gongubot_mobile_robot` (노트북 `~/vicpinky_ws/src/vicpinky_voice`)

새 세션은 이 문서 → `docs/ENGINEERING_LOG.md`(결정 기록 1~22번) 순서로 읽고 시작한다. 원리 공부는 `docs/PRINCIPLES.md`.

---

## 0. 작업 규칙 (사용자 요청, 꼭 지킬 것)
- **한국어 존댓말만.** 짧고 직관적으로. 틀리면 사용자가 바로 지적함 → 그대로 받아들임.
- 커밋: `git -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com commit ...` — **Claude 공동 작성자 줄 넣지 않기.**
- 명령마다 **어디서 실행하는지**: `[노트북] 터미널 N` / `[빅핑키]`(ssh vic1) / 가상환경.
- **robot 이 돌고 있는 터미널에 명령을 치라고 하지 않기** → 빈 터미널을 지정.
- 로봇 안쪽 코드를 바꿨으면 "robot 재시작 필요"라고 말하기.
- **하드웨어 안전 최우선**: home 이 아닌 곳에서 팔 힘 빼지 않기, 부딪힐 수 있는 동작 금지.
- 데이터를 확인하지 않고 단정하지 않기. 큰 설계 변경 전에 브리핑 + **독립 에이전트 2개로 교차 검증**(내 의견 빼고, 선택지 순서 섞어서).
- 사용자 노트북 로그는 연결된 폴더 `~/handover_logs`, `.../mobile_robot_arm/scripts` 에서 직접 읽을 수 있음.
- 사용자 바람: **이론보다 손으로 돌려 보며 빨리 완성**. 단계마다 로봇에서 돌아가는 결과로 끝낼 것.

## 1. 지금 상태 (2026-12-07: 시연 기능 완성, 남은 큰 것 = 모방학습·지도/Nav2)
| 기능 | 상태 |
|---|---|
| 음성 ("핑키야, …") | 됨 |
| 받쳐줘 / 됐어 (트레이) | 됨 (웨이포인트 재생) |
| 이리 와 | 됨 (건넴 거리 1.04 m 에서 멈춤, 앞 카메라) |
| 드라이버 가져와 | 됨 (간소화 D22: 사람 확인 → 손 한 번 보기 → 거리·몸 한 번 → **정면(+100)**으로 한 번 내밂 → 당김 → 놓기 → home) |
| 멈춰 / 제자리로 가 | 됨 (팔+바퀴 정지 / 복구. 시연엔 안 쓰지만 안전장치로 유지) |
| 팔 | **ros2_control 기본** (D23~D26). 예전 LeRobot 은 `robot arm_backend:=lerobot` |
| 보정 도구 | give_sweep·pull_probe·reach_measure 는 팔 연결 자동(ros2_control/예전). give_setup 만 예전 전용 |
| 공구 → 칸 | 적재표(`slots`: 1번 드라이버, 2번 스패너) → `pick_slot<N>` (D28). 2번 칸 경로 찍는 중 |
| ○○로 가 (지도·Nav2) | 없음 (아래 3-C) |

## 2. 실행
```bash
# [빅핑키] ssh vic1
ros2 launch vicpinky_bringup bringup.launch.xml
# [노트북] 터미널 1 (~/.bashrc 별칭: ros2 run mobile_robot_tools robot)
robot                        # 전부 켜짐 (팔·음성·카메라·이리 와·손 건네기). 바퀴 없이: robot dry_run:=true
# 빌드 (robot 끈 상태, 빈 터미널)
cd ~/vicpinky_ws && source ~/venvs/mobile_robot/bin/activate
python -m colcon build --packages-up-to mobile_robot && source install/setup.bash
# 테스트 (저장소 맨 위, ROS·팔 없이)
python3 -m pytest -q tests        # 157개 (GitHub 에 올리면 CI 가 테스트 + Jazzy 빌드)
```
- 숫자 기록(당김 대기·온도·인식 속도): `~/robot_logs/YYYYMMDD/*.log`, 노드 로그: `~/.ros/log/latest`
- 녹화: `~/handover_logs/<시각>-<작업>/` (video.mp4, frames.csv, wrists.csv)
- 보정: `~/give_grid.json`(손 y ↔ 팔 자세, **dist = 건넴 거리 D**), `~/tray_seq.json`(경로·give_grid·give_limits). 지금 값 = 12-01 손 매핑 + D 1.04 m(어깨 폭으로 추정). 12-02 보정은 `.bak-today`.
- 보정을 다시 할 때: `ros2 run mobile_robot_calibration give_sweep` — 머리·어깨가 화면에 보이는 거리에서, 허리 숙이지 말고 팔만.

## 3. 다음 순서 (2026-12-07 갱신)
끝난 것: twist_mux(D17), 저장소 정리, 카메라 두 대(D20·21), 가져와 간소화(D22), 경계 조사(D11), 팀원 문서, **ros2_control 전환(D23~D25)**, **정면 건네기(D26)**, 정리(보정 도구 연결·로그·문서).

- **3-A. 2번 칸 경로** (사용자 손 작업): robot 끈 상태에서 `[노트북, il venv] python mobile_robot_arm/scripts/tray_teach.py teach pick_slot2` (home 에서 시작, 잡는 점 `c`, 들어 올린 자세로 끝) → 음성 "스패너 가져와" 확인. 1번 칸은 지금 `pick_driver` 그대로 씀.
- **3-B. 모방학습 — 12-07 결정: 녹화를 ROS(ros2_control) 방식으로 바꾼다 (로보티즈 Physical AI Tools 방식)** (D29)
  - 지금 있는 것 (브랜치 `feat/il-record`, 시험 통과·데이터 0개): `il_record.py`(il venv, LeRobot 이 모터에 직접), `il_cam.py`(기준 사진 겹쳐 맞추기), `il_common.py`(카메라 이름 HCAM01N=탑뷰, Innomaker=손목). 흐름·안전 규칙(칸 위 3번 시작, 리더 맞춘 뒤만 따라감, 급변·너무 깊음 멈춤, 쥐고 1초 자동 끝, 쥔 자세에 내려놓기, 배치 5가지 기본/좌30°/우30°/뒤집힘/밀림)은 그대로 옮길 것.
  - 할 일: ① ROS + LeRobot 이 같이 있는 파이썬 3.12 환경(LeRobot 은 >=3.10, numpy·opencv 가 ROS 와 부딪히지 않게 고정, il venv 대체) ② 리더 OMX-L 을 ros2_control 로(로보티즈 `omx_l_leader_ai` 설정 참고, 이름공간 따로) ③ 녹화 노드: 리더 관절 → 팔로워 컨트롤러로 따라가기 + `/omx/joint_states`·카메라 토픽 → LeRobotDataset(15 fps) ④ 학습(ACT, chunk 30 / n_action_steps 15, 증강 켬, 칸별 정책) ⑤ 실행 노드(같은 환경, JTC 에 짧은 궤적) + 이어 붙이기(쥔 자세 기억 → 위로 빼기 → 7번 → 건네기, 실패 시 재시도 → 좌표 경로 → 알림).
  - 사용자 할 일은 녹화 때 공구 놓기·리더로 잡기만. 사용자 요청: 터미널 안내는 짧고 분명하게, 사람 동작 최소.
- **3-C. 지도 + Nav2**: 빅핑키로 지도 그리기 → Nav2 → "○○로 가". 바퀴는 twist_mux 의 nav 입력(우선순위 10)으로.
- 보류: 그리퍼 버티기 전류 350 mA (IL_PLAN 7절), msg·action 타입화(JSON 글자 토픽), `/robot/status`·이름공간 팀 합의.

<details><summary>예전 순서 기록 (12-02)</summary>

사용자 결정: **ROS 표준 패키지로 바꾸고, 정갈한 모듈로 다듬은 뒤, 모방학습 결과를 낸다.** 팀원들이 이 모듈을 토대로 자기 것을 진행할 수 있게.

1. **바퀴 중재 → twist_mux** (작음) — **코드 완료, 브랜치 `feat/twist-mux`, 실기 확인 대기** (아래 실기 순서)
   - 실기 순서(바퀴를 띄우거나 앞이 빈 곳에서): ① `sudo apt install ros-jazzy-twist-mux` ② 빌드 후 robot ③ 콘솔에 `/cmd_vel 보내는 노드` 경고 없는지 ④ "이리 와"로 바퀴 움직임 ⑤ 움직이는 중 "멈춰" → 바로 섬 ⑥ "가져와줘" 몸 돌리기·거리 맞추기 ⑦ (선택) 빈 터미널에서 `pkill -f wheel_guard` → 0.5초 안에 바퀴 막힘
   - (12-02 바뀜) 표준 twist_mux + wheel_guard. 입력: teleop 100 / mission 80 / follow 50 / nav 10 / brake 255. 잠금: 멈춤(전부), 팔 움직임(전부), 팔 작업 중(follow·nav만). 결정 기록 17.
   - twist_mux 로: 잠금은 std_msgs/Bool 토픽 + 우선순위(멈춤 255, 팔 움직임 255, 팔 작업 60). /arm/state → Bool 잠금 바꾸는 작은 노드 필요. 막힘 알림(누가 누구 때문에)은 유지할 방법 찾기.
   - **알려진 약점(꼭 고칠 것)**: 지금 mux 는 팔 상태가 2초 끊기면 잠금을 풂(위험 쪽). twist_mux 잠금은 timeout 이 있으면 보내는 쪽이 죽을 때 잠금이 걸림(안전 쪽).
   - 교차 검증 후 진행, 실기 확인.
2. **저장소 정리** (동작 변화 없음) — **완료 2026-12-02, 브랜치 `refactor/mobile-robot-names` (twist_mux 포함), 실기 확인 대기**
   - 저장소 `gongubot_mobile_robot`, 패키지 `mobile_robot_*` (구조는 README). `vicpinky_bringup`·`~/vicpinky_ws`·노트북 폴더 이름은 그대로.
   - 나눔: common(geometry·scan_reader·handover·diag) / approach(=follow, 토픽 `/follow/*` 은 그대로) / calibration / tools / mission(임무만) / `mobile_robot` 묶음.
   - 조정값 → `mobile_robot_bringup/config/mobile_robot.yaml` (`robot take_timeout:=` 대신 yaml, 빌드 없이: `params_file:=`). 바퀴 숫자는 `mobile_robot_safety/config/twist_mux.yaml`.
   - scripts/, docs/(HANDOFF_voice, IL_PLAN), hand_raise_demo, LICENSE, CI, .gitignore.
   - 별칭: `ros2 run mobile_robot_tools robot`. 옛 build/install(`vicpinky_*`, `mobile_robot_follow`, 옛 mission) 지우고 다시 빌드.
   - **남은 것 (동작이 바뀌어 따로)**: 보정값 이력 보관(시각별 저장 + 현재 링크), msg·action(HandFrame·RobotEvent·Fetch, JSON 글자 토픽 23곳), `mobile_robot_description`(팔·카메라 장착 위치만, 몸체 TF 는 빅핑키가 냄 → 3번과 같이).
   - 작업 방식: 기능 브랜치 → 테스트 → main, 중요한 시점 태그.
2-1. **카메라 두 대 + 다시 찾기** — 코드 완료, 브랜치 `feat/two-cameras` (위 둘 포함), **실기 확인 대기** (결정 기록 20)
   - 실기 순서: 켤 때 '앞 카메라' ✅ → 이리 와(먼 거리에서 손 들기) → 가져와줘: 1 m 에서 그냥 서 있기(→ '한 걸음 뒤로'), 아래팔만 위로 내밀기, 옆으로 비켜 서기(→ 둘러보기), 아무도 없기(→ 제자리에 넣기)
   - **12-02 14:06 실기**: 이리 와는 앞 카메라로 정상(1.37 → 1.04 m). 가져와줘 2번 실패 = 손 카메라 노드가 `/dev/robot_cam` 을 못 열고 죽음(by-id 목록에도 Lenovo 없음 → USB 빠짐/인식 안 됨 추정). 손 카메라 없이 '한 걸음 뒤로'만 반복한 건 고침(집기 전에 멈춤). **다음: Lenovo 연결 확인부터** (`ls -l /dev/robot_cam /dev/v4l/by-id/`).
   - **12-04 카메라 이름으로 찾기** (결정 기록 21): 경로·udev 설치 없이 `Integrated Camera`, `Lenovo FHD Webcam` 이름으로 엶. 켤 때 로그 `카메라 열림: /dev/videoN "…"` 확인. 못 찾으면 '찾은 카메라' 목록이 나옴.
   - **열린 문제: 끄는 중 살짝 움직임** — robot(Ctrl+C) 끈 뒤 빅핑키 bringup 을 끌 때 바퀴가 살짝 움직임. 노트북 노드는 모두 정상 종료(앞 카메라 노드만 끝날 때 `terminate called…` 비정상 종료). bringup 이 꺼지면 ROS 명령으로는 바퀴를 못 돌리므로 **빅핑키 쪽(모터 드라이버가 꺼지며 생기는 움직임)** 을 먼저 의심. 확인: robot 끈 뒤 `ros2 topic info /cmd_vel`(발행자 0 이어야), `ros2 node list` 에 남은 노드 없나 → 그 상태에서 bringup 끄기 → 그래도 움직이면 빅핑키 bringup 종료 처리(정지 명령·토크) 확인.
   - 숫자 파일: 앞 카메라 `perception_front.log`, 손 카메라 `perception.log` (쉬는 중이면 '(쉬는 중)')
3. **팔 → ros2_control** (큼, **별도 브랜치**, main 은 시연용으로 유지)
   - 로보티즈 open_manipulator(jazzy)가 OMX-F 지원, 드라이버 dynamixel_hardware_interface.
   - 지금 팔 서버(`mobile_robot_arm/scripts/arm_server.py`, LeRobot venv `~/venv/il` 파이썬 3.10, 소켓 127.0.0.1:5577, JSON)가 하는 일을 빠짐없이 옮길 것: 경로 재생(run/reverse/start), 한 번 옮기기(qs), open_here, 그리퍼 전류(쥐기 600 → 버티기 350 mA), 관절 전류 읽기(당김 감지), 범위 밖·한 바퀴 회전 거부, 부딪힘 감지, **꺼질 때 home 이 아니면 힘 유지**.
   - **먼저 확인**: 표준 드라이버가 꺼질 때 토크를 어떻게 하는지(팔 떨어짐 위험) → 확인 전엔 팔 안 움직임. LeRobot 0.4.4 가 파이썬 3.12 에서 도는지(되면 가상환경 하나로).
   - 효과: 평소 동작에 LeRobot·il venv·소켓이 필요 없어짐. 모방학습은 ROS 토픽으로 연결(로보티즈 Physical AI Tools 방식).
3-1. **팔 경계(±100 뒤집힘)를 캘리브레이션으로 근본 해결** — **12-07 결론: 모터에 쓰지 않음** (ENGINEERING_LOG D11). 읽어 보니 pan 만 문제, 오프셋은 이음매를 못 옮기고 LeRobot 이 덮어씀 → 지금 방어 유지. 진짜 해결은 pan 혼 다시 끼우기(기구) 또는 ros2_control 때. 아래는 조사 기록
   - 지금: D10 의 임시 방어(저장 자세 97.0 정리, 한 바퀴 이동 거부, 관절 ±98.5)만 있음. D11 은 "기준값 옮기기는 안 됨"으로 버렸는데 **근거 재확인 필요**.
   - 찾은 것: 다이나믹셀 `현재 위치 = 실제 위치 + Homing Offset`(모터 레지스터에 쓰면 보고 값 자체가 옮겨짐) → D11 의 '화면 값만 바뀜'은 파일만 고친 경우일 수 있음. 단 위치 제어 모드는 유효 범위 밖 오프셋을 무시. LeRobot 표준 캘리브레이션 = 가운데 자세 → homing offset, 끝까지 돌리기 → range_min/max (우리 파일: 오프셋 0, 범위 0~4095 = 경계 버그의 전형). 모터 Min/Max Position Limit 로 한 층 더 막기 가능.
   - 순서: ① **읽기만**: 팔 home 에서 모터 Homing_Offset·Min/Max Position Limit·Operating Mode 읽어 기록 (`mobile_robot_arm/scripts/motor_info.py`, 2026-12-07. LeRobot connect 는 연결마다 힘을 빼고 모드를 다시 써서 안 씀. OMX 는 확장 위치 모드 → 위치 한계 레지스터는 안 쓰임, 전원 켤 때 한 바퀴 안으로 다시 잡히는 '이음매'가 ±100 경계) ② 교차 검증(파일만 vs 모터까지, 저장 경로 `tray_seq.json`·`give_grid.json` 숫자 옮기는 법) ③ 바꾸기 ④ 임시 방어는 **그대로 유지**(여러 층).
   - 위험: EEPROM 변경 → 기존 경로 숫자가 전부 어긋날 수 있음. 바꾸기 전 백업, 처음 움직일 땐 저속·home 근처에서.
3-2. **팀원용 문서** — 완료 2026-12-07: `docs/TEAM_GUIDE.md`(모듈 틀·안전 규칙·팀 합의 제안), `docs/INTERFACES.md`(토픽·서비스 전체 + 안정 등급, `tests/test_interfaces_doc.py` 가 코드와 대조). 팀 합의 대기: 네임스페이스(우리 코드의 절대 이름 → 상대 이름 작업 필요), `/robot/status`, 공용 메시지 패키지.
3-3. **ros2_control 전환** — **완료 12-07, main 기본값** (D25 실기 통과, D26 정면 건네기). 이전 기록: (D23, `feat/ros2-control`, `mobile_robot_arm_control/README.md` 단계표). 0~3단계 실기 통과(읽기·힘·Ctrl+C 힘 유지·움직이기), 4단계(arm_node·/arm/run 액션) 구현 → `robot arm_backend:=ros2_control` 실기 대기 (D24).
4. **모방학습** → 결과 내기 (계획: `docs/IL_PLAN.md`, 그리퍼는 열기/쥐기 두 값, 정책은 pick 구간만)


</details>

## 4. 남은 문제·관찰
- 손이 화면 맨 위(v=10~30)에 걸리면 높이가 부정확 (12-07 부터 다시 맞춤은 없음 → 사람이 맞춤).
- 당김 여유: 12-07 가장 약한 당김이 전류 29 (기준 25). 잘못 놓거나 못 놓으면 `cur_delta` 재측정(`pull_probe`).
- 손 카메라 인식이 1.7~7장/s 로 느려지는 경고 (노트북 부하). 손 한 번 보기는 3장/s 까지 시험으로 확인.
- 보정은 서는 거리에 민감: 멀면 숙이고(1.08 m), 가까우면 손이 화면 밖. 어깨 기준 높이로 저장하는 방식이 근본 해결 후보(교차 검증 필요).
- Lenovo 카메라 시야각 미측정(70° 가정), 스패너 경로 미교시, 지도·Nav2 없음, 팀 통합(`/robot/status`) 없음.
- 구조 메모: 임무 요청·손목 좌표·사건이 JSON 글자 토픽(23곳) → 나중에 타입 메시지 + 가져와줘 Action.

## 5. 핵심 파일
| 파일 | 역할 |
|---|---|
| `mobile_robot_mission/fetch_mission.py` | 가져와줘 상태 머신 (가짜 io 로 테스트) |
| `mobile_robot_mission/mission_node.py` | 임무 노드: 팔 클라이언트, 당김 감지, 돌기·거리 맞추기(steer), 다가가기 끄기 |
| `mobile_robot_common/handover.py`, `geometry.py`, `scan_reader.py`, `diag.py` | 내민 손·높이 매핑, 건넴 거리 공용 계산, 라이다, 숫자 파일 로그 |
| `mobile_robot_approach/approach_node.py`, `smooth.py` | 이리 와 |
| `mobile_robot_safety/config/twist_mux.yaml`, `wheel_guard.py`, `mux_core.py` | 바퀴 중재 (표준 twist_mux + 잠금·브레이크·알림) |
| `mobile_robot_arm/scripts/arm_server.py`, `mobile_robot_arm/arm_bridge.py` | 팔 서버(LeRobot), ROS 다리 |
| `mobile_robot_perception/raised_hand_node.py`, `camera.py` | 카메라·자세 인식 |
| `mobile_robot_bringup/launch/robot.launch.xml`, `config/mobile_robot.yaml` | 전체 실행, 조정값 |
| `mobile_robot_tools/event_console.py`, `robot_cli.py`, `handover_recorder.py` | 터미널 사건·준비 점검, robot 명령, 녹화 |
| `mobile_robot_calibration/give_setup.py`, `give_sweep.py`, `reach_measure.py`, `pull_probe.py` | 보정·측정 |
