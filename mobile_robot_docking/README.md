# mobile_robot_docking — 정밀 도킹 (12-14 D99~D103, 12-15 D104~D107)

천장 정렬은 빅핑키 기본 `vicpinky_docking` 과 같은 구조 (**Nav2 `opennav_docking` docking_server + `image_proc` track_marker**, D99).
마지막 구간은 예전 팀 프로젝트(ros-repo-2 `dock_record`·`corridor.park`) 방식: **뒤로 빠지며 가르친 중간점 → 줄 따라 거의 직진** (D104).
우리 쪽 차이: 카메라가 위로 36°·거꾸로, 마커가 바닥과 평행 (천장 id0 18 cm · 테이블 아래 id10 5 cm), 맵 없이 odom 기준.

## 가르치기 (`dock_teach`, 사람은 최종 자리에 두기만)
로봇을 최종 자리에 손으로 반듯하게 → `ros2 run mobile_robot_docking dock_teach` (뒤쪽 1.5 m 비우기):
1. 최종: id10 30장
2. 곧게 3 cm/s 후진하며 id10·천장을 사진마다 기록 → id10 이 0.5초 넘게 안 보이면 멈춤 (그 거리 s_lost)
3. 중간점 = s_lost − 10 cm 로 곧게 돌아가 id10·천장 30장 (도킹 때 여기서 줄을 잼)
4. 시작점 = s_lost + 20 cm 로 곧게 후진해 천장 30장 (천장 정렬이 끝나는 곳)
저장: `~/dock_snaps/dock_teach_assembly.json` (+ 후진 경로), `dock_pose_assembly_start·final.json` →
`ros2 run mobile_robot_docking dock_make_config` 로 `~/dock_snaps/docking_assembly.yaml` (도킹 서버 천장 정렬 설정).

## 도킹 (`dock_assembly`)
1. 천장 id0 으로 시작점 (D109: 멈춘 채 15장 → 가까우면 그대로, 아니면 방향·앞뒤만 / Nav2 도킹 서버는 `use_dock_server:=true`)
2. 곧게 중간점까지
3. 중간점에서 id10 15장 → 줄(최종 자세) = 중간점 + 가르칠 때 후진 거리. **테이블 밖에서** 옆 5 mm·방향 0.5°·앞뒤 1 cm 안으로
   (옆은 줄 따라 20 cm 빠졌다 다시 — 제자리 큰 회전 없음)
4. 줄 따라 거의 직진으로 최종 (최대 3° 기울임) — 테이블 아래에선 몸을 틀지 않음
5. 멈춰 확인: 옆 > 1 cm·3° 면 중간점으로 빠졌다 다시 (최대 3번), 작은 방향·앞뒤만 마무리
결과: 판마다 `~/dock_logs/dock_assembly.jsonl`. `-p repeat:=10` = 10번 반복 (판마다 시작점으로 곧게 빠짐) + 평균·퍼짐 요약.
'가르친 자리에서' 값은 로봇 카메라로 잰 것 → **라이다 바깥 측정 (D108)**: 가르칠 때 최종 자리 스캔을 정답으로 저장, 도킹 끝에 겹쳐(점-선 ICP,
ros-repo-2 `scan_match`) 실제 자리를 따로 잼 → 로그 🛰️·jsonl `lidar`·요약에 카메라−라이다 차이 (차이가 크면 카메라·마커가 움직였다는 신호).
라이다 파라미터: `scan_topic`(/scan_filtered), `base_frame`(base_link), `lidar_r_min`(0.30 m, 몸·전선 뺌), `scan_r`(1.0 m, D110: 1 m 밖 사람은 안 봄).

## 코드 (C++ 노드, D107 — 판단은 ROS 없는 라이브러리, 노드는 얇게)
- `src/scan_match.cpp` — 라이다 점-선 ICP (정답 = `scan_match.py`, ros-repo-2 사용자 코드 그대로)
- `src/dock_core.cpp` — 계산. 정답 = 파이썬 `dock_core.py` (`tests/dock_golden.py` → `test/dock_golden.json`, gtest `test_dock_core`)
- `src/dock_machine.cpp` — 가르치기·도킹 상태 머신 (매 틱 입력 → 바퀴 명령). 가짜 로봇 gtest `test_dock_machine`
- `src/dock_io.cpp` — 기록 파일 (파이썬과 같은 JSON, gtest `test_dock_io`)
- `src/dock_teach_node.cpp`, `src/dock_assembly_node.cpp`, `src/odom_tf_relay.cpp` — 노드 (exec 이름은 예전과 같음)
- 파이썬 (정답·도구·되돌리기): `mobile_robot_docking/*.py`, `dock_make_config`, `dock_teach_py`·`dock_assembly_py`·`odom_tf_relay_py`
- 빌드가 ament_cmake 로 바뀜 (예전 ament_python) → 처음 한 번 `rm -rf build/mobile_robot_docking install/mobile_robot_docking`

안전: 팔 idle 일 때만, 바퀴는 `/cmd_vel_dock` (twist_mux 55 — 팔 작업 잠금 60·"멈춰" 잠금 255 에 막힘), /odom 이 0.5초 끊기면 멈춤, Ctrl+C = 취소 + 0.
아래 카메라는 docking.launch 의 usb_cam 이 씀 → robot 은 `hand_give:=false`.
**도킹만 시험 (D105, robot·팔 없이)**: `docking.launch.xml mux:=true` (twist_mux + wheel_guard 팔 잠금 끔) + 노드에 `--ros-args -p need_arm:=false`.
팔 상태가 들어오는데 idle 이 아니면 그래도 거부. "멈춰"(음성)가 없으니 멈춤은 Ctrl+C. robot 을 같이 켤 땐 `mux:=false` (twist_mux 가 둘이면 안 됨).
맵 뒤: Nav2 로 시작점 근처까지 → 이 순서 (link 의 `go_area(assembly)`).
