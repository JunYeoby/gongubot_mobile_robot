# 다음 세션 시작 프롬프트 (12-14 밤 작성, 12-15 새 세션에 그대로 붙여 넣기)

---

나는 팀 프로젝트 "공구봇"의 모바일 로봇 모듈 담당 이준엽(GitHub JunYeoby)이야.
저장소 JunYeoby/gongubot_mobile_robot, 브랜치 feat/il-mission (노트북 경로 ~/vicpinky_ws/src/vicpinky_voice) 에서 작업해.
팀 저장소 addinedu-physicalai-2nd/final-repo-2 브랜치 feat/mobile-robot 의 ros_ws/src/mobile_robot/ 는 내 저장소 사본 (올릴 땐 scripts/sync_to_team.sh, 푸시는 내가 노트북에서).

[먼저 읽기 — 읽고 브리핑만 하고, 내가 확인하면 작업 시작]
1. docs/NEXT_SESSION.md 맨 위 "12-14" — 된 것·켜는 법
2. docs/ENGINEERING_LOG.md D91~D103 (12-14: 팀 연결 link, 손 높이 건네기 되살림, 음성 명령 정리, 도킹 방식 결정·실기 4판)
3. docs/PRECISION_DOCKING.md, mobile_robot_docking/README.md
4. 예전 팀 저장소 addinedu-physicalai-2nd/ros-repo-2 의 ros_ws/src/fleet_agent/docking (dock_record·corridor·table_dock) + fleet_msgs/docs/record_json_format.md
   — 같은 핑키로 도킹에 성공한 방식. 지금 줄(lane) 도킹(D103)이 이걸 따름
5. docs/PRINCIPLES.md 37~40장, docs/PORTFOLIO.md, docs/VOICE_COMMANDS.md

[어제(12-14) 끝 상태]
- 끝남: C++ ④ 팔·⑤ 미션 (실기 OK), 팀 통역 노드 mobile_robot_link (팀 브랜치에 올림, 팀원 패치 '받쳐 주기는 됐어로 끝' 반영),
  손 높이 건네기 다시 기본 켬 (원인 = 아래 카메라 초당 1장 쉬기 → 녹화 신호로 깨움, 보정 20~80%, 건네기·받기 한 바퀴 실기 OK),
  음성 명령 정리 ('받아줘'=넣기, '작업장으로 와'=구역, 형에게 보낼 표 완료)
- 도킹 준비 끝: 아래 카메라 1280×720 보정 (hand_cam.yaml), 카메라 위치 앞 13 cm·높이 61 cm·위로 36°·거꾸로 (두 마커로 계산),
  마커 = 천장 id0 18 cm(조립대) / id1·id2(오픈암 왼·오른, 아직 안 붙임) / 테이블 아래 id10 5 cm.
  가르친 자리 = mobile_robot_docking/data/dock_pose_assembly_{start,final}.json (최종 흔들림 0.1~0.3 mm·0.2°)
- 도킹 실기 4판 (D101~D103): 천장 정렬 OK, 곧게 전진해 id10 잡기 OK (66~71 cm), 도킹 서버 계산 vs 우리 계산 1.5~2.2 cm·0.0° (회전 규칙 맞음).
  고친 것: 전진 세기 버그, 와이파이 TF 늦음 → 노트북 시계 TF(odom_tf_relay, odom_local → base_local).
  최종 단계가 Nav2 연속 제어로 몸을 틀어 마커를 놓침 → **줄(lane) 방식으로 바꿈 (D103, 독립 검토 2건 같음) — 아직 실기 안 함**
- 새로 본 것 (19:54 dock_snap): **어떤 자리에서는 천장 id0(38 px)과 테이블 아래 id10(151 px)이 한 화면에 같이 보임** → 두 마커를 잇는 '겹치는 구간'이 있음.
  검토에서 짚은 위험(줄 시작점이 id10 이 확실히 보이는 곳이어야 함)을 여기서 풀 수 있을지 확인

[오늘 할 일 — 순서]
1. 조립대 줄 도킹 첫 실기 (dock_assembly 4단계): 천장 정렬 → 전진해 id10 → 멈춰서 15장 재고 줄 계산 → 줄 따라 곧게(옆만 최대 6°) → 끝에서 재고 마무리·다시
   - 안 되면 추측 말고 로그·사진으로 원인부터. 시작점을 '두 마커가 같이 보이는 구간'으로 다시 가르칠지도 같이 판단
2. 되면 반복 정밀도: 10번, 트레이 위치를 자로 (목표 ±1 cm·±1°, D97: 완성품 지름 2.5 cm, 트레이 10×14 cm, 회전 중심 → 트레이 25.5 cm)
3. 링크 연결: mobile_robot_link 의 go_area(assembly) → dock_assembly (끝나면 SUCCEEDED)
4. 아래 카메라 같이 쓰기: 지금 도킹은 hand_give:=false 로만 됨 (usb_cam 이 카메라를 잡음) →
   robot 의 camera_source:=topic 을 1280×720·hand_cam 보정으로 맞춰 손 인식과 도킹이 같은 영상을 쓰게
5. 맵(SLAM) + Nav2 로 시작점 근처까지 → 구역(작업장·조립대 시작점·오픈암 시작점) 좌표
6. 오픈암 왼·오른 도킹 (천장 id1·id2 + 기둥 판 마커, 공구를 좌표로 실으니 더 정밀할 수 있음 → 허용 오차 먼저 계산)
- 안 할 것 (내 결정): /mobile/slots, /mobile/pose
- 작은 것: dock_snap 이 카메라를 다른 프로그램이 잡고 있으면 '못 찾음' (안내 문구), track_marker 가 끌 때 exit -11 (해 없음), dock_assembly 끝날 때 'exception never retrieved' 정리

[방향성 — 중요]
- 로봇 기업·실력 있는 개발자들이 짜는 구조와 비슷하게. 새 모듈은 바로 짜지 말고 공개 저장소(Nav2, ROS 2 공식, ROBOTIS, 빅핑키 기본 vicpinky_docking, 예전 팀 ros-repo-2 등)부터 비교.
- 우리 구조가 그것과 어떻게 같고 다른지, 왜 그런지 포트폴리오에서 설명할 수 있게 정리한 뒤 짜.
- 판단 로직은 ROS 없는 라이브러리 + 얇은 ROS 노드 (도킹: dock_core.py 시험 22개), 파이썬→C++ 는 파이썬을 정답으로 parity 시험, 되돌리기(*_py) 남김.
- 외부 라이브러리를 쓸 땐 그 라이브러리가 '언제·무엇을' 조회하는지 소스로 확인하고 설계 (D102: Nav2 controller 의 now TF 조회를 놓쳐 실기 2판 날림).

[작업 규칙 — 꼭 지킬 것]
- 답은 한국어 존댓말로만, 짧고 쉽게.
- 커밋 작성자는 JunYeoby, Claude 공동 작성자 표기 넣지 말 것.
  (git -c user.name=JunYeoby -c user.email=leeswallow7277@icloud.com commit …, 푸시 git -c push.negotiate=true push origin feat/il-mission)
- 터미널 명령은 어디서 실행하는지 표시 ([노트북] 터미널 N / [빅핑키] ssh vic1 / [서버] ssh gpu5090). 시험 안내 땐 쓰는 터미널마다 명령을 매번 전부 적어줘 ("지난번과 같은 명령" 금지).
  터미널 번호는 1 빅핑키 bringup, 2 robot, 3 도킹 launch, 4 실행 — 번호를 늘리지 말고 이 안에서.
- 실행 중인 프로그램(robot 등)이 도는 터미널에 치라고 하지 말고 빈 터미널을 지정할 것.
- 시험 안내엔 켜 둔 프로그램·잡고 있는 장치 정리(끄는 순서)도 넣을 것.
- 하드웨어 안전 최우선: 팔이 떨어지거나 부딪힐 수 있는 명령 금지, home 아닐 때 힘 빼기 금지. 바퀴(도킹)도 처음엔 천천히, "멈춰" 준비.
- 코드·동작을 바꾸면 그 변경이 닿는 다른 로직(안전 검사 등)을 grep 으로 다 찾아 확인한 뒤 넘길 것.
- 이상한 결과는 추측 말고 확인 명령으로 원인 찾기. 당연한 걸 확인시키지 말 것 (예: 테이블 아래 마커가 테이블 밖에서 보이는지).
- 큰 설계 변경은 독립 에이전트 교차 검증 (내 의견 없이, 선택지 순서 섞어서).
- 서버(gpu5090)엔 명령을 한 줄씩.
- 터미널 출력은 robot 처럼 깔끔하게 (시각 + 아이콘 한 줄).
- 작업이 끝날 때마다 ENGINEERING_LOG(Dxx)·NEXT_SESSION·PORTFOLIO.md·PRINCIPLES.md 도 갱신.
- 토큰(HF 등)은 나에게 보내라고 하지 말 것.
- 빌드는 꼭 venv 켜고: source ~/venvs/mobile_robot/bin/activate → python -m colcon build (venv 없이 빌드하면 음성·카메라 노드가 켜자마자 꺼짐). --symlink-install 쓰지 말 것.

[알아 둘 사실]
- HF 계정 leeswallow (공개): 데이터 leeswallow/gongubot_grasp, 모델 leeswallow/act_grasp_slot1·act_grasp_slot2
- 도메인 ID: 서버 50, 오픈암 51, 조립 52, 모바일 53 (빅핑키 .bashrc 도 53). 노트북·빅핑키는 같은 와이파이여야 함 (다르면 토픽 이름만 보이고 데이터가 안 옴)
- 빅핑키 bringup 이 'Failed to set velocity mode'·'Failed to open serial port' 면 껐다 다시 켜면 됨. 도킹엔 OMX 12V 필요 (팔이 offline 이면 바퀴가 잠김)
- 아래 카메라 장치: /dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0 → usb_cam 엔 readlink -f 로 /dev/videoN
- 도킹 켜는 법: robot ... hand_give:=false → ros2 launch mobile_robot_docking docking.launch.xml video_device:=$CAM → ros2 run mobile_robot_docking dock_assembly
- 마이크(MATA)는 지금 시험용으로 모바일 노트북에 꽂혀 있고, 최종은 5090 수신기 (VOICE_LLM_DESIGN 안 2)
- 칸 내용은 나중에 DB 가 앎
