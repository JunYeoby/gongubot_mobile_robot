# mobile_robot_docking — 정밀 도킹 (12-14 D99~D101)

빅핑키 기본 `vicpinky_docking` 과 같은 구조: **Nav2 `opennav_docking` docking_server + `image_proc` track_marker** (업계 표준, 독립 검토 2건 같음, D99).
우리 쪽 차이: 카메라가 위로 36°·거꾸로, 마커가 바닥과 평행 (천장 id0 18 cm · 테이블 아래 id10 5 cm), 맵 없이 odom 기준.

조립대 순서 (`dock_assembly`):
1. 천장 id0 으로 시작점에 정렬 (`assembly_align`, 거리 방향 ±3 cm 흔들림 → 대충)
2. 곧게 천천히 전진 (0.04 m/s, 안전 한도 80 cm) — 테이블 아래 id10 이 **새 사진으로 연속 5번** 잡히면 바로 멈춤 (0.25초 넘게 안 보이면 다시 셈)
3. id10 으로 최종 (`assembly_dock`, 도착 1.2 cm 안) — 도킹 서버의 `/dock_pose` 를 우리 계산과 비교, 3 cm·3° 넘게 다르면 바로 멈춤
4. 확인: 가르친 자리까지 앞·왼쪽·각도 (목표 ±1 cm·±1°, D97)

가르치기 (사람이 할 일 = 두 자리): 로봇을 그 자리에 두고 `scripts/dock_pose_stats.py --save assembly_start|assembly_final` (10초) →
`ros2 run mobile_robot_docking dock_make_config --out <저장소>/mobile_robot_docking/config/docking_assembly.yaml` + `data/` 에 json 복사.
카메라 보정: `config/hand_cam.yaml` (1280×720, 체커보드). 카메라 위치: 앞 13 cm·높이 61 cm (자), 기울기는 두 마커로 계산.

안전: 팔 idle 일 때만, 바퀴는 `/cmd_vel_dock` (twist_mux 55 — 팔 작업 잠금 60 에 막힘, "멈춰" 잠금 255 에 막힘), Ctrl+C = 취소 + 0.
맵 뒤: Nav2 로 시작점 근처까지 → 이 순서 (link 의 `go_area(assembly)`).
