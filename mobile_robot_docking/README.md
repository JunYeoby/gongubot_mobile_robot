# mobile_robot_docking — 정밀 도킹 (12-14 D99~D101)

빅핑키 기본 `vicpinky_docking` 과 같은 구조: **Nav2 `opennav_docking` docking_server + `image_proc` track_marker** (업계 표준, 독립 검토 2건 같음, D99).
우리 쪽 차이: 카메라가 위로 36°·거꾸로, 마커가 바닥과 평행 (천장 id0 18 cm · 테이블 아래 id10 5 cm), 맵 없이 odom 기준.

조립대 순서 (`dock_assembly`, D104):
1. 천장 id0 으로 시작점에 정렬 (`assembly_align`, Nav2 docking_server, 거리 방향 ±3 cm 흔들림 → 대충)
2. 곧게 천천히 전진 (0.04 m/s, 안전 한도 80 cm) — 테이블 아래 id10 이 **새 사진으로 연속 5번** 잡히면 멈춤
3. 멈춰서 15장 중앙값으로 최종 자리(odom) 계산 → **중간점**(줄 기록의 s_mid, 최종에서 곧게 뒤)으로 → 멈춘 채 옆 3 mm·방향 0.3° 안까지 맞춤
   (옆은 8° 로 돌고 비스듬히 옮긴 뒤 원래 방향 — 차동 바퀴는 옆으로 못 감, 앞쪽 직진이 20 cm 아래로 남으면 뒤로)
4. 거의 직진으로 들어감 (조향 최대 1.5°, 마지막 15 cm 는 방향 유지만) → 멈춰서 재고, 옆 > 1 cm 또는 각도 > 1° 면 **중간점까지** 빠졌다 다시 (최대 3번)
   → 1° 안만 제자리 마무리 (카메라가 13 cm 앞이라 1° 에 2 mm), 앞뒤 4 mm 넘으면 곧게 → 확인 (목표 ±1 cm·±1°, D97)

줄 기록 (`dock_record_lane`, D104 — 테이블·마커를 옮기면 다시): 로봇을 최종 자리에 손으로 반듯하게 → 3 cm 씩 곧게 후진하며 멈춰 1초씩 잼 →
id10 이 사라지고 id0 만 3걸음 보이면 끝 → 걸음마다 잡힘 비율·옆/각도 흔들림·화면 끝 여유로 **중간점**을 고름
(끊김 없이 조건(95%·2 mm·0.3°·120 px)을 만족하는 가장 먼 곳, id10 사라지는 곳보다 10 cm 안쪽, 거기서 5 cm 더 안쪽) → `~/dock_snaps/dock_lane_assembly.json`.
dock_assembly 는 `~/dock_snaps` 기록을 먼저, 없으면 저장소 `data/dock_lane_assembly.json` 을 씀.

가르치기 (사람이 할 일 = 두 자리): 로봇을 그 자리에 두고 `scripts/dock_pose_stats.py --save assembly_start|assembly_final` (10초) →
`ros2 run mobile_robot_docking dock_make_config --out <저장소>/mobile_robot_docking/config/docking_assembly.yaml` + `data/` 에 json 복사.
카메라 보정: `config/hand_cam.yaml` (1280×720, 체커보드). 카메라 위치: 앞 13 cm·높이 61 cm (자), 기울기는 두 마커로 계산.

안전: 팔 idle 일 때만, 바퀴는 `/cmd_vel_dock` (twist_mux 55 — 팔 작업 잠금 60 에 막힘, "멈춰" 잠금 255 에 막힘), Ctrl+C = 취소 + 0.
맵 뒤: Nav2 로 시작점 근처까지 → 이 순서 (link 의 `go_area(assembly)`).
