# mobile_robot_navigation — 팀 맵 + Nav2 (vic1, 도메인 53)

팀원이 vic2 로 만든 맵·Nav2 수정본(12-15, `vic2_nav_share`)을 vic1 에 맞춘 패키지. 원본 묶음은 **도메인 60** — 우리는 **53** (50 서버·51 오픈암·52 조립·53 모바일).

| 파일 | 내용 |
|---|---|
| `maps/finalproject_map.pgm`·`.yaml` | 팀 맵 (353×348칸, 5 cm/칸). 손으로 정리한 맵 — 막아 둔 경계 일부는 실제 벽이 아님(라이다에 안 보임), SLAM 원본과 ~5 cm 다를 수 있음 |
| `params/nav2_params_vic1.yaml` | 빅핑키 제조사 `vicpinky_navigation/params/nav2_params.yaml` 전체 + 팀원이 바꾼 3가지 (아래) |
| `config/areas.yaml` | go_area 자리 (assembly·home·workspace·openarm_l·openarm_r, 경유점 node5·node6). 팀원이 잡은 값, openarm_l·r 은 벽에서 몸 테두리 20 cm 띄우려 옆으로만 13·26 cm 옮김 |
| `launch/navigation.launch.xml` | `vicpinky_navigation/bringup_launch.xml` 에 팀 맵·이 설정을 기본값으로 넣음 |

설정 파일은 저장소에 그대로 둠 (실무 방식: 로봇별 설정 파일을 패키지에 넣고 launch 기본값으로, 실행할 때 만들지 않음 — D125).
원본과 다른 곳은 3가지뿐 (모두 `controller_server`, 시험 `tests/test_navigation_params.py` 가 확인):
1. `FollowPath.critics` 에 `ObstacleFootprint` 추가 + `ObstacleFootprint.scale: 0.02` (몸 테두리 전체로 충돌 검사)
2. `max_vel_x`·`max_speed_xy` 0.25 → 0.15 m/s
3. `xy_goal_tolerance` 0.25 → 0.10 m

로봇 크기(60×70 cm)·inflation 은 그대로 — 문 폭 약 78 cm, 한쪽 여유 약 9 cm.
도착 오차 10 cm 는 도킹 시작점 오차로 충분 (12-15 실기: 시작점 옆 4~10 cm 어긋나도 천장 마커로 다시 잡음).
제조사 원본이 바뀌면 이 파일도 같은 3가지로 다시 만듦.

## 도메인 53 (처음 한 번)
`~/.bashrc` 에 `export ROS_DOMAIN_ID=53` (노트북·빅핑키 둘 다). 새 터미널에서 `echo $ROS_DOMAIN_ID` → 53.
다르면 토픽 이름만 보이거나 `Frame [map] does not exist` (팀원 묶음은 60 이었음).

## 실행
- 빅핑키: `ros2 launch vicpinky_bringup bringup.launch.xml`
- Nav2 (빈 터미널, SLAM·텔레옵 끈 상태): `ros2 launch mobile_robot_navigation navigation.launch.xml`
  (다른 설정·맵: `params_file:=…` `map:=…`)
- RViz: `ros2 launch vicpinky_navigation nav2_view.launch.xml` → 2D Pose Estimate → 라이다 점이 문틀과 겹치는지 → 비상정지 옆에 사람 두고 Nav2 Goal
- 확인: `ros2 param get /controller_server FollowPath.critics` 에 `ObstacleFootprint`, `ros2 param get /controller_server FollowPath.max_vel_x` = 0.15

알려진 문제 (팀원 기록): bringup `Failed to set velocity mode` → Ctrl+C 후 다시. 문 앞 정렬 좌표 명령이 한 번 ABORTED (원인 모름).
구역 이름(`openarm_l`·`openarm_r`·대기(충전) 도킹 등)은 팀원이 정하면 맞춤.
