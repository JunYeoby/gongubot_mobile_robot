# vicpinky_follow

손 든 사람에게 다가가는 노드 (`approach_node`). 노트북에서 실행하고, 빅핑키에는 `/cmd_vel`만 보냅니다.

```
/person/target (방향) ─┐
                       ├─▶ approach_node ──▶ /cmd_vel ──▶ 빅핑키
/scan_filtered (거리) ─┘
```

1. 카메라 방향 ± 6° 안의 라이다 점 중 가장 가까운 덩어리(다리) = 사람 위치
2. 20° 넘게 틀어져 있으면 제자리 회전, 아니면 회전하면서 전진
3. 속도: 멀리서 0.15 m/s → 1.0 m부터 감속 → 0.5 m 앞에서 0.05 m/s로 정지 (SR-17). 회전 최대 0.4 rad/s
4. 방향이 틀어져 있을수록 전진 속도를 더 줄임

## 안전장치
- **기본은 꺼짐 + dry_run.** 둘 다 풀어야 로봇이 움직임
- 대상이나 라이다가 0.5초 넘게 끊기면 정지 / 전진 안 함
- 빅핑키 bringup의 cmd_vel 타임아웃(0.5초) 덕분에 노트북 쪽이 죽어도 로봇은 멈춤
- **팔이 작업 중이면 안 움직임** (`/arm/state`가 moving_support·supporting·moving_done·stopped·error)
  - 켜기 요청은 거절하고 `/robot/say`로 "작업 중이에요 …"를 보냄
  - 따라가는 중에 팔이 작업을 시작하면 멈추고 꺼짐
  - `/arm/state`가 2초 넘게 안 오면(팔 노드를 안 켰으면) 막지 않음

## 책상 테스트 [노트북] (로봇 없이, 안 움직임)
```bash
ros2 launch vicpinky_perception raised_hand.launch.xml          # 터미널 1
ros2 run vicpinky_follow approach_node                           # 터미널 2 (dry_run 기본)
ros2 service call /follow/enable std_srvs/srv/SetBool "{data: true}"   # 터미널 3
ros2 topic echo /follow/cmd_vel_preview                          # 터미널 3
```
라이다가 없으니 `TURN_ONLY` 상태로 회전 명령만 나옵니다. 화면 왼쪽에 서면 angular.z가 +, 오른쪽이면 −.

## 실제 주행 (빅핑키에 올린 뒤)
```bash
ros2 run vicpinky_follow approach_node --ros-args -p dry_run:=false \
  -p camera_x:=0.20 -p camera_y:=0.0 -p camera_yaw_deg:=0.0
```
`camera_x/y/yaw`는 노트북 카메라의 실제 위치 (base_link 기준, m / 도).
