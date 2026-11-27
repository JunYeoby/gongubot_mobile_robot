# vicpinky_safety — 바퀴 명령 교통정리 (`cmd_vel_mux`)

여러 노드가 보내는 바퀴 명령 중 **하나만** `/cmd_vel`로 보낸다 (twist_mux 와 같은 규칙).

```
수동조작 ──/cmd_vel_teleop──  100 ┐
임무     ──/cmd_vel_mission─   80 ├─▶ cmd_vel_mux ──/cmd_vel──▶ 빅핑키
다가가기 ──/cmd_vel_follow──   50 │      ▲  ▲
Nav2     ──/cmd_vel_nav─────   10 ┘      │  └─ /arm/state: 팔 작업 중이면 다가가기·Nav2 막음
                                         └──── /robot/stop_lock: "멈춰"면 전부 막음 (이동 명령이 오면 풀림)
```

- 최근 0.5초 안에 명령이 온 입력 중 우선순위가 가장 높은 것만 통과
- 통과하던 입력이 끊기거나 막히면 정지 명령(0)을 한 번 보냄. 아무도 안 보낼 때는 조용히 있음 (mux 밖 키보드 조작 방해 안 함)
- 지금 통과 중인 입력: `ros2 topic echo /cmd_vel_mux/active`
- 판단 로직은 `mux_core.py` (ROS 없음, 테스트 쉬움)
- 표준 twist_mux 대신 직접 만든 이유: Jazzy twist_mux 의 출력 형식(TwistStamped) 설정을 맞춰야 하고, 팔 상태로 막는 기능이 없어서

Nav2 를 붙일 때: Nav2 의 cmd_vel 출력을 `/cmd_vel_nav`로 remap 하면 된다.
