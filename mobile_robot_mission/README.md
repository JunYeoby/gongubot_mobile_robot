# mobile_robot_mission — 임무층 ("가져와줘")

여러 단계로 이루어진 작업의 **순서와 실패 대처**를 맡는다. 각 기능(팔·바퀴)은 순서를 모르고, 이 노드가 지휘한다.

```
"핑키야, 드라이버 가져와줘" → stt → command_node ─/mission/request {"cmd":"fetch","tool":"driver"}─▶ mission_node
                                                                                                   ├─ 팔: arm_server "run" (소켓)
                                                                                                   ├─ 바퀴: /cmd_vel_mission → twist_mux (손 쪽으로 몸 돌릴 때)
                                                                                                   └─ 말: /robot/say → tts
```

## 상태도 (가져와줘)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CHECK: "○○ 가져와줘"
    CHECK --> FAILED: 팔 작업 중 / 팔 연결 안 됨 / 경로 안 배움
    CHECK --> PICK: 팔 idle
    PICK --> FAILED: 팔 에러 / 두 번 다 빈손
    PICK --> PICK: 빈손 (그리퍼 위치 < 48.2) → 한 번 다시
    PICK --> FIND_HAND: hand_give + 보정 있음
    PICK --> GIVE: 손 건네기 안 씀 → 고정 give 자세
    FIND_HAND --> GIVE: 손 찾음 → 몸 돌리기 → 손 높이로 내밂
    FIND_HAND --> GIVE: 못 찾음 → 고정 give 자세
    GIVE --> WAIT_TAKE
    WAIT_TAKE --> WAIT_TAKE: 손을 따라감(TRACK) ↔ 서서 당김 감지
    WAIT_TAKE --> RELEASE: 사람이 당김 / "됐어"
    WAIT_TAKE --> PUT_BACK: 30초 지남 / 그리퍼 60°C
    RELEASE --> TURN_BACK: 돌았으면
    RELEASE --> DONE
    TURN_BACK --> DONE
    PUT_BACK --> DONE
    DONE --> IDLE
    FAILED --> IDLE
    PICK --> STOPPED: "멈춰"
    GIVE --> STOPPED: "멈춰"
    WAIT_TAKE --> STOPPED: "멈춰"
    STOPPED --> PUT_BACK: "됐어" / "제자리로 가"
```

| 상태 | 하는 일 | 로봇이 하는 말 |
|---|---|---|
| CHECK | 팔이 idle 인지, 경로를 배웠는지 확인 | (실패 시) "지금 다른 작업 중이에요" / "아직 ○○ 가져오는 동작을 배우지 않았어요" |
| PICK | `pick_<tool>` 실행 → **그리퍼 위치로 잡았나 확인** (48.2 미만이면 빈손 → 거꾸로 돌아가 한 번 다시) | "네, ○○ 가져다 드릴게요." / "잘 못 잡은 것 같아요. 다시 집어 볼게요." |
| FIND_HAND | 손을 찾고 따라갈 손(왼/오른)을 고정 → 손 쪽으로 몸 돌리기 → 손 높이로 내밂 | "○○ 드릴게요. 손을 내밀어 주세요." |
| GIVE | `give` 실행 → 작업자 쪽으로 내밂 (경로 없으면 건너뜀) | |
| WAIT_TAKE | 손을 따라가다 손이 멈추면 서서, **사람이 당기면** 바로 놓음 (선 자세에서 관절이 0.8 넘게 움직임 0.25초). "됐어"도 됨. 30초 기다림 | "○○ 여기 있어요. 잡아서 가져가세요." |
| RELEASE | `release` 실행 → 그리퍼 열고 home, 힘 OFF | "필요하면 또 불러 주세요." |
| PUT_BACK | `give` 거꾸로 → `pick_<tool>` 거꾸로 = 공구를 칸에 도로 넣음 | "안 가져가셔서 다시 넣어 둘게요." |
| STOPPED | "멈춰"로 멈춘 상태. 팔은 그 자리에서 힘 유지 | "멈췄어요. '됐어'라고 하시면 공구를 제자리에 넣을게요." |

임무 중에는 "받쳐줘"·"이리 와"를 받지 않는다 ("지금 공구 전달 중이에요"). 팔이 공구를 든 상태(`holding`)에서는 twist_mux 잠금(wheel_guard)이 다가가기·Nav2 를 막는다.

## 팔 경로 배우기 (`tray_teach.py`, 이름 고정)

```bash
# [노트북] LeRobot venv. robot / lerobot-teleoperate 는 꺼 둘 것
source ~/venv/il/bin/activate
cd ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/scripts
python tray_teach.py teach pick_driver   # 드라이버 칸에서 집기
python tray_teach.py teach give          # 내밀기 (공구 공통, 선택)
python tray_teach.py teach release       # 놓고 home (공구 공통)
python tray_teach.py teach pick_wrench   # 스패너 칸에서 집기
```

| 경로 | 첫 점 | 중간 | 마지막 점 |
|---|---|---|---|
| `pick_<tool>` | **home** (그리퍼 열림) | 높이 올리기 → 칸 바로 위 → `s` 내려가기(열린 채) → **같은 자리에서 `c` (꽉 쥐기)** → `s` 들어올리기 | **들고 있는 자세** |
| `give` | `pick` 의 마지막 자세 | | 작업자 쪽으로 내민 자세 |
| `release` | **`give` 마지막 자세 그대로 그리퍼만 열고 `o` (열기)** (당긴 순간 바로 놓이게) | 물러나기 | **home** |

- **꽉 쥐기 (`c`)**: 리더 그리퍼 값(=공구에 닿은 위치)을 그대로 보내면 모터가 거의 힘을 안 써서 공구가 빠짐. `c` 로 표시한 점부터 `o` 점 전까지는 그리퍼에 10 을 보내 최대 힘으로 쥔다 (teach 중에도 바로 적용). give 처럼 표시가 없는 경로는 '들고 있으면' 계속 꽉 쥔 채로 돈다
- 표시만 고치기: `python tray_teach.py grip pick_driver 4 close` (open / none)
- 되돌려 넣기는 따로 배우지 않는다: `pick` 을 거꾸로 돌리면 잡은 자리에서 그리퍼가 열려 공구가 칸에 들어간다
- 경로는 실행할 때마다 다시 읽으므로 arm_server 를 다시 켤 필요 없다
- 공구 트레이 위치가 바뀌면 `pick_<tool>` 을 다시 배운다 (`retake` / `nudge` 로 한 점만 고쳐도 됨)
- 나중에 모방학습 정책이 생기면 `pick_<tool>` 자리를 정책 실행으로 바꾸면 된다 (상태 머신은 그대로)

## 시험

```bash
# 경로를 배운 뒤, [노트북]
robot
# 음성: "핑키야, 드라이버 가져와줘" → (내밀면) 공구 잡고 "핑키야, 됐어"
# 글자로: ros2 topic pub --once /voice/command std_msgs/msg/String "{data: '드라이버 가져와줘'}"
ros2 topic echo /mission/state      # 상태 변화 보기
```

파라미터: `take_timeout`(30 s), `grasp_min`(48.2), `pull_delta`(0.6), `cur_delta`(25). 값은 `mobile_robot_bringup/config/mobile_robot.yaml` (고친 뒤 빌드). 빌드 없이 시험: 복사해 고친 뒤 `robot params_file:=$HOME/my.yaml`

## 잡았나 · 당겼나 (2026-11-27 측정)
| 상황 | 그리퍼 위치 | 그리퍼 전류 | 팔 밀림 |
|---|---|---|---|
| 빈손으로 닫음 | **47.5** (자석 마운트 때문에 끝까지 안 닫힘) | 600 mA (최대) | 0.44 |
| 드라이버 쥠 | **50.5** (흔들림 ±0.01) | 600 mA | 0.49 |
| 손만 댐 | 50.5 | 600 mA | 0.78 |
| 당김 (받아 가듯) | 50.5 | 600 mA | **2.1** |
- 잡았나: 그리퍼 위치 ≥ `grasp_min`(48.2, 꽉 쥐기로 드라이버 48.8~50.5). 다른 공구는 두께가 다르니 그 공구로 다시 재서 확인
- 당겼나: 팔 밀림이 내민 직후보다 `pull_delta`(0.6) 이상 **그리고** 관절 모터 전류 변화 `cur_delta`(25) 이상, `pull_hold`(0.25 s) 넘게 (2026-12-01 pull_probe: 당김 시 위치 2.5~6.7·전류 50~130, 가만히 0.05·5 이하). 전류 방향은 높이마다 달라 크기만 씀. 그리퍼 전류는 변화 없음
- 판단은 arm_server 의 `sense` 명령 (그리퍼 위치, 마지막 목표 자세와의 팔 밀림)
- 나중에: 노트북 카메라로 "손이 그리퍼 근처에 있음"까지 같이 보면 잘못 놓는 일이 더 줄어듦
- 노트북 카메라 확인 (2026-11-27): 건넴 자세에서 그리퍼 끝과 사람 손·상반신이 같이 보임 → 마지막 손 보정과 "손이 공구에 닿음" 확인은 노트북 카메라(YOLO 손목)로 가능

## 손 따라 건네기 (`hand_give:=true`)

노트북 카메라로 받는 사람의 손을 보고 건넨다. IK 는 쓰지 않는다. 팔을 뻗은 채로는 바퀴를 움직이지 않는다.

| 단계 | 하는 일 | 움직이는 것 |
|---|---|---|
| FIND_HAND | "드릴게요. 손을 내밀어 주세요." → **팔 자세로 내민 손을 고름** (손목이 팔꿈치 높이 이상 + 아래팔이 로봇 쪽 = 내민 손, 내린 손은 그리퍼에 가까워도 안 고름) → 그 손이 0.5초 안정되면 고정. 이 손만 끝까지 따라감 | 없음 |
| ① 좌우 | 손이 그리퍼 열(`u_ref`)에 오도록 제자리 회전 (최대 ±`hand_max_turn`°, 두 번까지 다시 보고 고침) | 바퀴 (팔은 들고 있는 자세) |
| ② 내밀기 | 손 높이(v)에 맞게 give_grid 자세를 섞은 곳으로. 가는 길 70%는 보통 속도, 마지막 30%는 천천히 | 팔 |
| ③ 따라가며 기다리기 | 손을 따라감 → 손이 멈추고 팔이 도착하면 그 자리에 섬 = **건넴 구역: 당김만 기다림**. 공구를 잡으려는 작은 움직임으로는 다시 따라가지 않음. 손이 60px 넘게 다른 높이로 옮겨 가 1초 머물 때만 다시 따라감 (`resume_px`, `resume_sec`). 손을 놓치면 그 자리에 서서히 멈추고 다시 보이면 이어감. 전체 `take_timeout` 30초 | 팔 |
| ④ 놓기 | 당기면 그 자리에서 0.4초에 걸쳐 스르르 열기 → release 2번부터 (물러나기 → home) | 그리퍼 → 팔 |
| ⑤ 돌아오기 | 돈 만큼 되돌아 돎 | 바퀴 |

- 손이 안 보이거나 보정 파일이 없으면 → 예전처럼 고정 `give` 자세.
- 팔 서버는 계산한 자세(`qs`)를 **찍어 둔 give_grid·give 자세 범위(±3 단위) 안일 때만** 받는다.
- pan 은 give_grid 에 찍은 값 그대로라 ±100 경계 쪽으로 가지 않는다. 직접 자세·따라가기는 어떤 관절도 ±98.5 를 넘지 않는다.
- 따라가기 안전은 **arm_server 제어 루프**가 한다 (위에서 이상한 목표가 와도): 관절 속도 ≤ 8 단위/s, 가속 ≤ 20 단위/s², 목표가 0.5초 끊기면 감속 정지, 늘 있는 처짐 대비 차이가 3.5 + 1.2초×속도 넘게 0.3초 이어지면 멈춤(부딪힘), 범위 밖 목표는 범위 끝으로 자름.
- 손 높이: 손목 키포인트 그대로 → 한 프레임 튐 버리기(60px, 3프레임) → One Euro 필터 → 12px 데드밴드 → 위·아래 두 점 직선 매핑.

준비 (환경이 바뀌면 이것만 다시)
1. `robot hand_give:=true`, 공구 없이, 팔은 home → 다른 터미널에서 `ros2 run mobile_robot_calibration give_setup`
   - 팔이 건넴 자세로 감 → **w 꾹 = 위로, x 꾹 = 아래로, 떼면 멈춤** (팔 서버 `jog`: 속도·가속 제한, 0.5초 안 오면 스스로 멈춤)
   - 위 끝에서 손바닥을 그리퍼 앞에 대고 Enter (팔 자세 + 손목 y + 가로 위치 + 어깨 폭), 아래 끝에서 Enter (손 안 보이면 화면 아래 끝)
   - 결과: 손목 y 두 점 ↔ 팔 자세 두 개. 기록은 `~/handover_logs/setup-날짜/setup.log`
2. 좌우(x)는 빅핑키가 몸을 돌려 맞춤 (u_ref 기준).
3. `robot hand_give:=true` (바퀴 회전에는 빅핑키 브링업 필요) → "핑키야, 드라이버 가져와줘".

## 녹화 (`handover_recorder`, `robot hand_give:=true` 면 같이 켜짐, 끄려면 `record:=false`)
give_setup 과 가져와줘가 시작·끝을 알리면 `~/handover_logs/<날짜시각>-<이름>/` 에 저장:
- `video.mp4`: 카메라 영상 + 모든 사람의 어깨·팔꿈치·손목 점(신뢰도), 고른 손목(빨강 원), 필터 거친 y(빨강 선), 아래쪽에 수치
- `frames.csv`: 영상 한 장마다 가장 큰 사람의 키포인트, 임무 debug(고른 손, 원래 y → 튐 버리기 → 필터 → 보낸 y, 팔 목표·실제, 차이), 팔 상태
손·팔이 튀면 이 두 파일로 어느 단계에서 튀는지 본다.
