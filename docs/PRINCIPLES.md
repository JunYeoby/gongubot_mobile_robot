# 원리 정리: 공구봇 이동 로봇이 어떻게 동작하나

> 공부·발표·면접 준비용. `ENGINEERING_LOG.md`가 **"왜 이걸 골랐나"**라면, 이 문서는 **"이게 어떻게 동작하나"**.
> 항목마다 **한 줄 요약 → 원리 → 그림·식 → 우리 코드 어디 → 면접에서 나올 질문** 순서.

---

## 0. 전체 흐름 한눈에

### 0-1. 누가 누구에게 보내나
색: 파랑 = 센서, 초록 = 알아듣기·알아보기, 노랑 = 판단, 빨강 = 안전·움직임

```mermaid
flowchart TB
    MIC(["🎤 마이크"]) --> VOICE["음성 인식·명령 해석<br/>stt_node · command_node"]
    FCAM(["📷 앞 카메라<br/>노트북"]) --> FRONT["손 든 사람 찾기<br/>front_camera_node"]
    HCAM(["📷 손 카메라<br/>몸 아래"]) --> HAND["내민 손 찾기<br/>hand_camera_node"]
    LIDAR(["📡 라이다"])
    VOICE -->|"이리 와"| APP["이리 와<br/>approach_node"]
    VOICE -->|"가져와줘"| MIS["가져와줘<br/>mission_node"]
    FRONT -->|"방향"| APP
    HAND -->|"손 위치"| MIS
    LIDAR -->|"거리"| APP
    LIDAR -->|"거리"| MIS
    APP -->|"바퀴 명령 · 우선순위 50"| MUX{{"twist_mux<br/>하나만 통과"}}
    MIS -->|"바퀴 명령 · 우선순위 80"| MUX
    MIS -->|"팔 명령 · 소켓"| ARMS(["🦾 팔 서버 → 팔"])
    ARMS -.->|"팔 상태"| GUARD["wheel_guard<br/>잠금 · 브레이크"]
    GUARD -->|"잠금"| MUX
    MUX --> WHEEL(["🛞 빅핑키 바퀴"])
    classDef sensor fill:#e8f4ff,stroke:#4a90d9
    classDef sense fill:#eef9ee,stroke:#4caf50
    classDef decide fill:#fff6e0,stroke:#e6a700
    classDef act fill:#fdecec,stroke:#d9534f
    class MIC,FCAM,HCAM,LIDAR sensor
    class VOICE,FRONT,HAND sense
    class APP,MIS decide
    class MUX,GUARD,ARMS,WHEEL act
```

- **듣기 → 판단 → 움직이기**가 층으로 나뉨 (`ENGINEERING_LOG.md` 1장 "4층 구조" 그림).
- 바퀴는 **누가 보내든 twist_mux 한 곳**을 거쳐야 함 → 안전 규칙이 한 곳에.

### 0-2. "이리 와"는 이렇게 흘러간다 (시간 순서)

```mermaid
sequenceDiagram
    actor P as 사람
    participant V as 음성<br/>command_node
    participant F as 앞 카메라<br/>front_camera_node
    participant A as approach_node
    participant L as 라이다
    participant M as twist_mux
    P->>V: "핑키야, 이리 와" + 손 들기
    V->>F: /person/select (8초 동안 손 든 사람 고르기)
    F-->>V: 고름 (번호 3)
    V->>A: /follow/enable true
    loop 초당 약 15번
        F->>A: /person/target (방향 각도)
        L->>A: /scan_filtered (그 방향 거리)
        A->>M: /cmd_vel_follow (가면서 방향 맞춤)
    end
    A->>A: 건넴 거리 D 1.04 m 도착 → 정지
    A-->>P: 🚗 도착 1.04m (/robot/event → 콘솔)
```

### 0-3. "가져와줘"의 상태 흐름

```mermaid
stateDiagram-v2
    [*] --> CHECK : "드라이버 가져와줘"
    CHECK --> FAILED : 팔 꺼짐 · 손 카메라 없음
    CHECK --> PICK
    PICK --> PICK : 빈손이면 다시 집기
    PICK --> FAILED : 계속 빈손
    PICK --> FIND_HAND : 쥠
    FIND_HAND --> PUT_BACK : 사람 없음 (둘러봐도) · 너무 가까움
    FIND_HAND --> FIT_DIST : 조금 멂 (한 번 다가감)
    FIND_HAND --> GIVE : 손 높이 (못 보면 기본 높이)
    FIT_DIST --> GIVE : 몸 한 번 돌리기
    GIVE --> WAIT_TAKE : 한 번 내밂 → "여기 있어요"
    WAIT_TAKE --> RELEASE : 당김 감지 · "됐어" (팔은 안 움직임)
    WAIT_TAKE --> PUT_BACK : 30초 안 가져감 · 그리퍼 뜨거움
    RELEASE --> TURN_BACK : 놓기 → 물러나기 → home
    TURN_BACK --> DONE : 돈 만큼 되돌기
    PUT_BACK --> DONE : 제자리에 넣고 home
    DONE --> [*]
    FAILED --> [*]
    note right of CHECK : 언제든 "멈춰" → STOPPED (팔 그 자리 유지)
```

- 실패하면 **FAILED**(집기 전) 또는 **PUT_BACK**(집은 뒤: 공구를 제자리에) → 팔을 아무 데나 뻗지 않는다.
- **건넬 자리는 한 번만 정한다** (12-07 단순화): 내민 뒤 손이 움직여도 팔은 그대로. 사람이 잡으려고 뻗는 손에 팔이 반응하면 느리고 끼일 수 있어서다. 업계(도요타 HSR·Fetch·PR2·Hello Robot)도 같은 방식 — 마지막 10~20 cm 는 사람이 맞춘다.
- 코드: `mobile_robot_mission/fetch_mission.py` (`self.state('…')` 가 이 그림의 상자)

---

## 1. YOLO-pose: 사람의 관절 점 찾기

**한 줄**: 사진 한 장에서 사람마다 상자(box)와 관절 점 17개(키포인트)를 찾고, 점마다 "얼마나 확실한지"(신뢰도 0~1)를 준다.

**원리**
- 신경망이 사진을 한 번 보고(그래서 You Only Look Once) 사람 상자와 관절 위치를 같이 예측.
- 관절 점 17개는 COCO 데이터셋 규칙: 코·눈·귀 + **어깨(5, 6)·팔꿈치(7, 8)·손목(9, 10)·엉덩이(11, 12)**·무릎·발목.
- 왼쪽/오른쪽은 **사람 몸 기준** (화면 기준 아님). 그래서 카메라 두 대에서도 "왼손"은 같은 손.
- **신뢰도**: 가려지거나 화면 밖이면 낮아짐. 우리는 **0.5 미만은 안 믿음** (`MIN_CONF`).

**우리 코드**
- `mobile_robot_perception/raised_hand_node.py` `process()`: `model.track(...)` → 사람별 `(x, y, 신뢰도)` → `/person/wrists`(JSON)
- 모델: `yolo11n-pose.pt` (n = 가장 작은 모델, GPU 에서 한 장 10~14 ms)

**면접 질문**: "왜 손 검출 모델이 아니라 자세 모델?" → 손만 보면 '누구 손인지', '내민 손인지 내린 손인지' 모름. 어깨·팔꿈치·손목 관계가 있어야 판단 가능.

---

## 2. ByteTrack: 사람에게 번호 붙여 따라가기

**한 줄**: 장면이 바뀌어도 같은 사람에게 같은 번호(ID)를 붙인다.

**원리** (추적 = 검출 + 짝짓기)
1. 지난 장의 사람 상자가 다음 장에 어디 있을지 **칼만 필터로 예측**.
2. 새 장의 검출 상자와 예측 상자를 **겹치는 정도(IoU)로 짝짓기**.
3. ByteTrack 의 핵심: **확실한 검출부터 짝짓고, 남은 추적은 덜 확실한 검출로 한 번 더** 짝짓기 → 잠깐 가려져 신뢰도가 떨어진 사람도 안 놓침.
4. 짝이 없는 추적은 몇 장 동안 남겨 둠 (잠깐 사라졌다 돌아오면 같은 번호).

```mermaid
flowchart LR
    A["지난 장의 사람들<br/>번호 1, 2, 3"] --> B["칼만 필터로<br/>이번 장 위치 예측"]
    C["이번 장 YOLO 검출"] --> D{"확실한 검출<br/>신뢰도 높음"}
    B --> E["1차 짝짓기<br/>겹침(IoU)"]
    D -->|"예"| E
    E -->|"남은 추적"| F["2차 짝짓기<br/>덜 확실한 검출과"]
    D -->|"아니오"| F
    E --> G["번호 유지"]
    F --> G
    F -->|"짝 없는 추적"| H["몇 장 동안 보관<br/>돌아오면 같은 번호"]
    E -->|"짝 없는 확실한 검출"| I["새 번호"]
```

**한계**: 외형(옷)을 안 봐서, 오래 사라졌다 돌아오면 새 번호. 카메라 두 대 사이엔 번호가 안 이어짐 → 이걸 메우는 게 외형 비교(ReID, 결정 기록 D12-20에서 보류)와 **위치 기억**(9장).

**우리 코드**: `model.track(..., tracker='bytetrack.yaml', persist=True)` / 손 든 사람 확정은 `hand_raise.py` `RaiseTracker` (번호별로 최근 1초 중 70% 이상 손을 들었으면 확정, 한 번 정하면 화면에서 사라질 때까지 유지)

---

## 3. 손 든 사람 판단 (이리 와)

**한 줄**: 손목이 어깨보다 얼마나 위에 있나를 **어깨 너비로 나눠서** 본다.

```
점수 = (어깨 y − 손목 y) / 어깨 너비        (화면 y 는 아래로 갈수록 커짐)
  0   : 손목이 어깨 높이
  0.3 : 얼굴 옆까지 가볍게 듦  ← 기준
  1.0+: 머리 위로 쭉
```

**왜 나누나**: 멀리 있으면 사람이 작게 보여 픽셀 차이도 작아짐. 어깨 너비로 나누면 **거리와 상관없는 비율**.
**손목이 화면 위로 잘리면**: 팔꿈치가 어깨보다 위인지로 대신 봄.
**우리 코드**: `mobile_robot_perception/hand_raise.py` `raise_score()`

---

## 4. 화면 x → 방향 각도 (핀홀 카메라)

**한 줄**: 화면 가운데에서 얼마나 옆에 있나로 좌우 각도를 계산한다.

```
           화면 (폭 W)
   |←──────── W ────────→|
   |          ·      u   |       fx = (W/2) / tan(화각/2)     ← 렌즈의 '초점 거리'(픽셀 단위)
   |        가운데   ▲    |       각도 θ = atan2(W/2 − u, fx)  ← 왼쪽이 +
                     │
   카메라 ───────────┘ θ
```

- 화각 70°, 폭 640이면 fx ≈ 457 px. 화면 오른쪽 끝(u=640) ≈ −35°.
- **위아래 기울기에는 거의 안 변함** → 노트북 화면 각도가 조금 달라도 이리 와 방향은 괜찮음 (카메라 역할 나눈 이유 중 하나).

**우리 코드**: `mobile_robot_common/geometry.py` `bearing_from_u()`, 손 쪽으로 몸 돌리기는 `handover.py` `yaw_error_deg()`

---

## 5. 카메라 방향 + 라이다 = 사람까지 거리

**한 줄**: 카메라로 "어느 방향"을, 라이다로 "그 방향 몇 m"를 잰다.

```
            사람(다리)  ● ● ●
                       ╲ │ ╱   ← 카메라 방향 ±6° 안의 라이다 점들
                        ╲│╱
   카메라(camera_x) ──────●──────▶ 로봇 앞
```

1. 라이다 점(극좌표)을 로봇 기준 (x, y)로 바꿈 (`scan_to_points`).
2. **카메라 위치에서 본** 각 점의 방향을 계산 → 사람 방향 ±6° 안의 점만.
3. 그중 **가장 가까운 덩어리**(뒤쪽 벽 제외)의 중앙값 = 사람 위치.

**왜 camera_x 가 중요**: 카메라가 로봇 중심에서 25 cm 앞/뒤에 있으면, 같은 사람도 각도가 달라짐 (가까울수록 차이 큼).
**우리 코드**: `geometry.py` `find_person()`, `person_distance()` / 이리 와 정지 거리 = 건넴 거리 D(1.04 m)

---

## 6. 좌표계: base_link, odom, TF

**한 줄**: "어디 기준으로 잰 위치냐"를 항상 같이 기억해야 한다.

| 좌표계 | 기준 | 특징 |
|---|---|---|
| `base_link` | 로봇 몸 (바퀴 축 가운데, 앞이 +x) | 로봇이 돌면 같이 돔 |
| `odom` | 로봇을 켠 자리 (바닥) | 바퀴 회전으로 계산. 짧은 시간엔 정확, 오래 가면 조금씩 틀어짐 |
| `map` | 지도 | 지도·위치 추정(Nav2)이 있어야 함 (우리는 아직 없음) |

```mermaid
flowchart TB
    ODOM["<b>odom</b><br/>로봇을 켠 자리 (바닥)<br/>사람 위치를 여기 저장"]
    BASE["<b>base_link</b><br/>로봇 몸 · 바퀴 축 가운데<br/>앞 +x, 왼쪽 +y"]
    LASER["라이다"]
    FC["앞 카메라<br/>camera_x +0.25 m"]
    HC["손 카메라<br/>camera_x −0.25 m"]
    ARM["팔 받침"]
    ODOM -->|"바퀴로 계산한 이동·회전<br/>(로봇이 돌면 바뀜)"| BASE
    BASE -->|"고정 (TF)"| LASER
    BASE -.->|"고정 (설정값)"| FC
    BASE -.->|"고정 (설정값)"| HC
    BASE -.->|"고정"| ARM
```

- **TF**: 좌표계 사이 관계(이동·회전)를 시간별로 알려 주는 ROS 시스템. 라이다 위치(라이다 → base_link)도 TF 로 받음.
- **왜 사람 위치를 odom 에 저장하나**: base_link 로 저장하면 로봇이 30° 돌았을 때 그 사람도 30° 돈 걸로 착각. 바닥 기준이면 그대로.
- **우리 단순화**: 가져와줘 동안 바퀴는 임무만 돌리므로, odom 대신 "임무가 돈 각도"(`hand_yaw`)로 같은 효과 (`fetch_mission.py` `target_dir()` = 그 사람 방향 − 돈 각도).

---

## 7. 내민 손 점수 (손 건네기)

**한 줄**: 팔꿈치와 손목의 높이 관계로 "로봇 쪽으로 내민 손"과 "늘어뜨린 손"을 가른다.

```
reach_score = (팔꿈치 y − 손목 y) / 위팔 길이  +  0.5 × (1 − 아래팔/위팔)
              └ 손목이 팔꿈치보다 위면 +          └ 아래팔이 카메라 쪽을 향하면 짧아 보임 → +
  늘어뜨린 손 ≈ −0.5 ~ −1      내민 손 ≈ 0 ~ +1.9      기준 −0.2, 두 손 차이 0.3 이상일 때만 고름
```

**어깨가 안 보일 때** (1 m 에서 아래 카메라 위로 잘림, 12-02 실기):
```
forearm_score = (팔꿈치 y − 손목 y) / 아래팔 길이     = 아래팔이 위로 향한 정도 (−1 ~ +1)
  녹화: 내민 손 +0.4 ~ +1.0, 내린 손 −0.8 ~ −1.0
```

**아래 카메라만 되는 이유**: 아래에서 올려다보면 내민 손은 팔꿈치보다 **위**에 찍힘. 노트북(위)에서 내려다보면 내민 손도 팔꿈치 **아래**에 찍혀 늘어뜨린 손과 점수가 같음 (12-01 비교 녹화: −0.80 vs −0.84).

**우리 코드**: `mobile_robot_common/handover.py` `reach_score()`, `forearm_score()`, `reaching_side()`, `body_cut()`

---

## 8. 흔들림 걸러내기: 안정 판단 + One Euro 필터

**한 줄**: 손은 늘 조금씩 떨리고 인식도 흔들리므로, **"가만있다"를 통계로 판단**하고 **움직임은 부드럽게** 따라간다.

**안정 판단** (`HandFilter`)
- 최근 0.6초 손 위치의 **중앙값**과, 중앙값에서 떨어진 정도의 중앙값(**MAD**)을 봄.
- 평균이 아니라 중앙값: 한두 장 튀는 값(오인식)에 안 끌려감.
- **장수가 아니라 '시간을 얼마나 덮었나'(80%)**로 판단: 카메라가 초당 3장으로 떨어져도 판단 가능 (12-01: '0.6초에 5장' 조건이 저속에서 영영 안 됨).

**One Euro 필터** (Casiez 2012, 손·자세 추적 표준)
```
속도 추정 dx → 거르는 정도 fc = min_cutoff + beta × |dx|
α = r / (r + 1),  r = 2π · fc · Δt
새 값 = α × 측정 + (1 − α) × 이전 값
```
- 가만있으면(속도 작음) fc 작음 → 강하게 걸러 떨림 제거.
- 빨리 움직이면 fc 큼 → 덜 걸러 늦지 않음. **떨림과 지연을 같이 줄이는** 게 일반 평균 필터와의 차이.

**손 높이가 팔까지 가는 길**

```mermaid
flowchart LR
    RAW["손목 y<br/>(YOLO, 장마다 흔들림)"] --> JUMP{"JumpGate<br/>한 장에 60px 넘게 튐?"}
    JUMP -->|"3장 연속이면 믿음"| HF
    JUMP -->|"한 장만 튐 → 버림"| X(["무시"])
    JUMP -->|"정상"| HF["HandFilter<br/>0.6초 중앙값 · MAD<br/>시간의 80% 덮었나"]
    HF -->|"가만있음 확인"| EURO["One Euro<br/>가만있으면 강하게<br/>움직이면 약하게 거름"]
    EURO --> MAP["손 높이 → 팔 자세<br/>보정 짝 사이 보간"]
    MAP --> ARM(["팔"])
```

**우리 코드**: `handover.py` `HandFilter`, `OneEuro`, `JumpGate`(한 장에 60px 넘게 튀면 3장 연속일 때만 믿음)
- 12-07 단순화 뒤 임무는 **HandFilter → 매핑**만 쓴다 (손을 한 번 보고 내밂). `JumpGate`·`OneEuro` 는 따라가기용이었고 지금은 보정 도구(give_setup)만 One Euro 를 씀.

---

## 9. 손 높이 → 팔 자세 (보정과 매핑)

**한 줄**: 미리 "화면 y 가 이만큼이면 팔은 이 자세" 짝을 재 두고, 그 사이는 **선형 보간**.

- 보정(`give_sweep`): 팔이 높이를 몇 단계로 바꿔 가며, 사람이 그 높이에 손을 대면 손목 y 를 잼 → `(손목 y, 팔 자세)` 짝 저장 (`~/give_grid.json`).
- 실행: 지금 손목 y 가 두 짝 사이면 비율만큼 섞은 자세 (`blend_height`). 범위 밖이면 끝 값으로 자름.
- **단조인 점만** 씀 (`monotonic_points`): 높이가 올라가는데 y 가 거꾸로 가는 점은 잘못 잰 것.
- **어깨 대신 팔꿈치+손목**으로 높이를 바꾸는 이유: 건넴 자세에서 어깨를 돌리면 그리퍼가 위아래보다 앞뒤로 움직임 (결정 기록 D12-2).
- **몸 기준 띠**: 손목 y 를 그 사람의 어깨~엉덩이 비율로 잘라 비현실적 높이를 막음 (`body_band`).

---

## 10. 당김 감지 (공구를 놓는 순간)

**한 줄**: 사람이 공구를 당기면 **팔 관절이 밀리고 모터 전류가 바뀐다** → 둘 다 일정 이상이 잠깐 이어지면 놓음.

```
기준 = 내민 직후의 관절 위치·전류
당김 = (관절 움직임 ≥ 0.6)  그리고  (전류 변화 ≥ 25 mA)     ← 어느 방향이든
       또는 그리퍼가 1.0 이상 벌어짐
       … 이 상태가 0.25초 이어짐
```

```mermaid
flowchart TB
    START["팔을 내민 직후<br/>관절 위치·전류를 기준으로 저장"] --> LOOP{"0.05초마다 비교"}
    LOOP --> J["관절이 밀린 양<br/>≥ 0.6"]
    LOOP --> C["모터 전류 변화<br/>≥ 25 mA"]
    LOOP --> G["그리퍼 벌어짐<br/>≥ 1.0"]
    J --> AND{"둘 다?"}
    C --> AND
    AND -->|"예"| HOLD{"0.25초 이어짐?"}
    G --> HOLD
    HOLD -->|"예"| REL(["놓기 RELEASE"])
    HOLD -->|"아니오 (흔들림)"| LOOP
    AND -->|"아니오"| LOOP
    LOOP -->|"30초"| BACK(["제자리에 넣기"])
```

- **둘 다 보는 이유**: 위치만 보면 팔 처짐·떨림에 오작동, 전류만 보면 잡음에 오작동.
- 서보모터(Dynamixel)는 목표 위치를 지키려고 힘을 내므로, 밖에서 밀면 **전류가 바뀜** = 힘 센서 대용.
- 그리퍼 온도도 같이 봄 (60°C 면 되돌려 넣기, 결정 기록 D9).

**우리 코드**: `mission_node.py` `wait_take()`, 숫자는 `~/robot_logs/날짜/mission.log`

---

## 11. 바퀴 중재: twist_mux + 잠금

**한 줄**: 여러 노드의 바퀴 명령 중 **우선순위가 가장 높은 하나만** 통과, **잠금**이 걸리면 그보다 낮은 건 막음.

```
brake 255 │ teleop 100 │ mission 80 │ follow 50 │ nav 10      ← 0.5초 안에 온 것 중 가장 높은 것
잠금: stop 255(전부) │ arm_moving 255(전부) │ arm_busy 60(follow·nav만)
```

```mermaid
flowchart LR
    T["teleop 100"] --> MUX
    MI["mission 80"] --> MUX
    FO["follow 50"] --> MUX
    NA["nav 10"] --> MUX
    BR["brake 255<br/>잠기는 순간 0"] --> MUX
    MUX{{"twist_mux<br/>0.5초 안에 온 것 중<br/>가장 높은 하나"}} --> OUT(["/cmd_vel → 바퀴"])
    subgraph LOCK["잠금 (wheel_guard 가 20Hz 로 보냄)"]
        S["멈춤 255 → 전부"]
        AM["팔 움직임 255 → 전부"]
        AB["팔 작업 60 → follow·nav"]
    end
    LOCK -->|"잠금 우선순위보다<br/>낮은 입력은 막음"| MUX
    DEAD["wheel_guard 가 죽음<br/>= 잠금이 0.5초 안 옴"] -.->|"잠긴 것으로 봄<br/>(고장 나면 멈춤)"| MUX
    classDef warn fill:#fdecec,stroke:#d9534f
    class DEAD,BR warn
```

- **fail-safe**: 잠금 토픽은 0.5초마다 와야 함. 안 오면(보내는 노드가 죽으면) **잠긴 것으로 봄** → 고장 나면 멈추는 쪽.
- twist_mux 는 잠겨도 0을 안 보냄 → `wheel_guard` 가 잠기는 순간 **255 입력으로 0을 0.25초**(브레이크).
- 빅핑키도 0.5초 명령이 없으면 스스로 섬 (마지막 안전망).

**우리 코드**: `mobile_robot_safety/config/twist_mux.yaml`, `wheel_guard.py`, `mux_core.py`

---

## 12. 영상 병목과 '최신 한 장' 버퍼

**한 줄**: 늦은 영상을 다 처리하면 계속 밀리므로, **가장 최신 한 장만** 처리하고 밀린 장은 버린다.

- 12-01 측정: 카메라 → ROS 토픽으로 원본 영상(한 장 0.9 MB)을 보내는 구간이 병목 (인식 1~16장/s, 최대 10초 끊김). 같은 카메라를 직접 읽으면 27~29장/s.
- 해결: 인식 노드 **안에서** 카메라를 읽는 스레드 + `LatestFrame` (새 장이 오면 덮어씀, 인식이 못 가져간 장은 `dropped` 로 셈).
- 밖으로는 좌표(JSON)와 압축 영상만.

**면접 질문**: "왜 큐(queue)가 아니라 최신 한 장?" → 로봇은 **지금** 손이 어디 있는지가 중요. 오래된 장을 처리하면 팔이 이미 지난 위치로 감 (위험).

---

## 13. ROS 2 QoS: 메시지를 어떻게 전달하나

| 설정 | 뜻 | 우리 사용 |
|---|---|---|
| RELIABLE / BEST_EFFORT | 다시 보내서라도 전달 / 빠짐 허용 | 명령은 RELIABLE, 센서(라이다)는 BEST_EFFORT(`qos_profile_sensor_data`) |
| VOLATILE / TRANSIENT_LOCAL | 지금부터 오는 것만 / **마지막 값을 보관해 늦게 온 구독자에게도 줌** | "멈춰" 잠금(`/robot/stop_lock`), 임무 상태(`/mission/state`)는 TRANSIENT_LOCAL |

- **왜 필요했나**: "멈춰" 잠금은 바뀔 때만 보냄. 받는 노드가 나중에 켜지면 VOLATILE 로는 지금 잠겼는지 모름 → TRANSIENT_LOCAL.
```mermaid
sequenceDiagram
    participant C as command_node<br/>(보냄)
    participant T as /robot/stop_lock
    participant W as wheel_guard<br/>(늦게 켜짐)
    C->>T: "멈춰" → true (바뀔 때만 보냄)
    Note over T: VOLATILE: 그냥 지나감<br/>TRANSIENT_LOCAL: 마지막 값 보관
    W->>T: 구독 시작 (나중에 켜짐)
    alt TRANSIENT_LOCAL (보내는 쪽·받는 쪽 둘 다)
        T-->>W: 보관한 true 전달 → 잠금 ✅
    else VOLATILE
        T--xW: 아무것도 안 옴 → 잠긴 줄 모름 ❌
    end
```

- **함정**: 보내는 쪽과 받는 쪽이 **둘 다** TRANSIENT_LOCAL 이어야 마지막 값을 받음.

---

## 14. 파이썬 환경 둘 + 소켓

**한 줄**: 팔(LeRobot)과 ROS 가 요구하는 라이브러리 버전이 달라, **프로세스를 나누고 소켓으로 연결**.

- `arm_server`(LeRobot 환경) ↔ TCP 127.0.0.1:5577 ↔ `arm_bridge`·`mission_node`(ROS 환경), 메시지는 JSON 한 줄.
```mermaid
sequenceDiagram
    participant M as mission_node<br/>(ROS · 파이썬 3.12)
    participant S as arm_server<br/>(LeRobot · 파이썬 3.10)
    participant D as 다이나믹셀 모터
    M->>S: {"cmd":"run","seq":"pick_driver"} (TCP 5577, JSON 한 줄)
    S-->>M: {"ok":true}
    loop 경로 재생
        S->>D: 목표 관절 각도
        D-->>S: 현재 위치 · 전류
    end
    M->>S: {"cmd":"status"}
    S-->>M: {"state":"holding"}
    M->>S: {"cmd":"sense"} (당김 감지 중 계속)
    S-->>M: {"q":[...],"cur":{...},"grip_pos":...}
    Note over S: 따라가기·조그 명령이 0.5초 끊기면 그 자리에서 멈춤<br/>(힘은 유지 → 팔이 안 떨어짐)
```

- 팔 서버는 **0.5초 데드맨**: 따라가기·조그 명령이 끊기면 그 자리에서 멈춤(힘은 유지 → 팔이 떨어지지 않음).

**우리 코드**: `mobile_robot_arm/scripts/arm_server.py`, `mobile_robot_arm/arm_client.py`

---

## 15. 사람·손 다시 찾기 (상태 흐름)

**한 줄**: 사람이 **있나**만 확인하고(없으면 마지막 방향 → 좌우 한 번 → 포기), 손은 **한 번** 본다. Nav2 따라가기 서버(opennav_following)의 "마지막 방향 → 둘러보기 → 횟수 제한" 흐름을 한 바퀴만 쓴다.

```mermaid
flowchart TB
    START(["공구 집음"]) --> HERE{"사람 있나?<br/>손 카메라(그 방향 ±20°)<br/>또는 앞 카메라(정면)"}
    HERE -->|"없음"| SCAN["그 방향 → +30° → −30°<br/>돌고 · 멈추고 · 0.6초 보기"]
    SCAN -->|"못 찾음"| PUT(["공구 제자리에 넣고 home"])
    SCAN -->|"찾음"| ASK
    HERE -->|"있음"| ASK["'손을 내밀어 주세요'<br/>최대 6초 한 번 봄"]
    ASK -->|"내민 손"| HV["그 손 높이"]
    ASK -->|"못 봄"| DV["기본 높이<br/>(보정 가운데)"]
    HV --> CLOSE{"뻗기 직전 라이다:<br/>0.6 m 보다 가까움 · 못 잼?"}
    DV --> CLOSE
    CLOSE -->|"예 · 한 번 부탁해도"| PUT
    CLOSE -->|"아니오"| GIVE(["몸 한 번 → 한 번 내밂 → 기다림"])
    classDef safe fill:#fdecec,stroke:#d9534f
    class PUT safe
```

- **그 사람 방향(±20°) 안의 손에만** 건넴 → 옆 사람 손에 안 줌.
- "한 걸음 뒤로" 같은 이유별 안내는 없앴다: 건넬 거리(1.04 m)에선 아래 카메라에 어깨가 원래 잘려서 잘못 울렸다 (12-07).

**우리 코드**: `mobile_robot_mission/fetch_mission.py` `present()`, `person_here()`, `search_person()`, `room_to_give()`

---

## 16. 테스트: 하드웨어 없이 확인하는 방법

- **판단 로직을 ROS 와 떼어 놓음**: `fetch_mission.py`, `mux_core.py`, `handover.py` 는 ROS 없이 돌아감 → 가짜 io 로 시간·카메라·팔을 흉내 내 시험 (`tests/`, 122개).
- **실기 녹화를 데이터로**: 영상 + 프레임별 관절 좌표(`frames.csv`)를 남겨, 실패를 재현하고 고친 뒤 같은 데이터로 다시 확인.
- **CI**: GitHub 에 올릴 때마다 테스트 + ROS 2 Jazzy 빌드 (`.github/workflows/ci.yml`).
- **교차 검증**: 큰 설계는 독립 에이전트 2개에게 의견 없이·선택지 순서를 섞어 물음 → 같은 결론이면 진행, 갈리면 데이터로 결정.

---

## 17. 카메라를 이름으로 찾기 (장치 이름이 바뀌는 문제)

**한 줄**: `/dev/video0` 같은 번호는 꽂는 순서로 바뀌므로, 켤 때 **카메라 이름**으로 찾아서 연다.

**왜 번호가 바뀌나**: 리눅스는 장치가 잡히는 순서대로 번호를 붙인다. 카메라 하나가 노드를 두 개(영상 index0, 부가 정보 index1) 만들어서, Lenovo 를 먼저 꽂으면 노트북 카메라가 `video2` 가 될 수도 있다.

**방법 비교**
| 방법 | 묶이는 것 | 약점 |
|---|---|---|
| `/dev/videoN` | 잡힌 순서 | 재부팅·꽂는 순서로 바뀜 |
| `/dev/v4l/by-id/…` | 제조사·모델·**일련번호** | 다른 노트북·같은 모델 다른 개체에선 없음 |
| `/dev/v4l/by-path/…` | 꽂은 **USB 포트** | 다른 포트·허브에 꽂으면 바뀜 |
| udev 규칙 → 별칭 | 규칙에 쓴 조건 | 컴퓨터마다 sudo 설치 |
| **켤 때 이름으로 찾기** (우리, RealSense 방식) | 장치 이름(+선택: 일련번호) | 같은 이름 카메라 두 대면 일련번호 필요 |

**우리 순서** (`camera.py` `resolve()`, `Camera._open()`)

```mermaid
flowchart TB
    S(["노드 켜짐"]) --> P{"video_device<br/>경로를 줬나?"}
    P -->|"예"| E{"그 경로 있음?"}
    E -->|"예"| OPEN
    E -->|"아니오"| FAIL
    P -->|"아니오"| SCAN["/sys/class/video4linux 훑기<br/>이름 맞음 · index 0 · IR 아님"]
    SCAN -->|"없음"| WAIT{"5초 지났나?"}
    WAIT -->|"아니오 · 0.5초 뒤 다시"| SCAN
    WAIT -->|"예"| FAIL(["멈춤 + '찾은 카메라' 목록<br/>다른 카메라로 대신 안 엶"])
    SCAN -->|"후보들"| OPEN["열고 한 장 읽기"]
    OPEN --> GRAY{"흑백? (IR · 가려짐)"}
    GRAY -->|"예 → 다음 후보"| OPEN
    GRAY -->|"아니오"| OK(["카메라 열림<br/>로그에 장치·이름 남김"])
    OK -.->|"실행 중 2초 못 읽음"| SCAN
    classDef bad fill:#fdecec,stroke:#d9534f
    class FAIL bad
```

1. 경로를 직접 줬으면 그걸 연다.
2. 아니면 `/sys/class/video4linux/video*/name` 에서 이름이 맞고 `index` 가 0 이고 IR 이 아닌 것을 고른다 (5초까지 다시 봄).
3. 열어서 한 장 읽어 보고, **흑백이면**(IR·가려짐) 다음 후보.
4. 못 찾으면 **찾은 카메라 목록**과 함께 멈춘다. 다른 카메라로 대신 열지 않는다 (엉뚱한 카메라로 손 높이를 재면 위험).

**면접 질문**: "왜 못 찾으면 그냥 다른 카메라라도 안 쓰나?" → 손 높이 보정은 아래 카메라 기준. 다른 카메라로 재면 팔 높이가 조용히 틀어진다. **조용한 오동작보다 시끄러운 실패**가 안전.

---

### 더 읽을 것
- 결정 이유와 실패 기록: [`ENGINEERING_LOG.md`](ENGINEERING_LOG.md)
- 지금 상태와 다음 할 일: [`NEXT_SESSION.md`](NEXT_SESSION.md)
- 패키지별 사용법: 각 `mobile_robot_*/README.md`
