"""가져와줘 임무 상태 머신. ROS 없음: 실제 동작은 io 객체가 한다 (노드에서는 ROS·팔 서버, 테스트에서는 가짜).

상태 흐름 (상태도: vicpinky_mission/README.md)

  IDLE ─fetch(tool)─▶ CHECK ─▶ PICK ─(잡았나?)─▶ [TURN] ─▶ [GIVE] ─▶ WAIT_TAKE ─당김/"됐어"─▶ RELEASE ─▶ [TURN_BACK] ─▶ DONE ─▶ IDLE
                        │        │                              │
                        │        │                              └─30초 지남─▶ PUT_BACK ─▶ DONE
                        ▼        ▼
                      FAILED   FAILED
  어느 단계든 "멈춰" ─▶ STOPPED ─"됐어"─▶ PUT_BACK ─▶ DONE

팔 경로 (tray_teach.py 로 저장, 이름 고정)
  pick_<tool>  home → 칸 위 → 잡기(그리퍼 닫힘) → 들어올림 → 들고 있는 자세      필수
  give         들고 있는 자세 → 작업자 쪽으로 내밂                              선택 (없으면 pick 끝 자세에서 건넴)
  release      내민 자세 → 그리퍼 열기 → 물러남 → home                          필수
  release 의 1번 점은 'give 자세 그대로 + 그리퍼 열림' 으로 저장하면 당긴 순간 바로 놓는다
  되돌려 넣기는 저장하지 않는다: give 를 거꾸로 → pick_<tool> 을 거꾸로 (잡은 자리에서 그리퍼가 열려 공구가 칸에 들어감)
"""

TOOL_NAMES = {'driver': '드라이버', 'wrench': '스패너'}

# 센서 판단 기준 (2026-11-27 grip_probe 측정: 빈손 닫힘 47.5, 드라이버 쥠 50.5, 흔들림 ±0.01)
GRASP_MIN = 48.2        # 꽉 쥐기 실측: 빈손 47.5, 드라이버 48.8~50.5. 집은 뒤 그리퍼 위치가 이보다 작으면 빈손 (자석 마운트 때문에 끝까지 안 닫혀 47 근처에서 멈춤)


class Cancelled(Exception):
    pass


class FetchMission:
    def __init__(self, io, tool, take_timeout=30.0, turn_deg=0.0, grasp_min=GRASP_MIN, pick_retry=1):
        self.io = io
        self.tool = tool
        self.name = TOOL_NAMES.get(tool, tool)
        self.take_timeout = take_timeout
        self.turn_deg = turn_deg
        self.grasp_min = grasp_min
        self.pick_retry = pick_retry
        self.turned = False
        self.gave = False

    # ---------- 공통 ----------
    def state(self, s):
        self.io.set_state(s)

    def arm(self, seq, after, reverse=False):
        """팔 경로 실행 후 끝날 때까지 기다림. 성공 True. 멈춤이면 Cancelled."""
        ok, msg = self.io.arm_run(seq, after=after, reverse=reverse)
        if not ok:
            self.io.log(f'팔 거절: {seq} {msg}')
            return False
        final = self.io.arm_wait()                  # 'holding' / 'idle' / 'stopped' / 'error' / 'offline'
        if final == 'stopped' or self.io.cancelled():
            raise Cancelled()
        return final == after

    # ---------- 실행 ----------
    def run(self):
        """끝나면 'DONE' / 'FAILED' / 'STOPPED' 를 돌려준다."""
        try:
            return self._run()
        except Cancelled:
            self.state('STOPPED')
            self.io.say('멈췄어요. "됐어"라고 하시면 공구를 제자리에 넣을게요.')
            return 'STOPPED'

    def _run(self):
        io = self.io
        self.state('CHECK')
        arm = io.arm_state()
        if arm == 'offline':
            io.say('팔이 준비되지 않았어요.')
            return self.fail()
        if arm != 'idle':
            io.say('지금 다른 작업 중이에요. 하던 걸 먼저 끝내 주세요.')
            return self.fail()
        if not io.has_path(f'pick_{self.tool}') or not io.has_path('release'):
            io.say(f'아직 {self.name} 가져오는 동작을 배우지 않았어요.')
            return self.fail()

        self.state('PICK')
        io.say(f'네, {self.name} 가져다 드릴게요.')
        for attempt in range(self.pick_retry + 1):
            if not self.arm(f'pick_{self.tool}', after='holding'):
                io.say(f'{self.name}를 집다가 문제가 생겼어요.')
                return self.fail()
            if self.grasped():
                break
            # 빈손: 집기 경로를 거꾸로 돌려 home 으로 (그리퍼가 칸 위에서 열리므로 안전)
            self.arm(f'pick_{self.tool}', after='idle', reverse=True)
            if attempt < self.pick_retry:
                io.say('잘 못 잡은 것 같아요. 다시 집어 볼게요.')
        else:
            io.say(f'{self.name}를 못 집었어요. 공구가 제자리에 있는지 확인해 주세요.')
            return self.fail()

        if self.turn_deg:
            self.state('TURN')
            if not io.turn(self.turn_deg):
                io.say('돌다가 문제가 생겼어요.')
                return self.fail()
            self.turned = True

        if io.has_path('give'):
            self.state('GIVE')
            if not self.arm('give', after='holding'):
                io.say('건네다가 문제가 생겼어요.')
                return self.fail()
            self.gave = True

        self.state('WAIT_TAKE')
        if getattr(io, 'use_pull', False):
            io.say(f'{self.name} 여기 있어요. 잡아서 가져가세요.')
        else:
            io.say(f'{self.name} 여기 있어요. 잡으시고 "됐어"라고 말해 주세요.')
        got = io.wait_take(self.take_timeout)        # 'pull'(당김 감지) / 'confirm'("됐어") / 'timeout' / 'cancel'
        if got == 'cancel':
            raise Cancelled()
        if got == 'timeout':
            io.say('안 가져가셔서 다시 넣어 둘게요.')
            return self.put_back()
        if got == 'hot':
            io.say('그리퍼가 뜨거워져서 다시 넣어 둘게요. 잠시 쉬었다 불러 주세요.')
            return self.put_back()
        if got == 'slip':                            # 이미 빈손: 그 자리에서 열고 home 으로 (release 경로)
            io.say(f'{self.name}가 그리퍼에서 빠졌어요. 가져가셨으면 괜찮아요.')
            self.state('RELEASE')
            self.arm('release', after='idle')
            self.turn_back()
            return self.fail()

        self.state('RELEASE')
        if not self.arm('release', after='idle'):
            io.say('놓다가 문제가 생겼어요.')
            return self.fail()
        self.turn_back()
        self.state('DONE')
        io.say('필요하면 또 불러 주세요.')
        return 'DONE'

    def grasped(self):
        """그리퍼 위치로 공구를 쥐었는지. 센서 값을 못 읽으면 쥐었다고 본다 (예전처럼 진행)."""
        g = self.io.arm_sense().get('grip_pos')
        if g is None:
            self.io.log('그리퍼 위치를 못 읽음: 잡았나 확인 건너뜀')
            return True
        self.io.log(f'그리퍼 위치 {g:.1f} (기준 {self.grasp_min}) → {"쥠" if g >= self.grasp_min else "빈손"}')
        return g >= self.grasp_min

    def put_back(self):
        """들고 있는 공구를 칸에 도로 넣는다 (give 거꾸로 → pick 거꾸로)."""
        self.state('PUT_BACK')
        if self.gave and not self.arm('give', after='holding', reverse=True):
            return self.fail()
        self.turn_back()
        if not self.arm(f'pick_{self.tool}', after='idle', reverse=True):
            self.io.say('넣다가 문제가 생겼어요.')
            return self.fail()
        self.state('DONE')
        self.io.say(f'{self.name} 제자리에 넣었어요.')
        return 'DONE'

    def turn_back(self):
        if self.turned:
            self.state('TURN_BACK')
            self.io.turn(-self.turn_deg)
            self.turned = False

    def fail(self):
        self.state('FAILED')
        return 'FAILED'


def recover(io, tool, gave):
    """STOPPED 뒤 "됐어": 공구를 제자리에 넣는다."""
    m = FetchMission(io, tool)
    m.gave = gave
    try:
        return m.put_back()
    except Cancelled:
        m.state('STOPPED')
        return 'STOPPED'
