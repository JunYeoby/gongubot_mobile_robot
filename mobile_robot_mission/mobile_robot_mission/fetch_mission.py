"""가져와줘 임무 상태 머신. ROS 없음: 실제 동작은 io 객체가 한다 (노드에서는 ROS·팔 서버, 테스트에서는 가짜).

상태 흐름 (상태도: mobile_robot_mission/README.md)

  IDLE ─fetch(tool)─▶ CHECK ─▶ PICK ─(잡았나?)─▶ FIND_HAND ─▶ GIVE ─▶ WAIT_TAKE(TRACK) ─당김/"됐어"─▶ RELEASE ─▶ [TURN_BACK] ─▶ DONE ─▶ IDLE
     (보정이 없으면 FIND_HAND 를 건너뛰고 고정 give 자세로. 손을 끝내 못 찾으면 PUT_BACK: 사람 위치를 모른 채 팔을 뻗지 않음)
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

from mobile_robot_common import handover as ho

TOOL_NAMES = {'driver': '드라이버', 'wrench': '스패너'}

# 센서 판단 기준 (2026-11-27 측정: 빈손 닫힘 47.5, 드라이버 쥠 50.5, 흔들림 ±0.01)
GRASP_MIN = 48.2        # 꽉 쥐기 실측: 빈손 47.5, 드라이버 48.8~50.5. 집은 뒤 그리퍼 위치가 이보다 작으면 빈손 (자석 마운트 때문에 끝까지 안 닫혀 47 근처에서 멈춤)


class Cancelled(Exception):
    pass


class FetchMission:
    def __init__(self, io, tool, take_timeout=30.0, grasp_min=GRASP_MIN, pick_retry=1, hand=None):
        self.io = io
        self.tool = tool
        self.name = TOOL_NAMES.get(tool, tool)
        self.take_timeout = take_timeout
        self.grasp_min = grasp_min
        self.pick_retry = pick_retry
        self.gave = False
        # 손 따라 건네기 설정 (None 이면 안 씀). 키: hfov, deadband, max_turn, turn_sign, look_sec, track_sec, freeze_*, deadband_px, euro_*
        self.hand = hand
        self.hand_yaw = 0.0          # 손 쪽으로 돈 각도 (끝나면 되돌림)
        self.target_off = 0.0        # 그 사람 방향 (시작 때 정면 = 0, 둘러보다 찾으면 갱신)
        self.hand_target = None      # 손 높이에 맞춰 간 자세 (None 이면 고정 give 자세)
        self.hand_side = None        # 이번 건네기에서 따라갈 손 ('l'/'r'), 처음 고르면 끝까지
        self.pairs = self.ref = None  # 손 y ↔ 팔 자세 짝, 그리퍼 기준 화면 위치 (보정이 있으면)
        self.hand_v = None            # 손 높이에 맞춰 내민 그때의 손 y (None 이면 먼저 따라가서 맞춤)
        self.corrected = False

    # ---------- 공통 ----------
    def ev(self, icon, text):
        """터미널 한 줄 사건 (io 에 event 가 없으면 조용히 넘어감: 테스트용 가짜 io)."""
        f = getattr(self.io, 'event', None)
        if f:
            f(icon, text)

    def state(self, s):
        self.io.set_state(s)

    def arm(self, seq, after, reverse=False, **extra):
        """팔 경로 실행 후 끝날 때까지 기다림. 성공 True. 멈춤이면 Cancelled.
        extra: start(경로 몇 번부터) / qs·grip(계산한 자세 직접)"""
        ok, msg = self.io.arm_run(seq, after=after, reverse=reverse, **extra)
        if not ok:
            self.io.log(f'팔 거절: {seq} {msg}')
            return False
        final = self.io.arm_wait()                  # 'holding' / 'idle' / 'stopped' / 'error' / 'offline'
        if final == 'stopped' or self.io.cancelled():
            raise Cancelled()
        return final == after

    # ---------- 실행 ----------
    def run(self):
        """끝나면 'DONE' / 'FAILED' / 'STOPPED' 를 돌려준다. 하는 동안 녹화 (녹화 노드가 켜져 있으면)."""
        self.rec(f'start fetch-{self.tool}')
        try:
            return self._run()
        except Cancelled:
            self.state('STOPPED')
            self.io.say('멈췄어요. "됐어"라고 하시면 공구를 제자리에 넣을게요.')
            return 'STOPPED'
        finally:
            self.rec('stop')

    def rec(self, cmd):
        f = getattr(self.io, 'record', None)
        if f:
            f(cmd)

    def dbg(self, **kw):
        """녹화용 한 줄 (/handover/debug). io 에 없으면 무시."""
        f = getattr(self.io, 'debug', None)
        if f:
            f({'t': round(self.io.now(), 3), 'side': self.hand_side, **kw})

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
        cam_ok = getattr(io, 'hand_camera_ok', None)
        if self.hand and cam_ok and not cam_ok():      # 손 카메라가 안 켜졌으면 집기 전에 멈춤 (12-02 실기: 노드가 죽은 채 집었다가 도로 넣음)
            self.ev('⚠️', '손 카메라(아래)가 안 켜져 가져와줘를 시작하지 않음')
            io.say('아래 카메라가 안 켜져서 손을 볼 수 없어요. 카메라 연결을 확인해 주세요.')
            return self.fail()
        if not io.has_path(f'pick_{self.tool}') or not io.has_path('release'):
            io.say(f'아직 {self.name} 가져오는 동작을 배우지 않았어요.')
            return self.fail()

        # 바퀴 주인은 한 명: 가져와줘 동안은 임무만 바퀴를 움직인다 → 다가가기를 끄고 응답 확인
        off = getattr(io, 'follow_off', None)
        if off and not off():
            io.say('다가가기를 멈추지 못해서 시작하지 않을게요.')
            return self.fail()
        self.state('PICK')
        self.ev('🦾', f'{self.name} 집으러 감')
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

        given = self.give_to_hand() if self.hand else False
        if given is None:                             # 손을 끝내 못 찾음 / 너무 가까움 → 팔을 뻗지 않고 제자리에 넣기
            self.ev('↩️', '손을 못 찾아 공구를 제자리에 넣음')
            io.say(f'손이 안 보여서 {self.name}를 제자리에 넣을게요. 필요하면 다시 불러 주세요.')
            return self.put_back()
        if not given:                                 # 보정이 없거나 팔이 거절: 예전처럼 고정 자세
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
        if self.hand_target is not None:
            got = self.follow_and_wait()               # 가져갈 때까지 손을 따라감 (손이 멈추면 서서 당김 감지)
        elif self.pairs is not None:
            # 고정 자세에서 기다리다가, 늦게 와서 손을 내밀면 그때부터 따라감 (2026-12-01: 사람이 17초에 왔는데
            # 손 찾기는 7.5초에 끝나 끝까지 안 따라감). 독립 검토 2건 같은 결론. 이미 잡거나 당기는 중이면 갈아타지 않음.
            got = io.wait_take(self.take_timeout, leave=self.late_hand())
            if got == 'resume':
                io.log(f'늦게 온 손: {"왼손" if self.hand_side == "l" else "오른손"} → 따라가기 시작')
                self.ev('✋', '늦게 내민 손 → 높이 맞춤')
                self.hand_target = io.arm_pose() or {}
                got = self.follow_and_wait()           # 시간은 이때부터 다시 take_timeout
        else:
            got = io.wait_take(self.take_timeout)      # 고정 자세: 'pull' / 'confirm' / 'timeout' / 'cancel' / 'hot' / 'slip'
        if got == 'cancel':
            raise Cancelled()
        self.ev(*{'pull': ('✅', '당김 감지 → 놓음'), 'confirm': ('✅', '"됐어" → 놓음'),
                  'timeout': ('↩️', '안 가져가셔서 제자리에 넣음'), 'hot': ('🌡️', '그리퍼가 뜨거워 제자리에 넣음'),
                  'slip': ('⚠️', '공구가 그리퍼에서 빠짐')}.get(got, ('•', got)))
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
        if self.hand_target is not None:              # 손에 맞춘 자세: 그 자리에서 그리퍼만 스르르 열고 → release 2번부터 (물러나기 → home)
            # 팔 관절은 움직이지 않는다: 잰 자세(처짐·당김이 섞임)를 다시 보내면 범위 밖이라 거절될 수 있음 (2026-12-01 실기)
            if not self.arm('', after='holding', open_here=True):
                io.say('놓지 못했어요. "됐어"라고 하시면 공구를 제자리에 넣을게요.')
                self.state('STOPPED')
                return 'STOPPED'
            ok = self.arm('release', after='idle', start=2)
        else:
            ok = self.arm('release', after='idle')
        if not ok:
            io.say('놓다가 문제가 생겼어요.')
            return self.fail()
        self.turn_back()
        self.state('DONE')
        self.ev('🏁', '건네기 끝')
        io.say('필요하면 또 불러 주세요.')
        return 'DONE'

    def grasped(self):
        """그리퍼 위치로 공구를 쥐었는지. 센서 값을 못 읽으면 쥐었다고 본다 (예전처럼 진행)."""
        g = self.io.arm_sense().get('grip_pos')
        if g is None:
            self.io.log('그리퍼 위치를 못 읽음: 잡았나 확인 건너뜀')
            return True
        self.io.log(f'그리퍼 위치 {g:.1f} (기준 {self.grasp_min}) → {"쥠" if g >= self.grasp_min else "빈손"}')
        self.ev('🦾', f'{self.name} 집음' if g >= self.grasp_min else f'빈손 (그리퍼 {g:.1f}) → 다시 집기')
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
        self.ev('↩️', f'{self.name} 제자리에 넣음')
        self.io.say(f'{self.name} 제자리에 넣었어요.')
        return 'DONE'

    def turn_back(self):
        if self.hand_yaw:
            self.state('TURN_BACK')
            self.io.turn(-self.hand_yaw)
        self.hand_yaw = 0.0

    # ---------- 손 따라 건네기 ----------
    def look(self, ref, sec):
        """sec 초 동안 손을 찾아 안정되면 (u, v, sh_w), 아니면 None.
        아직 손을 안 골랐으면 팔 자세로 '내민 손'(손목이 팔꿈치 높이 이상, 아래팔이 로봇 쪽)인 쪽만 보고,
        그 손이 0.5초 가만있으면 정한다(self.hand_side). 내린 손은 그리퍼에 가까워도 고르지 않는다.
        그 뒤로는 이번 건네기 내내 그 손만 본다."""
        filt = {}
        sh = None
        t_end = self.io.now() + sec
        extended = False
        grace = (self.hand or {}).get('grace_sec', 2.0)
        while True:
            if self.io.now() >= t_end:
                # 손을 찾아 가만있기를 기다리던 중이면 한 번 더 기다림 (12-02 실기: 왼손을 고른 채 0.5초 안정 전에 시간이 끝남)
                if not extended and any(f.buf and self.io.now() - f.buf[-1][0] < 0.5 for f in filt.values()):
                    t_end, extended = self.io.now() + grace, True
                else:
                    break
            if self.io.cancelled():
                raise Cancelled()
            msg = self.io.hand_frame()
            if msg and not self.in_target_dir(msg):        # 다른 사람(그 방향이 아님)의 손엔 건네지 않음
                msg = None
            side = self.hand_side
            if msg and side is None:
                p = ho.biggest(msg)
                side = ho.reaching_side(p) if p else None
                if side is None:                       # 아직 아무도 손을 안 내밂 → 기다림
                    filt.clear()
                    self.io.sleep(0.05)
                    continue
                for other in ('l', 'r'):
                    if other != side:
                        filt.pop(other, None)
            h = ho.offered_hand(msg, ref, side=side) if msg else None
            if h:
                f = filt.setdefault(h['side'], ho.HandFilter())
                f.add(self.io.now(), h['u'], h['v'])
                sh = h['sh_w'] or sh
                st = f.stable()
                if st:
                    if self.hand_side is None:
                        self.hand_side = h['side']
                        sc = {sd: ho.reach_score(ho.biggest(msg), sd) for sd in ('l', 'r')}
                        self.io.log(f'따라갈 손: {"왼손" if h["side"] == "l" else "오른손"} (화면 기준), '
                                    f'내민 정도 왼 {sc["l"]} 오른 {sc["r"]}')
                    return st[0], st[1], sh
            self.io.sleep(0.05)
        return None

    def give_to_hand(self):
        """①찾기(바퀴로 몸 돌리기) → ②내밀기(손 높이에 맞춘 자세, 끝은 천천히). 해냈으면 True.
        손이 안 보이거나 보정이 없으면 False (고정 give 자세로)."""
        io, hc = self.io, self.hand
        calib, grid = io.hand_calib(), io.path_q('give_grid')
        if not calib or not grid:
            io.log('손 따라 건네기: 보정(give_setup) 또는 give_grid 가 없음 → 고정 자세')
            return False
        pairs = ho.grid_by_v(calib, grid)
        ref = (calib['u_ref'], pairs[len(pairs) // 2][0])
        self.pairs, self.ref = pairs, ref               # 못 찾아도 남김: 고정 자세에서 늦게 온 손으로 갈아탈 때 씀
        self.state('FIND_HAND')
        io.say(f'{self.name} 드릴게요. 손을 내밀어 주세요.')
        io.sleep(hc.get('react_sec', 1.5))           # 말이 끝나고 사람이 손을 내밀 시간 (바로 보면 내리고 있던 손을 잡음)
        h = self.find_hand(ref)
        if h is None:                                 # 끝내 못 찾음: 사람 위치를 모른 채 팔을 뻗지 않는다 → 제자리에 넣기
            io.log('손을 못 찾음 → 공구를 제자리에 넣음')
            return None
        # 거리 (라이다로 D 가 있으면 아래 ①뒤에서 맞춤). 없을 때만 예전처럼 어깨 폭으로 안내
        sh0 = None if self.dist_ready(calib) else calib.get('sh_w')
        if sh0 and h[2]:
            if h[2] < sh0 * 0.75:
                io.say('조금 더 가까이 와 주세요.')
                h = self.look(ref, hc['look_sec']) or h
            elif h[2] > sh0 * 1.25:
                io.say('조금만 뒤로 가 주세요.')
                h = self.look(ref, hc['look_sec']) or h
        # ① 좌우: 바퀴로 제자리 회전 (팔은 들고 있는 자세 그대로). 두 번까지 다시 보고 고침
        for _ in range(2):
            err = ho.yaw_error_deg(h[0], calib['u_ref'], calib.get('w', 640), hc['hfov'])
            if abs(err) <= hc['deadband']:
                break
            room = hc['max_turn'] - abs(self.hand_yaw)
            deg = max(-room, min(room, -err * hc['turn_sign']))
            if abs(deg) < 1.0 or not io.turn(deg):
                break
            self.hand_yaw += deg
            h = self.look(ref, hc['look_sec']) or h
        # ①-2 거리: 보정 때 선 거리 D 로 (바퀴로 앞으로 최대 0.4 m, 아니면 사람에게 부탁). 움직였으면 손을 다시 봄
        if self.dist_ready(calib) and self.fit_distance(calib['dist']):
            h = self.look(ref, hc['look_sec']) or h
            err = ho.yaw_error_deg(h[0], calib['u_ref'], calib.get('w', 640), hc['hfov'])
            room = hc['max_turn'] - abs(self.hand_yaw)
            deg = max(-room, min(room, -err * hc['turn_sign']))
            if abs(err) > hc['deadband'] and abs(deg) >= 1.0 and io.turn(deg):
                self.hand_yaw += deg
                h = self.look(ref, hc['look_sec']) or h
        # ② 높이 전에: 사람이 너무 가까우면 팔을 뻗지 않음 (라이다)
        if not self.room_to_give():
            return None
        # ② 높이: 손 높이에 맞게 섞은 자세로. 가는 길 70% 는 보통 속도, 마지막 30% 는 천천히
        target = ho.blend_height(h[1], pairs)
        cur = io.arm_pose()
        if not cur:
            return False
        mid = {m: cur[m] + (target[m] - cur[m]) * 0.7 for m in cur}
        self.state('GIVE')
        if not self.arm('', after='holding', qs=[{'q': mid, 'slow': False}, {'q': target, 'slow': True}]):
            io.log('손 높이 자세로 못 감 → 고정 자세')
            return False
        self.gave, self.hand_target = True, target
        io.log(f'손 위치 u={h[0]:.0f} v={h[1]:.0f} → 몸 {self.hand_yaw:+.0f}°, 높이 자세로 내밂')
        self.ev('✋', '손 높이로 내밂' + (f' (몸 {self.hand_yaw:+.0f}°)' if abs(self.hand_yaw) >= 1 else ''))
        self.pairs, self.ref = pairs, ref               # WAIT_TAKE 동안 계속 따라갈 때 씀
        self.hand_v = h[1]                              # 맞춘 손 높이 (이 높이에서 서서 기다림)
        return True

    # ---------- 손·사람 다시 찾기 (2026-12-02, docs/ENGINEERING_LOG D12-20) ----------
    # 표본: Nav2 opennav_following (odom 기준 위치, 놓치면 잠깐 기다림 → 마지막 방향/회전 찾기 → 횟수 제한).
    # '그 사람' = 가져와줘를 시작할 때 로봇 정면 (이리 와가 사람을 정면에 두고 섬). 그 뒤 몸은 임무가 돌린 만큼만
    # 돌므로(집는 동안 바퀴는 안 움직임) 그 사람 방향(지금 몸 기준) = target_off − hand_yaw.
    # hand_yaw = 몸이 실제로 돈 양 (끝나면 turn_back 이 그대로 되돌림), target_off = 시작 기준 그 사람 방향 (찾으면 갱신)
    def target_dir(self):
        return self.target_off - self.hand_yaw

    def person_dir(self, msg, p):
        """손 카메라 화면의 그 사람 몸 가운데 방향 [도, 왼쪽 +]."""
        hc = self.hand or {}
        w = msg.get('w', 640)
        return -ho.yaw_error_deg(ho.torso_u(p), w / 2, w, hc.get('hfov', 70.0)) * hc.get('turn_sign', 1.0)

    def in_target_dir(self, msg):
        p = ho.biggest(msg)
        if p is None:
            return False
        tol = (self.hand or {}).get('dir_tol', 20.0)
        return abs(self.person_dir(msg, p) - self.target_dir()) <= tol

    def find_hand(self, ref):
        """손을 찾아 (u, v, sh_w) 또는 None. 못 찾으면 이유별로 안내하고 다시 (find_tries 번).
        이유: 'cut' 몸이 화면 위로 잘림 → 한 걸음 뒤로 / 'no_reach' 사람은 보이는데 손을 안 내밂 /
        'gone' 그 방향에 사람이 안 보임 → 마지막 방향부터 둘러보기."""
        io, hc = self.io, self.hand
        for i in range(hc.get('find_tries', 3)):
            h = self.look(ref, hc['look_sec'])
            if h is not None:
                return h
            why = self.why_no_hand()
            io.log(f'손을 못 찾음 ({i + 1}번째): {why}')
            if why == 'no_camera':                      # 손 카메라가 멈춤: 안내해도 소용없음 → 바로 제자리에 넣기
                self.ev('⚠️', '손 카메라(아래) 영상이 끊김')
                return None
            if why == 'cut':
                self.ev('🔎', '몸이 화면 위로 잘림 → 한 걸음 뒤로 부탁')
                io.say('한 걸음만 뒤로 물러나 주세요.')
            elif why == 'no_reach':
                self.ev('🔎', '손을 기다리는 중')
                io.say('그리퍼 쪽으로 손을 내밀어 주세요.')
            else:
                self.ev('🔎', '사람이 안 보임 → 둘러보기')
                if self.search_person():
                    io.say('여기 계셨네요. 손을 내밀어 주세요.')
                else:
                    io.say('어디 계신지 안 보여요.')
            io.sleep(hc.get('react_sec', 1.5))
        return None

    def why_no_hand(self):
        cam_ok = getattr(self.io, 'hand_camera_ok', None)
        if cam_ok and not cam_ok():
            return 'no_camera'
        m = self.io.hand_frame()
        p = ho.biggest(m) if (m and self.in_target_dir(m)) else None
        if p is not None:
            return 'cut' if ho.body_cut(p) else 'no_reach'
        front = getattr(self.io, 'front_sees_person', None)   # 앞 카메라(노트북)는 몸 전체가 보임
        if front and front():
            return 'cut'                                     # 앞 카메라엔 있는데 손 카메라엔 안 보임 = 너무 가까움
        return 'gone'

    def search_person(self):
        """그 사람 방향으로 돌아 보고, 없으면 좌우로 (돌기 → 멈춤 → 잠깐 보기). 찾으면 True.
        못 찾으면 그 사람 방향으로 돌아와서 False. 도는 만큼 hand_yaw 에 쌓여 끝나면 turn_back 이 되돌림."""
        io, hc = self.io, self.hand
        for off in [0.0] + list(hc.get('search_offsets', [30.0, -30.0])):
            want = self.target_dir() + off              # 지금 몸 기준으로 돌 각도
            room = hc['max_turn'] + max(abs(o) for o in hc.get('search_offsets', [30.0])) - abs(self.hand_yaw)
            deg = max(-room, min(room, want))
            if abs(deg) >= 1.0:
                if not io.turn(deg):
                    break
                self.hand_yaw += deg
                io.sleep(hc.get('settle_sec', 0.3))      # 멈춘 뒤 보기 (돌면서 보면 번지고 각도가 밀림)
            t_end = io.now() + hc.get('peek_sec', 0.6)
            while io.now() < t_end:
                m = io.hand_frame()
                if m and ho.biggest(m) is not None:
                    p = ho.biggest(m)
                    d = self.person_dir(m, p)
                    if abs(d) <= hc.get('dir_tol', 20.0):
                        self.target_off = self.hand_yaw + d   # 찾은 사람을 '그 사람'으로 (방향 갱신)
                        return True
                io.sleep(0.05)
        back = self.target_dir()
        if abs(back) >= 1.0 and io.turn(back):
            self.hand_yaw += back
        return False

    def room_to_give(self):
        """팔을 뻗기 직전 라이다로 사람 거리 확인: 너무 가까우면 한 번 부탁하고, 그래도 가까우면 False."""
        io, hc = self.io, self.hand
        near = hc.get('min_give_dist', 0.6)
        if not hasattr(io, 'person_dist'):
            return True
        for attempt in range(2):
            d = io.person_dist()
            if d is None or d >= near:
                return True
            io.log(f'사람이 너무 가까움 {d:.2f} m (< {near} m)')
            if attempt == 0:
                io.say('팔을 내밀게요. 조금만 뒤로 가 주세요.')
                io.sleep(2.5)
        self.ev('⚠️', f'사람이 너무 가까워 팔을 안 내밂 ({d:.2f} m)')
        return False

    def dist_ready(self, calib):
        d = calib.get('dist')
        return isinstance(d, (int, float)) and 0.45 <= d <= 1.5 and hasattr(self.io, 'person_dist')

    def fit_distance(self, D):
        """라이다로 잰 사람 거리를 건넴 거리 D 에 맞춤. 바퀴를 움직였으면 True (손을 다시 봐야 함).
        - D±tol 안: 그대로
        - 멀고 0.4 m 안: 천천히 앞으로 (임무만 바퀴를 움직임, 팔은 든 채 가만히)
        - 더 멀거나 너무 가까움: 사람에게 부탁하고 다시 잼 (두 번까지). 그래도 안 맞으면 그 자리에서 건넴"""
        io = self.io
        tol, reach = getattr(io, 'dist_tol', 0.08), getattr(io, 'dist_max_move', 0.40)
        moved = False
        for attempt in range(3):
            d = io.person_dist()
            if d is None:
                io.log('사람 거리를 못 잼 → 거리 맞추기 건너뜀')
                return moved
            err = d - D
            io.log(f'사람 거리 {d:.2f} m (건넴 거리 {D:.2f} m, 차이 {err:+.2f})')
            if abs(err) <= tol:
                return moved
            if 0 < err <= reach + tol:
                self.state('FIT_DIST')
                self.ev('🚗', f'건넴 거리로 다가감 ({d:.2f} → {D:.2f} m)')
                ok, why = io.drive_to(D)
                moved = True
                self.hand_yaw += getattr(io, 'last_drive_yaw', 0.0)   # 가면서 돈 만큼도 끝나고 되돌림
                if not ok:
                    io.log(f'거리 맞추기 멈춤: {why}')
                    if why == '멈춤':
                        raise Cancelled()
                    if why != '바퀴가 안 움직임':          # 그건 mission_node 가 이유와 함께 이미 알림
                        self.ev('⚠️', f'거리 맞추기 멈춤: {why}')
                    return moved
                continue                                    # 다시 재서 확인
            if attempt == 2:
                break
            io.say('조금 더 가까이 와 주세요.' if err > 0 else '조금만 뒤로 가 주세요.')
            io.sleep(2.5)
        self.ev('⚠️', '건넴 거리가 안 맞지만 그대로 건넴')
        return moved

    def late_hand(self):
        """고정 자세에서 기다리는 동안 부르는 검사: 내민 손이 0.5초 안정되면 True (그 손으로 고정).
        10초마다 한 번 더 안내. wait_take 가 '팔이 밀리는 중(잡거나 당기는 중)'이면 부르지 않음."""
        io, hc = self.io, self.hand
        f = ho.HandFilter(window=0.5, tol=hc['freeze_tol'])
        state = {'side': None, 'said': io.now()}

        def check():
            if io.now() - state['said'] > hc.get('reprompt_sec', 10.0):
                io.say('손을 그리퍼 쪽으로 내밀어 주시면 높이를 맞출게요.')
                state['said'] = io.now()
            m = io.hand_frame()
            p = ho.biggest(m) if m else None
            side = state['side'] or (ho.reaching_side(p) if p else None)
            h = ho.offered_hand(m, self.ref, side=side) if (m and side) else None
            if not h:
                f.clear()
                state['side'] = None
                return False
            state['side'] = side
            f.add(io.now(), h['u'], h['v'])
            if f.stable():
                self.hand_side = side
                return True
            return False
        return check

    def follow_and_wait(self):
        """가져갈 때까지: 손 높이로 한 번 맞춰 서서 당김을 기다림. 손이 확실히 다른 높이로(resume_px) 옮겨 resume_sec 머물면
        그때만 다시 맞춤 (2026-12-01 결정: 팔이 느려 계속 따라가면 당김을 볼 시간이 줄어듦 — 21초 중 15초를 못 봄.
        사람이 마지막 몇 cm 는 스스로 맞춤).
        단, 공구를 잡고 있으면(관절 전류가 바뀜, wait_take 의 quiet) 다시 따라가지 않음 → 잡는 동작으로 팔이 움직이지 않게. 전체 시간은 take_timeout.
        서 있을 때만 당김을 본다 (움직이는 중의 추종 오차를 당김으로 오인하지 않게)."""
        io = self.io
        t_end = io.now() + self.take_timeout
        v_hold = self.hand_v                           # 이미 손 높이로 내밀었으면 따라가지 않고 바로 서서 기다림
        moved_to = {'v': None}
        while io.now() < t_end:
            if v_hold is None and moved_to['v'] is not None:
                # 다시 맞춤 = 새 손 높이로 '한 번' 옮기고 바로 섬 (2~3초). 2026-12-02 실기: 예전처럼 따라가기(최대 8초)로 하면
                # 손이 계속 조금씩 움직여 8초를 다 쓰고, 그동안 당김을 못 봄 → 3번 중 3번 다 8초 버림
                v_hold = self.reach_once(moved_to['v'])
            if v_hold is None:
                v_hold = self.track_phase(self.pairs, self.ref, t_end)
            if io.now() >= t_end:
                return 'timeout'
            mover = ho.HandFilter(window=self.hand.get('resume_sec', 0.8), tol=self.hand['freeze_tol'])
            far = self.hand.get('resume_px', 50.0)

            def left():                                # 손이 다른 높이로 옮겨 가서 멈췄나
                if v_hold is None:
                    return False
                m = io.hand_frame()
                h = ho.offered_hand(m, self.ref, side=self.hand_side) if m else None
                if not h:
                    mover.clear()
                    return False
                mover.add(io.now(), h['u'], h['v'])
                st = mover.stable()
                if st and abs(st[1] - v_hold) > far:
                    moved_to['v'] = st[1]
                    return True
                return False
            got = io.wait_take(max(0.5, t_end - io.now()), leave=left)
            if got != 'resume':
                return got
            io.log('손이 다른 높이로 옮겨 가서 다시 맞춤')
            self.ev('↕️', '손이 옮겨 가서 높이 다시 맞춤')
            v_hold = None
        return 'timeout'

    def reach_once(self, v):
        """손 높이 v 에 맞는 자세로 한 번 옮기고 섬. 옮긴 v (실패하면 지금 자세에서 그대로 기다리도록 이전처럼 None 대신 v)."""
        tgt = ho.blend_height(v, self.pairs)
        self.state('GIVE')
        if self.arm('', after='holding', qs=[{'q': tgt, 'slow': True}]):
            self.hand_target = tgt
        else:
            self.io.log('다시 맞춤 자세로 못 감 → 지금 자세에서 기다림')
        self.state('WAIT_TAKE')
        self.io.sleep(0.3)                             # 완전히 선 뒤에 당김 기준을 잡게
        return v

    def track_phase(self, pairs, ref, t_end=None):
        """손을 따라가다가 손이 멈추고 팔이 도착하면 고정. 고정한 손 높이(v)를 돌려줌.
        팔 쪽 안전(속도·가속 제한, 끊기면 감속 정지, 충돌 멈춤)은 arm_server.
        손을 놓치면 목표를 안 보냄 → 팔은 그 자리에 부드럽게 멈춤 → 다시 보이면 거기서 이어서."""
        io, hc = self.io, self.hand
        ok, msg = io.arm_cmd('track_start')
        if not ok:
            io.log(f'따라가기 시작 못 함 → 지금 자세에서 건넴: {msg}')
            return None
        self.state('TRACK')
        f_v, sent_v = None, None
        euro, gate = ho.OneEuro(hc.get('euro_min_cutoff', 0.5), hc.get('euro_beta', 0.01)), ho.JumpGate()
        lost_t = None
        still = ho.HandFilter(window=hc['freeze_sec'], tol=hc['freeze_tol'])
        t0 = io.now()
        t_stop = min(t0 + hc['track_sec'], t_end) if t_end else t0 + hc['track_sec']
        why = '시간 다 됨'
        try:
            while io.now() < t_stop:
                if io.cancelled():
                    raise Cancelled()
                st = io.arm_status()
                tr = st.get('track') or {}
                if st.get('state') != 'tracking':      # 팔이 스스로 멈춤 (부딪힘 등)
                    why = f'팔이 멈춤: {st.get("msg", "")}'
                    break
                msg_f = io.hand_frame()
                h = ho.offered_hand(msg_f, ref, side=self.hand_side) if msg_f else None
                if h:
                    v_ok = gate(h['v'])                         # 한 프레임만 확 튄 값은 버림
                    if v_ok is None:
                        self.dbg(raw_v=h['v'], gated=None, arm=(tr.get('sp') or {}).get('elbow_flex'),
                                 err=tr.get('err'), jump=tr.get('jump'))
                        io.sleep(0.05)
                        continue
                    f_v = euro(io.now(), v_ok)                 # 가만있을 땐 매끄럽게, 움직일 땐 늦지 않게
                    still.add(io.now(), h['u'], h['v'])
                    if sent_v is None or abs(f_v - sent_v) > hc['deadband_px']:   # 조금 떨리는 건 무시
                        tgt = ho.blend_height(f_v, pairs)
                        io.arm_cmd('track', q={m: tgt[m] for m in tgt if m != 'gripper'})
                        sent_v = f_v
                        self.hand_target = tgt
                    elif sent_v is not None:            # 목표 유지 신호 (안 보내면 팔이 멈춤)
                        io.arm_cmd('track', q={m: self.hand_target[m] for m in self.hand_target if m != 'gripper'})
                    self.dbg(raw_v=h.get('v_raw', h['v']), band_v=round(h['v'], 1),
                             r=None if h.get('r') is None else round(h['r'], 2), gated=v_ok, filt=round(f_v, 1),
                             sent=round(sent_v, 1),
                             tgt=round(self.hand_target.get('elbow_flex', 0), 2),
                             arm=(tr.get('sp') or {}).get('elbow_flex'), err=tr.get('err'), jump=tr.get('jump'))
                    if still.stable() and st.get('track', {}).get('settled'):
                        why = '손이 멈춤'
                        break
                    lost_t = None
                else:
                    self.dbg(lost=True, arm=(tr.get('sp') or {}).get('elbow_flex'))
                    still.clear()                       # 놓침: 아무것도 안 보냄 → 팔은 감속해서 그 자리
                    lost_t = lost_t or io.now()
                    if io.now() - lost_t > 0.5:         # 오래 놓쳤으면 다시 보일 때 새로 시작 (먼 곳에 나타나도 받게)
                        gate.reset()
                        euro.reset()
                io.sleep(0.1)
        finally:
            io.arm_cmd('track_stop')
            end = io.arm_wait()
        pose = io.arm_pose()
        if pose:
            self.hand_target = {**self.hand_target, **pose}   # 놓을 때 '그 자리'
        io.log(f'따라가기 → 고정 ({why}), 팔 {end}')
        io.sleep(0.3)                                  # 완전히 선 뒤에 당김 감지 기준을 잡게
        return sent_v

    def fail(self):
        self.ev('❌', getattr(self.io, 'last_said', '') or '임무 실패')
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
