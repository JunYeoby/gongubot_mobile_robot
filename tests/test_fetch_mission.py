"""가져와줘 상태 머신 (mobile_robot_mission/fetch_mission.py): 가짜 io 로 흐름만."""
from mobile_robot_mission.fetch_mission import FetchMission


def Q(lift):
    return {'shoulder_pan': 97.7, 'shoulder_lift': lift, 'elbow_flex': -22, 'wrist_flex': 21, 'wrist_roll': 0.5,
            'gripper': 47}


class IO:
    use_pull = True

    def __init__(self, got='pull', grip=50.0, hand=None, track=False):
        self.got, self.grip, self.hand_fn = got, grip, hand
        self.t, self.runs, self.said, self.sent, self.st = 0.0, [], [], [], 'holding'
        self.after = 'idle'

    # 공통
    def set_state(self, x): pass
    def say(self, x): self.said.append(x)
    def log(self, x): pass
    def arm_state(self): return 'idle'
    def has_path(self, n): return True
    def cancelled(self): return False

    def arm_run(self, seq, after, reverse=False, **k):
        self.after = after
        self.runs.append((seq + ('-rev' if reverse else ''), k.get('start'), 'open_here' if k.get('open_here') else k.get('grip')))
        return True, ''

    def arm_wait(self):
        self.st = 'holding'
        return self.after

    def arm_sense(self): return {'grip_pos': self.grip}
    def wait_take(self, t, leave=None):
        self.waits = getattr(self, 'waits', 0) + 1
        got = self.got.pop(0) if isinstance(self.got, list) else self.got
        return got
    def turn(self, d): return False

    # 손
    def now(self): return self.t
    def sleep(self, x): self.t += x

    def hand_frame(self):
        if not self.hand_fn:
            return None
        uv = self.hand_fn(self.t)
        if uv is None:
            return None
        return {'people': [{'id': 1, 'box': [100, 50, 400, 470], 'ls': [150, 150, .9], 'rs': [260, 150, .9],
                            'le': [uv[0] - 20, uv[1], .9], 're': [260, 260, .9],      # 왼손 내밂, 오른손 안 보임
                            'lw': [uv[0], uv[1], .9], 'rw': [0, 0, .1]}]}

    def hand_calib(self): return {'u_ref': 320, 'w': 640, 'points': [{'i': 1, 'v': 150}, {'i': 2, 'v': 250},
                                                                     {'i': 3, 'v': 350}]}
    def path_q(self, n): return [Q(-30), Q(-11), Q(5)]
    def arm_pose(self): return {k: v for k, v in Q(-16).items() if k != 'gripper'}

    def arm_cmd(self, c, **k):
        if c == 'track_start':
            self.st = 'tracking'
            self.after = 'holding'
        if c == 'track':
            self.sent.append(round(k['q']['shoulder_lift'], 1))
        return True, ''

    def arm_status(self): return {'state': self.st, 'track': {'settled': self.t > 4.5}}


HAND = {'hfov': 70, 'deadband': 4, 'max_turn': 20, 'turn_sign': 1, 'look_sec': 3,
        'track_sec': 8, 'freeze_sec': 0.6, 'freeze_tol': 12, 'deadband_px': 12}


def seqs(io):
    return [r[0] for r in io.runs]


def test_pull_releases():
    io = IO('pull')
    assert FetchMission(io, 'driver').run() == 'DONE'
    assert seqs(io) == ['pick_driver', 'give', 'release']


def test_timeout_puts_back():
    io = IO('timeout')
    FetchMission(io, 'driver').run()
    assert seqs(io)[-2:] == ['give-rev', 'pick_driver-rev']


def test_hot_puts_back_and_says_so():
    io = IO('hot')
    FetchMission(io, 'driver').run()
    assert seqs(io)[-2:] == ['give-rev', 'pick_driver-rev']
    assert any('뜨거워' in s for s in io.said)


def test_slip_opens_and_fails():
    io = IO('slip')
    assert FetchMission(io, 'driver').run() == 'FAILED'
    assert seqs(io)[-1] == 'release'


def test_empty_grip_retries_once_then_fails():
    io = IO(grip=47.0)
    assert FetchMission(io, 'driver').run() == 'FAILED'
    assert seqs(io) == ['pick_driver', 'pick_driver-rev', 'pick_driver', 'pick_driver-rev']


def test_reach_hand_once_then_wait_and_release_in_place():
    def hand(t):
        if 3.0 < t < 3.8:
            return None                                   # 놓침 → 그동안 목표 안 보냄
        return (320, 300 if t < 4 else 340)               # 손이 내려감
    io = IO('pull', hand=hand)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.sent == []                                  # 손 높이로 한 번 내밀고 바로 서서 기다림 (쫓아가지 않음)
    # 놓기: 팔은 그대로 그리퍼만 열고(open_here) → release 2번부터
    assert io.runs[-2] == ('', None, 'open_here') and io.runs[-1] == ('release', 2, None)


def test_hand_never_seen_puts_tool_back_without_extending():
    """12-02 결정: 손을 끝내 못 찾으면 사람 위치를 모른 채 팔을 뻗지 않고 공구를 제자리에 넣는다 (예전: 기본 자세로 내밂)."""
    io = IO('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert 'give' not in seqs(io) and seqs(io)[-1] == 'pick_driver-rev'
    assert any('제자리에 넣을게요' in x for x in io.said)


def test_follow_resumes_when_hand_moves_then_pull():
    io = IO(['resume', 'pull'], hand=lambda t: (320, 300 if t < 6 else 200))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.waits == 2                                   # 서서 기다림 → 손 옮겨감 → 다시 따라감 → 서서 당김
    assert io.runs[-1] == ('release', 2, None)


def test_asks_to_come_closer_when_farther_than_setup():
    class IO2(IO):
        def hand_calib(self):
            c = super().hand_calib()
            c['sh_w'] = 200                                   # 설정 때 어깨 폭 200px, 지금은 110px (멀리 섬)
            return c
    io = IO2('pull', hand=lambda t: (320, 250))
    FetchMission(io, 'driver', hand=HAND).run()
    assert any('가까이' in s for s in io.said)


def test_handover_zone_small_grab_motion_does_not_retrack():
    """도착한 뒤 손이 조금(15px) 움직이면 그대로 당김을 기다리고, 다른 높이로(80px) 옮겨 0.5초 머물면 다시 따라간다."""
    def run(shift):
        class IO3(IO):
            def wait_take(self, t, leave=None):
                self.waits = getattr(self, 'waits', 0) + 1
                if self.waits > 1:
                    return 'pull'
                t_end = self.t + 5
                while self.t < t_end:                  # 서서 기다리는 5초 동안 leave() 를 실제로 부름
                    if leave and leave():
                        return 'resume'
                    self.t += 0.05
                return 'pull'
        t_arr = {}

        def hand(t):
            if 'at' not in t_arr and getattr(io, 'waits', 0):
                t_arr['at'] = t
            return (320, 300 + (shift if 'at' in t_arr and t > t_arr['at'] + 1 else 0))
        io = IO3('pull', hand=hand)
        FetchMission(io, 'driver', hand=HAND).run()
        return io.waits
    assert run(15) == 1        # 조금 움직임 → 계속 서서 당김 대기
    assert run(80) == 2        # 사람이 크게 옮겨 감 → 다시 따라간 뒤 당김


def test_release_refused_goes_to_stopped_not_failed():
    """그 자리 열기가 거절되면 공구를 든 채 FAILED 로 끝나지 않고 STOPPED (됐어 → 제자리에 넣기). 2026-12-01 실기."""
    class IO4(IO):
        def arm_run(self, seq, after, reverse=False, **k):
            if k.get('open_here'):
                return False, '거절'
            return super().arm_run(seq, after, reverse, **k)
    io = IO4('pull', hand=lambda t: (320, 300))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'STOPPED'


def test_finds_hand_at_low_fps_and_waits_for_late_reach():
    """카메라가 초당 3장이어도 손을 찾는다. 첫 안내 때 안 내밀고 나중에 내밀어도 찾는다."""
    io = IO('pull', hand=lambda t: (320, 300) if (t > 6.0 and int(t * 20) % 7 == 0) else None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert any('안 보여요' in x for x in io.said) and 'give' not in seqs(io)   # 처음엔 사람이 안 보임 → 둘러보기 안내


def test_hand_found_on_later_try_after_guidance():
    """처음 두 번은 손이 안 보이다가 세 번째 찾기에서 보이면 그 손으로 건넨다 (찾기 3번)."""
    io = IO('pull', hand=lambda t: (320, 300) if t > 12 else None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert 'give' not in seqs(io) and io.runs[-2] == ('', None, 'open_here')


def test_hand_moves_to_other_height_reach_once_no_8s_tracking():
    """2026-12-02 실기: 다시 맞춤이 따라가기(8초)로 가서 그동안 당김을 못 봄 → 한 번 옮기고 바로 섬."""
    class IO2(IO):
        def wait_take(self, t, leave=None):
            self.waits = getattr(self, 'waits', 0) + 1
            if self.waits == 1:                       # 손이 300 → 380 으로 옮겨 1초 머묾
                for _ in range(15):
                    self.t += 0.1
                    if leave and leave():
                        return 'resume'
                return 'timeout'
            return 'pull'
    io = IO2('pull', hand=lambda t: (320, 300) if t < 2.3 else (320, 380))
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.sent == []                                  # 따라가기(track) 안 씀
    reach = [r for r in io.runs if r[0] == '']
    assert len(reach) >= 3                                # 처음 내밀기 + 다시 맞춤 한 번 + 놓기(open_here)


# ---------- 12-02: 다시 찾기 (이유별 안내, 그 사람 방향, 둘러보기, 너무 가까움) ----------
def person_frame(lw, le, sh_c=.9, sh_v=150, box=(100, 50, 400, 470), torso_u=None):
    u = torso_u if torso_u is not None else (box[0] + box[2]) / 2
    return {'w': 640, 'people': [{'id': 1, 'box': list(box), 'ls': [u - 55, sh_v, sh_c], 'rs': [u + 55, sh_v, sh_c],
                                  'le': [le[0], le[1], .9], 're': [u + 60, 260, .9],
                                  'lw': [lw[0], lw[1], .9], 'rw': [u + 60, 380, .9]}]}


def test_body_cut_asks_to_step_back_then_uses_forearm():
    """12-02 실기: 1 m 에 서면 아래 카메라에 어깨가 잘림 → '한 걸음 뒤로'. 잘린 채라도 아래팔이 위로 향하면 내민 손."""
    class IOc(IO):
        def hand_frame(self):
            if self.t < 6:                               # 어깨 잘림 + 두 손 다 내림
                return person_frame(lw=(200, 400), le=(205, 280), sh_c=.1, sh_v=5)
            return person_frame(lw=(320, 200), le=(330, 300), sh_c=.1, sh_v=5)   # 어깨는 여전히 잘렸지만 왼 아래팔이 위로
    io = IOc('pull', hand=lambda t: True)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert any('뒤로 물러나' in x for x in io.said)
    assert 'give' not in seqs(io) and io.runs[-2] == ('', None, 'open_here')


def test_hand_of_person_in_other_direction_is_ignored():
    """그 사람(가져와줘 시작 때 정면) 방향이 아닌 사람의 손엔 건네지 않는다."""
    class IOo(IO):
        def hand_frame(self):                            # 화면 오른쪽 끝(약 30° 옆)에서만 손을 내미는 사람
            return person_frame(lw=(560, 200), le=(570, 300), box=(480, 50, 640, 470), torso_u=600)
    io = IOo('pull', hand=lambda t: True)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert 'give' not in seqs(io) and seqs(io)[-1] == 'pick_driver-rev'


def test_search_turns_toward_person_and_finds_them():
    """사람이 안 보이면 그 방향 → 좌우로 돌며(돌고 멈춰서 봄) 찾고, 찾으면 손을 받는다. 끝나면 돈 만큼 되돌림."""
    class IOs(IO):
        yaw = 0.0
        def turn(self, d):
            self.yaw += d
            self.turns = getattr(self, 'turns', []) + [d]
            return True
        def hand_frame(self):
            if abs(self.yaw - 30) > 1:                   # 사람은 왼쪽 30° 에 서 있음
                return None
            return person_frame(lw=(320, 200), le=(330, 300))
    io = IOs('pull', hand=lambda t: True)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert io.turns[0] == 30 and abs(io.yaw) < 1e-6      # 30° 돌아서 찾고 → 끝나면 제자리로
    assert any('여기 계셨네요' in x for x in io.said)


def test_too_close_person_does_not_get_arm_extended():
    class IOn(IO):
        def person_dist(self): return 0.4
        def hand_frame(self):
            return person_frame(lw=(320, 200), le=(330, 300))
    io = IOn('pull', hand=lambda t: True)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert any('뒤로 가 주세요' in x for x in io.said)
    assert seqs(io)[-1] == 'pick_driver-rev' and not getattr(io, 'sent', None)


def test_hand_camera_down_stops_before_picking():
    """12-02 실기: 손 카메라 노드가 죽은 채 가져와줘 → 집었다가 '한 걸음 뒤로'만 반복하고 도로 넣음. 이제 집기 전에 멈춤."""
    class IOd(IO):
        def hand_camera_ok(self): return False
    io = IOd('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'FAILED'
    assert seqs(io) == [] and any('아래 카메라' in x for x in io.said)


def test_hand_camera_drops_during_search_puts_back_without_guidance_loop():
    class IOd(IO):
        def hand_camera_ok(self): return self.t < 3.0            # 집은 뒤 손 찾는 중 끊김
    io = IOd('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert seqs(io)[-1] == 'pick_driver-rev' and not any('뒤로 물러나' in x for x in io.said)
