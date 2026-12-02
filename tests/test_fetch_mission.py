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


def test_hand_not_seen_falls_back_to_fixed_give():
    io = IO('pull', hand=lambda t: None)
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert 'give' in seqs(io)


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
    assert any('그리퍼 쪽으로' in s for s in io.said) and 'give' not in seqs(io)


def test_late_hand_switches_fixed_pose_into_following():
    """손 찾기가 끝난 뒤(고정 자세)에 사람이 와서 손을 내밀면 그때부터 따라간다. 2026-12-01 실기."""
    class IO5(IO):
        def wait_take(self, t, leave=None):
            self.waits = getattr(self, 'waits', 0) + 1
            if self.waits == 1:                        # 고정 자세에서 기다리는 중: leave 를 실제로 부름
                t_end = self.t + 20
                while self.t < t_end:
                    if leave and leave():
                        return 'resume'
                    self.t += 0.05
                return 'timeout'
            return 'pull'
    io = IO5('pull', hand=lambda t: (320, 300) if t > 15 else None)    # 15초 뒤에야 나타남
    assert FetchMission(io, 'driver', hand=HAND).run() == 'DONE'
    assert 'give' in seqs(io)                                            # 먼저 고정 자세로 건넸고
    assert io.waits == 2 and io.sent                                     # 늦게 온 손을 따라감(목표 보냄) → 당김
    assert io.runs[-2] == ('', None, 'open_here')                       # 따라간 자리에서 그리퍼만 열기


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
