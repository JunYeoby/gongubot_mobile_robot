"""모방학습 잡기 루프 (scripts/il_grasp.py, D40): 가짜 팔·카메라·정책으로 끝나는 길과 안전 멈춤만."""
import il_grasp as G
from mobile_robot_arm import il_core as c
from mobile_robot_arm.joint_units import lerobot_to_rad

P3 = {'joint1': 0.0, 'joint2': -0.5, 'joint3': 0.5, 'joint4': 0.5, 'joint5': 0.0}
P4 = {'joint1': 0.0, 'joint2': -0.3, 'joint3': 0.3, 'joint4': 0.6, 'joint5': 0.0}


class Arm:
    def __init__(self, grip_u=50.0):
        self.q = dict(P3, gripper_joint_1=c.GRIP_OPEN)
        self.grip_u, self.streams, self.gos, self.holds, self.vels = grip_u, 0, [], [], []

    def follower(self):
        return dict(self.q)

    def stream(self, q, grip, dt):
        self.streams += 1
        self.q.update(q)
        self.q['gripper_joint_1'] = lerobot_to_rad('gripper', self.grip_u) if grip == c.GRIP_FIRM else grip

    def hold_here(self, grip=None):
        self.holds.append(grip)

    def go(self, q, grip, vel=None, tol=None, stop=None):
        if stop is not None and stop():
            self.hold_here()
            raise G.Stopped()
        self.vels.append(vel)
        self.gos.append((dict(q), grip))
        self.q.update({m: q[m] for m in c.ARM})


class Cams:
    def read(self):
        return {'top': 0, 'wrist': 0}


class Clock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.001)                             # 루프가 정한 만큼 (배속을 가리지 않게)


def policy(target, close_after=0):
    n = {'k': 0}

    def infer(obs):
        n['k'] += 1
        g = c.GRIP_FIRM if n['k'] > close_after else c.GRIP_OPEN
        return [target[m] for m in c.ARM] + [g]
    return infer


def run(arm, infer, stop=lambda: '', run_max=20.0):
    clk = Clock()
    return G.grasp(arm, Cams(), infer, P3, P4, 1.4, stop, run_max=run_max, now=clk.now, sleep=clk.sleep)


def test_grasp_ok_lifts_with_firm_grip():
    arm = Arm(grip_u=50.0)                                  # 공구에 막혀 50
    down = dict(P3, joint2=-0.35, joint3=0.35)
    reason, q, _ = run(arm, policy(down, close_after=5))
    assert reason == 'ok' and q is not None
    assert arm.gos[-1][1] == c.GRIP_FIRM                    # 쥔 채 들어 올림
    assert c.depth(arm.gos[-1][0], P3, P4) < 1e-6


def test_thin_grip_is_not_called_empty_by_default():
    """12-09 실기: 고리를 잡으면 47.4 (빈손 47.5 와 같음) → 위치로 빈손 판단 안 함, 쥔 채 들어 올림."""
    arm = Arm(grip_u=47.4)
    reason, q, _ = run(arm, policy(P3, close_after=2))
    assert reason == 'ok' and q is not None and arm.gos[-1][1] == c.GRIP_FIRM


def test_empty_check_when_turned_on_opens_and_returns_to_p3():
    arm = Arm(grip_u=47.5)
    clk = Clock()
    reason, q, _ = G.grasp(arm, Cams(), policy(P3, close_after=2), P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep,
                           check_empty=True)
    assert reason == 'empty' and q is None
    assert arm.gos[-1] == (P3, c.GRIP_OPEN)


def test_too_deep_stops_before_sending_and_retreats():
    arm = Arm()
    deep = dict(P3, joint2=0.5, joint3=-0.5)                # 3→4 의 몇 배나 아래
    reason, _, _ = run(arm, policy(deep, close_after=99))
    assert reason == 'too_deep' and arm.streams == 0        # 한 번도 보내지 않고 멈춤
    assert arm.gos[-1] == (P3, c.GRIP_OPEN)


def test_too_far_and_timeout():
    arm = Arm()
    far = dict(P3, joint1=1.5)
    assert run(arm, policy(far, close_after=99))[0] == 'too_far'
    arm = Arm()
    assert run(arm, policy(P3, close_after=10 ** 6), run_max=1.0)[0] == 'timeout'


def test_stop_holds_in_place_without_moving():
    arm = Arm()
    reason, _, _ = run(arm, policy(P3, close_after=99), stop=lambda: '멈춰')
    assert reason == 'stopped' and arm.gos == [] and arm.holds == [None]


def test_stop_while_lifting_holds_and_reports_holding_not_ok():
    """검토 12-09: 들어 올리는 중 "멈춰" → 그 자리 유지, 쥔 채라고 알림 (빈손처럼 열면 공구가 떨어짐)."""
    arm = Arm(grip_u=50.0)
    state = {'lift': False}

    def stop():
        return '멈춰' if state['lift'] else ''

    def fb(phase, sec, step):
        if phase == 'lift':
            state['lift'] = True
    clk = Clock()
    reason, q, _ = G.grasp(arm, Cams(), policy(dict(P3, joint2=-0.35, joint3=0.35), close_after=5), P3, P4, 1.4, stop,
                           feedback=fb, now=clk.now, sleep=clk.sleep)
    assert reason == 'stopped_holding' and q is not None and arm.gos == [] and arm.holds


def test_place_goes_down_to_grasp_pose_then_opens_slowly():
    arm = Arm()
    q = dict(P3, joint2=-0.35, joint3=0.35)
    G.place(arm, q, P3, P4)
    grips = [g for _, g in arm.gos]
    assert grips == [c.GRIP_FIRM, c.GRIP_FIRM, c.GRIP_OPEN, c.GRIP_OPEN, c.GRIP_OPEN]
    assert arm.gos[1][0] == q and arm.gos[-1][0] == P3


def test_marks_are_recorded_without_changing_motion_even_if_they_fail():
    arm = Arm(grip_u=50.0)
    seen = []

    def mark(phase):
        seen.append(phase)
        raise ValueError('기록 실패')                       # 기록이 깨져도 잡기는 그대로
    clk = Clock()
    reason, _, _ = G.grasp(arm, Cams(), policy(dict(P3, joint2=-0.35, joint3=0.35), close_after=5), P3, P4, 1.4,
                           lambda: '', now=clk.now, sleep=clk.sleep, mark=mark)
    assert reason == 'ok' and seen == ['start', 'grip', 'held', 'lifted']


def test_wait_stable_waits_for_exposure_to_settle_and_gives_up_otherwise():
    import numpy as np
    clk = Clock()

    def settling():                                         # 켠 직후 1.5초 동안 밝아지다가 멈춤
        b = min(120.0, 40.0 + 60.0 * clk.t)
        return {'top': np.full((48, 64), b), 'wrist': np.full((48, 64), 90.0)}
    assert G.wait_stable(settling, now=clk.now, sleep=clk.sleep)
    assert clk.t >= 1.5                                     # 밝기가 멈춘 뒤에야 True

    clk2 = Clock()

    def flicker():
        return {'top': np.full((48, 64), 100.0 + 30 * (int(clk2.t * 10) % 2)), 'wrist': np.full((48, 64), 90.0)}
    assert not G.wait_stable(flicker, now=clk2.now, sleep=clk2.sleep)

    clk3 = Clock()

    def broken():
        raise RuntimeError('카메라 끊김')
    assert not G.wait_stable(broken, now=clk3.now, sleep=clk3.sleep)


def test_slow_inference_stops_and_retreats_with_reason():
    """12-09 실기: GPU 가 바빠 추론이 느리면 (녹화는 15 Hz) 멈추고 열고 칸 위로. 첫 추론은 빼고 봄."""
    arm = Arm()
    clk = Clock()
    base = policy(P3, close_after=99)
    calls = {'n': 0}

    def slow(obs):
        calls['n'] += 1
        clk.t += 0.8 if calls['n'] in (1, 3) else 0.01      # 첫 번째는 봐줌, 세 번째에서 멈춤
        return base(obs)
    st = {}
    reason, _, msg = G.grasp(arm, Cams(), slow, P3, P4, 1.4, lambda: '', now=clk.now, sleep=clk.sleep, stats=st)
    assert reason == 'slow' and '추론' in msg and st['n'] == 3 and st['max_ms'] >= 800
    assert arm.gos[-1] == (P3, c.GRIP_OPEN)


def test_lend_allowed_to_clean_up_after_takeback():
    from mobile_robot_arm import arm_core as core
    assert core.lend_refusal('stopped', False, 'policy') == ''        # 정책 중 거둬 감 → 정책 노드가 정리
    assert core.lend_refusal('stopped', False, 'run')                  # 좌표 경로에서 멈춘 것은 아님


def test_lift_is_faster_and_speed_factor_shortens_the_policy_part():
    """12-09 사용자 결정: 쥔 채 들기 0.6 rad/s, 재생 배속 옵션 (1.2배면 같은 행동 수를 더 짧게)."""
    down = dict(P3, joint2=-0.35, joint3=0.35)
    times = {}
    for sp in (1.0, 1.2):
        arm, clk = Arm(grip_u=50.0), Clock()
        st = {}
        reason, _, _ = G.grasp(arm, Cams(), policy(down, close_after=30), P3, P4, 1.4, lambda: '',
                               now=clk.now, sleep=clk.sleep, stats=st, speed=sp)
        assert reason == 'ok' and arm.vels[-1] == G.LIFT_VEL
        times[sp] = clk.t
    assert times[1.2] < times[1.0] * 0.95                  # 쥐기 전 구간이 짧아짐 (쥔 뒤 1초는 그대로)
