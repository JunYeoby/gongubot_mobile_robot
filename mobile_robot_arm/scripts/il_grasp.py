"""모방학습 정책으로 잡기·내려놓기 한 번 (D40). il_run_ros.py(실기로 검증, D36·D37)의 루프를 그대로 옮긴 것.

정책 노드(il_policy_node.py)가 부름. 팔·카메라·추론은 밖에서 넣어 줌 → ROS·LeRobot 없이 테스트 가능 (tests/test_il_grasp.py).
  arm   : il_record_ros.Arm 과 같은 함수 (follower, stream, hold_here, go)
  cams  : read() → {'top': 영상, 'wrist': 영상}
  infer : (obs) → 행동 6개 [joint1~5, 그리퍼] (rad)
  stop  : () → 멈출 이유 문자열 또는 '' (사람의 "멈춰" / 액션 취소)

il_run_ros.py 와 다른 점 (이유)
  - 끝을 사람이 Enter 로 확인하지 않음. 그리퍼 위치로 '빈손'을 판단하지 않음 (check_empty 기본 끔):
    12-09 실기 — 오픈암 공구는 얇은 곳(고리)을 잡아 쥐어도 47.3~47.4 = 빈손(47.5)과 구분이 안 됨 → 쥐고도 '빈손'으로 열었음
  - "멈춰"/취소: 그 자리에서 힘 유지만 (열거나 움직이지 않음, 팔 전체 규칙 '어디서 멈춰도 힘 유지'와 같게)
  - 그 밖의 안전 멈춤(너무 깊음·너무 멂·시간 초과): il_run_ros 와 같게 그 자리 유지 → 열기 → 위로 → 칸 위(p3)
"""
import time

from mobile_robot_arm import il_core as c
from mobile_robot_arm.joint_units import rad_to_lerobot

RUN_MAX = 20.0          # il_run_ros 와 같음
FAR = 40 * c.U          # 칸 위(p3)에서 어느 관절이든 이만큼 넘게 멀어지면 멈춤
LATCH_N = 3             # 정책이 '닫기'를 이만큼 연달아 내면 쥠으로 고정
AFTER_GRIP = 1.0        # 쥐고 이만큼 뒤 끝 (녹화와 같음)
SLOW = 0.35             # 내려놓을 때 [rad/s] (il_record_ros.SLOW)
LIFT_VEL = 0.6          # 쥔 채 위로 빼기 [rad/s] (12-09 사용자 결정: 0.35 는 느림. 내려놓기·정리는 SLOW 그대로)
SLOW_INFER = 0.5        # 추론 한 번이 이보다 오래 걸리면 멈춤 (녹화는 15 Hz = 0.067초. GPU 를 다른 프로그램이 쓰면 느려짐, 12-09 실기)
GRASP_MIN = 48.2        # 그리퍼(LeRobot 단위)가 이 이상 = 공구에 막혀 덜 닫힘 = 쥠 (빈손 47.5, 미션 grasp_min 과 같음)


def has_tool(grip_rad, grasp_min=GRASP_MIN):
    return rad_to_lerobot('gripper', grip_rad) >= grasp_min


class Stopped(Exception):
    """팔 움직임 중 멈춤 (arm.go 가 stop 을 보고 냄). il_record_ros.Stopped 와 같은 뜻."""


def _go(arm, q, grip, stop=None, **k):
    """stop 을 받는 팔이면 넘김 (정책 노드). 테스트의 가짜 팔도 같은 모양."""
    if stop is None:
        return arm.go(q, grip, **k)
    return arm.go(q, grip, stop=stop, **k)


def retreat(arm, p3, p4, holding, stop=None):
    """그 자리 유지 → 열기 → 위로 → 칸 위. il_run_ros 의 안전 멈춤 처리 그대로."""
    arm.hold_here(c.GRIP_FIRM if holding else c.GRIP_OPEN)
    here = arm.follower()
    _go(arm, here, c.GRIP_OPEN, stop, tol=0.35)              # 쥐고 있었으면 그 자리에서 놓기
    _go(arm, c.up_from(here, p3, p4), c.GRIP_OPEN, stop)
    _go(arm, p3, c.GRIP_OPEN, stop)


def grasp(arm, cams, infer, p3, p4, deep, stop, feedback=None, run_max=RUN_MAX, grasp_min=GRASP_MIN,
          now=time.time, sleep=time.sleep, check_empty=False, mark=None, stats=None, speed=1.0):
    """칸 위(p3)에서 시작해 잡고 위로 빼기. (reason, q_grasp, 말).
    mark(phase): 기록용 (start=칸 위, grip=쥐기 시작, held=쥐고 1초 뒤, lifted=들어 올린 뒤). 팔 동작에는 영향 없음.
    speed: 정책 재생 배속 (1.0 = 녹화와 같은 15 Hz). 1.2 면 추론·명령을 1.2배 자주, 틱당 이동 제한은 같아서 최대 속도도 1.2배.
           정책은 녹화 속도로 배웠으므로 빠르게 하면 성공률이 떨어질 수 있음 → 시험으로 고름 (12-09).
    stats: 넘기면 추론 시간 기록 {'n', 'mean_ms', 'max_ms'} (느린지 확인용).
    reason: ok(쥔 채 위로 뺌) / empty(빈손 → 열고 p3) / too_deep·too_far·timeout·slow(추론이 느림)(→ 열고 p3)
            / stopped(그 자리 유지, 빈손) / stopped_holding(그 자리 유지, 쥔 채 → 되돌려 넣기는 place). 멈춤이면 q_grasp 도 돌려줌."""
    import numpy as np

    def note(phase):
        if mark:
            try:
                mark(phase)
            except Exception:
                pass                                            # 기록이 실패해도 팔은 그대로
    note('start')
    mid = (c.GRIP_OPEN + c.GRIP_FIRM) / 2
    closed_is_low = c.GRIP_FIRM < c.GRIP_OPEN
    speed = min(1.5, max(0.5, float(speed)))
    period = 1.0 / (c.FPS * c.SUB * speed)                      # 한 틱 (기본 1/45 초)
    sent, t0, tick = dict(p3), now(), 0
    closes, latched, q_grasp = 0, None, None
    target, g = dict(p3), c.GRIP_OPEN
    why, stop_src, slow_t = '', '', 0.0
    st = stats if stats is not None else {}
    st.update(n=0, mean_ms=0.0, max_ms=0.0)
    while True:
        tic = now()
        if tick % c.SUB == 0:                                   # 15 Hz: 녹화와 같은 속도로 정책 한 번
            fq = arm.follower()
            obs = {'observation.state': np.array([fq[m] for m in c.NAMES], np.float32)}
            for k, img in cams.read().items():
                obs[f'observation.images.{k}'] = img
            t_inf = now()
            act = list(infer(obs))
            dt = now() - t_inf
            st['mean_ms'] = (st['mean_ms'] * st['n'] + dt * 1000) / (st['n'] + 1)
            st['n'] += 1
            st['max_ms'] = max(st['max_ms'], dt * 1000)
            if st['n'] > 1:                                     # 첫 추론은 GPU 준비로 느릴 수 있어 빼고 봄
                slow_t = max(slow_t, dt)
            target = {m: act[i] for i, m in enumerate(c.ARM)}
            if latched is None:
                want_close = (act[5] < mid) if closed_is_low else (act[5] > mid)
                closes = closes + 1 if want_close else 0
                if closes >= LATCH_N:
                    latched, q_grasp = now(), dict(fq)
                    note('grip')
            g = c.GRIP_FIRM if latched else c.GRIP_OPEN
            if feedback:
                feedback('policy', now() - t0, tick)
        tick += 1
        # 안전 검사 (보낼 값 기준, il_run_ros 와 같은 순서)
        if c.depth(target, p3, p4) > deep:
            why = 'too_deep'
        elif max(abs(target[m] - p3[m]) for m in c.ARM) > FAR:
            why = 'too_far'
        elif now() - t0 > run_max:
            why = 'timeout'
        elif slow_t > SLOW_INFER:
            why = 'slow'
        else:
            s = stop()
            if s:
                why, stop_src = 'stopped', s
        if why:
            break
        sent = c.follow_step(sent, target, c.STEP / c.SUB)
        arm.stream(sent, g, dt=0.01)
        if latched and now() - latched > AFTER_GRIP:
            break
        sleep(max(0.0, period - (now() - tic)))

    holding = latched is not None
    if why == 'stopped':
        arm.hold_here(c.GRIP_FIRM if holding else None)
        return ('stopped_holding' if holding else 'stopped'), q_grasp, f'멈춤({stop_src}): 그 자리에서 힘 유지'
    if why:
        retreat(arm, p3, p4, holding, stop)                     # 움직이는 동안에도 stop 을 봄 (= 정책 노드가 살아 있다는 신호도 계속)
        return why, None, {'too_deep': '너무 깊이 내려가려 함', 'too_far': '칸 위에서 너무 멀리 가려 함',
                           'timeout': f'{run_max:.0f}초 안에 못 잡음',
                           'slow': f'추론이 느림 ({slow_t * 1000:.0f}ms, 녹화는 67ms 안) → GPU 를 쓰는 다른 프로그램 확인'}[why]
    here = arm.follower()
    note('held')
    if check_empty and not has_tool(here['gripper_joint_1'], grasp_min):   # 공구마다 쥔 값이 달라 기본은 안 봄 (위 설명)
        retreat(arm, p3, p4, holding=False, stop=stop)
        return 'empty', None, f'빈손 (그리퍼 {rad_to_lerobot("gripper", here["gripper_joint_1"]):.1f})'
    if feedback:
        feedback('lift', now() - t0, tick)
    try:
        _go(arm, c.up_from(here, p3, p4), c.GRIP_FIRM, stop, vel=LIFT_VEL)   # 쥔 채로 들어 올리기 ("멈춰"면 그 자리)
    except Exception as e:
        if type(e).__name__ != 'Stopped':
            raise
        return 'stopped_holding', q_grasp, '들어 올리다 멈춤: 그 자리에서 힘 유지'
    note('lifted')
    return 'ok', q_grasp, '쥠'


def place(arm, q_grasp, p3, p4, stop=None):
    """되돌려 넣기: 쥐었던 자세 위 → 쥐었던 자세 → 천천히 열기 → 위로 → 칸 위. il_run_ros 의 '제자리에 내려놓기' 그대로."""
    _go(arm, c.up_from(q_grasp, p3, p4), c.GRIP_FIRM, stop)
    _go(arm, q_grasp, c.GRIP_FIRM, stop, tol=0.35)
    _go(arm, q_grasp, c.GRIP_OPEN, stop, vel=SLOW, tol=0.35)
    _go(arm, c.up_from(q_grasp, p3, p4), c.GRIP_OPEN, stop)
    _go(arm, p3, c.GRIP_OPEN, stop)


def wait_stable(read, now=time.time, sleep=time.sleep, min_sec=1.0, max_sec=4.0, spread=4.0, n=5):
    """카메라를 막 켰을 때 노출이 자리 잡을 때까지 (D41). 정책은 안정된 화면으로 배움.
    read() → {'top': 영상, 'wrist': 영상}. min_sec 이 지나고 최근 n 번(0.1초 간격) 밝기 평균의 폭이 카메라마다 spread 안이면 True.
    max_sec 안에 안 되면 False (영상이 안 와도 False)."""
    t0, hist = now(), []
    while now() - t0 < max_sec:
        try:
            imgs = read()
            hist.append({k: float(v[::8, ::8].mean()) for k, v in imgs.items()})
        except Exception:
            hist.clear()
        hist = hist[-n:]
        if now() - t0 >= min_sec and len(hist) == n:
            if all(max(h[k] for h in hist) - min(h[k] for h in hist) <= spread for k in hist[0]):
                return True
        sleep(0.1)
    return False
