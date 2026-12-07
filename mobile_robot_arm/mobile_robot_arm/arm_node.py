"""팔 노드 (ros2_control 버전): 예전 arm_server(LeRobot, 소켓) + arm_bridge 를 ROS 안에서 한 노드로.

밑에서는 ros2_control 표준만 씀 (docs/ENGINEERING_LOG.md D23·D24):
  보냄  /arm_controller/follow_joint_trajectory (FollowJointTrajectory 액션, 관절 5개 + 그리퍼 = 로보티즈 omx_f_follower_ai 구성)
        /dynamixel_hardware_interface/set_dxl_torque (힘 켜기·끄기: 켤 땐 목표 = 지금 자세 먼저, 끌 땐 home 에서만)
  읽음  /joint_states, /dynamic_joint_states (arm_sense.JointReader), /dynamixel_hardware_interface/dxl_state (힘 상태)
위로는 예전과 같은 이름을 그대로 냄 (다른 모듈이 안 깨지게, INTERFACES.md 2-6):
  /arm/state (String, 10Hz)  idle / moving_support / supporting / moving_done / moving_run / holding / stopped / error / offline
  /arm/support, /arm/done, /arm/stop, /arm/home (Trigger)
  /arm/run (mobile_robot_interfaces/ArmRun 액션)  ← 임무 노드 (예전 소켓 'run')
동작 규칙은 arm_server 그대로 (arm_core): 쥐기/열기 점에서 멈추고 1초, 스르르 열기, 경계 거부, 찍어 둔 범위 밖 자세 거부,
부딪힘(컨트롤러의 경로 오차 한계)이면 그 자리에 멈춤(힘 유지), home 이면 힘 OFF.
"""
import json
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from mobile_robot_arm import arm_core as core
from mobile_robot_arm.arm_bridge import SAY, arm_event
from mobile_robot_arm.arm_sense import JointReader

OFFLINE_SEC = 1.0
CODE_OK, CODE_PATH, CODE_GOAL = 0, -4, -5       # FollowJointTrajectory.Result error_code


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        p = self.declare_parameter
        self.seq_name = p('seq', 'cycle').value
        self.support_end = int(p('support_end', 6).value)
        self.speed = float(p('speed', 1.5).value)
        self.release_at_home = bool(p('release_at_home', True).value)
        ctrl = p('controller', '/arm_controller/follow_joint_trajectory').value

        cb = ReentrantCallbackGroup()
        self.reader = JointReader(self)
        self.torque = None                                # 모든 모터 힘 ON 인가 (dxl_state), 모르면 None
        from dynamixel_interfaces.msg import DynamixelState
        self.create_subscription(DynamixelState, '/dynamixel_hardware_interface/dxl_state', self.on_dxl, 10)
        from control_msgs.action import FollowJointTrajectory
        self.FJT = FollowJointTrajectory
        self.jtc = ActionClient(self, FollowJointTrajectory, ctrl, callback_group=cb)
        self.cli_torque = self.create_client(SetBool, '/dynamixel_hardware_interface/set_dxl_torque', callback_group=cb)

        self.pub_state = self.create_publisher(String, '/arm/state', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        for name in ('support', 'done', 'stop', 'home'):
            self.create_service(Trigger, f'/arm/{name}', self._srv(name), callback_group=cb)
        from mobile_robot_interfaces.action import ArmRun
        self.ArmRun = ArmRun
        ActionServer(self, ArmRun, '/arm/run', execute_callback=self.on_run, goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=self.on_run_cancel, callback_group=cb)

        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.state, self.msg, self.last_pub = 'offline', '', None
        self.resume = None                                 # 처음 연결 / 다시 연결 때 정할 상태
        self.grip_cmd = None                               # 마지막으로 보낸 그리퍼 목표 (≤ 10.5 = 꽉 쥐는 중)
        self.hold_q = None
        self.kind = 'tray'
        self.worker = None
        self.goal = None                                   # 지금 컨트롤러에 보낸 목표 (멈출 때 취소)
        self.off_since, self.off_told = None, False
        self.create_timer(0.1, self.tick, callback_group=cb)
        self.get_logger().info(f'arm_node 시작 (ros2_control, 경로 "{self.seq_name}" 받쳐줘 1~{self.support_end}번, 속도 x{self.speed})')

    # ---------- 상태 ----------
    def set(self, state, msg=''):
        if state != self.state or msg:
            self.get_logger().info(f'팔 상태: {self.state} → {state} {msg}'.rstrip())
        self.state, self.msg = state, msg

    def event(self, icon, text):
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': 'arm'}, ensure_ascii=False)))

    def on_dxl(self, m):
        self.torque = bool(m.torque_state) and all(m.torque_state)

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def tick(self):
        fresh = self.reader.fresh()
        if not fresh and not self.busy() and self.state != 'offline':
            self.resume = 'idle' if self.state == 'idle' else 'stopped'
            self.set('offline', '팔 상태가 안 옴 (arm_control 켜졌나, USB·12V)')
        if fresh and self.state == 'offline':
            self.on_connect()
        self.pub_state.publish(String(data=self.state))
        if self.state == 'offline':
            self.off_since = self.off_since or time.time()
            if time.time() - self.off_since > 5.0 and not self.off_told:
                self.event('⚠️', '팔 연결 안 됨 (arm_control·USB·12V 확인)')
                self.off_told = True
        else:
            self.off_since, self.off_told = None, False
        if self.state != self.last_pub:
            ev = arm_event(self.last_pub, self.state)
            if ev:
                self.event(*ev)
            self.last_pub = self.state

    def on_connect(self):
        """처음 (또는 다시) 팔 값이 들어옴: home 이면 힘 OFF → idle, 아니면 그 자리에서 힘 유지 → stopped."""
        d = core.load()
        q = self.reader.pose()
        if self.resume in (None, 'idle') and core.at_home(q, d):
            if self.release_at_home and self.torque:
                self.torque_set(False)
            self.set('idle', '팔 연결됨')
        else:
            held = q['gripper'] < core.GRIP_OPEN - 4
            self.grip_cmd = core.GRIP_FIRM if held else None
            self.set('stopped', '켤 때 home 이 아님 → 힘 유지. "핑키야, 제자리로 가"')
        self.resume = None

    # ---------- 힘 ----------
    def torque_set(self, on, timeout=3.0):
        if not self.cli_torque.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('set_dxl_torque 서비스 없음')
            return False
        fut = self.cli_torque.call_async(SetBool.Request(data=on))
        t_end = time.time() + timeout
        while not fut.done() and time.time() < t_end:
            time.sleep(0.02)
        while time.time() < t_end and self.torque is not on:       # dxl_state 로 실제로 바뀌었나
            time.sleep(0.02)
        ok = self.torque is on
        self.get_logger().info(f'팔 힘 {"ON" if on else "OFF"}: {"확인" if ok else "확인 못 함"}')
        return ok

    def ensure_torque(self):
        """움직이기 전 힘 켜기. 켜기 전에 컨트롤러 목표를 지금 자세로 (손으로 옮긴 뒤 켜도 예전 목표로 튀지 않게)."""
        if self.torque:
            return True
        q = self.reader.pose()
        if q is None:
            return False
        self.send_traj([(q, 0.2)], hold_only=True)
        return self.torque_set(True)

    # ---------- 컨트롤러에 보내기 ----------
    def send_traj(self, seg, gripper_only=False, hold_only=False):
        """seg = [(LeRobot 자세 dict, 도착 s)]. (성공?, 이유). 멈춤이면 목표 취소 → 컨트롤러가 그 자리에 세움."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        if not self.jtc.wait_for_server(timeout_sec=2.0):
            return False, 'arm_controller 없음 (arm_control motion:=true)'
        goal = self.FJT.Goal()
        names = ['gripper_joint_1'] if gripper_only else core.NAMES
        goal.trajectory.joint_names = names
        pts = list(seg)
        if not gripper_only and not hold_only and core.firm(pts[0][0]):
            cur = self.reader.pose()                        # 꽉 쥐는 구간: 출발 순간부터 그리퍼 = 꽉 (보간하면 힘이 빠짐)
            if cur is not None:
                pts = [(dict(cur, gripper=pts[0][0]['gripper']), 0.0)] + pts
                pts = [(q, t + 0.05) for q, t in pts]
        for q, t in pts:
            pos = [core.to_rad(q)[-1]] if gripper_only else core.to_rad(q)
            pt = JointTrajectoryPoint(positions=pos, velocities=[0.0] * len(pos))
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(pt)
        fut = self.jtc.send_goal_async(goal)
        t_end = time.time() + 3.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.01)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            return False, 'arm_controller 가 목표를 거절'
        self.goal = gh
        res = gh.get_result_async()
        while not res.done():
            if self.stop_evt.is_set():
                gh.cancel_goal_async()
                t_end = time.time() + 2.0
                while not res.done() and time.time() < t_end:
                    time.sleep(0.01)
                self.goal = None
                return False, ''
            time.sleep(0.01)
        self.goal = None
        r = res.result().result
        if r.error_code == CODE_OK:
            return True, ''
        if r.error_code == CODE_GOAL:                      # 끝에서 처짐만큼 덜 감 (경로 중엔 정상이었음) → 도착으로 봄
            self.get_logger().warn(f'도착 허용 밖이지만 계속: {r.error_string}')
            return True, ''
        if r.error_code == CODE_PATH:
            return False, '움직이다 무언가에 걸려 멈췄어요'
        return False, f'컨트롤러 오류 {r.error_code} {r.error_string}'

    # ---------- 실행 ----------
    def run_path(self, path, moving, after):
        """경로를 끝까지. 끝난 상태와 이유를 돌려줌. 어디서 멈춰도 힘은 유지."""
        self.stop_evt.clear()
        self.set(moving)
        cur = self.reader.pose()
        if cur is None:
            self.set('error', '팔 상태가 안 옴')
            return self.state, self.msg
        if not self.ensure_torque():
            self.set('error', '팔 힘을 켜지 못함')
            return self.state, self.msg
        prev = cur
        for i, step in enumerate(core.plan(cur, path, self.grip_cmd, self.speed), 1):
            if self.stop_evt.is_set():
                self.set('stopped', f'{moving} 멈춤')
                return self.state, self.msg
            if step[0] == 'traj':
                for q, _ in step[1]:
                    bad = core.wrap_risk(prev, q)
                    if bad:                                   # 경계를 넘어 한 바퀴 돌 위험 → 움직이지 않음
                        self.get_logger().error('이동 거부 (한 바퀴 돌 위험): ' + ' / '.join(bad))
                        self.set('stopped', '관절이 경계를 넘어가 있음: 손으로 돌려 놓아야 함')
                        return self.state, self.msg
                    prev = q
                ok, why = self.send_traj(step[1])
                if ok:
                    self.grip_cmd = step[1][-1][0]['gripper']
            elif step[0] == 'grip':
                q, sec = step[1], step[2]
                ok, why = self.send_traj([(q, max(0.05, sec))], gripper_only=True)
                if ok:
                    self.grip_cmd = q['gripper']
            else:                                             # wait
                t_end = time.time() + step[1]
                while time.time() < t_end and not self.stop_evt.is_set():
                    time.sleep(0.02)
                ok, why = True, ''
            if not ok:
                self.set('stopped', why or f'{moving} 멈춤')
                return self.state, self.msg
        self.hold_q = path[-1][0] if path else self.hold_q
        if after == 'idle' and self.release_at_home and core.at_home(self.reader.pose() or path[-1][0], core.load()):
            self.torque_set(False)
        self.set(after)
        return self.state, self.msg

    def begin(self, cmd, req=None):
        """명령 확인 (arm_server.handle 과 같은 규칙). (path, moving, after) 또는 (None, 거절 이유)."""
        req = req or {}
        if self.state == 'offline':
            return None, '팔이 연결되지 않음 (arm_control·USB·12V 확인)'
        if self.busy():
            return None, '아직 움직이는 중'
        d = core.load()
        if cmd in ('support', 'done') and self.state in ('stopped', 'error') and self.kind == 'run':
            return None, '가져와줘 하다 멈춘 상태: "됐어"로 공구부터 정리 (임무 노드)'
        if cmd in ('support', 'done'):
            pts = d.get(self.seq_name) or []
            if not 1 <= self.support_end < len(pts):
                return None, f'받쳐줘 경로 "{self.seq_name}" 가 없거나 짧음'
            full = core.build(pts)
            if cmd == 'support':
                if self.state not in ('idle', 'stopped', 'error'):
                    return None, f'지금({self.state})은 받쳐줘를 할 수 없음'
                return (full[:self.support_end], 'moving_support', 'supporting'), ''
            if self.state not in ('supporting', 'stopped', 'error'):
                return None, f'지금({self.state})은 됐어를 할 수 없음'
            return (full[self.support_end:], 'moving_done', 'idle'), ''
        cur = self.reader.pose()
        if cmd == 'home':
            if self.state == 'supporting':
                return (core.build(d[self.seq_name])[self.support_end:], 'moving_done', 'idle'), ''
            if self.state not in ('idle', 'holding', 'stopped', 'error'):
                return None, f'지금({self.state})은 돌아갈 수 없음'
            path, err = core.home_path(d, cur, self.grip_cmd, self.seq_name, self.support_end)
            if err == 'already':
                if self.state != 'idle':
                    if self.release_at_home:
                        self.torque_set(False)
                    self.set('idle')
                return None, 'already'
            if err:
                return None, err
            return (path, 'moving_run', 'idle'), ''
        # run
        if self.state not in ('idle', 'holding', 'stopped', 'error'):
            return None, f'지금({self.state})은 경로를 실행할 수 없음'
        after = req.get('after') or 'holding'
        if after not in ('holding', 'idle'):
            return None, f'after 는 holding 또는 idle: {after}'
        if req.get('open_here'):
            if self.state != 'holding' or self.hold_q is None:
                return None, f'지금({self.state})은 그 자리에서 열 수 없음'
            path = [(dict(self.hold_q, gripper=core.GRIP_OPEN), True)]
        elif req.get('waypoints'):
            path, err = core.direct_path(d, cur, req['waypoints'], self.grip_cmd if self.grip_cmd is not None else cur['gripper'])
            if err:
                return None, err
        else:
            name = req.get('seq', '')
            path = core.load_path(d, name, req.get('reverse', False), holding=self.state == 'holding')
            if path is None:
                return None, f'저장된 경로 없음: {name} (tray_teach.py teach {name})'
            path = path[max(0, int(req.get('start', 1)) - 1):]
        bad = core.check_limits(path)
        if bad:
            return None, '경계(±98.5) 밖 자세: ' + ', '.join(bad)
        return (path, 'moving_run', after), ''

    # ---------- 서비스·액션 ----------
    def _srv(self, cmd):
        def cb(req, res):
            if cmd == 'stop':
                if self.busy():
                    self.stop_evt.set()
                    res.success, res.message = True, '멈추는 중'
                else:
                    res.success, res.message = True, '움직이는 중이 아님'
                return res
            with self.lock:
                job, why = self.begin(cmd)
                if job is not None:
                    self.kind = 'tray' if cmd in ('support', 'done') else 'run'
                    self.worker = threading.Thread(target=self.run_path, args=job, daemon=True)
                    self.set(job[1])
                    self.worker.start()
            if job is None and why != 'already':
                self.get_logger().warn(f'{cmd} 거절 [{self.state}] {why}')
                self.pub_say.publish(String(data=SAY.get(self.state, '지금은 할 수 없어요.')))
            res.success = job is not None or why == 'already'
            res.message = f'{self.state} {why or "시작"}'.strip()
            return res
        return cb

    def on_run_cancel(self, goal_handle):
        self.stop_evt.set()
        return CancelResponse.ACCEPT

    def on_run(self, gh):
        g = gh.request
        req = {'seq': g.seq, 'reverse': g.reverse, 'start': g.start, 'after': g.after, 'open_here': g.open_here,
               'waypoints': [({m: float(v) for m, v in zip(core.ARM, w.q)}, core.sanitize(float(w.gripper)), w.slow)
                             for w in g.waypoints]}
        result = self.ArmRun.Result()
        with self.lock:
            job, why = self.begin('run', req)
            if job is not None:
                self.kind = 'run'
                self.worker = threading.current_thread()
                self.set(job[1])
        if job is None:
            self.get_logger().warn(f'run 거절 [{self.state}] {why}')
            result.ok, result.state, result.message = False, self.state, why
            gh.abort()
            return result
        fb = self.ArmRun.Feedback()
        fb.state = job[1]
        gh.publish_feedback(fb)
        state, msg = self.run_path(*job)
        self.worker = None
        result.ok, result.state, result.message = state == job[2], state, msg
        if gh.is_cancel_requested:
            gh.canceled()
        elif result.ok:
            gh.succeed()
        else:
            gh.abort()
        return result

    def shutdown(self):
        """끌 때: 움직이면 멈추고, home 이면 힘 OFF, 아니면 힘 유지 (드라이버 패치가 꺼져도 힘을 유지)."""
        self.stop_evt.set()
        q = self.reader.pose()
        if q is not None and core.at_home(q, core.load()) and self.torque:
            self.torque_set(False, timeout=1.5)


def main():
    # Ctrl+C 를 직접 받음: rclpy 기본 처리는 신호가 오면 바로 ROS 를 닫아서 'home 이면 힘 OFF' 를 못 함
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ArmNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            t = threading.Thread(target=node.shutdown, daemon=True)
            t.start()
            end = time.time() + 2.0
            while t.is_alive() and time.time() < end and rclpy.ok():
                ex.spin_once(timeout_sec=0.05)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
