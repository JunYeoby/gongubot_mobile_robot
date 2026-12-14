"""조립대 도킹 한 번 (12-14 D101): 천장 id0 정렬 → 곧게 천천히 전진해 테이블 아래 id10 잡기 → id10 으로 최종 → 확인.

  ros2 run mobile_robot_docking dock_assembly                  # 시작점(천장 마커가 보이는 곳)에 두고
  ros2 run mobile_robot_docking dock_assembly --ros-args -p skip_align:=true   # 정렬 건너뛰기

정렬·최종은 Nav2 docking_server(/dock_robot 액션, dock_id assembly_align·assembly_dock)가 하고, 이 노드는 순서·전진·확인만.
docking_server 는 마커 토픽 하나(/detected_dock_pose)만 받아서, 단계마다 천장(/dock/marker/ceiling)·테이블(/dock/marker/table) 중 하나를 넘겨준다.
안전: 팔이 idle 일 때만 시작, 바퀴는 /cmd_vel_dock (twist_mux, 팔 작업 잠금에 막힘), Ctrl+C = 액션 취소 + 0.
docking_server 가 계산한 도킹 자리(/dock_pose)를 우리 계산과 비교해 5 cm·3° 넘게 다르면 바로 멈춤 (설정 회전 규칙이 틀렸을 때 안전).
"""
import math
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from mobile_robot_docking import dock_core as dc


def log(icon, text):
    print(f'{time.strftime("%H:%M:%S")}  {icon} {text}', flush=True)


def pose_tuple(m):
    p, q = m.pose.position, m.pose.orientation
    return np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])


class DockAssembly(Node):
    def __init__(self):
        super().__init__('dock_assembly')
        p = self.declare_parameter
        self.cam = (p('cam_x', 0.13).value, 0.0, p('cam_z', 0.61).value)
        self.cam_q = dc.camera_quat(p('cam_pitch_deg', 36.0).value)
        fm = list(p('final_marker', default_final_marker()).value)
        self.final_rec = dict(zip(['x', 'y', 'z', 'roll', 'pitch', 'yaw'], fm))
        if not any(fm):
            raise RuntimeError('가르친 최종 자리가 없음 (config/docking_assembly.yaml 의 final_marker)')
        self.speed = p('forward_speed', 0.04).value
        self.max_fwd = p('max_forward', 0.8).value
        self.n_consec = p('n_consec', 5).value
        self.tol_xy = p('tol_xy', 0.01).value
        self.tol_yaw = math.radians(p('tol_yaw_deg', 1.0).value)
        self.skip_align = p('skip_align', False).value
        self.check_xy, self.check_yaw = 0.05, math.radians(3.0)   # 12-14 실기: 2.2 cm·0.0° (필터·시각 차이) → 위치는 넉넉히, 각도로 규칙 확인

        self.lock = threading.Lock()
        self.last = {'ceiling': None, 'table': None}     # (msg, 받은 시각)
        self.stage = ''
        self.odom = None
        self.arm = None
        self.dock_pose_msg = None
        self.create_subscription(PoseStamped, '/dock/marker/ceiling', lambda m: self.on_marker('ceiling', m), 10)
        self.create_subscription(PoseStamped, '/dock/marker/table', lambda m: self.on_marker('table', m), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        self.create_subscription(PoseStamped, '/dock_pose', self.on_dock_pose, 10)
        self.pub_det = self.create_publisher(PoseStamped, '/detected_dock_pose', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_dock', 10)
        from nav2_msgs.action import DockRobot
        self.DockRobot = DockRobot
        self.ac = ActionClient(self, DockRobot, '/dock_robot')
        self.goal = None

    # ---------- 받기 ----------
    def on_marker(self, which, m):
        with self.lock:
            self.last[which] = (m, time.time())
            forward = which == self.stage
        if forward:                                       # 지금 단계의 마커만 도킹 서버로
            self.pub_det.publish(m)                       # 시각은 그대로 (노트북 카메라 시계 = odom_local TF 시계, D102)

    def on_odom(self, m):
        self.odom = m

    def on_arm(self, m):
        self.arm = m.data

    def on_dock_pose(self, m):
        self.dock_pose_msg = m

    def fresh(self, which, since=None, age=0.3):
        with self.lock:
            v = self.last[which]
        if v is None:
            return None
        if time.time() - v[1] > age or (since is not None and v[1] <= since):
            return None
        return v

    # ---------- 계산 ----------
    def marker_base(self, msg):
        p, q = pose_tuple(msg)
        rpy = quat_to_rpy(q)
        rec = {'x': p[0], 'y': p[1], 'z': p[2], 'roll': rpy[0], 'pitch': rpy[1], 'yaw': rpy[2]}
        return dc.marker_in_base(rec, self.cam, self.cam_q)

    def odom_pose(self):
        o = self.odom
        if o is None:
            return None
        p, q = o.pose.pose.position, o.pose.pose.orientation
        return np.array([p.x, p.y, 0.0]), np.array([q.x, q.y, q.z, q.w])

    def expected_dock(self, msg):
        """우리 계산의 도킹 자리 (odom 기준 x, y, yaw)."""
        op = self.odom_pose()
        if op is None:
            return None
        pb, qb = self.marker_base(msg)
        pw = dc.q_rot(op[1], pb) + op[0]
        qw = dc.q_mul(op[1], qb)
        prm = dc.dock_params(self.final_rec, self.cam, self.cam_q)
        return dc.nav2_refined(pw, qw, prm)

    # ---------- 동작 ----------
    def stop_wheels(self):
        for _ in range(5):
            self.pub_cmd.publish(Twist())
            time.sleep(0.02)

    def dock(self, dock_id, stage, check):
        with self.lock:
            self.stage = stage
        if not self.ac.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('도킹 서버(/dock_robot)가 없음: docking.launch 를 켰는지')
        g = self.DockRobot.Goal()
        g.use_dock_id = True
        g.dock_id = dock_id
        g.navigate_to_staging_pose = False
        self.dock_pose_msg = None
        fut = self.ac.send_goal_async(g)
        while not fut.done():
            time.sleep(0.05)
        self.goal = fut.result()
        if not self.goal.accepted:
            raise RuntimeError(f'{dock_id} 거절됨')
        res = self.goal.get_result_async()
        checked = False
        while not res.done():
            time.sleep(0.05)
            m = self.dock_pose_msg
            if check and m is not None and not checked:
                v = self.fresh('table', age=0.5)
                exp = self.expected_dock(v[0]) if v else None
                if exp is not None:
                    _, q = pose_tuple(m)
                    dx, dy = m.pose.position.x - exp[0], m.pose.position.y - exp[1]
                    dyaw = math.atan2(math.sin(dc.q_yaw(q) - exp[2]), math.cos(dc.q_yaw(q) - exp[2]))
                    checked = True
                    log('🧮', f'도킹 서버 계산 vs 우리 계산: {math.hypot(dx, dy) * 100:.1f} cm, {math.degrees(dyaw):+.1f}°')
                    if math.hypot(dx, dy) > self.check_xy or abs(dyaw) > self.check_yaw:
                        self.cancel()
                        raise RuntimeError('도킹 자리 계산이 서로 다름 → 멈춤 (설정 회전 규칙 확인 필요)')
        r = res.result().result
        self.goal = None
        return bool(r.success), int(r.error_code)

    def cancel(self):
        if self.goal is not None:
            self.goal.cancel_goal_async()
        self.stop_wheels()

    def forward_until_table(self):
        with self.lock:
            self.stage = 'table'
        gate = dc.ForwardGate(self.n_consec, self.max_fwd)
        op0 = self.odom_pose()
        if op0 is None:
            raise RuntimeError('/odom 이 안 옴 (빅핑키 bringup 확인)')
        while True:
            op = self.odom_pose()
            travelled = float(np.linalg.norm((op[0] - op0[0])[:2]))
            with self.lock:
                v = self.last['table']
            st = gate.update(time.time(), v[1] if v else None, travelled)
            if st != 'go':
                self.stop_wheels()
                return st, travelled
            t = Twist()
            t.linear.x = self.speed
            self.pub_cmd.publish(t)
            time.sleep(0.02)                                # 50 Hz 로 봄 (세는 건 새 사진이 올 때만)

    def verify(self, sec=1.0):
        xs = []
        t_end = time.time() + sec
        last_t = 0.0
        while time.time() < t_end:
            v = self.fresh('table', since=last_t, age=0.5)
            if v:
                last_t = v[1]
                xs.append(dc.dock_error(self.marker_base(v[0]), dc.marker_in_base(self.final_rec, self.cam, self.cam_q)))
            time.sleep(0.03)
        if not xs:
            return None
        return tuple(float(np.mean([x[i] for x in xs])) for i in range(3))

    def run(self):
        t_end = time.time() + 3.0
        while self.arm is None and time.time() < t_end:
            time.sleep(0.1)
        if self.arm != 'idle':
            log('⛔', f'팔이 idle 이 아님 ({self.arm}) → "핑키야, 제자리로 가" 뒤 다시')
            return False
        t0 = time.time()
        if not self.skip_align:
            log('🧭', '1/3 천장 마커로 시작점 정렬')
            ok, code = self.dock('assembly_align', 'ceiling', check=False)
            if not ok:
                log('⚠️', f'정렬 실패 (error {code}): 천장 마커가 보이는지')
                return False
        log('➡️', f'2/3 곧게 천천히 전진 ({self.speed:.2f} m/s, 최대 {self.max_fwd * 100:.0f} cm) — 테이블 아래 마커 찾기')
        st, d = self.forward_until_table()
        if st != 'found':
            log('⚠️', f'{d * 100:.0f} cm 가도 테이블 아래 마커가 안 잡힘 → 멈춤')
            return False
        log('👀', f'테이블 아래 마커 잡음 ({d * 100:.0f} cm 전진)')
        log('🎯', '3/3 테이블 아래 마커로 최종 맞춤')
        ok, code = self.dock('assembly_dock', 'table', check=True)
        err = self.verify()
        if err is None:
            log('⚠️', '확인 실패: 마커가 안 보임')
            return False
        fx, fy, fyaw = err
        good = math.hypot(fx, fy) <= self.tol_xy * math.sqrt(2) and abs(fx) <= self.tol_xy and abs(fy) <= self.tol_xy \
            and abs(fyaw) <= self.tol_yaw
        log('✅' if good else '⚠️', f'도킹 {"끝" if ok else "서버 실패"} {time.time() - t0:.0f}초 · 가르친 자리까지: 앞 {fx * 100:+.1f} cm, '
            f'왼쪽 {fy * 100:+.1f} cm, 각도 {math.degrees(fyaw):+.1f}° (목표 ±{self.tol_xy * 100:.0f} cm·±{math.degrees(self.tol_yaw):.0f}°)')
        return good


def restamp(m, odom):
    """도킹 서버로 넘길 마커 자세의 시각을 '마지막으로 받은 바퀴 위치(odom) 시각'보다 늦지 않게 (12-14 실기).
    빅핑키 odom TF 가 와이파이로 0.1~0.25초 늦게 와서, 사진 시각의 TF 를 찾던 도킹 서버가 'extrapolation into the future' 로 포기함
    (Nav2 docking_server 엔 기다려 주는 설정이 없음). 4 cm/s 에서 0.1초 = 4 mm, 멈춘 최종 자리에선 0."""
    if odom is None:
        return m
    t_m = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    t_o = odom.header.stamp.sec + odom.header.stamp.nanosec * 1e-9
    if t_m <= t_o:
        return m
    out = PoseStamped()
    out.header.frame_id = m.header.frame_id
    out.header.stamp = odom.header.stamp
    out.pose = m.pose
    return out


def default_final_marker():
    """설치된 config/docking_assembly.yaml 의 dock_assembly.final_marker (dock_make_config 가 씀). 없으면 0."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        d = yaml.safe_load(open(get_package_share_directory('mobile_robot_docking') + '/config/docking_assembly.yaml'))
        return [float(v) for v in d['dock_assembly']['ros__parameters']['final_marker']]
    except Exception:                                    # noqa: BLE001
        return [0.0] * 6


def quat_to_rpy(q):
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 를 우리가 받아 취소·0 을 보냄
    node = DockAssembly()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        log('🛑', '멈춤 (Ctrl+C)')
        node.cancel()
    except Exception as e:                                 # noqa: BLE001 — 무엇이든 바퀴는 세움
        log('⛔', str(e))
        node.cancel()
    finally:
        node.stop_wheels()
        ex.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
