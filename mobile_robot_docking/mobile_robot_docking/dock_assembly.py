"""조립대 도킹 한 번 (12-14 D101·D103, 12-15 D104): 천장 id0 정렬 → 곧게 전진해 테이블 아래 id10 잡기
→ 중간점(줄 기록)에서 멈춘 채 옆·방향을 다 맞춤 → 거의 직진(조향 1.5°)으로 들어감 → 확인, 틀어졌으면 중간점까지 빠졌다 다시.
D103: 최종 단계를 Nav2 연속 제어 대신 예전 팀 프로젝트(ros-repo-2) 줄 방식으로 — 연속 제어가 들어가며 몸을 틀어 위를 보는 카메라에서 마커가 빠짐.
D104: 줄 시작점을 '처음 잡힌 자리' 대신 기록한 중간점으로 (dock_record_lane) — 테이블 아래에서 옆을 고치면 몸을 틀어 비빔. 독립 검토 2건 같음.

  ros2 run mobile_robot_docking dock_assembly                  # 시작점(천장 마커가 보이는 곳)에 두고
  ros2 run mobile_robot_docking dock_assembly --ros-args -p skip_align:=true   # 정렬 건너뛰기

천장 정렬만 Nav2 docking_server(/dock_robot 액션, dock_id assembly_align)가 하고, 나머지(전진·중간점·직진·확인)는 이 노드가 odom 으로.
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
    def __init__(self, name='dock_assembly'):
        super().__init__(name)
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
        # D104 중간점: 넓은 곳에서 멈춘 채 옆·방향을 다 맞추고 테이블 아래로는 거의 직진만
        self.lane_file = p('lane_file', '').value              # 비면 ~/dock_snaps/dock_lane_assembly.json → 저장소 data/
        self.mid_tol_xy = p('mid_tol_xy', 0.003).value
        self.mid_tol_yaw = math.radians(p('mid_tol_yaw_deg', 0.3).value)
        self.entry_steer = p('entry_steer_deg', 1.5).value      # 들어갈 때 조향 한도 (D103 은 6°)
        self.end_turn_max = math.radians(p('end_turn_max_deg', 1.0).value)   # 끝에서 제자리로 고쳐도 되는 각 (넘으면 중간점으로)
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

    # ---------- 줄 도킹 (D103: ros-repo-2 방식, 독립 검토 2건 같음) ----------
    def odom_se2(self):
        o = self.odom
        if o is None:
            return None
        p, q = o.pose.pose.position, o.pose.pose.orientation
        return dc.se2(p.x, p.y, dc.q_yaw(np.array([q.x, q.y, q.z, q.w])))

    def measure_table(self, frames=15, timeout=3.0):
        """멈춘 채 테이블 마커를 여러 장 → 중앙값 → 가르친 최종 자리의 odom 자세 (없으면 None)."""
        self.stop_wheels()
        time.sleep(0.3)
        recs, last_t, t_end = [], 0.0, time.time() + timeout
        while len(recs) < frames and time.time() < t_end:
            v = self.fresh('table', since=last_t, age=0.5)
            if v:
                last_t = v[1]
                p, q = pose_tuple(v[0])
                r = quat_to_rpy(q)
                recs.append({'x': p[0], 'y': p[1], 'z': p[2], 'roll': r[0], 'pitch': r[1], 'yaw': r[2]})
            time.sleep(0.02)
        if len(recs) < max(3, frames // 2):
            return None
        med = dc.median_pose(recs)
        rel = dc.dock_error(dc.marker_in_base(med, self.cam, self.cam_q), dc.marker_in_base(self.final_rec, self.cam, self.cam_q))
        return dc.se2_compose(self.odom_se2(), rel)

    def goal_live(self, goal, alpha=0.15):
        """움직이는 중 새 테이블 사진이 오면 목표를 살짝 고침 (가까워서 믿을 만함, ros-repo-2: 가까울수록 많이 믿음)."""
        v = self.fresh('table', age=0.15)
        if not v or v[1] == getattr(self, '_live_t', None):
            return goal
        self._live_t = v[1]
        p, q = pose_tuple(v[0])
        r = quat_to_rpy(q)
        rec = {'x': p[0], 'y': p[1], 'z': p[2], 'roll': r[0], 'pitch': r[1], 'yaw': r[2]}
        rel = dc.dock_error(dc.marker_in_base(rec, self.cam, self.cam_q), dc.marker_in_base(self.final_rec, self.cam, self.cam_q))
        g2 = dc.se2_compose(self.odom_se2(), rel)
        dth = math.atan2(math.sin(g2[2] - goal[2]), math.cos(g2[2] - goal[2]))
        return dc.se2(goal[0] + alpha * (g2[0] - goal[0]), goal[1] + alpha * (g2[1] - goal[1]), goal[2] + alpha * dth)

    def drive_lane(self, goal, forward=True, stop_at=0.0, max_dist=0.9, live=True, steer_deg=6.0, live_until=0.0, alpha=0.15):
        """줄을 따라 곧게: 앞으로면 남은 거리가 stop_at 이 될 때까지, 뒤로면 남은 거리가 stop_at 이상이 될 때까지.
        D104: steer_deg = 조향 한도, 목표 고침(live)은 남은 거리가 live_until 보다 클 때만 (마지막 구간은 방향 유지만, 검토 2건)."""
        p0 = self.odom_se2()
        while True:
            p = self.odom_se2()
            if math.hypot(p[0] - p0[0], p[1] - p0[1]) > max_dist:
                self.stop_wheels()
                raise RuntimeError(f'{max_dist * 100:.0f} cm 넘게 감 → 멈춤')
            remain, _, _ = dc.lane_offset(p, goal)
            if live and forward and remain > live_until:
                goal = self.goal_live(goal, alpha)
                remain, _, _ = dc.lane_offset(p, goal)
            if (forward and remain <= stop_at) or (not forward and remain >= stop_at):
                self.stop_wheels()
                return goal
            v = self.speed if forward else -self.speed
            if forward and remain < 0.05:
                v = max(0.015, self.speed * remain / 0.05)       # 끝 5 cm 는 천천히
            v, w = dc.lane_cmd(p, goal, v, steer_max_deg=steer_deg)
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.pub_cmd.publish(t)
            time.sleep(0.02)

    def drive_straight(self, dist, heading, max_time=15.0):
        """odom 으로 heading 방향 그대로 dist m (+ 앞 / − 뒤). 중간점에서 비스듬히 옮길 때 (D104)."""
        p0 = self.odom_se2()
        t_end = time.time() + max_time
        while time.time() < t_end:
            p = self.odom_se2()
            done = (p[0] - p0[0]) * math.cos(heading) + (p[1] - p0[1]) * math.sin(heading)
            left = dist - done
            if abs(left) < 0.002 or (dist > 0) != (left > 0):
                break
            e = math.atan2(math.sin(heading - p[2]), math.cos(heading - p[2]))
            t = Twist()
            t.linear.x = math.copysign(max(0.015, min(self.speed, 0.8 * abs(left))), left)
            t.angular.z = max(-0.1, min(0.1, 1.5 * e))
            self.pub_cmd.publish(t)
            time.sleep(0.02)
        self.stop_wheels()

    def load_lane(self):
        """dock_record_lane 기록 → (중간점 s_mid, 최종 마커 기록, 파일). 노트북의 새 기록(~/dock_snaps) 먼저, 없으면 저장소 data/."""
        import json
        import os
        cands = [self.lane_file] if self.lane_file else [os.path.expanduser('~/dock_snaps/dock_lane_assembly.json'), share_data('dock_lane_assembly.json')]
        for f in cands:
            if f and os.path.exists(f):
                d = json.load(open(f))
                if d.get('s_mid') is None:
                    raise RuntimeError(f'{f}: 중간점이 없는 기록 ({d.get("pick", {}).get("why", "")}) → dock_record_lane 다시')
                return float(d['s_mid']), dict(zip(['x', 'y', 'z', 'roll', 'pitch', 'yaw'], d['final_marker'])), f
        raise RuntimeError('줄 기록이 없음 → 먼저 ros2 run mobile_robot_docking dock_record_lane')

    def turn_to(self, heading, tol=math.radians(0.3), timeout=8.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            e = math.atan2(math.sin(heading - self.odom_se2()[2]), math.cos(heading - self.odom_se2()[2]))
            if abs(e) < tol:
                break
            t = Twist()
            t.angular.z = max(-0.2, min(0.2, 1.5 * e))
            if abs(t.angular.z) < 0.05:
                t.angular.z = math.copysign(0.05, e)
            self.pub_cmd.publish(t)
            time.sleep(0.02)
        self.stop_wheels()

    def run(self):
        t_end = time.time() + 3.0
        while self.arm is None and time.time() < t_end:
            time.sleep(0.1)
        if self.arm != 'idle':
            log('⛔', f'팔이 idle 이 아님 ({self.arm}) → "핑키야, 제자리로 가" 뒤 다시')
            return False
        self.s_mid, self.final_rec, f = self.load_lane()        # 줄 기록의 최종을 씀 (같은 줄 위의 중간점)
        log('📂', f'줄 기록 {f}: 중간점 = 최종에서 {self.s_mid * 100:.0f} cm 뒤')
        t0 = time.time()
        if not self.skip_align:
            log('🧭', '1/4 천장 마커로 시작점 정렬')
            ok, code = self.dock('assembly_align', 'ceiling', check=False)
            if not ok:
                log('⚠️', f'정렬 실패 (error {code}): 천장 마커가 보이는지')
                return False
        log('➡️', f'2/4 곧게 천천히 전진 ({self.speed:.2f} m/s, 최대 {self.max_fwd * 100:.0f} cm) — 테이블 아래 마커 찾기')
        st, d = self.forward_until_table()
        if st != 'found':
            log('⚠️', f'{d * 100:.0f} cm 가도 테이블 아래 마커가 안 잡힘 → 멈춤')
            return False
        for attempt in range(1, 4):
            goal = self.measure_table()
            if goal is None:
                log('⚠️', '멈춰서 테이블 마커를 못 잼 → 멈춤')
                return False
            goal = self.to_mid(goal, attempt)
            if goal is None:
                return False
            log('🎯', f'4/4 거의 직진으로 들어감 (조향 최대 {self.entry_steer:.1f}°, 마지막 15 cm 는 방향 유지만)')
            self.drive_lane(goal, forward=True, stop_at=0.0, steer_deg=self.entry_steer, live_until=0.15, alpha=0.1)
            fin = self.measure_table()
            if fin is None:
                log('⚠️', '끝에서 마커를 못 잼')
                return False
            fx, fy, fyaw = dc.lane_offset(self.odom_se2(), fin)
            log('📏', f'끝 ({attempt}번째): 앞뒤 {-fx * 100:+.1f} cm, 옆 {fy * 100:+.1f} cm, 각도 {math.degrees(fyaw):+.2f}°')
            if abs(fy) <= self.tol_xy and abs(fyaw) <= self.end_turn_max:
                break
            if attempt == 3:
                log('⚠️', '3번 해도 옆·각도가 남음 → 여기서 끝 (확인 결과를 봄)')
                break
            log('↩️', f'중간점({self.s_mid * 100:.0f} cm 뒤)까지 곧게 빠졌다가 다시')
            self.drive_lane(fin, forward=False, stop_at=self.s_mid, live=False, steer_deg=self.entry_steer)
        if self.tol_yaw * 0.5 < abs(fyaw) <= self.end_turn_max:   # 1° 안만 제자리 (카메라가 13 cm 앞 → 1° 에 2 mm)
            self.turn_to(fin[2])
        if abs(fx) > 0.004:                                        # 앞뒤 마무리 (곧게)
            self.drive_lane(fin, forward=fx > 0, stop_at=0.0, live=False, steer_deg=self.entry_steer)
        fin2 = self.measure_table()
        if fin2 is None:
            log('⚠️', '확인 실패: 마커가 안 보임')
            return False
        fx, fy, fyaw = dc.lane_offset(self.odom_se2(), fin2)
        good = abs(fx) <= self.tol_xy and abs(fy) <= self.tol_xy and abs(fyaw) <= self.tol_yaw
        log('✅' if good else '⚠️', f'도킹 끝 {time.time() - t0:.0f}초 · 가르친 자리에서: 앞뒤 {-fx * 100:+.1f} cm, 옆 {fy * 100:+.1f} cm, '
            f'각도 {math.degrees(fyaw):+.1f}° (목표 ±{self.tol_xy * 100:.0f} cm·±{math.degrees(self.tol_yaw):.0f}°)')
        return good

    def to_mid(self, goal, attempt):
        """중간점으로 가서 멈춘 채 옆·방향을 맞춤 (D104). 돌려줌: 새로 잰 최종 자리(odom) 또는 None."""
        remain, lat, dth = dc.lane_offset(self.odom_se2(), goal)
        log('📏', f'3/4 줄 재기 ({attempt}번째): 남은 {remain * 100:.1f} cm, 옆 {lat * 100:+.1f} cm, 방향 {math.degrees(dth):+.1f}° '
                  f'→ 중간점 {self.s_mid * 100:.0f} cm 뒤')
        if abs(remain - self.s_mid) > 0.01:                       # 넓은 곳이라 조향 6° 로 중간점까지
            self.drive_lane(goal, forward=remain > self.s_mid, stop_at=self.s_mid, live=False)
            goal = self.measure_table()
            if goal is None:
                goal = self.refind()
                if goal is None:
                    return None
        for k in range(1, 6):
            remain, lat, dth = dc.lane_offset(self.odom_se2(), goal)
            if abs(lat) <= self.mid_tol_xy and abs(dth) <= self.mid_tol_yaw:
                log('🧭', f'중간점 맞춤 끝: 남은 {remain * 100:.1f} cm, 옆 {lat * 1000:+.1f} mm, 방향 {math.degrees(dth):+.2f}°')
                return goal
            if abs(lat) > self.mid_tol_xy:
                dh, d = dc.side_fix_plan(lat, remain)
                log('↔️', f'중간점 옆 맞추기 {k}: 옆 {lat * 1000:+.1f} mm → {math.degrees(dh):+.0f}° 로 {d * 100:+.1f} cm')
                self.turn_to(goal[2] + dh)
                self.drive_straight(d, goal[2] + dh)
            self.turn_to(goal[2])
            g2 = self.measure_table()
            if g2 is None:
                g2 = self.refind()
                if g2 is None:
                    return None
            goal = g2
        log('⚠️', '중간점에서 5번 맞춰도 남음 → 멈춤')
        return None

    def refind(self):
        """중간점에서 옮기다 테이블 마커가 화면에서 빠졌으면: 곧게 최대 20 cm 앞으로 가며 다시 찾고 잼."""
        log('🔎', '테이블 마커가 안 보임 → 곧게 앞으로 다시 찾기 (최대 20 cm)')
        mf = self.max_fwd
        self.max_fwd = 0.2
        try:
            st, _ = self.forward_until_table()
        finally:
            self.max_fwd = mf
        if st != 'found':
            log('⚠️', '다시 못 찾음 → 멈춤')
            return None
        return self.measure_table()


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


def share_data(name):
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('mobile_robot_docking') + '/data/' + name
    except Exception:                                    # noqa: BLE001
        return ''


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
