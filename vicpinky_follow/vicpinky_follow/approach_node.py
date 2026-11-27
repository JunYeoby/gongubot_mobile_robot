"""손 든 사람에게 다가간다. 카메라로 방향, 라이다로 거리.

구독  /person/target  (vicpinky_interfaces/PersonTarget)  ← raised_hand_node
      /scan_filtered  (sensor_msgs/LaserScan)              ← 빅핑키 bringup
발행  /cmd_vel        (geometry_msgs/Twist)    dry_run=false 일 때만 (cmd_topic 파라미터로 변경, robot.launch 는 /cmd_vel_follow)
      /follow/cmd_vel_preview                  dry_run=true 일 때 (로봇 안 움직임)
      /follow/state   (std_msgs/String)
      /robot/say      (std_msgs/String)         작업자에게 알릴 말 (예: "작업 중이에요"). 스피커 노드가 생기면 읽어 준다
구독  /arm/state      (std_msgs/String)         ← vicpinky_arm arm_bridge
서비스 /follow/enable (std_srvs/SetBool)        켜기/끄기. 기본은 꺼짐

안전
- 기본 꺼짐 + 기본 dry_run. 둘 다 풀어야 로봇이 움직인다
- 대상이 0.5초 넘게 안 보이면 정지
- 라이다가 0.5초 넘게 안 오면 전진하지 않음 (회전만)
- 앞 통로에 stop_distance보다 가까운 물체가 있으면 전진 정지
- 속도: 멀리서 0.15 m/s, 1.0 m부터 감속해 0.5 m 앞에서 0.05 m/s로 정지, 회전 최대 0.4 rad/s
  (빅핑키 bringup의 가속 제한 0.4 m/s² 도 같이 걸려서 출발·정지가 부드럽다)
- 빅핑키 bringup에 cmd_vel 0.5초 타임아웃이 있어서, 이 노드가 죽어도 로봇은 선다
- 팔이 작업 중(받쳐줘로 트레이를 들고 있거나 떼고·돌려놓는 중)이면 움직이지 않는다
  · 그때 켜기 요청("이리 와")이 오면 거절하고 /robot/say 로 "작업 중"을 알린다
  · 따라가는 중에 팔이 작업을 시작하면 멈추고 꺼진다
  · /arm/state 가 arm_state_timeout 넘게 안 오면 (팔 노드를 안 켰으면) 막지 않는다
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from vicpinky_interfaces.msg import PersonTarget

from .geometry import find_person, front_clearance, scan_to_points


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class ApproachNode(Node):
    def __init__(self):
        super().__init__('approach_node')
        p = self.declare_parameter
        self.dry_run = p('dry_run', True).value
        self.enabled = p('start_enabled', False).value
        self.base_frame = p('base_frame', 'base_link').value
        # 노트북 카메라의 base_link 기준 위치·방향 (빅핑키에 올린 뒤 실측해서 넣기)
        self.cam_x = p('camera_x', 0.0).value
        self.cam_y = p('camera_y', 0.0).value
        self.cam_yaw = math.radians(p('camera_yaw_deg', 0.0).value)
        self.stop_dist = p('stop_distance', 0.5).value        # 사람 앞 정지 거리 [m]
        # 사람에게 다가가는 속도 (SR-17: 1.0 m부터 감속, 0.5 m 정지)
        self.max_lin = p('max_linear', 0.15).value        # 멀리 있을 때 [m/s]
        self.min_lin = p('min_linear', 0.05).value        # 정지 직전 [m/s]
        self.slow_dist = p('slow_distance', 1.0).value    # 이 거리부터 감속 [m]
        self.max_ang = p('max_angular', 0.4).value        # [rad/s]
        self.k_ang = p('k_angular', 1.2).value
        self.turn_first = math.radians(p('turn_first_deg', 20.0).value)  # 이보다 틀어져 있으면 제자리 회전만
        self.timeout = p('timeout', 0.5).value
        scan_topic = p('scan_topic', '/scan_filtered').value
        # 이 상태일 때는 팔이 작업 중이라 주행 금지 (idle, offline 은 허용)
        self.arm_busy_states = set(p('arm_busy_states', ['moving_support', 'supporting', 'moving_done',
                                                         'moving_run', 'holding', 'stopped', 'error']).value)
        self.arm_timeout = p('arm_state_timeout', 2.0).value
        self.arm_state = ''
        self.arm_t = 0.0

        self.target = None
        self.target_t = 0.0
        self.scan = None
        self.scan_t = 0.0
        self.scan_tf = None
        self.state = ''

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(PersonTarget, '/person/target', self.on_target, 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        # 실제 주행 출력 토픽. robot.launch 에서는 /cmd_vel_follow 로 바꿔서 cmd_vel_mux 를 거치게 한다
        cmd_topic = p('cmd_topic', '/cmd_vel').value
        out_topic = '/follow/cmd_vel_preview' if self.dry_run else cmd_topic
        self.pub_cmd = self.create_publisher(Twist, out_topic, 10)
        self.pub_state = self.create_publisher(String, '/follow/state', 10)
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        self.create_service(SetBool, '/follow/enable', self.on_enable)
        self.create_timer(0.1, self.step)
        self.get_logger().info(
            f'출력: {out_topic}  ({"dry_run: 로봇 안 움직임" if self.dry_run else "실제 주행"}), '
            f'{"켜짐" if self.enabled else "꺼짐 — /follow/enable 로 켜기"}')

    # ---------- 입력 ----------
    def on_target(self, msg):
        self.target = msg
        self.target_t = time.time()

    def on_scan(self, msg):
        if self.scan_tf is None:
            try:
                t = self.tf_buf.lookup_transform(self.base_frame, msg.header.frame_id, Time(),
                                                 timeout=Duration(seconds=0.1))
            except Exception as e:
                self.get_logger().warn(f'라이다 TF 없음: {e}', throttle_duration_sec=5.0)
                return
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.scan_tf = (t.transform.translation.x, t.transform.translation.y, yaw)
            self.get_logger().info(f'라이다 위치 (base_link 기준) x={self.scan_tf[0]:.3f} '
                                   f'y={self.scan_tf[1]:.3f} yaw={math.degrees(yaw):.0f}°')
        self.scan = msg
        self.scan_t = time.time()

    def on_arm(self, msg):
        self.arm_state = msg.data
        self.arm_t = time.time()

    def arm_busy(self):
        return time.time() - self.arm_t < self.arm_timeout and self.arm_state in self.arm_busy_states

    def say(self, text):
        self.get_logger().warn(text)
        self.pub_say.publish(String(data=text))

    def on_enable(self, req, res):
        if req.data and self.arm_busy():
            self.say('작업 중이에요. 트레이를 받치고 있어서 지금은 갈 수 없어요. "됐어" 하면 갈게요.')
            res.success = False
            res.message = f'팔 작업 중 ({self.arm_state})'
            return res
        self.enabled = req.data
        if not self.enabled:
            self.publish(0.0, 0.0)
        res.success = True
        res.message = '켜짐' if self.enabled else '꺼짐'
        return res

    # ---------- 제어 ----------
    def publish(self, lin, ang):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.pub_cmd.publish(t)

    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(f'상태: {s}')
        self.state = s
        self.pub_state.publish(String(data=s))

    def step(self):
        now = time.time()
        if not self.enabled:
            self.set_state('OFF')
            return
        if self.arm_busy():
            self.enabled = False
            self.publish(0.0, 0.0)
            self.set_state(f'ARM_BUSY {self.arm_state}')
            self.say('팔 작업을 시작해서 멈출게요.')
            return
        tg = self.target
        if tg is None or not tg.found or now - self.target_t > self.timeout:
            self.set_state('NO_TARGET')
            self.publish(0.0, 0.0)
            return

        ray = self.cam_yaw + tg.bearing          # base_link 기준 카메라→사람 방향
        person = None
        clear = math.inf
        if self.scan is not None and self.scan_tf is not None and now - self.scan_t < self.timeout:
            s = self.scan
            pts = scan_to_points(s.ranges, s.angle_min, s.angle_increment,
                                 s.range_min, s.range_max, self.scan_tf)
            person = find_person(pts, (self.cam_x, self.cam_y), ray)
            clear = front_clearance(pts)

        if person is None:
            # 거리를 모르면 방향만 맞춘다 (책상 테스트도 이 경우)
            ang = clamp(self.k_ang * ray, -self.max_ang, self.max_ang)
            self.set_state(f'TURN_ONLY bearing={math.degrees(ray):+.0f}°')
            self.publish(0.0, ang)
            return

        px, py = person
        dist = math.hypot(px, py)
        heading = math.atan2(py, px)
        ang = clamp(self.k_ang * heading, -self.max_ang, self.max_ang)
        gap = dist - self.stop_dist
        if gap <= 0.0:
            self.set_state(f'ARRIVED dist={dist:.2f}m')
            self.publish(0.0, ang if abs(heading) > math.radians(5) else 0.0)
            return
        if abs(heading) > self.turn_first:
            self.set_state(f'TURN dist={dist:.2f}m heading={math.degrees(heading):+.0f}°')
            self.publish(0.0, ang)
            return
        # 1.0 m 밖: max_linear / 1.0 m ~ 0.5 m: min_linear까지 서서히 감속
        slow_zone = max(self.slow_dist - self.stop_dist, 1e-3)
        lin = self.min_lin + (self.max_lin - self.min_lin) * clamp(gap / slow_zone, 0.0, 1.0)
        # 방향이 틀어져 있을수록 더 천천히 (회전하면서 사람 쪽으로 쏠리지 않게)
        lin *= math.cos(heading)
        if clear < self.stop_dist:
            lin = 0.0                                 # 앞에 다른 물체가 너무 가까움
        self.set_state(f'APPROACH dist={dist:.2f}m heading={math.degrees(heading):+.0f}°')
        self.publish(lin, ang)


def main():
    # 기본 설정이면 Ctrl+C를 누르는 순간 rclpy가 먼저 통신을 끊어 버려서,
    # 마지막 정지 명령이 로봇에 못 간다. 그래서 Ctrl+C를 직접 받아 정지 명령을 보낸 뒤 끈다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.enabled = False
        for _ in range(5):                 # 한 번은 유실될 수 있으니 여러 번
            node.publish(0.0, 0.0)
            time.sleep(0.05)
        node.get_logger().info('정지 명령 보내고 종료')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
