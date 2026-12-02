"""바퀴 명령 교통정리 노드 (twist_mux 역할). 여러 노드의 바퀴 명령 중 하나만 /cmd_vel 로 보낸다.

입력 (geometry_msgs/Twist)          우선순위  팔 작업 중
  /cmd_vel_teleop   수동조작           100      통과
  /cmd_vel_mission  임무 (가져와줘 회전)  80      통과
  /cmd_vel_follow   다가가기 (이리 와)    50      막음
  /cmd_vel_nav      Nav2 (○○로 가)       10      막음
잠금
  /robot/stop_lock (std_msgs/Bool, 마지막 값 유지)  true 면 전부 막음. command_node 가 "멈춰"에 켜고, 이동 명령에 끔
  /arm/state       (std_msgs/String)                팔이 작업 중이면 다가가기·Nav2 를 막음 (2초 넘게 안 오면 무시)
출력
  /cmd_vel           빅핑키로
  /cmd_vel_mux/active (std_msgs/String)  지금 통과 중인 입력 (확인용)

표준 twist_mux 대신 직접 만든 이유: Jazzy 의 twist_mux 는 TwistStamped 출력 설정을 따로 맞춰야 하고,
팔 상태(/arm/state)로 막는 기능이 없어서. 규칙은 twist_mux 와 같다.
"""
import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from .mux_core import Mux, Source, blocked_text

ARM_BUSY = ('moving_support', 'supporting', 'moving_done', 'moving_run', 'holding', 'tracking', 'stopped', 'error')
ARM_MOVING = ('moving_support', 'moving_done', 'moving_run', 'tracking')   # 팔이 실제로 움직이는 중 → 바퀴 전부 0


class CmdVelMux(Node):
    def __init__(self):
        super().__init__('cmd_vel_mux')
        p = self.declare_parameter
        timeout = p('timeout', 0.5).value
        self.arm_timeout = p('arm_state_timeout', 2.0).value
        out = p('output', '/cmd_vel').value
        srcs = [  # (이름, 토픽, 우선순위, 팔 작업 중 막기)
            ('teleop', '/cmd_vel_teleop', 100, False),
            ('mission', '/cmd_vel_mission', 80, False),
            ('follow', '/cmd_vel_follow', 50, True),
            ('nav', '/cmd_vel_nav', 10, True),
        ]
        self.mux = Mux([Source(n, pr, timeout, arm) for n, _, pr, arm in srcs])
        for name, topic, _, _ in srcs:
            self.create_subscription(Twist, topic, lambda m, n=name: self.on_cmd(n, m), 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/robot/stop_lock', self.on_lock, latched)
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        self.arm_state, self.arm_t = '', 0.0

        self.pub = self.create_publisher(Twist, out, 10)
        self.pub_active = self.create_publisher(String, '/cmd_vel_mux/active', 10)
        self.create_timer(0.05, self.tick)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.last_report = None
        self.last_blocked = ''
        self.get_logger().info(f'cmd_vel_mux 시작 → {out}')

    def event(self, icon, text):
        """터미널 한 줄 사건 (event_console 이 찍음)."""
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': self.get_name()},
                                                      ensure_ascii=False)))

    def on_cmd(self, name, m):
        self.mux.feed(name, m.linear.x, m.angular.z, time.time())

    def on_lock(self, m):
        if m.data != self.mux.stop_lock:
            self.get_logger().info('멈춤 잠금 ON: 바퀴 명령 전부 막음' if m.data else '멈춤 잠금 OFF')
            self.event('🛑', '멈춤: 바퀴 잠금') if m.data else self.event('▶️', '바퀴 잠금 풀림')
        self.mux.stop_lock = m.data

    def on_arm(self, m):
        self.arm_state, self.arm_t = m.data, time.time()

    def tick(self):
        now = time.time()
        fresh = now - self.arm_t < self.arm_timeout
        self.mux.arm_lock = fresh and self.arm_state in ARM_BUSY
        self.mux.arm_moving = fresh and self.arm_state in ARM_MOVING
        cmd, active, reason = self.mux.select(now)
        if cmd is not None:
            t = Twist()
            t.linear.x, t.angular.z = cmd
            self.pub.publish(t)
        report = f'{active or "-"} {reason}'.strip()
        if report != self.last_report:
            self.get_logger().info(f'통과: {report}')
            self.last_report = report
            b = blocked_text(reason)
            if b and b != self.last_blocked:          # 막힘은 숨기지 않고 터미널에 한 줄 (바뀔 때만)
                self.event('🚧', b)
            self.last_blocked = b
        self.pub_active.publish(String(data=report))

    def destroy_node(self):
        try:
            self.pub.publish(Twist())      # 꺼질 때 정지 한 번 (Ctrl+C 로 ROS 가 먼저 닫혔으면 못 보냄 → 무시)
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
