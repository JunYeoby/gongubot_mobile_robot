"""음성 명령 해석 노드. "핑키야, ~" 다음 말을 해석해서 맞는 기능을 부르고, 결과를 말로 알린다.

구독  /voice/command (std_msgs/String)   ← stt_node (호출어 뗀 문장)
발행  /robot/say     (std_msgs/String)   → tts_node
      /command/intent (std_msgs/String)  해석 결과 JSON (확인용)

명령 → 동작 (해석 규칙은 command_rules.py, 나중에 LLM 으로 바꿔도 출력 형식은 같음)
  받쳐줘   → /arm/support        (vicpinky_arm)
  됐어     → /arm/done
  이리 와  → /person/select → /follow/enable true   (vicpinky_perception, vicpinky_follow)
  멈춰     → /follow/enable false + /arm/stop
  ○○로 가  → 아직 맵/장소 등록이 없어서 "갈 수 없어요"라고만 말함 (Nav2 연결 자리)
  그 밖    → "잘 못 알아들었어요"

거절 이유는 각 노드가 직접 /robot/say 로 말한다 (팔 작업 중, 이미 받치는 중 등).
이 노드는 받아들여졌을 때의 대답과, 기능 노드가 꺼져 있을 때만 말한다.
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .command_rules import parse


class CommandNode(Node):
    def __init__(self):
        super().__init__('command_node')
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        self.pub_intent = self.create_publisher(String, '/command/intent', 10)
        self.create_subscription(String, '/voice/command', self.on_command, 10)
        self.cli = {
            'support': self.create_client(Trigger, '/arm/support'),
            'done': self.create_client(Trigger, '/arm/done'),
            'arm_stop': self.create_client(Trigger, '/arm/stop'),
            'select': self.create_client(Trigger, '/person/select'),
            'follow': self.create_client(SetBool, '/follow/enable'),
        }
        self.get_logger().info('command_node 시작: /voice/command 대기')

    # ---------- 공통 ----------
    def say(self, text):
        self.get_logger().info(f'말하기: {text}')
        self.pub_say.publish(String(data=text))

    def call(self, name, req, on_done=None, missing=None):
        """서비스를 비동기로 부른다. 노드가 없으면 missing 문장을 말하고 False."""
        cli = self.cli[name]
        if not cli.service_is_ready():
            self.get_logger().warn(f'{cli.srv_name} 없음')
            if missing:
                self.say(missing)
            return False
        fut = cli.call_async(req)
        if on_done:
            fut.add_done_callback(lambda f: on_done(f.result()))
        return True

    # ---------- 명령 ----------
    def on_command(self, msg):
        intent = parse(msg.data)
        self.get_logger().info(f'"{msg.data}" → {intent}')
        self.pub_intent.publish(String(data=json.dumps(intent, ensure_ascii=False)))
        getattr(self, 'do_' + intent['action'])(intent)

    def do_support(self, _):
        self.call('support', Trigger.Request(), missing='팔이 준비되지 않았어요.',
                  on_done=lambda r: r.success and self.say('네, 트레이 받쳐 드릴게요.'))

    def do_done(self, _):
        self.call('done', Trigger.Request(), missing='팔이 준비되지 않았어요.',
                  on_done=lambda r: r.success and self.say('네, 트레이 정리할게요.'))

    def do_come(self, _):
        def after_select(r):
            if not r.success:
                self.say('사람을 찾을 수 없어요.')
                return
            req = SetBool.Request()
            req.data = True
            # 거절(팔 작업 중)은 approach_node 가 직접 이유를 말한다
            self.call('follow', req, missing='따라가기 기능이 꺼져 있어요.',
                      on_done=lambda r2: r2.success and self.say('네, 손 들어 주신 분께 갈게요.'))
        self.call('select', Trigger.Request(), on_done=after_select, missing='사람 인식 기능이 꺼져 있어요.')

    def do_stop(self, _):
        req = SetBool.Request()
        req.data = False
        self.call('follow', req)
        self.call('arm_stop', Trigger.Request())
        self.say('멈출게요.')

    def do_go(self, intent):
        # TODO: 맵·장소 등록이 생기면 등록된 장소인지 확인 후 Nav2 NavigateToPose
        self.say(f'아직 지도가 없어서 {intent["target"]}(으)로 갈 수 없어요.')

    def do_unknown(self, _):
        self.say('잘 못 알아들었어요. 다시 말씀해 주세요.')


def main():
    rclpy.init()
    node = CommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
