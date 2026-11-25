"""마이크로 들은 한국어를 텍스트로 바꾼다.

/voice/text     : 들린 문장 전부 (디버깅용)
/voice/command  : 호출어("핑키야")를 들은 명령만, 호출어는 뗀 문장
"""
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .stt_core import DEFAULT_PROMPT, Recorder, Transcriber, WakeGate


class SttNode(Node):
    def __init__(self):
        super().__init__('stt_node')
        p = self.declare_parameter
        model = p('model', 'small').value
        device = p('device', 'cpu').value
        self.require_wake = p('require_wake', True).value
        wake_window = p('wake_window', 5.0).value
        mic = p('mic_device', -1).value
        prompt = p('prompt', DEFAULT_PROMPT).value
        start_ratio = p('start_ratio', 3.0).value
        silence_sec = p('silence_sec', 0.8).value
        max_sec = p('max_sec', 8.0).value

        self.pub_text = self.create_publisher(String, '/voice/text', 10)
        self.pub_cmd = self.create_publisher(String, '/voice/command', 10)
        self.gate = WakeGate(window=wake_window)

        self.get_logger().info(f'Whisper 모델 불러오는 중: {model}')
        self.stt = Transcriber(model=model, device=device, prompt=prompt)
        self.rec = Recorder(device=None if mic < 0 else mic, start_ratio=start_ratio,
                            silence_sec=silence_sec, max_sec=max_sec)
        th = self.rec.calibrate()
        self.get_logger().info(f'시작 기준 RMS = {th:.4f}. 듣는 중...')

        self._stop = threading.Event()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _loop(self):
        while not self._stop.is_set():
            audio = self.rec.listen(stop=self._stop.is_set)
            if audio is None:
                break
            text = self.stt(audio)
            if not text:
                continue
            self.pub_text.publish(String(data=text))
            cmd = self.gate.feed(text) if self.require_wake else text
            if cmd:
                self.get_logger().info(f'명령: {cmd}')
                self.pub_cmd.publish(String(data=cmd))
            elif self.gate.armed:
                self.get_logger().info(f'호출됨: {text}')
            else:
                self.get_logger().info(f'무시 (호출어 없음): {text}')

    def destroy_node(self):
        self._stop.set()
        self._th.join(timeout=2.0)
        self.rec.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = SttNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
