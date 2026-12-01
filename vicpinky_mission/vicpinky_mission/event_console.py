"""터미널에는 사람이 알아야 할 사건만 한 줄씩 (2026-12-01).

받기  /robot/event  std_msgs/String JSON {"icon": "🦾", "text": "...", "src": "mission"}   ← 각 노드가 중요한 일만 보냄
      /rosout       rcl_interfaces/Log                                                   ← 경고(⚠️)·오류(❌)는 항상
나머지(1초마다 값, 상태 변화, 바퀴 명령 등)는 노드별 로그 파일(~/.ros/log/latest)에만 남는다.
같은 줄이 5초 안에 또 오면 한 번만 찍는다.
"""
import json
import time

import rclpy
from rcl_interfaces.msg import Log
from rclpy.node import Node
from std_msgs.msg import String

DEDUP_SEC = 5.0
QUIET_NODES = {'event_console'}


def event_line(t, icon, text):
    return f'{time.strftime("%H:%M:%S", time.localtime(t))}  {icon} {text}'


def parse_event(data):
    """/robot/event 한 개 → (icon, text). JSON 이 아니면 글자 그대로 (테스트 가능)."""
    try:
        d = json.loads(data)
        return d.get('icon', '•'), d.get('text', '')
    except (ValueError, AttributeError):
        return '•', data


def rosout_line(level, name, msg):
    """경고 이상만 (icon, text). 아니면 None."""
    if level >= Log.ERROR:
        return '❌', f'[{name}] {msg}'
    if level >= Log.WARN:
        return '⚠️', f'[{name}] {msg}'
    return None


class Dedup:
    def __init__(self, sec=DEDUP_SEC):
        self.sec, self.seen = sec, {}

    def ok(self, key, now):
        last = self.seen.get(key)
        self.seen[key] = now
        return last is None or now - last > self.sec


class EventConsole(Node):
    def __init__(self):
        super().__init__('event_console')
        self.dedup = Dedup()
        self.create_subscription(String, '/robot/event', self.on_event, 50)
        self.create_subscription(Log, '/rosout', self.on_rosout, 100)
        self.show('🤖', '공구봇 켜는 중… (자세한 로그: ~/.ros/log/latest)')

    def show(self, icon, text):
        now = time.time()
        if self.dedup.ok((icon, text), now):
            print(event_line(now, icon, text), flush=True)

    def on_event(self, m):
        self.show(*parse_event(m.data))

    def on_rosout(self, m):
        if m.name in QUIET_NODES:
            return
        r = rosout_line(m.level, m.name, m.msg.split('\n')[0])
        if r:
            self.show(*r)


def main():
    rclpy.init()
    node = EventConsole()
    try:
        rclpy.spin(node)
    except BaseException:                            # Ctrl+C 등: 조용히 끝
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
