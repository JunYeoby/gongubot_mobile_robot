"""바퀴 명령 선택 로직 (twist_mux 와 같은 규칙). ROS 없음, 단위 테스트 가능.

- 입력마다 우선순위와 timeout 이 있다. 최근 timeout 초 안에 명령이 온 입력 중 우선순위가 가장 높은 것 하나만 통과
- 멈춤 잠금(stop_lock)이 켜지면 모든 입력을 막는다 (풀릴 때까지)
- 팔 잠금(arm_lock)이 켜지면 blocked_by_arm 인 입력만 막는다 (다가가기·Nav2). 임무·수동조작은 통과
  (공구를 들고 '서 있는' 팔은 임무가 몸을 돌리고 거리를 맞춰야 하므로)
- 팔 움직임 잠금(arm_moving)이 켜지면 모든 입력을 막는다: 팔이 실제로 움직이는 동안은 누구도 바퀴를 못 움직임
- 막을 때는 이유에 막힌 입력 이름을 붙인다 (예: 'arm_moving(mission)'). cmd_vel_mux 가 이걸 터미널 한 줄로 알림
  → '누가 누구를 조용히 막는' 일이 없게
- 통과하던 입력이 끊기거나 막히면 정지 명령(0)을 한 번 보낸다. 아무것도 없을 때 0 을 계속 보내지는 않는다
  (그러면 mux 밖에서 /cmd_vel 로 직접 보내는 키보드 조작을 방해하므로)
"""
from dataclasses import dataclass, field

ZERO = (0.0, 0.0)


@dataclass
class Source:
    name: str
    priority: int
    timeout: float
    blocked_by_arm: bool = False
    last_t: float = field(default=-1e9)
    cmd: tuple = ZERO


class Mux:
    def __init__(self, sources):
        self.sources = {s.name: s for s in sources}
        self.stop_lock = False
        self.arm_lock = False
        self.arm_moving = False
        self.active = None          # 지금 통과 중인 입력 이름

    def feed(self, name, lin, ang, now):
        s = self.sources[name]
        s.cmd, s.last_t = (lin, ang), now

    def select(self, now):
        """(출력할 명령 또는 None, 통과 중인 입력 이름 또는 None, 막힌 이유)"""
        live = [s for s in self.sources.values() if now - s.last_t <= s.timeout]
        reason = ''
        if self.stop_lock:
            reason = 'stop_lock' + ('(' + ','.join(x.name for x in live) + ')' if live else '')
            live = []
        elif self.arm_moving:
            blocked = [s.name for s in live]
            live = []
            if blocked:
                reason = 'arm_moving(' + ','.join(blocked) + ')'
        elif self.arm_lock:
            blocked = [s.name for s in live if s.blocked_by_arm]
            live = [s for s in live if not s.blocked_by_arm]
            if blocked:
                reason = 'arm_lock(' + ','.join(blocked) + ')'
        best = max(live, key=lambda s: s.priority, default=None)
        if best is None:
            if self.active is not None:          # 방금까지 움직이던 게 끊김 → 정지 한 번
                self.active = None
                return ZERO, None, reason
            return None, None, reason
        self.active = best.name
        return best.cmd, best.name, reason


KO = {'stop_lock': '멈춤 잠금', 'arm_moving': '팔이 움직이는 중', 'arm_lock': '팔 작업 중'}


def blocked_text(reason):
    """'arm_moving(mission)' → '바퀴 막힘: mission ← 팔이 움직이는 중'. 막힌 입력이 없으면 ''."""
    if '(' not in reason:
        return ''
    why, who = reason.rstrip(')').split('(', 1)
    return f'바퀴 막힘: {who} ← {KO.get(why, why)}'
