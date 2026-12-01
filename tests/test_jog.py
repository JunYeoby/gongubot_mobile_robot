"""give_setup 연속 이동 (Jogger): 가짜 팔 서버·키보드."""
import pytest

from vicpinky_mission import give_setup as gs

GIVE = {'shoulder_pan': 97.0, 'shoulder_lift': -11.1, 'elbow_flex': -22.4, 'wrist_flex': 21.1, 'wrist_roll': 0.5}


class Clock:
    def __init__(self): self.t = 0.0
    def now(self): return self.t
    def sleep(self, x): self.t += x


class KB:
    """(시각, 키) 목록. 그 시각이 되면 키가 들어옴."""
    def __init__(self, clock, events): self.c, self.ev = clock, list(events)
    def clear(self): pass
    def get(self, timeout=None):
        if self.ev and self.c.t >= self.ev[0][0]:              # 쌓인 키는 기다리지 않고 바로 (실제 Keys 와 같게)
            return self.ev.pop(0)[1]
        self.c.t += timeout or 0
        if self.ev and self.c.t >= self.ev[0][0]:
            return self.ev.pop(0)[1]
        if not self.ev and self.c.t > 100:
            raise SystemExit('키 다 씀')
        return None


class Server:
    def __init__(self, block_after=None):
        self.state, self.sent, self.block_after, self.starts = 'tracking', [], block_after, 0
    def __call__(self, cmd, **k):
        if cmd == 'track_start':
            self.starts += 1
            self.state = 'tracking'
            return {'ok': True}
        if cmd == 'track':
            e = k['q']['elbow_flex']
            self.sent.append(e)
            if self.block_after is not None and e > self.block_after:   # 닿아서 팔 서버가 멈춤
                self.state = 'holding'
            return {'ok': True}
        if cmd == 'status':
            return {'state': self.state, 'msg': '부딪힘?', 'track': {'settled': True}}
        if cmd == 'sense':
            return {'q': {'elbow_flex': self.block_after}}
        return {'ok': True}


def jog(events, srv, label='최대', want_hand=True, hand_v=300):
    c = Clock()
    jg = gs.Jogger(srv, KB(c, events), GIVE, 'elbow_flex', 1.0, -1.0, hand=lambda: hand_v, now=c.now, sleep=c.sleep)
    jg.start()
    return jg, jg.run(label, want_hand, lambda j: {'u': 330, 'v': hand_v, 'sh_w': 200, 'n': 20} if hand_v else None)


def held(key, t0, t1, first_delay=0.5, rate=0.033):
    """꾹 누름: 처음 한 번, first_delay 뒤부터 rate 간격으로 반복 (터미널 키 반복과 같게)."""
    ev, t = [(t0, key)], t0 + first_delay
    while t < t1:
        ev.append((round(t, 3), key))
        t += rate
    return ev


def test_hold_w_moves_up_smoothly_then_stop_and_save():
    srv = Server()
    jg, (dv, m) = jog(held('w', 0.1, 2.1) + [(3.5, '\n')], srv)
    assert -14.0 <= dv <= -10.0                                 # 꾹 누른 2초(+뗀 뒤 HOLD_SEC) × 5 단위/s, 위 = 감소
    steps = [b - a for a, b in zip(srv.sent, srv.sent[1:])]
    assert max(abs(x) for x in steps) <= gs.JOG_SPEED * 0.06    # 한 틱(0.05s)에 조금씩 = 부드럽게
    assert m['v'] == 300


def test_x_moves_down_and_min_without_hand_ok():
    srv = Server()
    jg, (dv, m) = jog(held('x', 0.1, 1.0) + [(2.5, '\n')], srv, want_hand=False, hand_v=None)
    assert 7 <= dv <= 9.5 and m is None                         # 꾹 누른 0.9초 + 뗀 뒤 HOLD_SEC 동안만
    assert gs.end_points(300, None, 480) == (300, 480 - gs.EDGE_V)


def test_contact_stops_and_resyncs():
    srv = Server(block_after=-22.4 + 3)                         # 아래로 3 넘게 가면 닿음
    jg, (dv, m) = jog(held('x', 0.1, 2.5) + [(3.0, '\n')], srv, want_hand=False, hand_v=None)
    assert srv.starts >= 2                                      # 멈춘 뒤 실제 자세에서 다시 시작
    assert abs(dv - 3) < 1e-6                                   # 닿은 곳(실제 자세)에 맞춰짐


def test_need_hand_at_max():
    srv = Server()
    with pytest.raises(SystemExit):                             # 손이 안 잡히면 저장 안 하고 계속 기다림
        jog([(0.1, '\n')], srv, hand_v=None)


def test_single_press_moves_briefly_then_stops_by_itself():
    srv = Server()
    jg, (dv, m) = jog([(0.1, 'w'), (3.0, '\n')], srv)
    assert -gs.JOG_SPEED * (gs.HOLD_SEC + 0.1) <= dv < 0         # 한 번 누르면 HOLD_SEC 만큼만 가고 섬 (떼면 멈춤)
