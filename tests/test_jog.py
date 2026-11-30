"""give_setup 의 키보드 높이 찾기 (jog_range): 가짜 팔·키보드."""
import pytest

from vicpinky_mission import give_setup as gs


class KB:
    def __init__(self, keys): self.k = list(keys)
    def clear(self): pass
    def get(self, timeout=None):
        if not self.k:
            raise SystemExit('키 다 씀')
        return self.k.pop(0)


class Arm:
    """보낸 자세로 가는 팔. wall 보다 아래(elbow 큰 쪽)로 가면 막혀서 못 감. sag 는 항상 있는 처짐."""
    def __init__(self, wall=None, sag=4.0):
        self.cmd, self.wall, self.sag, self.sent = None, wall, sag, []
    def send(self, cmd, **k):
        if cmd == 'run':
            self.cmd = k['qs'][0]['q']
            self.sent.append(self.cmd['elbow_flex'])
            return {'ok': True}
        if cmd == 'sense':
            q = dict(self.cmd)
            q['elbow_flex'] += self.sag                     # 늘 있는 처짐 (닿음 아님)
            if self.wall is not None and self.cmd['elbow_flex'] > self.wall:
                q['elbow_flex'] = self.wall + self.sag
            return {'q': q}
        return {'ok': True}


GIVE = {'shoulder_pan': 97.0, 'shoulder_lift': -11.1, 'elbow_flex': -22.4, 'wrist_flex': 21.1, 'wrist_roll': 0.5}


def jog(keys, arm):
    return gs.jog_range(arm.send, lambda: 'holding', KB(keys), GIVE, 'elbow_flex', 1.0, -1.0)


def test_up_then_down(monkeypatch):
    monkeypatch.setattr(gs, 'STEP_SEC', 0)
    top, bottom = jog(['w', 'w', 'w', '\n'] + ['s'] * 8 + ['\n'], Arm())
    assert top == -3 and bottom == 5                     # w = elbow 감소(위), s = 증가(아래)


def test_constant_sag_is_not_contact(monkeypatch):
    monkeypatch.setattr(gs, 'STEP_SEC', 0)
    top, bottom = jog(['w', '\n', 's', 's', 's', 's', '\n'], Arm(sag=5.0))   # 처짐 5 여도 출발점 대비 변화만 봄
    assert (top, bottom) == (-1, 3)


def test_contact_backs_off_two_steps(monkeypatch):
    monkeypatch.setattr(gs, 'STEP_SEC', 0)
    arm = Arm(wall=-22.4 + 4)                            # 아래로 4칸 넘게 가면 막힘
    top, bottom = jog(['\n'] + ['s'] * 8 + ['\n'], arm)        # 8칸째에 닿음 감지 → 4칸까지 물러남
    assert bottom <= 4                                   # 막힌 곳(4칸)까지 되돌아와서 멈춤
    assert max(arm.sent) <= -22.4 + 8 + 1e-9


def test_reverse_key(monkeypatch):
    monkeypatch.setattr(gs, 'STEP_SEC', 0)
    top, bottom = jog(['r', 'w', 'w', '\n', 's', 's', 's', 's', 's', '\n'], Arm())
    assert top == 2 and bottom == -3
