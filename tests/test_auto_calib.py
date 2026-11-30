"""자가 보정 한 점 (give_calib.auto_point): 가짜 카메라·팔."""
import sys
import types

import numpy as np
import cv2

sys.modules.setdefault('vicpinky_arm.arm_client', types.ModuleType('vicpinky_arm.arm_client')).send = None
from vicpinky_mission import give_calib as gc  # noqa: E402


def img(gap, v0=275):
    a = np.full((480, 640, 3), 90, np.uint8)
    cv2.rectangle(a, (330, v0 - 20 - gap), (370, v0 - 13 - gap), (220, 220, 220), -1)
    cv2.rectangle(a, (330, v0 + 13 + gap), (370, v0 + 20 + gap), (220, 220, 220), -1)
    return a


class Node:
    def __init__(self, v0):
        self.v0, self.gap = v0, 12
        self.person = False

    def people(self):
        return self.person

    def grab(self, n=5, timeout=3.0):
        return img(self.gap, self.v0)


def test_auto_point_finds_jaw_height(monkeypatch):
    node = Node(300)
    def fake_run(home_on_fail=False, **kw):            # 집게 닫기/열기 → 다음 사진이 바뀜
        node.gap = 0 if kw.get('grip') == gc.CLOSE_TO else 12
    monkeypatch.setattr(gc, 'run', fake_run)
    monkeypatch.setattr(gc, 'SETTLE', 0)
    p = gc.auto_point(node, {'shoulder_lift': 0, 'gripper': 58}, 2, 'test')
    assert p['i'] == 2 and abs(p['v'] - 300) < 5 and 330 <= p['u'] <= 372
