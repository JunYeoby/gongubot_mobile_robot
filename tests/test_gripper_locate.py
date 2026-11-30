"""마커 없이 그리퍼 집게 찾기 (열었다 닫은 차이)."""
import numpy as np
import cv2

from vicpinky_mission.gripper_locate import locate_jaws, median_frame


def scene(jaw_gap, noise=0, seed=0, person=False):
    rng = np.random.default_rng(seed)
    img = np.full((480, 640, 3), 90, np.uint8)
    cv2.rectangle(img, (200, 250), (330, 300), (60, 60, 60), -1)          # 팔 (안 움직임)
    cv2.rectangle(img, (330, 255 - jaw_gap), (370, 262 - jaw_gap), (200, 200, 200), -1)   # 위 집게
    cv2.rectangle(img, (330, 288 + jaw_gap), (370, 295 + jaw_gap), (200, 200, 200), -1)   # 아래 집게
    if person:
        cv2.rectangle(img, (0, 0), (639, 479), (230, 230, 230), -1)
    if noise:
        img = np.clip(img.astype(int) + rng.integers(-noise, noise + 1, img.shape), 0, 255).astype(np.uint8)
    return img


def test_finds_jaws_not_arm():
    r, why = locate_jaws(scene(12), scene(0))
    assert r, why
    assert 330 <= r['u'] <= 372 and 240 <= r['v'] <= 310                  # 집게 근처 (팔 200~330 아님)


def test_noise_filtered_with_median():
    o = median_frame([scene(12, noise=15, seed=s) for s in range(5)])
    c = median_frame([scene(0, noise=15, seed=s + 9) for s in range(5)])
    r, why = locate_jaws(o, c)
    assert r and abs(r['v'] - 275) < 15, why


def test_rejects_no_motion_and_big_change():
    assert locate_jaws(scene(0), scene(0))[0] is None
    r, why = locate_jaws(scene(12), scene(0, person=True))
    assert r is None and '넓음' in why
