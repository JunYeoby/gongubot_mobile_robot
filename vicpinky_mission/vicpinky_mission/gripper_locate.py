"""그리퍼 집게가 화면 어디에 있나: 마커 없이, 집게를 열었다 닫아서 '움직인 곳'을 찾는다.

카메라와 팔이 같은 로봇에 붙어 있어서, 팔 자세가 같으면 그리퍼는 화면 같은 곳에 보인다.
→ 자세마다 [열린 사진] 과 [닫힌 사진] 을 비교하면 바뀐 곳은 집게뿐 (팔·배경은 그대로).
   팔 전체를 움직여 차이를 보면 위팔·그림자까지 섞이지만, 집게만 움직이면 끝 부분만 잡힌다.

ROS 없음 (numpy + cv2). 테스트는 tests/test_gripper_locate.py
"""
import cv2
import numpy as np

DIFF_THRESH = 25       # 밝기 차이가 이보다 커야 '움직였다'
MIN_AREA = 40          # 이보다 작으면 잡음 [px²]
MAX_AREA = 40000       # 이보다 크면 사람이 지나갔거나 조명이 바뀜
JOIN_PX = 100          # 가장 큰 덩어리에서 이 거리 안의 덩어리는 같은 집게로 봄


def image_to_bgr(msg):
    """sensor_msgs/Image → BGR (rgb8 / bgr8 / yuyv)."""
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    if msg.encoding in ('yuv422_yuy2', 'yuyv'):
        img = buf.reshape(msg.height, msg.step // 2, 2)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)
    raise ValueError(f'지원하지 않는 인코딩: {msg.encoding}')


def median_frame(frames):
    """여러 장의 중앙값 (센서 잡음·깜빡임 제거). frames: BGR 이미지 리스트."""
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def locate_jaws(img_open, img_closed, thresh=DIFF_THRESH):
    """열린/닫힌 사진의 차이 중 가장 큰 덩어리 → {'u','v','area','box'} 또는 None (이유 문자열과 함께).
    반환: (결과 또는 None, 이유)"""
    a = cv2.GaussianBlur(cv2.cvtColor(img_open, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    b = cv2.GaussianBlur(cv2.cvtColor(img_closed, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    diff = cv2.absdiff(a, b)
    _, mask = cv2.threshold(diff, thresh, 255, cv2.THRESH_BINARY)
    k = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.dilate(mask, k, iterations=2)                   # 두 집게 손가락을 한 덩어리로
    total = int(np.count_nonzero(mask))
    if total > MAX_AREA:
        return None, f'바뀐 곳이 너무 넓음 ({total}px²): 사람이 지나갔거나 조명이 바뀜'
    n, lab, stats, cent = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return None, '바뀐 곳이 없음: 그리퍼가 화면에 안 보이거나 안 움직임'
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if int(stats[i, cv2.CC_STAT_AREA]) < MIN_AREA:
        return None, f'바뀐 곳이 너무 작음 ({int(stats[i, cv2.CC_STAT_AREA])}px²)'
    # 위·아래 집게 손가락이 따로 잡힐 수 있음 → 가장 큰 덩어리 가까이(JOIN_PX) 있는 큰 덩어리들을 합침
    keep = [j for j in range(1, n) if stats[j, cv2.CC_STAT_AREA] >= MIN_AREA
            and np.hypot(*(cent[j] - cent[i])) <= JOIN_PX]
    areas = np.array([stats[j, cv2.CC_STAT_AREA] for j in keep], float)
    c = (np.array([cent[j] for j in keep]) * areas[:, None]).sum(0) / areas.sum()
    x0 = min(stats[j, cv2.CC_STAT_LEFT] for j in keep)
    y0 = min(stats[j, cv2.CC_STAT_TOP] for j in keep)
    x1 = max(stats[j, cv2.CC_STAT_LEFT] + stats[j, cv2.CC_STAT_WIDTH] for j in keep)
    y1 = max(stats[j, cv2.CC_STAT_TOP] + stats[j, cv2.CC_STAT_HEIGHT] for j in keep)
    return {'u': float(c[0]), 'v': float(c[1]), 'area': int(areas.sum()),
            'box': [int(x0), int(y0), int(x1 - x0), int(y1 - y0)]}, ''
