"""손 든 사람 판단 로직. 카메라·YOLO·ROS와 무관한 순수 계산만 둔다 (테스트 쉽게).

COCO 키포인트 번호: 0 코, 5/6 왼/오른 어깨, 7/8 팔꿈치, 9/10 손목
"""
import collections
import math

NOSE, L_SH, R_SH, L_WR, R_WR = 0, 5, 6, 9, 10


def body_scale(kp, conf, box_h, min_conf=0.5):
    """사람 크기 기준(픽셀). 어깨 너비를 쓰되, 옆으로 서서 어깨가 좁아 보이면 박스 높이로 보정."""
    floor = 0.12 * box_h
    if conf[L_SH] >= min_conf and conf[R_SH] >= min_conf:
        w = math.dist(kp[L_SH], kp[R_SH])
        return max(w, floor)
    return floor


def raise_score(kp, conf, box_h, min_conf=0.5):
    """손목이 코보다 얼마나 위에 있는지, 어깨 너비 단위로. 양팔 중 큰 값. 판단 불가면 None.

    0   : 손목이 코 높이
    1.0 : 코보다 어깨 너비만큼 위 (팔을 쭉 든 상태는 보통 1.0 이상)
    """
    scale = body_scale(kp, conf, box_h, min_conf)
    best = None
    for sh, wr in ((L_SH, L_WR), (R_SH, R_WR)):
        if conf[wr] < min_conf:
            continue
        if conf[NOSE] >= min_conf:
            ref_y = kp[NOSE][1]
        elif conf[sh] >= min_conf:
            ref_y = kp[sh][1] - 0.8 * scale      # 코가 안 보이면 어깨 기준으로 코 높이 추정
        else:
            continue
        s = (ref_y - kp[wr][1]) / scale         # 이미지 y는 아래로 갈수록 커짐
        best = s if best is None else max(best, s)
    return best


class RaiseTracker:
    """사람(추적 ID)별로 최근 window초 동안 손을 든 비율을 보고 확정한다.

    한 번 정한 대상은 손을 내려도 화면에서 사라지기 전까지 유지한다 (따라가기용).
    """

    def __init__(self, window=1.0, ratio=0.7, min_frames=5, lost_timeout=2.0):
        self.window = window
        self.ratio = ratio
        self.min_frames = min_frames
        self.lost_timeout = lost_timeout
        self.hist = {}
        self.last_seen = {}
        self.target = None

    def update(self, people, now):
        """people: [(track_id, raised: bool)]. 반환: (확정된 ID 집합, 대상 ID 또는 None)"""
        for pid, raised in people:
            h = self.hist.setdefault(pid, collections.deque())
            h.append((now, raised))
            while h and now - h[0][0] > self.window:
                h.popleft()
            self.last_seen[pid] = now

        for pid in [p for p, t in self.last_seen.items() if now - t > self.lost_timeout]:
            self.last_seen.pop(pid)
            self.hist.pop(pid, None)

        confirmed = {}
        for pid, h in self.hist.items():
            if self.last_seen.get(pid) != now or len(h) < self.min_frames:
                continue
            r = sum(v for _, v in h) / len(h)
            if r >= self.ratio:
                confirmed[pid] = r

        if self.target is not None and self.target not in self.last_seen:
            self.target = None
        if self.target is None and confirmed:
            self.target = max(confirmed, key=confirmed.get)
        return set(confirmed), self.target

    def ratio_of(self, pid):
        h = self.hist.get(pid)
        return sum(v for _, v in h) / len(h) if h else 0.0

    def reset(self):
        self.target = None


def bearing_deg(cx, img_w, hfov_deg):
    """화면 x 위치 → 로봇 기준 방향(도). 왼쪽이 +, 오른쪽이 − (ROS 관례)."""
    fx = (img_w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return math.degrees(math.atan2(img_w / 2 - cx, fx))
