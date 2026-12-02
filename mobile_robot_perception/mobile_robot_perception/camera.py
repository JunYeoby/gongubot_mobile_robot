"""카메라를 인식 노드 안에서 직접 읽는다 (2026-12-01).

왜: usb_cam 이 원본 영상(0.9MB/장)을 ROS 로 뿌리면, 파이썬 구독 노드들이 초당 1~16장만 받았다
    (인식·녹화 노드가 매초 똑같은 수 → 보내는 구간이 병목). 같은 카메라를 OpenCV 로 직접 읽으면 27~29장.
어떻게: 읽기 스레드가 계속 읽으며 '가장 최신 한 장'만 들고 있고, 인식은 끝날 때마다 그 최신 장을 가져간다.
        처리 못 한 이전 장은 버린다 → 지연이 쌓이지 않는다.
"""
import subprocess
import threading
import time

import cv2


def disable_dynamic_framerate(dev, log=print):
    """어두우면 카메라가 스스로 초당 장수를 줄이는 기능을 끈다 (커널 따라 이름이 다름). 실패해도 계속."""
    for ctrl in ('exposure_dynamic_framerate', 'exposure_auto_priority'):
        try:
            r = subprocess.run(['v4l2-ctl', '-d', dev, '-c', f'{ctrl}=0'], capture_output=True, timeout=3)
            if r.returncode == 0:
                log(f'카메라: {ctrl}=0 (어두워도 장수 유지)')
                return True
        except (OSError, subprocess.TimeoutExpired):
            return False
    return False


class LatestFrame:
    """가장 최신 한 장만 보관 (테스트 가능). put 은 덮어쓰기, get 은 새 장이 올 때까지 기다림."""

    def __init__(self):
        self.cond = threading.Condition()
        self.frame, self.stamp, self.seq, self.taken = None, 0.0, 0, 0
        self.dropped = 0

    def put(self, frame, stamp):
        with self.cond:
            if self.frame is not None and self.seq != self.taken:
                self.dropped += 1                   # 인식이 못 가져간 장 = 버림
            self.frame, self.stamp = frame, stamp
            self.seq += 1
            self.cond.notify_all()

    def get(self, timeout=1.0):
        """(frame, stamp, seq) 새 장, 시간 안에 안 오면 None."""
        with self.cond:
            last = self.taken
            if not self.cond.wait_for(lambda: self.seq != last, timeout):
                return None
            self.taken = self.seq
            return self.frame, self.stamp, self.seq


class Camera:
    def __init__(self, dev, width=640, height=480, fps=30, rotate180=False, log=print):
        self.dev, self.rotate180, self.log = dev, rotate180, log
        self.buf = LatestFrame()
        self.running = True
        import os
        if isinstance(dev, str) and dev.startswith('/dev/') and not os.path.exists(dev):
            raise RuntimeError(f'카메라 {dev} 가 없음: USB 가 빠졌거나 인식이 안 됨 (ls -l /dev/v4l/by-id/ 로 확인)')
        disable_dynamic_framerate(dev, log)
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f'카메라 {dev} 를 못 엶 (다른 프로그램이 쓰는 중인지 확인)')
        log(f'카메라 {dev}: {int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} {self.cap.get(cv2.CAP_PROP_FPS):.0f}fps 요청, 180°={rotate180}')
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        fails = 0
        while self.running:
            ok, frame = self.cap.read()
            stamp = time.time()                     # 찍힌 시각 (인식 끝난 시각이 아니라)
            if not ok:
                fails += 1
                if fails % 30 == 1:
                    self.log(f'카메라 {self.dev} 읽기 실패 ({fails}번)')
                time.sleep(0.05)
                continue
            fails = 0
            if self.rotate180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            self.buf.put(frame, stamp)

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()
