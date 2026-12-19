#!/usr/bin/env python3
# 아래 카메라 마커 보기 (12-18): id10 을 초록 테두리로, 화면 위아래 각도(아침 -3°, 놓침 약 -25°)를 크게 보여 줌.
# 보기만 함 (로봇 안 움직임). 끄기: 창에서 q 또는 Ctrl+C
import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
try:
    DET = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
    detect = lambda g: DET.detectMarkers(g)
except AttributeError:
    PAR = cv2.aruco.DetectorParameters_create()
    detect = lambda g: cv2.aruco.detectMarkers(g, DICT, parameters=PAR)

GOOD, LOST = -3.0, -25.0   # 아침 시작 각도, 마커를 놓친 각도 (위쪽이 -)


class View(Node):
    def __init__(self):
        super().__init__('marker_view')
        self.fy, self.cy = None, None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_img, qos_profile_sensor_data)

    def on_info(self, m):
        self.fy, self.cy = m.k[4], m.k[5]

    def on_img(self, m):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        img = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a.copy()
        h, w = img.shape[:2]
        fy = self.fy or w * 0.75
        cy = self.cy or h / 2
        # 기준선: 화면 가운데(노랑), 아침 자리(초록), 놓치는 줄(빨강)
        for ang, col, txt in ((0, (0, 255, 255), 'center'), (GOOD, (0, 200, 0), 'morning -3deg'),
                              (LOST, (0, 0, 255), 'LOST -25deg')):
            v = int(cy + fy * math.tan(math.radians(ang)))
            cv2.line(img, (0, v), (w, v), col, 2)
            cv2.putText(img, txt, (10, v - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        corners, ids, _ = detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        msg, col = 'id10 NOT FOUND', (0, 0, 255)
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                p = c.reshape(4, 2).astype(int)
                good = i == 10
                cv2.polylines(img, [p], True, (0, 255, 0) if good else (255, 0, 0), 5)
                if good:
                    u, v = p.mean(axis=0)
                    cv2.circle(img, (int(u), int(v)), 8, (0, 255, 0), -1)
                    ang = math.degrees(math.atan((v - cy) / fy))
                    room = ang - LOST
                    col = (0, 200, 0) if ang >= GOOD - 2 else ((0, 200, 255) if room > 12 else (0, 0, 255))
                    msg = f'id10 OK  angle {ang:+.1f} deg  (room to LOST {room:.0f} deg)'
        cv2.rectangle(img, (0, h - 50), (w, h), (0, 0, 0), -1)
        cv2.putText(img, msg, (15, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
        cv2.imshow('marker_view (q: quit)', img)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise SystemExit


def main():
    rclpy.init()
    n = View()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
