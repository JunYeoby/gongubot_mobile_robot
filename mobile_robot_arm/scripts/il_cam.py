#!/usr/bin/env python3
"""모방학습 카메라 맞추기 (D29): 탑뷰·손목 화면을 띄우고, 저장해 둔 기준 사진을 반투명하게 겹쳐 보여 줌.

  [노트북, mobile_robot venv, robot 끈 상태]  python -I il_cam.py
    창에서  s = 지금 화면을 기준으로 저장 (처음 한 번, 카메라를 맞춘 뒤)
            g = 겹쳐 보기 켜기/끄기
            q = 끝
  녹화·실행 전에 켜서, 탑뷰가 기준 사진과 겹치는지(틀어지지 않았는지) 보고 맞춘다.
  손목 카메라는 팔과 같이 움직이므로 팔이 같은 자세(칸 위)일 때만 비교 의미가 있음.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from il_common import CAMS, cam_path  # noqa: E402  (LeRobot 없이: mobile_robot venv 에서도)

REF = os.path.expanduser('~/il_data/cam_ref')


def main():
    import cv2
    import numpy as np
    os.makedirs(REF, exist_ok=True)
    caps = {}
    for k, name in CAMS.items():
        p = cam_path(name)
        if p is None:
            sys.exit(f'{k} 카메라({name})를 못 찾음')
        c = cv2.VideoCapture(p, cv2.CAP_V4L2)
        c.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        c.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        caps[k] = c
        print(f'  {k}: {p}')
    refs = {k: cv2.imread(os.path.join(REF, f'{k}.jpg')) for k in caps}
    overlay = True
    print('  s = 기준 저장   g = 겹쳐 보기 켜기/끄기   q = 끝')
    while True:
        frames = {}
        for k, c in caps.items():
            ok, f = c.read()
            frames[k] = f if ok else np.zeros((480, 640, 3), np.uint8)
        shown = []
        for k, f in frames.items():
            v = f.copy()
            if overlay and refs.get(k) is not None and refs[k].shape == v.shape:
                v = cv2.addWeighted(v, 0.6, refs[k], 0.4, 0)
            cv2.putText(v, k + (' + ref' if overlay and refs.get(k) is not None else ''), (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
            shown.append(v)
        shown = [cv2.resize(v, (640, 480)) for v in shown]
        try:
            cv2.imshow('il_cam (s=save ref, g=overlay, q=quit)', np.hstack(shown))
        except cv2.error:
            sys.exit('이 파이썬의 OpenCV 는 화면을 못 띄웁니다 (headless). mobile_robot venv 에서 실행하세요.')
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            break
        if key == ord('g'):
            overlay = not overlay
        if key == ord('s'):
            for k, f in frames.items():
                cv2.imwrite(os.path.join(REF, f'{k}.jpg'), f)
            refs = {k: f.copy() for k, f in frames.items()}
            print(f'  기준 저장: {REF}  ({time.strftime("%H:%M:%S")})')
    for c in caps.values():
        c.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
