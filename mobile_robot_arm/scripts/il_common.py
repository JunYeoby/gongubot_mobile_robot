"""모방학습 도구 공용 (LeRobot 없이 import 가능): 카메라 이름 → 장치."""
import glob
import os

CAMS = {'top': 'HCAM01N', 'wrist': 'Innomaker-U20CAM'}          # 이름으로 찾음 (/dev/video 번호는 바뀔 수 있음)


def cam_path(name):
    """이름에 name 이 들어간 카메라의 영상 장치(index 0) → /dev/videoN. 없으면 None."""
    for d in sorted(glob.glob('/sys/class/video4linux/video*'), key=lambda p: int(p.rsplit('video', 1)[1])):
        try:
            nm = open(os.path.join(d, 'name')).read()
            idx = open(os.path.join(d, 'index')).read().strip()
        except OSError:
            continue
        if name in nm and idx == '0':
            return '/dev/' + os.path.basename(d)
    return None
