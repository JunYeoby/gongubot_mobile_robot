"""카메라 영상에서 손 든 사람을 찾아 /person/target 으로 보낸다.

구독  /camera/image_raw              sensor_msgs/Image (rgb8 또는 bgr8)
발행  /person/target                 vicpinky_interfaces/PersonTarget (프레임마다)
      /person/wrists                 std_msgs/String JSON (프레임마다, 건네기용: 사람마다 손목·어깨 화면 좌표)
      /person/debug_image/compressed sensor_msgs/CompressedImage (debug_rate Hz, 관제·확인용)
서비스 /person/select                 std_srvs/Trigger  새 대상 고르기 시작 (select_window초 동안)
      /person/reset                  std_srvs/Trigger  대상 해제

select_window = 0 이면 항상 새 대상을 고른다 (책상 테스트용).
실제 운용에서는 음성 명령 노드가 /person/select 를 부른 뒤에만 대상을 잡는다.
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ultralytics import YOLO
from vicpinky_interfaces.msg import PersonTarget

from .hand_raise import RaiseTracker, bearing_deg, raise_score, torso_x

GREEN, YELLOW, GRAY = (0, 220, 0), (0, 220, 255), (160, 160, 160)


def image_to_bgr(msg):
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    if msg.encoding in ('yuv422_yuy2', 'yuyv'):
        img = buf.reshape(msg.height, msg.step // 2, 2)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)
    raise ValueError(f'지원하지 않는 인코딩: {msg.encoding}')


def wrists_json(people, w_img, h_img, now):
    """건네기용: 사람마다 박스·어깨·손목 화면 좌표. 신뢰도 낮은 점은 c 로 거른다 (받는 쪽에서)."""
    out = []
    for pid, box, kp, cf, _ in people:
        pts = {}
        for name, i in (('ls', 5), ('rs', 6), ('le', 7), ('re', 8), ('lw', 9), ('rw', 10)):
            pts[name] = [round(float(kp[i][0]), 1), round(float(kp[i][1]), 1), round(float(cf[i]), 2)]
        out.append({'id': int(pid), 'box': [round(float(v), 1) for v in box], **pts})
    return {'t': now, 'w': w_img, 'h': h_img, 'people': out}


class RaisedHandNode(Node):
    def __init__(self):
        super().__init__('raised_hand_node')
        p = self.declare_parameter
        self.threshold = p('threshold', 0.3).value
        self.hfov = p('hfov_deg', 70.0).value
        self.device = p('device', '0').value
        self.rotate180 = p('rotate180', False).value   # 카메라를 거꾸로 달았으면 (로봇 몸 아래 Lenovo 카메라)
        self.select_window = p('select_window', 0.0).value
        debug_rate = p('debug_rate', 5.0).value
        model = p('model', 'yolo11n-pose.pt').value

        self.get_logger().info(f'YOLO 모델 불러오는 중: {model}')
        self.model = YOLO(model)
        self.tracker = RaiseTracker(window=p('window', 1.0).value,
                                    ratio=p('ratio', 0.7).value)
        self.select_until = 0.0
        self.debug_period = 1.0 / debug_rate if debug_rate > 0 else math.inf
        self.last_debug = 0.0
        self.fps = 0.0
        self.last_t = time.time()

        self.pub = self.create_publisher(PersonTarget, '/person/target', 10)
        self.pub_wr = self.create_publisher(String, '/person/wrists', 10)
        self.pub_dbg = self.create_publisher(CompressedImage, '/person/debug_image/compressed', 1)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_service(Trigger, '/person/select', self.on_select)
        self.create_service(Trigger, '/person/reset', self.on_reset)
        self.get_logger().info('준비 완료. /camera/image_raw 기다리는 중')

    def selecting(self, now):
        return self.select_window <= 0 or now < self.select_until

    def on_select(self, req, res):
        self.tracker.reset()
        self.select_until = time.time() + self.select_window
        res.success = True
        res.message = f'{self.select_window:.0f}초 동안 손 든 사람을 찾습니다'
        return res

    def on_reset(self, req, res):
        self.tracker.reset()
        self.select_until = 0.0
        res.success = True
        res.message = '대상 해제'
        return res

    def on_image(self, msg):
        try:
            frame = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        if self.rotate180:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        now = time.time()
        h_img, w_img = frame.shape[:2]

        res = self.model.track(frame, persist=True, tracker='bytetrack.yaml',
                               device=self.device, verbose=False)[0]
        people = []
        if res.boxes is not None and res.boxes.id is not None and res.keypoints is not None:
            for pid, box, kp, cf in zip(res.boxes.id.int().tolist(),
                                        res.boxes.xyxy.cpu().numpy(),
                                        res.keypoints.xy.cpu().numpy(),
                                        res.keypoints.conf.cpu().numpy()):
                people.append((pid, box, kp, cf, raise_score(kp, cf, box[3] - box[1])))

        selecting = self.selecting(now)
        confirmed, target = self.tracker.update(
            [(pid, s is not None and s > self.threshold) for pid, _, _, _, s in people],
            now, allow_new=selecting)

        out = PersonTarget()
        out.header = msg.header
        out.raised_ids = sorted(confirmed)
        out.selecting = selecting
        out.track_id = -1
        for pid, box, kp, cf, s in people:
            if pid == target:
                out.found = True
                out.track_id = pid
                out.bearing = math.radians(bearing_deg(torso_x(kp, cf, box), w_img, self.hfov))
                out.raise_score = float(s) if s is not None else 0.0
                out.box_height = float(box[3] - box[1])
        self.pub.publish(out)
        self.pub_wr.publish(String(data=json.dumps(wrists_json(people, w_img, h_img, now))))

        dt = now - self.last_t
        self.last_t = now
        self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt if dt > 0 else 0)
        if now - self.last_debug >= self.debug_period and self.pub_dbg.get_subscription_count() > 0:
            self.last_debug = now
            self.publish_debug(msg, res, people, confirmed, target, w_img, h_img, selecting)

    def publish_debug(self, msg, res, people, confirmed, target, w_img, h_img, selecting):
        img = res.plot(boxes=False)
        for pid, box, kp, cf, s in people:
            x1, y1, x2, y2 = map(int, box)
            color = GREEN if pid == target else YELLOW if pid in confirmed else GRAY
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            sc = f'{s:+.2f}' if s is not None else ' n/a'
            cv2.putText(img, f'#{pid} s={sc} r={self.tracker.ratio_of(pid):.1f}',
                        (x1, max(y1 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            if pid == target:
                tx = torso_x(kp, cf, box)
                cv2.line(img, (int(tx), y1), (int(tx), y2), GREEN, 1)
                cv2.putText(img, f'TARGET {bearing_deg(tx, w_img, self.hfov):+.1f} deg',
                            (x1, y2 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 2)
        state = 'SELECTING' if selecting else 'LOCKED' if target is not None else 'IDLE'
        cv2.putText(img, f'{self.fps:.0f} FPS  {state}', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            m = CompressedImage()
            m.header = msg.header
            m.format = 'jpeg'
            m.data = jpg.tobytes()
            self.pub_dbg.publish(m)


def main():
    rclpy.init()
    node = RaisedHandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
