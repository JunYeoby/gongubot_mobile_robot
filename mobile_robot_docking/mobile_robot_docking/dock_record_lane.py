"""줄(lane) 기록 (12-15 D104): 최종 자리에서 곧게 뒤로 빠지며 멈춰 재고 → 데이터로 중간점을 고름.

  ros2 run mobile_robot_docking dock_record_lane                       # 조립대 (로봇을 최종 자리에 손으로 반듯하게 두고)
  ros2 run mobile_robot_docking dock_record_lane --ros-args -p station:=assembly -p max_back:=1.0

사용자 안 + 예전 팀 프로젝트 ros-repo-2 dock_record all (D3 에 손으로 → 곧게 나와 N15) 와 같은 생각, 독립 검토 2건 같음.
한 걸음(3 cm)마다 멈춰 1초 동안 테이블 id10·천장 id0 을 재고, id10 으로 '최종 자리'를 다시 계산해 처음 자리와 비교 (흔들림·치우침).
멈춤: id10 이 사라진 뒤 id0 만 3걸음 연속 보이면 정상 끝 / 최대 거리·두 마커 다 안 보임(3걸음)·팔 idle 아님·바퀴 안 움직임(멈춰 잠금)·odom 끊김 = 안전 멈춤.
결과: ~/dock_snaps/dock_lane_<station>.json (중간점 s_mid·최종 마커·걸음별 통계). 저장소 data/ 로 복사하면 dock_assembly 가 씀.
바퀴: /cmd_vel_dock (twist_mux 55, 팔 작업 잠금 60·멈춰 255 에 막힘), Ctrl+C = 0.
"""
import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor

from mobile_robot_docking import dock_core as dc
from mobile_robot_docking.dock_assembly import DockAssembly, log, pose_tuple, quat_to_rpy


def load_K():
    """설치된 config/hand_cam.yaml 의 camera_matrix (9개)."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        d = yaml.safe_load(open(get_package_share_directory('mobile_robot_docking') + '/config/hand_cam.yaml'))
        return [float(v) for v in d['camera_matrix']['data']]
    except Exception:                                    # noqa: BLE001
        return [748.0, 0.0, 618.8, 0.0, 746.3, 372.1, 0.0, 0.0, 1.0]


def rec_of(msg):
    p, q = pose_tuple(msg)
    r = quat_to_rpy(q)
    return {'x': float(p[0]), 'y': float(p[1]), 'z': float(p[2]), 'roll': r[0], 'pitch': r[1], 'yaw': r[2]}


class LaneRecorder(DockAssembly):
    def __init__(self):
        super().__init__('dock_record_lane')
        p = self.declare_parameter
        self.station = p('station', 'assembly').value
        self.step = p('step', 0.03).value
        self.back_speed = p('back_speed', 0.025).value
        self.max_back = p('max_back', 1.0).value
        self.K = load_K()

    def on_odom(self, m):
        self.odom = m
        self._odom_rx = time.time()

    def collect(self, sec):
        """멈춘 채 sec 초: 테이블 마커 기록들, 천장 마커 장수."""
        self.stop_wheels()
        time.sleep(0.3)
        t0 = time.time()
        recs, n_ceil, lt, lc = [], 0, t0, t0
        while time.time() - t0 < sec:
            v = self.fresh('table', since=lt, age=0.5)
            if v:
                lt = v[1]
                recs.append(rec_of(v[0]))
            c = self.fresh('ceiling', since=lc, age=0.5)
            if c:
                lc = c[1]
                n_ceil += 1
            time.sleep(0.01)
        return recs, n_ceil

    def check_safe(self):
        if self.arm != 'idle':
            raise RuntimeError(f'팔이 idle 이 아님 ({self.arm}) → 멈춤')
        if time.time() - getattr(self, '_odom_rx', 0.0) > 0.5:
            raise RuntimeError('/odom 이 0.5초 넘게 안 옴 → 멈춤')

    def back_one(self, start, s_next):
        """처음 방향 그대로(odom) 곧게 뒤로, 최종에서 s_next 까지."""
        h0 = start[2]
        t0, p_last, t_last = time.time(), self.odom_se2(), time.time()
        while True:
            self.check_safe()
            p = self.odom_se2()
            s = -((p[0] - start[0]) * math.cos(h0) + (p[1] - start[1]) * math.sin(h0))
            if s >= s_next:
                self.stop_wheels()
                return s
            if math.hypot(p[0] - p_last[0], p[1] - p_last[1]) > 0.005:
                p_last, t_last = p, time.time()
            elif time.time() - t_last > 2.0:
                self.stop_wheels()
                raise RuntimeError('2초 동안 바퀴가 안 움직임 ("멈춰" 잠금·팔 작업 잠금·걸림?) → 멈춤')
            if time.time() - t0 > 10.0:
                self.stop_wheels()
                raise RuntimeError('한 걸음에 10초 넘게 걸림 → 멈춤')
            e = math.atan2(math.sin(h0 - p[2]), math.cos(h0 - p[2]))
            t = Twist()
            t.linear.x = -self.back_speed
            t.angular.z = max(-0.1, min(0.1, 1.5 * e))
            self.pub_cmd.publish(t)
            time.sleep(0.02)

    def run(self):
        t_end = time.time() + 3.0
        while (self.arm is None or self.odom is None) and time.time() < t_end:
            time.sleep(0.1)
        if self.arm != 'idle':
            log('⛔', f'팔이 idle 이 아님 ({self.arm}) → "핑키야, 제자리로 가" 뒤 다시')
            return False
        if self.odom is None:
            log('⛔', '/odom 이 안 옴 (빅핑키 bringup·와이파이 확인)')
            return False
        with self.lock:
            self.stage = ''                                # 도킹 서버로는 아무것도 안 넘김
        log('📍', f'[{self.station}] 최종 자리에서 2초 재기 (로봇을 손으로 반듯하게 둔 자리)')
        recs, _ = self.collect(2.0)
        fps = len(recs) / 2.0
        if len(recs) < 20:
            log('⛔', f'테이블 마커가 2초에 {len(recs)}장만 잡힘 (15장/초 기대) → 카메라·마커 확인')
            return False
        final = dc.median_pose(recs)
        d = dc.dock_error(dc.marker_in_base(final, self.cam, self.cam_q), dc.marker_in_base(self.final_rec, self.cam, self.cam_q))
        log('🧮', f'초당 {fps:.1f}장 · 어제 가르친 최종과 차이: 앞 {d[0] * 100:+.1f} cm, 옆 {d[1] * 100:+.1f} cm, {math.degrees(d[2]):+.1f}° '
                  f'(이번 기록의 최종을 씀)')
        start = self.odom_se2()
        gate = dc.RecordGate(max_back=self.max_back)
        steps, result, s = [], '', 0.0
        st = dc.step_stats(0.0, recs[:int(fps)], 0, fps, start, start, final, self.cam, self.cam_q, self.K)
        steps.append(st)
        try:
            k = 0
            while True:
                k += 1
                s = self.back_one(start, k * self.step)
                recs, n_ceil = self.collect(1.0)
                st = dc.step_stats(s, recs, n_ceil, fps, self.odom_se2(), start, final, self.cam, self.cam_q, self.K)
                steps.append(st)
                lat = f"옆 {st['lat_bias'] * 1000:+.1f}±{st['lat_std'] * 1000:.1f} mm, {math.degrees(st['yaw_bias']):+.2f}±{math.degrees(st['yaw_std']):.2f}°, " \
                      f"화면 끝 {st['edge_px']:.0f} px" if st['lat_bias'] is not None else '테이블 마커 거의 없음'
                log('↩️', f"{s * 100:5.1f} cm · id10 {st['table_rate'] * 100:3.0f}% · id0 {st['ceiling_rate'] * 100:3.0f}% · {lat}")
                g = gate.update(s, st['table_rate'], st['ceiling_rate'])
                if g == 'done':
                    result = 'done'
                    log('✅', f'id10 이 사라지고 id0 만 보임 → 기록 끝 ({s * 100:.0f} cm)')
                    break
                if g.startswith('abort'):
                    result = g
                    log('⚠️', g[6:] + ' → 멈춤 (기록은 저장)')
                    break
        except RuntimeError as e:
            result = f'abort:{e}'
            log('⛔', str(e))
        finally:
            self.stop_wheels()
        pick = dc.pick_mid(steps)
        out = {'station': self.station, 'made': time.strftime('%Y-%m-%d %H:%M:%S'), 'result': result,
               'final_marker': [final[k] for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')], 'fps': fps,
               'step': self.step, 'pick': pick, 's_mid': pick['s_mid'] if pick['ok'] else None,
               'steps': [{k: v for k, v in x.items() if k != 'marker'} for x in steps]}
        path = os.path.expanduser(f'~/dock_snaps/dock_lane_{self.station}.json')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        json.dump(out, open(path, 'w'), ensure_ascii=False, indent=1, default=float)
        ov = pick['overlap']
        log('📏', f"id10 사라짐 {pick['s_lost'] * 100:.0f} cm · 조건 만족 끝 {(pick['s_good'] or 0) * 100:.0f} cm · "
                  f"두 마커 같이 보임 {'없음' if ov is None else f'{ov[0] * 100:.0f}~{ov[1] * 100:.0f} cm'}")
        if pick['ok']:
            m = min(steps, key=lambda x: abs(x['s'] - pick['s_mid']))
            log('🎯', f"중간점 = 최종에서 {pick['s_mid'] * 100:.0f} cm 뒤 (그 근처 치우침: 옆 {m['lat_bias'] * 1000:+.1f} mm, "
                      f"{math.degrees(m['yaw_bias']):+.2f}° — 크면 후진이 곧지 않았거나 미끄러짐)")
        else:
            log('⚠️', f"중간점 못 고름: {pick['why']}")
        log('💾', f'{path}  → 저장소 mobile_robot_docking/data/ 로 복사하면 dock_assembly 가 씀')
        return pick['ok']


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LaneRecorder()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        log('🛑', '멈춤 (Ctrl+C)')
    except Exception as e:                                 # noqa: BLE001 — 무엇이든 바퀴는 세움
        log('⛔', str(e))
    finally:
        node.stop_wheels()
        ex.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
