"""ROS 2 node: ArUco detection on CompressedImage streams with confirmation logic."""
import json
import os
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go1_aruco.core import (Confirmer, MarkerDetector, Preprocessor, annotate,
                            decode_gray)

DEFAULT_TOPICS = ['/camera_left/image_raw/compressed',
                  '/camera_right/image_raw/compressed',
                  '/camera/color/image_raw/compressed']
DEFAULT_NAMES = ['camera_left', 'camera_right', 'camera']


class Stream:
    def __init__(self, name, topic, max_rate_hz, pre, decode_reduce):
        self.name = name
        self.topic = topic
        self.period = 1.0 / max_rate_hz if max_rate_hz > 0 else 0.0
        self.pre = pre
        self.decode_reduce = decode_reduce
        self.last_t = 0.0
        self.last_debug_t = 0.0
        self.last_ids = []
        self.last_ids_t = 0.0
        self.frames = 0
        self.rate_dropped = 0
        self.stale_dropped = 0
        self.errors = 0
        self.wall_s = 0.0
        self.cpu_s = 0.0
        self.debug_pub = None


class ArucoDetectorNode(Node):
    def __init__(self, **kwargs):
        super().__init__('aruco_detector', **kwargs)
        d = self.declare_parameter
        topics = list(d('topics', DEFAULT_TOPICS).value)
        names = list(d('camera_names', DEFAULT_NAMES).value)
        if len(names) != len(topics):
            raise ValueError('camera_names and topics must have the same length')
        cv2.setNumThreads(int(d('opencv_threads', 2).value))  # leave CPU for Nav2
        self.max_rate_hz = d('max_rate_hz', 5.0).value
        self.max_age_s = d('max_age_s', 0.0).value  # 0 = off (clocks of body Jetsons may be skewed)
        decode_reduce = d('decode_reduce', 1).value
        self.confirm_frames = d('confirm_frames', 3).value
        self.confirm_window_s = d('confirm_window_s', 4.0).value
        self.hold_s = d('detections_hold_s', 1.0).value
        self.debug_rate_hz = d('debug_rate_hz', 1.0).value
        self.debug_width = d('debug_width', 480).value
        self.debug_quality = d('debug_jpeg_quality', 60).value
        self.stats_period_s = d('stats_period_s', 10.0).value
        self.results_dir = d('results_dir', '/tmp/go1_results').value
        self.detector = MarkerDetector(
            dictionary=d('dictionary', 'DICT_4X4_50').value,
            error_correction_rate=d('error_correction_rate', 0.2).value,
            min_perimeter_rate=d('min_perimeter_rate', 0.02).value,
            refine=d('corner_refine', True).value,
            min_side_px=d('min_side_px', 18.0).value,
            min_side_ratio=d('min_side_ratio', 0.3).value,
            border_margin_px=d('border_margin_px', 2.0).value,
            allowed_ids=list(d('allowed_ids', [-1]).value))
        self.confirmer = Confirmer(self.confirm_frames, self.confirm_window_s)

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_det = self.create_publisher(String, '/aruco/detections', 10)
        self.pub_unique = self.create_publisher(String, '/aruco/unique_ids', latched)
        self.streams = {}
        self._subs = []
        for name, topic in zip(names, topics):
            rate = d(name + '.max_rate_hz', -1.0).value
            pre = Preprocessor(
                crop=list(d(name + '.crop', [0.0, 0.0, 1.0, 1.0]).value),
                rotate=d(name + '.rotate', 0).value,
                scale=d(name + '.scale', 1.0).value,
                clahe=d(name + '.clahe', False).value)
            st = Stream(name, topic, rate if rate > 0 else self.max_rate_hz, pre,
                        d(name + '.decode_reduce', decode_reduce).value)
            st.debug_pub = self.create_publisher(
                CompressedImage, '/aruco/debug/%s/compressed' % name, 1)
            self.streams[name] = st
            self._subs.append(self.create_subscription(
                CompressedImage, topic,
                lambda msg, s=st: self._on_image(s, msg), sensor_qos))
        self.create_service(Trigger, '~/reset', self._on_reset)
        self.create_timer(self.stats_period_s, self._log_stats)
        self.details = {}
        self._publish_unique()
        self._save()
        self.get_logger().info(
            'aruco_detector: %s, min_side_px=%.0f, confirm %d frames/%.1fs, streams=%s'
            % (self.detector_name(), self.detector.min_side_px, self.confirm_frames,
               self.confirm_window_s, ', '.join(topics)))

    def detector_name(self):
        return 'cv2 %s' % cv2.__version__

    # ------------------------------------------------------------------ images
    def _on_image(self, st, msg):
        now = time.monotonic()
        if st.period and now - st.last_t < 0.85 * st.period:  # tolerance: a 5 Hz source jitters
            st.rate_dropped += 1
            return
        if self.max_age_s > 0 and (msg.header.stamp.sec or msg.header.stamp.nanosec):
            age = (self.get_clock().now().nanoseconds
                   - (msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec)) / 1e9
            if age > self.max_age_s:
                st.stale_dropped += 1
                return
        st.last_t = now
        w0, c0 = time.perf_counter(), time.thread_time()
        try:
            gray = decode_gray(bytes(msg.data), st.decode_reduce)
            if gray is None:
                raise ValueError('imdecode failed')
            gray = st.pre(gray)
            dets = self.detector.detect(gray)
        except Exception as e:  # a corrupt JPEG must not kill the node
            st.errors += 1
            if st.errors <= 3:
                self.get_logger().warn('%s: frame error: %s' % (st.name, e))
            return
        st.frames += 1
        st.last_ids = sorted({x.id for x in dets})
        st.last_ids_t = now
        new = self.confirmer.update(now, st.name, dets)
        for mid, info in new:
            info = dict(info, wall_time=time.strftime('%Y-%m-%d %H:%M:%S'),
                        stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            info.pop('mono_t', None)
            self.details[mid] = info
            self.get_logger().info(
                'CONFIRMED id=%d camera=%s side=%.1fpx frames=%d at %s'
                % (mid, info['camera'], info['side_px'], info['seen'], info['wall_time']))
        if new:
            self._publish_unique()
            self._save()
        self._publish_detections(now)
        if self.debug_rate_hz > 0 and now - st.last_debug_t >= 1.0 / self.debug_rate_hz:
            st.last_debug_t = now
            self._publish_debug(st, gray, dets, msg.header)
        st.wall_s += time.perf_counter() - w0
        st.cpu_s += time.thread_time() - c0

    def _publish_detections(self, now):
        cams, ids = {}, set()
        for st in self.streams.values():
            if now - st.last_ids_t <= self.hold_s and st.last_ids:
                cams[st.name] = st.last_ids
                ids.update(st.last_ids)
        m = String()
        m.data = json.dumps({'ids': sorted(ids), 'cams': cams})
        self.pub_det.publish(m)

    def _publish_debug(self, st, gray, dets, header):
        img = annotate(gray, dets, set(self.confirmer.confirmed), st.name, self.debug_width)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(self.debug_quality)])
        if not ok:
            return
        out = CompressedImage()
        out.header = header
        out.format = 'jpeg'
        out.data = buf.tobytes()
        st.debug_pub.publish(out)

    # ------------------------------------------------------------- unique ids
    def _publish_unique(self):
        m = String()
        m.data = json.dumps({'ids': self.confirmer.ids()})
        self.pub_unique.publish(m)

    def _save(self):
        try:
            os.makedirs(self.results_dir, exist_ok=True)
            path = os.path.join(self.results_dir, 'aruco_unique_ids.json')
            tmp = path + '.tmp'
            with open(tmp, 'w') as f:
                json.dump({'ids': self.confirmer.ids(),
                           'details': {str(k): v for k, v in sorted(self.details.items())},
                           'saved_at': time.strftime('%Y-%m-%d %H:%M:%S')}, f, indent=1)
            os.replace(tmp, path)
        except OSError as e:
            self.get_logger().error('cannot save ids: %s' % e)

    def _on_reset(self, request, response):
        self.confirmer.reset()
        self.details.clear()
        for st in self.streams.values():
            st.last_ids = []
        self._publish_unique()
        self._save()
        self.get_logger().warn('unique id list RESET')
        response.success = True
        response.message = 'reset'
        return response

    def _log_stats(self):
        parts = []
        for st in self.streams.values():
            n = max(st.frames, 1)
            parts.append('%s: %d fr, %.1f ms/fr wall, %.1f ms/fr cpu, drop rate=%d stale=%d err=%d'
                         % (st.name, st.frames, 1e3 * st.wall_s / n, 1e3 * st.cpu_s / n,
                            st.rate_dropped, st.stale_dropped, st.errors))
        self.get_logger().info('stats | ' + ' | '.join(parts) +
                               ' | unique=%s' % self.confirmer.ids())

    def shutdown_save(self):
        self._save()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown_save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
