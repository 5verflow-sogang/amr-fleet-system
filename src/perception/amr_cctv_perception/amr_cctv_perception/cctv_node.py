"""고정 카메라 사람 인식 노드: /demo_cam/<camera>/image → /fleet/cctv_people (카메라별 CctvPeople) + /fleet/cctv_status.

- 카메라마다 최신 프레임 하나만 들고 있다가(sensor QoS, depth 1) inference_rate_hz 타이머에서 처리한다. 밀린 프레임을
  쌓지 않고, 같은 프레임은 다시 처리하지 않는다. Fleet 서버와 다른 프로세스라 추론이 배정을 막지 않는다.
- 영상 구독은 추론 타이머와 다른 콜백 그룹·스레드에서 받는다 (MultiThreadedExecutor 2개). 한 스레드면 카메라 다섯 대 추론
  (Gazebo와 CPU를 나눠 한 장 0.5~0.7 s) 동안 영상 콜백이 밀려, 영상이 오는데도 heartbeat가 끊김(valid=false)으로 판정했다
  (11/29 통합 실행, 묶음의 약 15 %).
- 모델은 시작할 때 한 번만 읽는다. 파일이 없으면 내려받지 않고 모든 카메라를 valid=false(model_missing)로 알린다.
- 프레임이 stale_timeout_s 넘게 안 오거나 프레임 시각이 그만큼 오래됐으면 valid=false를 status_rate_hz로 보낸다
  (heartbeat). 0명과 unknown을 소비자(혼잡도 노드)가 구분할 수 있게 한다.
- 시계가 거꾸로 가면(시뮬레이션 리셋) 카메라별 추적·캐시를 비운다.
- 영상은 저장하지 않는다. 얼굴·신원도 다루지 않는다.
"""

from __future__ import annotations

import math
import os
import time

import rclpy
from amr_msgs.msg import CctvPeople, CctvPerson
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from .calibration import load_calibration
from .pipeline import DUPLICATE, CameraPipeline, FrameResult, PipelineConfig, to_bgr


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class CctvNode(Node):

    def __init__(self):
        super().__init__('cctv_perception')
        p = self.declare_parameter
        self._camera_ids = [c for c in p('camera_ids', ['top']).value if c]
        calibration_file = p('calibration_file', '').value
        topic_pattern = p('image_topic_pattern', '/demo_cam/{camera}/image').value
        origin = [float(v) for v in p('map_origin_in_world', [0.0, 0.0, 0.0]).value]
        bounds = tuple(float(v) for v in p('map_bounds', [-12.5, 12.5, -8.5, 8.5]).value)
        self._frame_id = p('frame_id', 'map').value
        self._stale_s = float(p('stale_timeout_s', 2.0).value)
        rate = float(p('inference_rate_hz', 5.0).value)
        status_rate = float(p('status_rate_hz', 1.0).value)
        config = dict(
            min_confidence=float(p('confidence_threshold', 0.35).value),
            confirm_hits=int(p('tracker.confirm_hits', 2).value),
            max_coast_time=float(p('tracker.max_coast_time', 1.0).value),
            measurement_noise_std=float(p('tracker.measurement_noise_std', 0.3).value),
            hold_s=float(p('tracker.hold_s', 0.0).value),
            map_bounds=bounds)
        model_path = p('model.path', '/opt/models/yolov8n.pt').value
        model_classes = list(p('model.classes', ['person']).value)
        device = p('model.device', 'cpu').value
        image_size = int(p('model.image_size', 1280).value)
        iou = float(p('model.iou', 0.45).value)
        threads = int(p('model.num_threads', 2).value)
        if not self._camera_ids:
            raise ValueError('camera_ids가 비었다')
        if not calibration_file:
            raise ValueError('calibration_file이 필요하다 (카메라 자세·화각 또는 바닥 대응점)')
        calibrations = load_calibration(calibration_file, self._camera_ids, origin)
        max_range = float(p('max_range_m', 0.0).value) or math.inf
        self._pipelines = {}
        for cam, cal in calibrations.items():
            self._pipelines[cam] = CameraPipeline(cam, cal.model, PipelineConfig(
                view=cal.view, plane_height_m=cal.plane_height_m,
                max_range_m=cal.max_range_m if cal.max_range_m is not None else max_range, **config))
            if cal.check_errors_m:
                self.get_logger().info(f'{cam} homography 검증 오차 [m]: {[round(e, 3) for e in cal.check_errors_m]}')

        # 모델 (프레임마다 읽지 않는다). 없으면 내려받지 않는다: ultralytics는 이름만 주면 인터넷에서 받으려 한다
        self._detector = None
        self._model_error = ''
        if not os.path.isfile(model_path):
            self._model_error = f'model_missing: {model_path} (docker/Dockerfile이 /opt/models에 받아 둔다)'
        else:
            try:
                from amr_detection.detector import YoloDetector, build_class_map
                t0 = time.monotonic()
                self._detector = YoloDetector(model_path, build_class_map(model_classes, model_classes), device,
                                              image_size, config['min_confidence'], iou, threads)
                self.get_logger().info(f'모델 {model_path} ({device}, imgsz {image_size}) {time.monotonic() - t0:.1f} s')
            except Exception as e:  # noqa: BLE001 - 모델을 못 읽으면 invalid로 알리고 계속 돈다
                self._model_error = f'model_error: {type(e).__name__}: {e}'
        if self._model_error:
            self.get_logger().error(self._model_error)

        self._latest: dict[str, Image] = {}
        self._received: dict[str, float] = {}
        self._last: dict[str, FrameResult] = {}
        self._last_now = None
        # 영상 구독은 따로 (추론 중에도 최신 프레임·받은 시각을 갱신한다)
        images = MutuallyExclusiveCallbackGroup()
        for cam in self._camera_ids:
            topic = topic_pattern.format(camera=cam)
            self.create_subscription(Image, topic, lambda msg, cam=cam: self._on_image(cam, msg),
                                     qos_profile_sensor_data, callback_group=images)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(CctvPeople, p('output_topic', '/fleet/cctv_people').value, reliable)
        self._status_pub = self.create_publisher(DiagnosticArray, p('status_topic', '/fleet/cctv_status').value,
                                                 reliable)
        # 추론과 heartbeat는 같은 그룹 (서로 겹치지 않게 차례로)
        work = MutuallyExclusiveCallbackGroup()
        self.create_timer(1.0 / rate, self._tick, callback_group=work)
        self.create_timer(1.0 / status_rate, self._status, callback_group=work)
        self.get_logger().info(
            f'CCTV 인식: 카메라 {self._camera_ids} ({calibration_file}), {rate:g} Hz, 확신도 ≥ '
            f'{config["min_confidence"]:g}, stale {self._stale_s:g} s, '
            + ', '.join(f'{c}: {cal.view} h={cal.plane_height_m:g} m ≤{self._pipelines[c].config.max_range_m:g} m'
                        for c, cal in calibrations.items()))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_image(self, cam: str, msg: Image):
        # 다른 스레드(추론 타이머)가 읽는다: dict 한 칸 대입이라 따로 잠그지 않는다
        self._latest[cam] = msg
        self._received[cam] = self._now()

    def _tick(self):
        now = self._now()
        if self._last_now is not None and now < self._last_now:
            # 시뮬레이션 시간이 되돌아갔다: 카메라별 추적·캐시를 비운다
            for pipe in self._pipelines.values():
                pipe.reset()
            self._latest.clear()
            self._received.clear()
            self.get_logger().warn('시계가 거꾸로 감 → CCTV 추적·캐시 초기화')
        self._last_now = now
        for cam, pipe in self._pipelines.items():
            msg = self._latest.pop(cam, None)
            if msg is None:
                continue
            stamp = stamp_to_sec(msg.header.stamp)
            if self._detector is None:
                result = FrameResult(stamp, False, reason=self._model_error)
            elif now - stamp > self._stale_s:
                result = FrameResult(stamp, False, reason=f'stale_frame {now - stamp:.1f} s')
            else:
                t0 = time.monotonic()
                try:
                    bgr = to_bgr(bytes(msg.data), msg.width, msg.height, msg.step, msg.encoding)
                except ValueError as e:
                    result = FrameResult(stamp, False, reason=f'bad_image: {e}')
                else:
                    result = pipe.process(stamp, bgr, self._detect)
                result.latency_s = time.monotonic() - t0
            if result.reason == DUPLICATE:
                continue
            self._last[cam] = result
            self._publish(cam, result, msg.header.stamp)

    def _detect(self, bgr):
        return [(d.xyxy, d.confidence) for d in self._detector.detect(bgr)]

    def _status(self):
        """heartbeat: 프레임이 끊긴 카메라는 valid=false를 보내고, 모든 카메라 상태를 진단 토픽으로."""
        now = self._now()
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for cam in self._camera_ids:
            age = now - self._received[cam] if cam in self._received else None
            last = self._last.get(cam)
            stale = age is None or age > self._stale_s
            if stale:
                reason = self._model_error or ('no_frame' if age is None else f'stale {age:.1f} s')
                self._publish(cam, FrameResult(now, False, reason=reason), self.get_clock().now().to_msg())
            st = DiagnosticStatus()
            st.name = f'cctv/{cam}'
            st.hardware_id = cam
            ok = not stale and last is not None and last.valid
            st.level = DiagnosticStatus.OK if ok else (DiagnosticStatus.ERROR if self._model_error
                                                       else DiagnosticStatus.WARN)
            st.message = 'ok' if ok else (self._model_error or (last.reason if last and not stale else
                                                                 ('no_frame' if age is None else 'stale')))
            values = {
                'frame_age_s': '' if age is None else f'{age:.2f}',
                'inference_latency_s': f'{last.latency_s:.3f}' if last else '',
                'people_count': str(len(last.people)) if last and last.valid else '',
                'detections': str(last.detections) if last else '',
                'valid': str(ok).lower(),
                'tracker_resets': str(self._pipelines[cam].resets),
            }
            st.values = [KeyValue(key=k, value=v) for k, v in values.items()]
            arr.status.append(st)
        self._status_pub.publish(arr)

    def _publish(self, cam: str, result: FrameResult, stamp):
        msg = CctvPeople()
        msg.header.stamp = stamp
        msg.header.frame_id = self._frame_id
        msg.camera_id = cam
        msg.valid = result.valid
        for person in result.people:
            m = CctvPerson(camera_id=cam, track_id=int(person.track_id), confidence=float(person.confidence),
                           age_s=float(person.age_s))
            m.position.x, m.position.y = float(person.xy[0]), float(person.xy[1])
            msg.people.append(m)
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CctvNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
