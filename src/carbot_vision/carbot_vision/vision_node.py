import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CompressedImage, Image
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Bool, Float32, String
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult, ParameterDescriptor
from cv_bridge import CvBridge

from carbot_vision.vision_utils import RoadLaneDetector
from carbot_vision.vision_session import VisionSession


class RoadVisionNode(Node):
    """Publish road-boundary tracking data without commanding vehicle motion."""

    def __init__(self):
        super().__init__('carbot_vision_node')
        self.bridge = CvBridge()
        self.last_timing_log = -float('inf')
        self.last_visual_publish = -float('inf')
        self.visual_publish_period = 1.0 / 20.0

        self.declare_parameter('image_topic', '/image')
        self.declare_parameter('image_type', 'compressed')
        self.declare_parameter('persistence_file', '')
        self.declare_parameter('scan_backend', 'cpp', ParameterDescriptor(read_only=True))
        self.declare_parameter('white_max_s', 90)
        self.declare_parameter('white_min_v', 170)
        self.declare_parameter('white_min_l', 175)
        self.declare_parameter('roi_top_left', [0.24, 0.38])
        self.declare_parameter('roi_top_right', [0.76, 0.38])
        self.declare_parameter('roi_bottom_right', [0.98, 0.94])
        self.declare_parameter('roi_bottom_left', [0.02, 0.94])
        self.declare_parameter('bird_width', 640)
        self.declare_parameter('bird_height', 480)
        self.declare_parameter('scan_top_row', 144)
        self.declare_parameter('scan_bottom_row', 403)
        self.declare_parameter('min_segment_width', 4)
        self.declare_parameter('min_row_lane_width_px', 140)
        self.declare_parameter('min_lane_width_ratio', 0.22)
        self.declare_parameter('max_lane_width_ratio', 0.94)
        self.declare_parameter('max_hold_frames', 4)
        self.declare_parameter('lateral_weight', 1.0)
        self.declare_parameter('heading_weight', 0.65)
        self.declare_parameter('steering_gain', 0.008)

        parameters = {
            name: self.get_parameter(name).value
            for name in (
                'scan_backend', 'white_max_s', 'white_min_v', 'white_min_l',
                'roi_top_left', 'roi_top_right', 'roi_bottom_right', 'roi_bottom_left',
                'bird_width', 'bird_height', 'scan_top_row', 'scan_bottom_row',
                'min_segment_width', 'min_row_lane_width_px', 'min_lane_width_ratio', 'max_lane_width_ratio',
                'max_hold_frames', 'lateral_weight', 'heading_weight', 'steering_gain',
            )
        }
        self.detector = RoadLaneDetector(parameters)
        self.session = VisionSession()
        self.persistence_file = str(self.get_parameter('persistence_file').value)
        self.add_on_set_parameters_callback(self.on_parameters)

        self.pub_mask_compressed = self.create_publisher(
            CompressedImage, '/road_vision/mask_image/compressed', 1)
        self.pub_offset = self.create_publisher(Float32, '/road_vision/lane_offset_px', 10)
        self.pub_heading = self.create_publisher(Float32, '/road_vision/heading_error_px', 10)
        self.pub_steering = self.create_publisher(Float32, '/road_vision/steering_error', 10)
        self.pub_suggested = self.create_publisher(Float32, '/road_vision/suggested_steering', 10)
        self.pub_width = self.create_publisher(Float32, '/road_vision/lane_width_px', 10)
        self.pub_valid = self.create_publisher(Bool, '/road_vision/lane_valid', 10)
        self.pub_control = self.create_publisher(Vector3Stamped, '/road_vision/control_sample', 1)
        self.pub_timed = self.create_publisher(String, '/road_vision/timed_control_sample', 1024)
        self.pub_camera = self.create_publisher(Bool, '/road_vision/camera_alive', 1)
        gate_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.gate_subscription = self.create_subscription(
            String, '/visual_steering/vision_gate', self.gate_callback, gate_qos)

        image_topic = self.get_parameter('image_topic').value
        image_type = self.get_parameter('image_type').value.lower()
        if image_type == 'compressed':
            self.subscription = self.create_subscription(
                CompressedImage, image_topic, self.compressed_callback, 1)
        elif image_type == 'raw':
            self.subscription = self.create_subscription(
                Image, image_topic, self.raw_callback, 1)
        else:
            raise ValueError("image_type must be 'compressed' or 'raw'")

        self.get_logger().info(
            f'Road vision started: topic={image_topic}, type={image_type}, scan_backend={self.detector.scan_backend}. '
            'This node never publishes /cmd_vel.')

    def gate_callback(self, msg):
        try:
            changed = self.session.gate(msg.data)
        except (TypeError, ValueError) as error:
            self.get_logger().error(str(error))
            return
        if changed:
            self.detector.reset_tracking()
        # Retry ACK on repeated gates: discovery may have lost the first one.
        # Repeating a gate never resets tracking or its sequence.
        self.pub_timed.publish(String(data=(
            f'ready {self.session.session} {self.detector.scan_backend}')))

    def on_parameters(self, params):
        allowed = {
            'white_max_s', 'white_min_v', 'white_min_l',
            'scan_top_row', 'scan_bottom_row',
            'min_segment_width', 'min_row_lane_width_px',
        }
        updates = {}
        for parameter in params:
            if parameter.name not in allowed:
                continue
            if isinstance(parameter.value, bool) or not isinstance(parameter.value, int):
                return SetParametersResult(successful=False, reason=f'{parameter.name} must be an integer')
            if parameter.name == 'white_max_s' and not 0 <= parameter.value <= 255:
                return SetParametersResult(successful=False, reason='white_max_s must be 0..255')
            if parameter.name in ('white_min_v', 'white_min_l') and not 0 <= parameter.value <= 255:
                return SetParametersResult(successful=False, reason=f'{parameter.name} must be 0..255')
            if parameter.name == 'min_segment_width' and not 1 <= parameter.value <= 100:
                return SetParametersResult(successful=False, reason='min_segment_width must be 1..100')
            if parameter.name == 'min_row_lane_width_px' and not 1 <= parameter.value < self.detector.cfg['bird_width']:
                return SetParametersResult(successful=False, reason='min_row_lane_width_px must be within bird width')
            updates[parameter.name] = int(parameter.value)
        proposed = {name: int(self.get_parameter(name).value) for name in allowed}
        proposed.update(updates)
        bird_height = int(self.get_parameter('bird_height').value)
        if not 0 <= proposed['scan_top_row'] < proposed['scan_bottom_row'] < bird_height:
            return SetParametersResult(
                successful=False,
                reason=f'require 0 <= scan_top_row < scan_bottom_row < {bird_height}')
        reset_tracking = any(name in updates for name in ('scan_top_row', 'scan_bottom_row'))
        if updates and self.persistence_file:
            try:
                self.save_persistent_parameters(updates)
            except OSError as error:
                return SetParametersResult(successful=False, reason=f'cannot save parameters: {error}')
        for name, value in updates.items():
            self.detector.cfg[name] = value
        if reset_tracking:
            self.detector.reset_tracking()
        return SetParametersResult(successful=True)

    def save_persistent_parameters(self, updates=None):
        path = Path(self.persistence_file)
        path.parent.mkdir(parents=True, exist_ok=True)
        names = (
            'white_max_s', 'white_min_v', 'white_min_l',
            'scan_top_row', 'scan_bottom_row',
            'min_segment_width', 'min_row_lane_width_px',
        )
        values = {name: int(self.get_parameter(name).value) for name in names}
        if updates:
            values.update(updates)
        text = '/carbot_vision_node:\n  ros__parameters:\n' + ''.join(
            f'    {name}: {value}\n' for name, value in values.items())
        temp = path.with_suffix(path.suffix + '.tmp')
        temp.write_text(text, encoding='utf-8')
        temp.replace(path)

    def compressed_callback(self, msg):
        self.pub_camera.publish(Bool(data=True))
        if not self.session.accepts_frame():
            return
        received_mono = time.monotonic()
        received_stamp = self.get_clock().now().to_msg()
        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
        except Exception as error:
            self.get_logger().warn(f'Cannot decode compressed image: {error}')
            return
        decoded_mono = time.monotonic()
        self.process_frame(frame, msg.header, received_stamp, received_mono, decoded_mono)

    def raw_callback(self, msg):
        self.pub_camera.publish(Bool(data=True))
        if not self.session.accepts_frame():
            return
        received_mono = time.monotonic()
        received_stamp = self.get_clock().now().to_msg()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as error:
            self.get_logger().warn(f'Cannot decode raw image: {error}')
            return
        decoded_mono = time.monotonic()
        self.process_frame(frame, msg.header, received_stamp, received_mono, decoded_mono)

    def process_frame(self, frame, header, received_stamp, received_mono, decoded_mono):
        process_start = time.monotonic()
        result = self.detector.process(frame)
        process_end = time.monotonic()
        generated_ns = time.monotonic_ns()
        timed_sample = self.session.sample(generated_ns, float(result['steering_error']),
                                           bool(result['lane_valid']), bool(result['held']))
        if timed_sample is not None:
            self.pub_timed.publish(String(data=timed_sample))
        sample = Vector3Stamped()
        sample.header.frame_id = header.frame_id
        sample.header.stamp = header.stamp if (header.stamp.sec or header.stamp.nanosec) else received_stamp
        sample.vector.x = float(result['steering_error'])
        sample.vector.y = 1.0 if result['lane_valid'] else 0.0
        sample.vector.z = 1.0 if result['held'] else 0.0
        control_publish_ns = self.get_clock().now().nanoseconds
        self.pub_control.publish(sample)
        debug_start = time.monotonic()
        if debug_start - self.last_visual_publish >= self.visual_publish_period:
            visual = self.detector.draw_mask_result(result)
            visual_msg = self.bridge.cv2_to_compressed_imgmsg(visual, dst_format='jpg')
            visual_msg.header = sample.header
            self.pub_mask_compressed.publish(visual_msg)
            self.last_visual_publish = debug_start
        debug_end = time.monotonic()
        self.pub_offset.publish(Float32(data=float(result['lateral_error_px'])))
        self.pub_heading.publish(Float32(data=float(result['heading_error_px'])))
        self.pub_steering.publish(Float32(data=float(result['steering_error'])))
        self.pub_suggested.publish(Float32(data=float(result['suggested_steering'])))
        self.pub_width.publish(Float32(data=float(result['lane_width_px'])))
        self.pub_valid.publish(Bool(data=bool(result['lane_valid'])))
        callback_end = time.monotonic()
        if callback_end - self.last_timing_log >= 1.0:
            self.last_timing_log = callback_end
            stages = result['timing_ms']
            camera_ns = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
            received_ns = received_stamp.sec * 1_000_000_000 + received_stamp.nanosec
            sample_ns = sample.header.stamp.sec * 1_000_000_000 + sample.header.stamp.nanosec
            # ROS-clock differences expose timestamp offset as well as latency.
            # Monotonic intervals measure local work, unaffected by clock steps.
            receive_age = f'{(received_ns - camera_ns) / 1e9:.3f}' if camera_ns else 'NA'
            self.get_logger().info(
                'VISION_TIMING '
                f'backend={self.detector.scan_backend} session={self.session.session} '
                f'stamp_source={"camera" if camera_ns else "receive"} '
                f'stamp_ns={camera_ns} '
                f'receive_age_s={receive_age} '
                f'decode_ms={(decoded_mono - received_mono) * 1000:.2f} '
                f'process_ms={(process_end - process_start) * 1000:.2f} '
                f'warp_ms={stages["warp"]:.2f} mask_ms={stages["mask"]:.2f} '
                f'scan_ms={stages["scan"]:.2f} fit_ms={stages["fit"]:.2f} '
                f'control_age_s={(control_publish_ns - sample_ns) / 1e9:.3f} '
                f'debug_ms={(debug_end - debug_start) * 1000:.2f} '
                f'callback_ms={(callback_end - received_mono) * 1000:.2f} '
                f'error_px={result["steering_error"]:.2f} '
                f'valid={int(result["lane_valid"])} held={int(result["held"])}')


def main(args=None):
    rclpy.init(args=args)
    node = RoadVisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
