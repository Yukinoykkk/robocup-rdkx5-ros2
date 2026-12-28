import ast
import json
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String

from carbot_vision.yolo_utils import prepare_image, decode_detections


class YoloNode(Node):
    """Independent CPU inference baseline, dropping pending older camera frames."""
    def __init__(self):
        super().__init__('carbot_yolo')
        model = str(self.declare_parameter('model_path', '/root/tros_ws/best.onnx').value)
        topic = str(self.declare_parameter('image_topic', '/image').value)
        self.threshold = float(self.declare_parameter('confidence_threshold', 0.4).value)
        self.iou = float(self.declare_parameter('iou_threshold', 0.5).value)
        self.green_threshold = float(self.declare_parameter('green_light_threshold', 0.6).value)
        self.green_confirm_frames = int(self.declare_parameter('green_light_confirm_frames', 1).value)
        self.persistence_file = str(self.declare_parameter('persistence_file', '').value)
        self.yolo_start_row = int(self.declare_parameter('yolo_start_row', 0).value)
        self.yolo_max_row = int(self.declare_parameter('yolo_max_row', 479).value)
        rate = float(self.declare_parameter('max_fps', 5.0).value)
        threads = int(self.declare_parameter('cpu_threads', 2).value)
        if (not 0 <= self.threshold <= 1 or not 0 < self.iou <= 1 or
                not 0 <= self.green_threshold <= 1 or self.green_confirm_frames < 1 or
                self.yolo_start_row < 0 or self.yolo_max_row >= 480 or
                self.yolo_start_row > self.yolo_max_row or
                rate <= 0 or threads < 1):
            raise ValueError('Invalid YOLO thresholds, frame rate or CPU thread count')
        self.add_on_set_parameters_callback(self.on_parameters)
        if not Path(model).is_file():
            raise FileNotFoundError(f'Model does not exist: {model}')
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(model, sess_options=options, providers=['CPUExecutionProvider'])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError('Expected one input and one output for this YOLO11 export')
        self.input = inputs[0]
        shape = self.input.shape
        if self.input.type != 'tensor(float)' or len(shape) != 4 or shape[:2] != [1, 3] or not all(isinstance(x, int) and x > 0 for x in shape[2:]):
            raise ValueError(f'Expected fixed float32 NCHW input, got {shape} / {self.input.type}')
        self.height, self.width = shape[2:]
        metadata = self.session.get_modelmeta().custom_metadata_map
        if metadata.get('task') != 'detect':
            raise ValueError('Only detection exports are supported')
        names = ast.literal_eval(metadata.get('names', '{}'))
        if not isinstance(names, dict) or not names or set(names) != set(range(len(names))) or not all(isinstance(v, str) for v in names.values()):
            raise ValueError('Expected contiguous class names in ONNX metadata')
        self.names = [names[i] for i in range(len(names))]
        output_shape = outputs[0].shape
        if len(output_shape) != 3 or output_shape[:2] != [1, 4 + len(self.names)]:
            raise ValueError(f'Unsupported output shape: {output_shape}')
        self.pub = self.create_publisher(String, '/road_vision/yolo_detections', 1)
        self.green_pub = self.create_publisher(Bool, '/road_vision/green_light_start', 1)
        self.green_count = 0
        self.condition = threading.Condition()
        self.pending = None
        self.stopping = False
        self.period = 1.0 / rate
        self.subscription = self.create_subscription(CompressedImage, topic, self.on_image, 1)
        self.worker = threading.Thread(target=self.run_worker, daemon=True)
        self.worker.start()
        self.get_logger().info(f'YOLO CPU baseline: {model}, input={shape}, output={output_shape}, names={self.names}')

    def on_parameters(self, parameters):
        start = self.yolo_start_row
        maximum = self.yolo_max_row
        for parameter in parameters:
            if parameter.name == 'yolo_start_row':
                if isinstance(parameter.value, bool) or not isinstance(parameter.value, int):
                    return SetParametersResult(successful=False, reason='yolo_start_row must be an integer')
                start = int(parameter.value)
            elif parameter.name == 'yolo_max_row':
                if isinstance(parameter.value, bool) or not isinstance(parameter.value, int):
                    return SetParametersResult(successful=False, reason='yolo_max_row must be an integer')
                maximum = int(parameter.value)
        if start < 0 or maximum >= 480 or start > maximum:
            return SetParametersResult(successful=False, reason='Require 0 <= yolo_start_row <= yolo_max_row < 480')
        if self.persistence_file:
            try:
                self.save_persistent_parameters(start, maximum)
            except OSError as error:
                return SetParametersResult(successful=False, reason=f'cannot save YOLO parameters: {error}')
        self.yolo_start_row = start
        self.yolo_max_row = maximum
        return SetParametersResult(successful=True)

    def save_persistent_parameters(self, start, maximum):
        path = Path(self.persistence_file)
        path.parent.mkdir(parents=True, exist_ok=True)
        text = '/carbot_yolo:\n  ros__parameters:\n' + (
            f'    yolo_start_row: {int(start)}\n'
            f'    yolo_max_row: {int(maximum)}\n')
        temp = path.with_suffix(path.suffix + '.tmp')
        temp.write_text(text, encoding='utf-8')
        temp.replace(path)

    def on_image(self, msg):
        with self.condition:
            self.pending = (msg, time.monotonic())
            self.condition.notify()

    def run_worker(self):
        next_start = 0.0
        while True:
            with self.condition:
                while not self.stopping and (self.pending is None or time.monotonic() < next_start):
                    delay = max(0.001, next_start - time.monotonic()) if self.pending else None
                    self.condition.wait(timeout=delay)
                if self.stopping:
                    return
                msg, received = self.pending
                self.pending = None
            start = time.monotonic()
            next_start = start + self.period
            try:
                frame = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    raise ValueError('Cannot decode camera JPEG')
                tensor, transform = prepare_image(frame, self.width, self.height)
                inference_start = time.monotonic()
                output = self.session.run(None, {self.input.name: tensor})[0]
                inference_end = time.monotonic()
                h, w = frame.shape[:2]
                all_detections = decode_detections(output, self.names, transform, w, h, self.threshold, self.iou)
                green_seen = any(
                    d['name'] == 'green_light' and d['confidence'] >= self.green_threshold
                    for d in all_detections)
                self.green_count = self.green_count + 1 if green_seen else 0
                green_open = self.green_count >= self.green_confirm_frames
                self.green_pub.publish(Bool(data=green_open))
                detections = [
                    d for d in all_detections
                    if d['name'] != 'green_light' and self.yolo_start_row <= d['center_y'] <= self.yolo_max_row]
                now_ns = self.get_clock().now().nanoseconds
                stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                value = {'state': 'ok', 'detections': detections, 'image_width': w, 'image_height': h,
                         'yolo_start_row': self.yolo_start_row, 'yolo_max_row': self.yolo_max_row,
                         'stamp_ns': stamp_ns, 'result_stamp_ns': now_ns,
                         'camera_age_s': (now_ns - stamp_ns) / 1e9 if stamp_ns else None,
                         'local_age_s': time.monotonic() - received,
                         'inference_ms': (inference_end - inference_start) * 1000,
                         'total_ms': (time.monotonic() - start) * 1000,
                         'green_light_seen': green_seen, 'green_light_start': green_open}
            except Exception as error:
                self.get_logger().error(f'YOLO inference failed: {error}')
                self.green_count = 0
                self.green_pub.publish(Bool(data=False))
                value = {'state': 'error', 'error': str(error), 'detections': []}
            self.pub.publish(String(data=json.dumps(value, ensure_ascii=False, allow_nan=False)))

    def close_worker(self):
        with self.condition:
            self.stopping = True
            self.condition.notify_all()
        self.worker.join()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close_worker()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
