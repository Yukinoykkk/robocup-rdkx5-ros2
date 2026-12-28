"""Image steering with a constant single rear-drive speed sent to STM32."""

from dataclasses import asdict
import fcntl
import json
import os
import select
import termios
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from carbot_vision.steering_control import SteeringConfig, SteeringController
from carbot_vision.stm32_protocol import DiagnosticParser, steering_frame


# Forward rear-drive target, mm/s (integer 0..255); persisted for every boot.
# Set 0 for initial wiring/encoder checks or to disable driving.
RDK_DRIVE_SPEED_MM_S = 100


class VisualSteeringNode(Node):
    def __init__(self):
        super().__init__('visual_steering')
        steering_frame(80, RDK_DRIVE_SPEED_MM_S)  # Validate before opening UART.
        self.declare_parameter('serial_device', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('image_topic', '/image')
        self.declare_parameter('image_type', 'compressed')
        image_type = str(self.get_parameter('image_type').value).lower()
        if image_type not in ('compressed', 'raw'):
            raise ValueError("image_type must be 'compressed' or 'raw'")
        for name, value in asdict(SteeringConfig()).items():
            self.declare_parameter(name, value)
        self.controller = SteeringController(SteeringConfig(**{
            name: float(self.get_parameter(name).value) for name in asdict(SteeringConfig())
        }))
        self.device = str(self.get_parameter('serial_device').value)
        self.baud = int(self.get_parameter('baud_rate').value)
        if getattr(termios, f'B{self.baud}', None) is None:
            raise ValueError(f'Unsupported baud rate: {self.baud}')
        self.fd = None
        self.last_open = -float('inf')
        self.last_log = -float('inf')
        self.parser = DiagnosticParser()
        self.status = None
        self.status_time = None
        self.sent_command = 80
        self.sent_speed = 0
        self.camera_ready = False
        self.stm32_ready = False
        self.last_handshake = None
        self.image_subscription = self.create_subscription(
            CompressedImage if image_type == 'compressed' else Image,
            str(self.get_parameter('image_topic').value), self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub = self.create_publisher(String, '/visual_steering/status', 1)
        self.subscription = self.create_subscription(
            Vector3Stamped, '/road_vision/control_sample', self.on_sample, 1)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.timer = self.create_timer(0.02, self.tick)
        self.get_logger().info(
            'Visual steering: left=60 center=80 right=105; '
            f'rear drive target={RDK_DRIVE_SPEED_MM_S} mm/s')

    def on_parameters(self, parameters):
        values = asdict(self.controller.config)
        changed = False
        for p in parameters:
            if p.name in ('serial_device', 'baud_rate', 'image_topic', 'image_type'):
                return SetParametersResult(successful=False, reason='Restart node to change I/O settings')
            if p.name in values:
                if isinstance(p.value, bool) or not isinstance(p.value, (int, float)):
                    return SetParametersResult(successful=False, reason=f'{p.name} must be numeric')
                values[p.name] = float(p.value)
                changed = True
        try:
            config = SteeringConfig(**values)
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        if changed:
            self.controller.configure(config)
        return SetParametersResult(successful=True)

    def on_image(self, msg):
        # Latch the first nonempty camera image, independently of lane detection.
        # Later missing/invalid lane samples do not revoke permission to drive.
        if msg.data:
            self.camera_ready = True

    def on_sample(self, msg):
        # Each delivered scan result is evaluated on arrival. Camera timestamps
        # remain diagnostic data, not an actuator acceptance condition.
        self.controller.observe(msg.vector.x, msg.vector.y == 1.0,
                                time.monotonic(), msg.vector.z == 1.0)

    def close_uart(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
        self.parser = DiagnosticParser()
        self.controller.reset()
        self.controller.command = self.controller.config.center
        self.controller.last_step = None
        self.status = None
        self.status_time = None
        self.stm32_ready = False
        self.last_handshake = None

    def open_uart(self, now):
        if self.fd is not None:
            return True
        if now - self.last_open < 2.0:
            return False
        self.last_open = now
        fd = None
        try:
            fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            # Exclude ordinary new openers; privileged/root programs can bypass
            # TIOCEXCL, so old calibration programs must still be stopped first.
            fcntl.ioctl(fd, termios.TIOCEXCL)
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
            attrs[4] = attrs[5] = getattr(termios, f'B{self.baud}')
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
            self.fd = fd
            self.stm32_ready = False
            self.last_handshake = None
            self.controller.reset()
            self.controller.command = 80.0
            self.controller.last_step = None
            self.get_logger().info(f'Opened {self.device} at {self.baud}; starting zero-speed handshake')
            return True
        except (OSError, termios.error) as exc:
            if fd is not None:
                os.close(fd)
            self.get_logger().error(f'UART unavailable: {exc}')
            return False

    def send_command(self, command, speed):
        frame = steering_frame(command, speed)
        if os.write(self.fd, frame) != len(frame):
            raise OSError('Partial UART write')
        self.sent_command = command
        self.sent_speed = speed

    def tick(self):
        now = time.monotonic()
        if self.open_uart(now):
            try:
                # Always send a zero-speed frame first, including after reconnect.
                first_handshake = self.last_handshake is None
                if first_handshake:
                    self.send_command(80, 0)
                    self.last_handshake = now
                received = False
                # Bound polling work; this timer is not the command send rate.
                for _ in range(4):
                    if not select.select([self.fd], [], [], 0)[0]:
                        break
                    try:
                        data = os.read(self.fd, 256)
                    except BlockingIOError:
                        break
                    if not data:
                        raise OSError('UART disconnected')
                    for status in self.parser.feed(data):
                        self.status, self.status_time = status, now
                        received = True
                if received:
                    self.stm32_ready = True
                    # Coalesce queued diagnostics into one latest reply. The
                    # first handshake already supplies this tick's safe reply.
                    if not first_handshake:
                        command = self.controller.step(now) if self.camera_ready else 80
                        speed = RDK_DRIVE_SPEED_MM_S if self.camera_ready else 0
                        self.send_command(command, speed)
                elif not self.stm32_ready and now - self.last_handshake >= 0.2:
                    self.send_command(80, 0)
                    self.last_handshake = now
            except (OSError, termios.error) as exc:
                self.get_logger().error(f'UART I/O failed: {exc}')
                self.close_uart()
                self.last_open = now
        if now - self.last_log >= 0.5:
            self.last_log = now
            c = self.controller
            report = {
                'state': c.state if self.fd is not None else 'UART_OFFLINE',
                'link_state': ('UART_OFFLINE' if self.fd is None else
                               'WAIT_STM32' if not self.stm32_ready else
                               'WAIT_CAMERA' if not self.camera_ready else 'RUNNING'),
                'camera_ready': self.camera_ready,
                'error_px': round(c.error_px, 2),
                'filtered_error': round(c.filtered_error, 3),
                'target': round(c.target, 2),
                'command': self.sent_command if self.fd is not None else None,
                # Last successfully written command; offline does not imply stop.
                'speed': self.sent_speed,
                'stm32_age_s': None if self.status_time is None else round(now - self.status_time, 2),
                'stm32': self.status,
            }
            text = json.dumps(report, allow_nan=False)
            self.pub.publish(String(data=text))
            self.get_logger().info(text)

    def destroy_node(self):
        if self.fd is not None:
            try:
                self.send_command(80, 0)
            except OSError:
                self.get_logger().error('Shutdown zero-speed command failed; STM32 may retain its last command')
        self.close_uart()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VisualSteeringNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
