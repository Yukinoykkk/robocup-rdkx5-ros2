import os
import select
import termios
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Stm32UartServoTest(Node):
    def __init__(self):
        super().__init__('stm32_uart_servo_test')
        self.declare_parameter('serial_device', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('angles_deg', [60, 90, 120, 90])
        self.declare_parameter('dwell_seconds', 1.0)
        self.declare_parameter('speed', 0)
        self.declare_parameter('direction', 0)

        self.device = str(self.get_parameter('serial_device').value)
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.angles = [int(v) for v in self.get_parameter('angles_deg').value] or [90]
        self.dwell_seconds = float(self.get_parameter('dwell_seconds').value)
        self.speed = max(0, min(255, int(self.get_parameter('speed').value)))
        self.direction = 1 if int(self.get_parameter('direction').value) else 0
        self.serial_fd = None
        self.angle_index = 0
        self.last_send_time = 0.0
        self.last_open_attempt = 0.0
        self.rx_buffer = bytearray()

        self.sent_pub = self.create_publisher(String, '/stm32_uart/last_sent', 10)
        self.received_pub = self.create_publisher(String, '/stm32_uart/raw_received', 10)
        self.timer = self.create_timer(0.02, self._tick)
        self.get_logger().info(
            f'UART servo test configured: device={self.device}, '
            f'baud={self.baud_rate}, angles={self.angles}, '
            f'dwell={self.dwell_seconds}s, speed={self.speed}')

    def _open_uart(self):
        if self.serial_fd is not None:
            return True
        now = time.monotonic()
        if now - self.last_open_attempt < 2.0:
            return False
        self.last_open_attempt = now
        try:
            fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
            attrs[3] = 0
            baud = getattr(termios, f'B{self.baud_rate}', None)
            if baud is None:
                raise ValueError(f'Unsupported baud rate: {self.baud_rate}')
            attrs[4] = baud
            attrs[5] = baud
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            self.serial_fd = fd
            self.get_logger().info(f'Opened STM32 UART: {self.device} at {self.baud_rate} 8N1')
            return True
        except (OSError, termios.error) as exc:
            self.get_logger().error(f'Cannot open STM32 UART {self.device}: {exc}')
            return False

    def _close_uart(self):
        if self.serial_fd is not None:
            try:
                os.close(self.serial_fd)
            except OSError:
                pass
            self.serial_fd = None

    def _send_frame(self, angle):
        angle = max(0, min(180, int(angle)))
        frame = bytes((self.speed, self.direction, angle, 0, 0, 0, 0, 0))
        try:
            os.write(self.serial_fd, frame)
            msg = String()
            msg.data = f'angle={angle} speed={self.speed} direction={self.direction} frame={frame.hex(" ")}'
            self.sent_pub.publish(msg)
            self.get_logger().info(msg.data)
            return True
        except OSError as exc:
            self.get_logger().error(f'UART write failed: {exc}')
            self._close_uart()
            return False

    def _read_bytes(self):
        if self.serial_fd is None:
            return
        try:
            while select.select([self.serial_fd], [], [], 0)[0]:
                data = os.read(self.serial_fd, 256)
                if not data:
                    break
                self.rx_buffer.extend(data)
                msg = String()
                msg.data = data.hex(' ')
                self.received_pub.publish(msg)
                self._parse_diagnostic_frames()
        except OSError as exc:
            self.get_logger().error(f'UART read failed: {exc}')
            self._close_uart()

    @staticmethod
    def _signed16(high, low):
        value = (high << 8) | low
        return value - 0x10000 if value & 0x8000 else value

    def _parse_diagnostic_frames(self):
        while len(self.rx_buffer) >= 18:
            header_index = self.rx_buffer.find(b'\xA5\x5A')
            if header_index < 0:
                self.rx_buffer.clear()
                return
            if header_index:
                del self.rx_buffer[:header_index]
            if len(self.rx_buffer) < 18:
                return

            frame = bytes(self.rx_buffer[:18])
            checksum = 0
            for value in frame[:16]:
                checksum ^= value
            if frame[17] != 0x7D or frame[16] != checksum:
                del self.rx_buffer[0]
                continue

            del self.rx_buffer[:18]
            receive_count = (frame[2] << 8) | frame[3]
            request_angle = frame[4]
            theoretical_angle = frame[5]
            servo_pwm = (frame[6] << 8) | frame[7]
            left_target = self._signed16(frame[8], frame[9])
            left_actual = self._signed16(frame[10], frame[11])
            right_target = self._signed16(frame[12], frame[13])
            right_actual = self._signed16(frame[14], frame[15])
            self.get_logger().info(
                'STM32 STATUS: '
                f'rx_count={receive_count} '
                f'request_angle={request_angle}deg '
                f'theoretical_angle={theoretical_angle}deg '
                f'servo_pwm={servo_pwm} '
                f'left_target={left_target}mm/s '
                f'left_actual={left_actual}mm/s '
                f'right_target={right_target}mm/s '
                f'right_actual={right_actual}mm/s')

    def _tick(self):
        if not self._open_uart():
            return
        self._read_bytes()
        now = time.monotonic()
        if now - self.last_send_time >= self.dwell_seconds:
            if self._send_frame(self.angles[self.angle_index]):
                self.angle_index = (self.angle_index + 1) % len(self.angles)
                self.last_send_time = now

    def destroy_node(self):
        self._close_uart()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Stm32UartServoTest()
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
