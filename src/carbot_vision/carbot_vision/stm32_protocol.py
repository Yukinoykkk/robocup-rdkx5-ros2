"""Framed eight-byte drive requests and eighteen-byte diagnostic responses."""


def request_crc(data):
    """CRC-8/SMBUS: polynomial 0x07, initial zero, no reflection/xor-out."""
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xff
    return crc


def steering_frame(command, speed=0):
    command = max(60, min(105, int(command)))
    if isinstance(speed, bool) or not isinstance(speed, int) or not 0 <= speed <= 255:
        raise ValueError('speed must be an integer in 0..255 mm/s')
    # Preserve speed/direction/angle offsets; reserved bytes carry framing.
    frame = bytes((speed, 0, command, 0xa5, 0x5a, 0x01))
    return frame + bytes((request_crc(frame), 0x7d))


class DiagnosticParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while True:
            start = self.buffer.find(b'\xa5\x5a')
            if start < 0:
                # Preserve a split header across reads.
                self.buffer[:] = b'\xa5' if self.buffer[-1:] == b'\xa5' else b''
                break
            del self.buffer[:start]
            if len(self.buffer) < 18:
                break
            frame = bytes(self.buffer[:18])
            checksum = 0
            for value in frame[:16]:
                checksum ^= value
            if frame[17] != 0x7d or frame[16] != checksum:
                del self.buffer[0]
                continue
            del self.buffer[:18]
            result.append({
                'rx_count': int.from_bytes(frame[2:4], 'big'),
                'request_angle': frame[4],
                'theoretical_angle': frame[5],
                'servo_pwm': int.from_bytes(frame[6:8], 'big'),
                # Single rear-drive firmware: first speed pair is motor D.
                'drive_target': int.from_bytes(frame[8:10], 'big', signed=True),
                'drive_actual': int.from_bytes(frame[10:12], 'big', signed=True),
                'left_target': int.from_bytes(frame[8:10], 'big', signed=True),
                'left_actual': int.from_bytes(frame[10:12], 'big', signed=True),
                'right_target': int.from_bytes(frame[12:14], 'big', signed=True),
                'right_actual': int.from_bytes(frame[14:16], 'big', signed=True),
            })
        return result
