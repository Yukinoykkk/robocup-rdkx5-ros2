"""Two independent JPEG streams: no decoding, composition, or re-encoding."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


PAGE = '''<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>RDK 图像</title>
<style>body{margin:0;background:#10151c;color:#eee;font-family:system-ui}main{max-width:900px;margin:auto;padding:12px}img{display:block;width:100%;height:auto;background:#222}h2{font-size:18px}.remote{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:300px;margin:12px auto}.remote button{padding:14px;border:0;border-radius:8px;background:#2d8cff;color:#fff;font-size:20px}.remote .up{grid-column:2}.remote .left{grid-column:1;grid-row:2}.remote .down{grid-column:2;grid-row:2}.remote .right{grid-column:3;grid-row:2}.hint{color:#9fb1c5;text-align:center}.state{white-space:pre-wrap;background:#0d1218;border-radius:8px;padding:8px;font:12px monospace}</style></head>
<body><main><h2>遥控接管</h2><div class="remote"><button class="up" onclick="remote('up')">上</button><button class="left" onclick="remote('left')">左</button><button class="down" onclick="remote('down')">下</button><button class="right" onclick="remote('right')">右</button></div><div class="hint">先在 8081 页面切换为“遥控接管”，再使用这里的按钮。</div><div id="remote_state" class="state">等待控制结果...</div><h2>原始图像</h2><img src="/stream/raw" alt="等待原图"><h2>二值化扫线图</h2><img src="/stream/mask" alt="等待二值化图"></main><script>async function remote(action){try{const r=await fetch('/api/remote',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action})});const x=await r.json();document.getElementById('remote_state').textContent=x.ok?'已发送：'+action:'失败：'+(x.error||'未知错误')}catch(e){document.getElementById('remote_state').textContent='请求失败：'+e}}</script></body></html>'''


class ImageWeb(Node):
    def __init__(self):
        super().__init__('carbot_image_web')
        port = int(self.declare_parameter('port', 8000).value)
        raw_topic = str(self.declare_parameter('raw_topic', '/image').value)
        mask_topic = str(self.declare_parameter('mask_topic', '/road_vision/mask_image/compressed').value)
        fps = float(self.declare_parameter('max_fps', 20.0).value)
        if fps <= 0:
            raise ValueError('max_fps must be positive')
        self.period = 1.0 / fps
        self.condition = threading.Condition()
        self.frames = {}
        self.sequence = {'raw': 0, 'mask': 0}
        self.stopping = False
        self.control_get = self.create_client(GetParameters, '/visual_steering/get_parameters')
        self.control_set = self.create_client(SetParametersAtomically, '/visual_steering/set_parameters_atomically')
        self.remote_pub = self.create_publisher(String, '/visual_steering/remote_command', 10)
        self.raw_sub = self.create_subscription(CompressedImage, raw_topic, lambda m: self.receive('raw', m), 1)
        self.mask_sub = self.create_subscription(CompressedImage, mask_topic, lambda m: self.receive('mask', m), 1)
        self.server = ThreadingHTTPServer(('0.0.0.0', port), self.handler())
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.get_logger().info(f'Image web at :{port}, raw={raw_topic}, mask={mask_topic}')

    def receive(self, channel, msg):
        # The existing camera and lane topics are JPEG CompressedImage messages.
        raw = bytes(msg.data)
        if not raw.startswith(b'\xff\xd8'):
            return
        with self.condition:
            self.frames[channel] = raw
            self.sequence[channel] += 1
            self.condition.notify_all()

    def change_speed(self, action):
        if not self.control_get.wait_for_service(timeout_sec=0.5):
            return False, 'parameter service unavailable'
        request = GetParameters.Request(); request.names = ['drive_speed_mm_s']
        future = self.control_get.call_async(request)
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return False, 'parameter read timeout'
        value = future.result().values[0]
        if value.type != Parameter.Type.INTEGER.value:
            return False, 'drive_speed_mm_s is not an integer'
        delta = 30 if action == 'up' else -30
        target = max(-255, min(255, value.integer_value + delta))
        if not self.control_set.wait_for_service(timeout_sec=0.5):
            return False, 'parameter service unavailable'
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter('drive_speed_mm_s', Parameter.Type.INTEGER, target).to_parameter_msg()]
        future = self.control_set.call_async(request)
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return False, 'parameter update timeout'
        result = future.result().result
        return bool(result.successful), result.reason

    def remote(self, action):
        if action in ('up', 'down'):
            return self.change_speed(action)
        if action in ('left', 'right'):
            self.remote_pub.publish(String(data=action))
            return True, ''
        return False, 'invalid remote action'

    def handler(self):
        node = self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                self.connection.settimeout(5.0)
                path = urlparse(self.path).path
                if path == '/':
                    raw = PAGE.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                    return
                channel = path.removeprefix('/stream/')
                if not path.startswith('/stream/') or channel not in ('raw', 'mask'):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                last_sequence = -1
                next_send = 0.0
                try:
                    while True:
                        with node.condition:
                            while not node.stopping and (channel not in node.frames or node.sequence[channel] == last_sequence or time.monotonic() < next_send):
                                delay = max(0.001, next_send - time.monotonic()) if channel in node.frames and node.sequence[channel] != last_sequence else 1.0
                                node.condition.wait(timeout=delay)
                            if node.stopping:
                                return
                            raw = node.frames[channel]
                            last_sequence = node.sequence[channel]
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(raw)).encode() + b'\r\n\r\n')
                        self.wfile.write(raw)
                        self.wfile.write(b'\r\n')
                        self.wfile.flush()
                        next_send = time.monotonic() + node.period
                except (OSError, TimeoutError):
                    pass
            def do_POST(self):
                path = urlparse(self.path).path
                if path != '/api/remote':
                    self.send_error(404); return
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    body = json.loads(self.rfile.read(size) or b'{}')
                    ok, error = node.remote(body.get('action'))
                    raw = json.dumps({'ok': ok, **({'error': error} if error else {})}, ensure_ascii=False).encode()
                    self.send_response(200 if ok else 400)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Content-Length', str(len(raw))); self.end_headers(); self.wfile.write(raw)
                except Exception as error:
                    raw = json.dumps({'ok': False, 'error': str(error)}, ensure_ascii=False).encode()
                    self.send_response(400); self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Content-Length', str(len(raw))); self.end_headers(); self.wfile.write(raw)

        return Handler

    def close_server(self):
        with self.condition:
            self.stopping = True
            self.condition.notify_all()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()


def main(args=None):
    rclpy.init(args=args)
    node = ImageWeb()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_server()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
