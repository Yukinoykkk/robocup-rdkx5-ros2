#!/usr/bin/env python3
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger


CONTROL_PARAMS = (
    'drive_speed_mm_s', 'start_speed_mm_s', 'green_speed_mm_s', 'running_min_speed_mm_s', 'speed_error_max_px', 'green_delay_s', 'vision_error_delay_s', 'servo_enable', 'kp', 'kd', 'error_scale_px',
    'deadband_px', 'slew_rate')
INERTIAL_PARAMS = ('inertial_replay_speed_mm_s', 'heading_gain_servo_per_rad', 'lookahead_base_m', 'lookahead_time_s')
VISION_PARAMS = (
    'white_max_s', 'white_min_v', 'white_min_l',
    'scan_top_row', 'scan_bottom_row',
    'min_segment_width', 'min_row_lane_width_px')
YOLO_PARAMS = ('yolo_start_row', 'yolo_max_row')
TRAFFIC_SIGN_NAMES = ('go_straight', 'turn_left', 'turn_right', 'u_turn', 'park', 'barrier', 'xin')
TRAFFIC_SIGN_PARAMS = tuple(f'traffic_signs.{sign}.{field}' for sign in TRAFFIC_SIGN_NAMES for field in ('x_min', 'x_max', 'y_min', 'y_max', 'valid_frames', 'wait_disappear', 'disappear_frames')) + ('traffic_signs.barrier.min_area_px2', 'traffic_signs.xin.min_area_px2')


PAGE = r'''<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>RDK 调参</title>
<style>body{font-family:system-ui;margin:0;background:#10151c;color:#eee}main{max-width:720px;margin:auto;padding:16px}section{background:#1b2430;border-radius:12px;padding:14px;margin:12px 0}h1{font-size:22px}h2{font-size:17px;margin:0 0 10px}.row{display:flex;align-items:center;gap:10px;margin:9px 0}.row label{flex:1}.row input{width:130px;padding:8px;border-radius:6px;border:1px solid #536274;background:#0e141b;color:#fff}.row button,.remote button{padding:12px 18px;border:0;border-radius:8px;background:#2d8cff;color:#fff;font-size:18px}.remote{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;max-width:300px;margin:auto;text-align:center}.remote .up{grid-column:2}.remote .left{grid-column:1;grid-row:2}.remote .down{grid-column:2;grid-row:2}.remote .right{grid-column:3;grid-row:2}.state{white-space:pre-wrap;background:#0d1218;border-radius:8px;padding:10px;font:12px monospace;min-height:40px}.hint{color:#9fb1c5;font-size:12px}button.stop{background:#d44747}</style></head>
<body><main><h1>RDK X5 在线调参</h1><div class="hint">参数直接写入 ROS 2 节点，并由节点保存到持久化 YAML。图像行号范围为 0..479，0 最远，479 最近。</div><section><h2>车辆控制</h2><div id="control"></div><div class="hint">自动视觉模式下，绿灯后按绿灯速度直行并接受视觉、惯导和 YOLO 控制；遥控接管模式下，速度只由速度输入框和上下按钮改变，舵机只由左右按钮改变。修改延迟前请停车。</div><div id="vision_delay_status" class="state">等待视觉状态...</div><button class="stop" onclick="setv('drive_speed_mm_s',0)">后轮立即停止</button></section><section><h2>手机遥控器</h2><div class="remote"><button class="up" onclick="remote('up')">上</button><button class="left" onclick="remote('left')">左</button><button class="down" onclick="remote('down')">下</button><button class="right" onclick="remote('right')">右</button></div><div class="hint">遥控接管模式下，上/下每次改变速度 30；左/右每次改变舵机 5。</div></section><section><h2>转向环</h2><div id="steer"></div></section><section><h2>二值化与处理范围</h2><div id="vision"></div></section><section><h2>YOLO 检测结果</h2><div id="traffic_signs"></div><div id="triggered_signs" class="state">暂无已触发标志</div><div id="yolo_params"></div><div id="yolo" class="state">等待检测结果...</div></section><section><h2>惯导路径 Demo</h2><div id="path_rows"></div><div id="inertial"></div><div class="remote"><button onclick="pathAction('start_recording')">开始录制</button><button onclick="pathAction('end_recording')">结束录制</button><button onclick="pathAction('replay')">复现</button><button class="stop" onclick="pathAction('stop')">停止惯导</button></div><div id="path_summary" class="hint"></div><div id="path_status" class="state">等待惯导状态...</div></section><section><h2>实时状态</h2><div id="status" class="state">读取中...</div></section></main>
<script>const groups={traffic_signs:[] ,control:['drive_speed_mm_s','green_speed_mm_s','start_speed_mm_s','running_min_speed_mm_s','speed_error_max_px','green_delay_s','vision_error_delay_s','servo_enable'],inertial:['inertial_replay_speed_mm_s','heading_gain_servo_per_rad','lookahead_base_m','lookahead_time_s'],steer:['kp','kd','error_scale_px','deadband_px','slew_rate'],vision:['white_max_s','white_min_v','white_min_l','scan_top_row','scan_bottom_row','min_segment_width','min_row_lane_width_px'],yolo_params:['yolo_start_row','yolo_max_row']};const TRAFFIC_SIGN_NAMES=['go_straight','turn_left','turn_right','u_turn','park','barrier','xin'];let vals={};
const signLabels={go_straight:'直行',turn_left:'左转',turn_right:'右转',u_turn:'掉头',park:'停车',barrier:'障碍物1（barrier）',xin:'障碍物2（xin）',red_light:'红灯',green_light:'绿灯'};
function renderTrafficParams(){document.getElementById('traffic_signs').innerHTML=TRAFFIC_SIGN_NAMES.map(sign=>`<section><h3>${signLabels[sign]}</h3>`+['x_min','x_max','y_min','y_max','valid_frames','disappear_frames'].concat((sign==='barrier'||sign==='xin')?['min_area_px2']:[]).map(field=>{const n=`traffic_signs.${sign}.${field}`;return `<div class="row"><label>${field}</label><input id="i_${n}" type="number" step="1" value="${vals[n]??''}"><button onclick="setv('${n}',document.getElementById('i_${n}').value)">应用</button></div>`}).join('')+`<div class="row"><label>wait_disappear</label><button onclick="setv('traffic_signs.${sign}.wait_disappear',${!vals[`traffic_signs.${sign}.wait_disappear`]})">${vals[`traffic_signs.${sign}.wait_disappear`]? '等待消失：开':'等待消失：关'}</button></div></section>`).join('')}

async function refresh(){try{let r=await fetch('/api/params');let payload=await r.json();if(!r.ok||payload.error){const message='参数读取失败：'+(payload.error||('HTTP '+r.status));for(const id of ['traffic_signs','control','inertial','steer','vision','yolo_params'])document.getElementById(id).textContent=message;return}vals=payload;renderTrafficParams();for(const [id,names] of Object.entries(groups)){if(id==='traffic_signs')continue;document.getElementById(id).innerHTML=names.map(n=>{let v=vals[n];if(n==='servo_enable')return `<div class="row"><label>控制模式</label><button onclick="setv('${n}',${v?'false':'true'})">${v?'自动视觉':'遥控接管'}</button></div>`;return `<div class="row"><label>${({drive_speed_mm_s:'目标速度 mm/s',start_speed_mm_s:'起步巡线速度 mm/s',green_speed_mm_s:'绿灯速度 mm/s',running_min_speed_mm_s:'运行最小速度 mm/s',speed_error_max_px:'限速最大误差 px',green_delay_s:'绿灯延迟 s',vision_error_delay_s:'视觉误差延迟 s',inertial_replay_speed_mm_s:'惯导复现速度 mm/s',heading_gain_servo_per_rad:'惯导航向增益（单位/rad）',lookahead_base_m:'基础前瞻距离 m',lookahead_time_s:'速度前瞻时间 s',min_segment_width:'最小白段宽度 px',min_row_lane_width_px:'每行最小赛道宽度 px',yolo_start_row:'YOLO开始行',yolo_max_row:'YOLO最大行'})[n]||n}</label><input id="i_${n}" type="number" step="any" value="${v??''}"><button onclick="setv('${n}',document.getElementById('i_${n}').value)">应用</button></div>`}).join('')}}catch(error){for(const id of ['traffic_signs','control','inertial','steer','vision','yolo_params'])document.getElementById(id).textContent='参数读取失败：'+error}}
async function setv(n,v){let value=v;if(n.endsWith('wait_disappear'))value=String(v).toLowerCase();else if(n==='servo_enable')value=String(v).toLowerCase();else{value=Number(v);if(!Number.isFinite(value)){alert('请输入有效数字');return}if(['drive_speed_mm_s','start_speed_mm_s','green_speed_mm_s','running_min_speed_mm_s','inertial_replay_speed_mm_s','white_max_s','white_min_v','white_min_l','scan_top_row','scan_bottom_row','min_segment_width','min_row_lane_width_px','yolo_start_row','yolo_max_row','traffic_signs.go_straight.x_min','traffic_signs.go_straight.x_max','traffic_signs.go_straight.y_min','traffic_signs.go_straight.y_max','traffic_signs.go_straight.valid_frames','traffic_signs.go_straight.disappear_frames','traffic_signs.turn_left.x_min','traffic_signs.turn_left.x_max','traffic_signs.turn_left.y_min','traffic_signs.turn_left.y_max','traffic_signs.turn_left.valid_frames','traffic_signs.turn_left.disappear_frames','traffic_signs.turn_right.x_min','traffic_signs.turn_right.x_max','traffic_signs.turn_right.y_min','traffic_signs.turn_right.y_max','traffic_signs.turn_right.valid_frames','traffic_signs.turn_right.disappear_frames','traffic_signs.u_turn.x_min','traffic_signs.u_turn.x_max','traffic_signs.u_turn.y_min','traffic_signs.u_turn.y_max','traffic_signs.u_turn.valid_frames','traffic_signs.u_turn.disappear_frames','traffic_signs.park.x_min','traffic_signs.park.x_max','traffic_signs.park.y_min','traffic_signs.park.y_max','traffic_signs.park.valid_frames','traffic_signs.park.disappear_frames','traffic_signs.barrier.x_min','traffic_signs.barrier.x_max','traffic_signs.barrier.y_min','traffic_signs.barrier.y_max','traffic_signs.barrier.valid_frames','traffic_signs.barrier.disappear_frames','traffic_signs.barrier.min_area_px2','traffic_signs.xin.x_min','traffic_signs.xin.x_max','traffic_signs.xin.y_min','traffic_signs.xin.y_max','traffic_signs.xin.valid_frames','traffic_signs.xin.disappear_frames','traffic_signs.xin.min_area_px2'].includes(n))value=Math.trunc(value)}let r=await fetch('/api/params',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name:n,value:value})});let x=await r.json();if(!x.ok){alert(x.error||'参数修改失败');return}await refresh()}
async function remote(action){let r=await fetch('/api/remote',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action})});let x=await r.json();if(!x.ok){alert(x.error||'遥控命令失败');return}if(action==='up'||action==='down')await refresh();}
function renderYolo(data){const box=document.getElementById('yolo');if(!data||!Array.isArray(data.detections)){box.textContent='等待检测结果...';return}if(data.stale){box.textContent='检测结果已过期，等待新结果';return}if(data.state==='error'){box.textContent='检测失败：'+(data.error||'未知错误');return}if(!data.detections.length){box.textContent='未检测到目标';return}const age=data.age_s==null?'':`\n数据年龄：${Number(data.age_s).toFixed(2)} s`;box.textContent=data.detections.map((d,i)=>{const rawName=d.name??('class_'+d.class_id);const name=signLabels[rawName]??rawName;const score=Number(d.confidence);const x=Number(d.center_x),y=Number(d.center_y);const center=Number.isFinite(x)&&Number.isFinite(y)?`中心点 [${Math.round(x)}, ${Math.round(y)}]`:'中心点未知';const x0=Number(d.x_min),y0=Number(d.y_min),x1=Number(d.x_max),y1=Number(d.y_max),area=Number(d.area_px2);const box=Number.isFinite(x0)&&Number.isFinite(y0)&&Number.isFinite(x1)&&Number.isFinite(y1)?`左上 [${Math.round(x0)}, ${Math.round(y0)}] 右下 [${Math.round(x1)}, ${Math.round(y1)}]`:'框坐标未知';const areaText=Number.isFinite(area)?`面积 ${Math.round(area)} px²`:'面积未知';return `${i+1}. ${name}  置信度 ${(Number.isFinite(score)?score:0).toFixed(3)}  ${center}  ${box}  ${areaText}`}).join('\n')+age}
function renderVisionDelay(d){const names={WAIT_GREEN:'等待绿灯',GREEN_WAIT:'绿灯直行等待',RESET_WAIT:'等待扫线重置确认',BUFFERING:'等待首个有效误差到期',TRACKING:'延时视觉巡线',SUSPENDED:'视觉控制暂停',FAULT:'视觉异常，已请求停车'};document.getElementById('vision_delay_status').textContent=`${names[d.vision_phase]||'等待状态'}\n扫线核心：${d.scan_backend||'未知'}；绿灯等待剩余：${Number(d.green_remaining_s||0).toFixed(2)} s\n排队：${d.vision_queue_size||0} 帧；收到序号：${d.vision_received_sequence||0}；已消费序号：${d.vision_applied_sequence||0}\n最近消费样本等待：${Number(d.vision_applied_age_s||0).toFixed(3)} s${d.vision_error?'\n异常：'+d.vision_error:''}`;}
function renderTriggered(d){const items=Array.isArray(d.triggered_signs)?d.triggered_signs:[];document.getElementById('triggered_signs').textContent=items.length?items.map((x,i)=>`${i+1}. ${signLabels[x]??x}`).join('\n'):'暂无已触发标志';}
const pathNames={straight:'直行',left:'左转',right:'右转',u_turn:'掉头',park:'停车',barrier:'避障'};async function selectPath(p){let r=await fetch('/api/path/select',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({path:p})});let x=await r.json();if(!x.ok)alert(x.error||'选择路径失败');}function renderPaths(data){const current=data?.selected_path;const timed=['straight','left','right','u_turn','park','barrier'].includes(current);const count=Number(data.segment_count||0);const index=data.mode==='REPLAYING'?Number(data.segment_index||0)+1:(data.completed?count:0);document.getElementById('path_summary').textContent=timed?`${pathNames[current]}：时间录制/回放。使用录制的速度和舵机，普通路径的复现速度、航向增益和前瞻参数不影响当前动作。\n状态 ${data.mode||'等待'}；动作 ${index}/${count}；总时长 ${Number(data.total_duration_s||0).toFixed(2)} s；已回放 ${Number(data.elapsed_s||0).toFixed(2)} s；目标速度 ${data.target_speed_mm_s??0} mm/s；舵机 ${data.servo_command??'-'}。${data.error?' 异常：'+data.error:''}`:'普通路径：按实际里程与航向复现。';document.getElementById('path_rows').innerHTML=Object.entries(pathNames).map(([k,v])=>`<div class="row"><label>${v} ${current===k?'（当前）':''}</label><button onclick="selectPath('${k}')">选择标志</button><button onclick="pathAction('stop')">取消惯导</button></div>`).join('')}async function pathAction(a){let r=await fetch('/api/path/'+a,{method:'POST'});let x=await r.json();if(!x.ok)alert(x.error||x.message||'惯导操作失败')}async function status(){try{let r=await fetch('/api/status');let data=await r.json();let yolo=data.yolo_detections;delete data.yolo_detections;renderYolo(yolo);renderVisionDelay(data);renderTriggered(data);document.getElementById('status').textContent=JSON.stringify(data,null,2);renderPaths(data.inertial_path||{});document.getElementById('path_status').textContent=JSON.stringify(data.inertial_path||{},null,2)}catch(e){document.getElementById('status').textContent='状态服务暂不可用'}setTimeout(status,1000)}refresh();status();</script></body></html>'''


class TunerNode(Node):
    def __init__(self):
        super().__init__('carbot_tuner_web')
        self.control_client = self.create_client(SetParametersAtomically, '/visual_steering/set_parameters_atomically')
        self.inertial_client = self.create_client(SetParametersAtomically, '/inertial_path/set_parameters_atomically')
        self.inertial_get = self.create_client(GetParameters, '/inertial_path/get_parameters')
        self.vision_client = self.create_client(SetParametersAtomically, '/carbot_vision_node/set_parameters_atomically')
        self.control_get = self.create_client(GetParameters, '/visual_steering/get_parameters')
        self.vision_get = self.create_client(GetParameters, '/carbot_vision_node/get_parameters')
        self.yolo_client = self.create_client(SetParametersAtomically, '/carbot_yolo/set_parameters_atomically')
        self.yolo_get = self.create_client(GetParameters, '/carbot_yolo/get_parameters')
        self.data = {}
        self.lock = threading.Lock()
        self.speed_lock = threading.RLock()
        self.create_subscription(String, '/visual_steering/status', self.status_cb, 10)
        self.create_subscription(Float32, '/road_vision/lane_offset_px', lambda m: self.put('lane_offset_px', m.data), 10)
        self.create_subscription(Float32, '/road_vision/heading_error_px', lambda m: self.put('heading_error_px', m.data), 10)
        self.create_subscription(Float32, '/road_vision/steering_error', lambda m: self.put('steering_error', m.data), 10)
        self.create_subscription(Bool, '/road_vision/lane_valid', lambda m: self.put('lane_valid', m.data), 10)
        self.create_subscription(Vector3Stamped, '/road_vision/control_sample', lambda m: self.put('camera_sample', True), 10)
        self.create_subscription(String, '/road_vision/yolo_detections', self.yolo_cb, 10)
        self.create_subscription(String, '/inertial/path_status', self.path_status_cb, 10)
        self.path_clients = {name: self.create_client(Trigger, '/inertial_path/' + name) for name in ('start_recording', 'end_recording', 'replay', 'stop')}
        self.path_select_pub = self.create_publisher(String, '/inertial/select_path', 10)
        self.remote_pub = self.create_publisher(String, '/visual_steering/remote_command', 10)
        self.server = ThreadingHTTPServer(('0.0.0.0', int(self.declare_parameter('port', 8081).value)), self.handler())
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.get_logger().info('Tuner web listening on 0.0.0.0:8081')

    def put(self, key, value):
        with self.lock: self.data[key] = value

    def status_cb(self, msg):
        try: value = json.loads(msg.data)
        except json.JSONDecodeError: value = {'raw': msg.data}
        with self.lock: self.data.update(value)

    def yolo_cb(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or not isinstance(value.get('detections'), list):
                raise ValueError('expected object with detections list')
        except (TypeError, ValueError, json.JSONDecodeError) as error:
            self.get_logger().warn(f'Ignoring invalid YOLO detection JSON: {error}')
            return
        value['received_time'] = time.time()
        value['_received_mono'] = time.monotonic()
        value['age_s'] = 0.0
        with self.lock:
            self.data['yolo_detections'] = value

    def path_status_cb(self, msg):
        try: value = json.loads(msg.data)
        except json.JSONDecodeError: value = {'raw': msg.data}
        with self.lock: self.data['inertial_path'] = value

    def handler(self):
        node = self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_): pass
            def send_json(self, value, code=200):
                raw = json.dumps(value, ensure_ascii=False).encode()
                self.send_response(code); self.send_header('Content-Type','application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(raw))); self.end_headers(); self.wfile.write(raw)
            def do_GET(self):
                path = urlparse(self.path).path
                if path == '/':
                    raw = PAGE.encode(); self.send_response(200); self.send_header('Content-Type','text/html; charset=utf-8'); self.send_header('Content-Length',str(len(raw))); self.end_headers(); self.wfile.write(raw); return
                if path == '/api/status':
                    with node.lock: value = dict(node.data)
                    yolo = value.get('yolo_detections')
                    if isinstance(yolo, dict) and isinstance(yolo.get('received_time'), (int, float)):
                        yolo = dict(yolo)
                        yolo['age_s'] = max(0.0, time.monotonic() - yolo.pop('_received_mono'))
                        yolo['stale'] = yolo['age_s'] > 3.0
                        value['yolo_detections'] = yolo
                    self.send_json(value); return
                if path == '/api/params':
                    node.get_all(self.send_json); return
                self.send_json({'error':'not found'},404)
            def do_POST(self):
                path = urlparse(self.path).path
                try:
                    raw_body = self.rfile.read(int(self.headers.get('Content-Length','0')))
                    body = json.loads(raw_body) if raw_body else {}
                    if path.startswith('/api/path/'):
                        name = path.rsplit('/', 1)[-1]
                        if name == 'select':
                            selected = body.get('path')
                            if selected not in ('straight', 'left', 'right', 'u_turn', 'park', 'barrier'):
                                self.send_json({'ok':False,'error':'invalid path'},400); return
                            node.path_select_pub.publish(String(data=selected))
                            self.send_json({'ok':True,'selected_path':selected}); return
                        client = node.path_clients.get(name)
                        if client is None or not client.wait_for_service(timeout_sec=0.5):
                            self.send_json({'ok':False,'error':'inertial service unavailable'},503); return
                        future = client.call_async(Trigger.Request()); deadline = time.monotonic() + 1.0
                        while not future.done() and time.monotonic() < deadline: time.sleep(0.01)
                        if not future.done(): self.send_json({'ok':False,'error':'inertial service timeout'},504); return
                        result = future.result(); self.send_json({'ok':bool(result.success),'message':result.message}); return
                    if path == '/api/remote':
                        action = body.get('action')
                        if action not in ('up', 'down', 'left', 'right'):
                            self.send_json({'ok':False,'error':'invalid remote action'},400); return
                        if action in ('up', 'down'):
                            node.change_speed(action, self.send_json); return
                        node.remote_pub.publish(String(data=action))
                        self.send_json({'ok':True}); return
                    if path != '/api/params': self.send_json({'error':'not found'},404); return
                    node.set_one(body['name'],body['value'],self.send_json)
                except Exception as e: self.send_json({'ok':False,'error':str(e)},400)
        return Handler

    def change_speed(self, action, reply):
        with self.speed_lock:
            self.change_speed_locked(action, reply)

    def change_speed_locked(self, action, reply):
        if not self.control_get.wait_for_service(timeout_sec=0.5):
            reply({'ok':False,'error':'parameter service unavailable'},503); return
        req = GetParameters.Request(); req.names = ['drive_speed_mm_s']
        future = self.control_get.call_async(req)
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline: time.sleep(0.01)
        if not future.done():
            reply({'ok':False,'error':'parameter read timeout'},504); return
        current = future.result().values[0]
        if current.type != Parameter.Type.INTEGER.value:
            reply({'ok':False,'error':'drive_speed_mm_s is not an integer'},503); return
        delta = 30 if action == 'up' else -30
        self.set_one('drive_speed_mm_s', max(-255, min(255, current.integer_value + delta)), reply)

    def get_all(self, reply):
        names=list(CONTROL_PARAMS+VISION_PARAMS+YOLO_PARAMS+TRAFFIC_SIGN_PARAMS+INERTIAL_PARAMS)
        values={}
        pending=[]
        for client, group in ((self.control_get, CONTROL_PARAMS+TRAFFIC_SIGN_PARAMS),(self.vision_get, VISION_PARAMS),(self.yolo_get, YOLO_PARAMS),(self.inertial_get, INERTIAL_PARAMS)):
            if not client.wait_for_service(timeout_sec=0.2):
                if group == YOLO_PARAMS:
                    continue
                if group == INERTIAL_PARAMS:
                    continue
                reply({'error':'parameter service unavailable'},503); return
            req=GetParameters.Request(); req.names=list(group); pending.append((client.call_async(req),group))
        for future, group in pending:
            deadline = time.monotonic() + 1.0
            while not future.done() and time.monotonic() < deadline: time.sleep(0.01)
            if not future.done(): reply({'error':'parameter read timeout'},504); return
            for name,value in zip(group,future.result().values): values[name]=value.string_value if value.type==4 else (value.bool_value if value.type==1 else (value.integer_value if value.type==2 else value.double_value))
        reply(values)

    def set_one(self, name, raw, reply):
        if name == 'drive_speed_mm_s':
            with self.speed_lock:
                self.set_one_locked(name, raw, reply)
        else:
            self.set_one_locked(name, raw, reply)

    def set_one_locked(self, name, raw, reply):
        if name not in CONTROL_PARAMS+VISION_PARAMS+YOLO_PARAMS+INERTIAL_PARAMS+TRAFFIC_SIGN_PARAMS: reply({'ok':False,'error':'unknown parameter'},400); return
        try:
            if name.endswith('wait_disappear'):
                text = str(raw).strip().lower(); value=Parameter(name,Parameter.Type.BOOL,text in ('1','true','on'))
            elif name == 'servo_enable':
                text = str(raw).strip().lower()
                if text not in ('0', '1', 'false', 'true', 'off', 'on'):
                    raise ValueError('servo_enable must be true or false')
                value=Parameter(name,Parameter.Type.BOOL, text in ('1', 'true', 'on'))
            elif name in ('drive_speed_mm_s', 'start_speed_mm_s', 'green_speed_mm_s', 'running_min_speed_mm_s', 'inertial_replay_speed_mm_s',
                          'min_segment_width', 'min_row_lane_width_px', 'yolo_start_row', 'yolo_max_row') or name.startswith('white_') or name.startswith('scan_') or name.startswith('traffic_signs.'):
                numeric = float(raw)
                if not math.isfinite(numeric) or numeric != math.trunc(numeric):
                    raise ValueError(f'{name} must be an integer')
                value=Parameter(name,Parameter.Type.INTEGER,int(numeric))
            else:
                numeric = float(raw)
                if not math.isfinite(numeric): raise ValueError(f'{name} must be finite')
                value=Parameter(name,Parameter.Type.DOUBLE,numeric)
        except (TypeError, ValueError) as error:
            reply({'ok':False,'error':str(error)},400); return
        if name in CONTROL_PARAMS:
            client=self.control_client
        elif name in VISION_PARAMS:
            client=self.vision_client
        elif name in YOLO_PARAMS or name in TRAFFIC_SIGN_PARAMS:
            client=self.yolo_client if name in YOLO_PARAMS else self.control_client
        else:
            client=self.inertial_client
        if not client.wait_for_service(timeout_sec=0.5): reply({'ok':False,'error':'parameter service unavailable'},503); return
        req=SetParametersAtomically.Request(); req.parameters=[value.to_parameter_msg()]; future=client.call_async(req)
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline: time.sleep(0.01)
        if not future.done(): reply({'ok':False,'error':'parameter update timeout'},504); return
        result=future.result(); reply({'ok':bool(result.result.successful),'error':result.result.reason})

def main(args=None):
    rclpy.init(args=args); node=TunerNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.server.shutdown(); node.destroy_node(); rclpy.shutdown()
