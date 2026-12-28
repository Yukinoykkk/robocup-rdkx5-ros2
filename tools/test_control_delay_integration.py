"""Compile the real control callbacks against in-memory ROS/UART adapters.

Exercises startup, parameter failure, manual/inertial ownership and stop without
hardware. It is not a ROS build or a serial integration test. Requires C++17.
Linux: python3 tools/test_control_delay_integration.py
Windows: run in a configured MSVC developer environment (cl.exe on PATH).
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def section(source, start, end):
    return source[source.index(start):source.index(end, source.index(start))]


def main():
    source = (ROOT / 'src/carbot_control_cpp/src/carbot_control_node.cpp').read_text(encoding='utf-8')
    methods = ''.join([
        section(source, '  rcl_interfaces::msg::SetParametersResult OnParameters(', '  void SavePersistentLocked()'),
        section(source, '  void ResetSteeringLocked()', '  bool ConfigureLocked()'),
        section(source, '  void SendTick()', '  void ReadLoop()'),
    ])
    fields = section(source, '    std::string device_;', '\n};')
    header = r'''
#include <algorithm>
#include <array>
#include <deque>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <variant>
#include <vector>
#include "vision_delay.hpp"
using namespace std::chrono_literals;
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_WARN(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)
template<class T> T Clamp(T v,T a,T b) { return std::max(a,std::min(b,v)); }
namespace rcl_interfaces { namespace msg {
struct SetParametersResult { bool successful{false}; std::string reason; };
}}
namespace std_msgs { namespace msg {
struct String { using SharedPtr=std::shared_ptr<String>; std::string data; };
struct Bool { using SharedPtr=std::shared_ptr<Bool>; bool data{false}; };
struct Float32 { float data; };
}}
namespace rclcpp {
struct Parameter {
  std::string name; std::variant<int,double,bool> value;
  template<class T> Parameter(std::string n,T v): name(n),value(v) {}
  std::string get_name() const { return name; }
  int as_int() const { return std::get<int>(value); }
  double as_double() const { return std::get<double>(value); }
  bool as_bool() const { return std::get<bool>(value); }
};
template<class T> struct Publisher {
  using SharedPtr=std::shared_ptr<Publisher<T>>;
  std::vector<T> messages; void publish(const T &v) { messages.push_back(v); }
};
template<class T> struct Subscription { using SharedPtr=std::shared_ptr<Subscription<T>>; };
struct TimerBase { using SharedPtr=std::shared_ptr<TimerBase>; };
namespace node_interfaces { struct OnSetParametersCallbackHandle { using SharedPtr=std::shared_ptr<OnSetParametersCallbackHandle>; }; }
}
static int64_t fake_ns=1000000000LL;
void check(bool v,const char *why) { if(!v){ std::cerr<<"FAIL: "<<why<<'\n'; std::exit(1); } }
class Harness {
public:
  using Clock=std::chrono::steady_clock;
  static int64_t MonoNs() { return fake_ns; }
  bool save_fails=false; int saves=0;
  std::unordered_map<std::string,rclcpp::Parameter> parameters;
  template<class T> T declare_parameter(const std::string &, T value) { return value; }
  Harness() {
    drive_speed_=0; start_speed_=40; green_speed_=20; running_min_speed_=0; speed_error_max_px_=120.; green_delay_s_=1.; vision_delay_s_=0.5;
    servo_enable_=true; left_=60; center_=80; right_=105; kp_=0.8; kd_=0.03;
    error_scale_=120; deadband_=2; filter_tau_=0.1; derivative_tau_=0.08; slew_rate_=60;
    command_=target_=manual_command_=80; filtered_error_=derivative_=error_px_=0;
    stm32_ready_=camera_ready_=true; last_camera_ns_=fake_ns;
    last_sample_=last_step_=Clock::time_point::min();
    persistence_file_="simulated.yaml";
    tx_command_pub_=std::make_shared<rclcpp::Publisher<std_msgs::msg::String>>();
    inertial_select_pub_=std::make_shared<rclcpp::Publisher<std_msgs::msg::String>>();
    inertial_auto_replay_pub_=std::make_shared<rclcpp::Publisher<std_msgs::msg::String>>();
    InitializeTrafficSigns();
    vision_gate_pub_=std::make_shared<rclcpp::Publisher<std_msgs::msg::String>>();
    inertial_cancel_pub_=std::make_shared<rclcpp::Publisher<std_msgs::msg::String>>();
    parameters.emplace("drive_speed_mm_s",rclcpp::Parameter("drive_speed_mm_s",0));
    vision_.Pause(fake_ns,VisionDelay::Phase::WaitGreen);
  }
  rcl_interfaces::msg::SetParametersResult set_parameter(const rclcpp::Parameter &p) {
    auto result=OnParameters({p}); if(result.successful) parameters.insert_or_assign(p.name,p); return result;
  }
  rclcpp::Parameter get_parameter(const std::string &name) { return parameters.at(name); }
  void SavePersistentLocked() { ++saves; if(save_fails) throw std::runtime_error("disk full"); }
  bool ConfigureLocked() { return true; }
  bool SendFrameLocked(int command,int speed) { sent_command_=command; sent_speed_=speed; return true; }
  void PublishStatus() {}
  void tick(double seconds) { fake_ns=static_cast<int64_t>(seconds*1e9); last_camera_ns_=fake_ns; SendTick(); }
  void green() { auto m=std::make_shared<std_msgs::msg::Bool>();m->data=true;OnGreenLightStart(m); }
  void timed(const std::string &text) { auto m=std::make_shared<std_msgs::msg::String>();m->data=text;OnTimedSample(m); }
  void inertial(const std::string &text) { auto m=std::make_shared<std_msgs::msg::String>();m->data=text;OnInertialControl(m); }
  void ack() { timed("ready "+std::to_string(vision_.session)+" cpp"); }
  void sample(int seq,double value,bool valid=true) {
    timed("sample "+std::to_string(vision_.session)+" "+std::to_string(seq)+" "+std::to_string(fake_ns)+" "+std::to_string(value)+" "+(valid?"1":"0")+" 0");
  }
'''
    tests = r'''
};
int main() {
  Harness road;
  auto detections = std::make_shared<std_msgs::msg::String>();
  auto right_sign = [&] {
    detections->data=R"([{"name":"turn_right","center_x":220,"center_y":145}])";
    road.OnYoloDetections(detections);
  };
  right_sign(); right_sign(); right_sign();
  check(road.inertial_queue_.empty(), "closed start gate ignores signs");
  road.green(); road.tick(2.01); road.ack();
  check(road.set_parameter(rclcpp::Parameter("traffic_signs.turn_right.valid_frames",3)).successful,
        "three-frame confirmation");
  right_sign(); right_sign();
  detections->data="[]"; road.OnYoloDetections(detections);
  right_sign(); right_sign();
  check(road.inertial_queue_.empty(), "one missing frame interrupts a detection streak");
  right_sign();
  check(road.inertial_queue_.size()==1 && road.inertial_queue_.front()=="right",
        "third consecutive observation queues the correct path");
  right_sign();
  check(road.inertial_auto_replay_pub_->messages.size()==1 &&
        road.inertial_auto_replay_pub_->messages.front().data=="right",
        "no duplicate replay while launch is pending");
  std::cout<<"Traffic sign confirmation and dispatch tests passed\n";
  fake_ns=1000000000LL;
  Harness h;
  h.green(); h.tick(1.01);
  check(h.sent_speed_==20 && h.sent_command_==80,"green speed plus center");
  h.tick(1.99); check(h.vision_.phase==VisionDelay::Phase::GreenWait,"G guard");
  h.tick(2.01); h.ack();
  fake_ns=2020000000LL; h.sample(1,70.,false); h.sample(2,70.); // same timestamp must fault
  check(h.vision_.phase==VisionDelay::Phase::Fault,"duplicate generation timestamp caught");
  h.tick(2.03); check(h.sent_speed_==0,"fault requests zero speed");

  fake_ns=3000000000LL; Harness v; v.green(); v.tick(4.01); v.ack();
  fake_ns=4020000000LL; v.sample(1,0.,false);
  fake_ns=4100000000LL; v.sample(2,0.);
  v.tick(4.53); check(v.sent_speed_==20 && v.sent_command_==80,"invalid first doesn't switch speed");
  v.tick(4.59); check(v.sent_speed_==20 && v.sent_command_==80,"delay guard");
  v.tick(4.61); check(v.sent_speed_==40 && v.vision_.phase==VisionDelay::Phase::Tracking,"first valid due switches once");
  v.set_parameter(rclcpp::Parameter("drive_speed_mm_s",30)); v.tick(4.63);
  check(v.sent_speed_==30,"later speed change remains");
  v.save_fails=true;
  check(v.set_parameter(rclcpp::Parameter("drive_speed_mm_s",0)).successful,"stop doesn't depend on disk");
  v.tick(4.65); check(v.sent_speed_==0 && v.vision_.queue.empty() && !v.startup_speed_pending_,"stop cancels queue and auto speed");
  const double old_delay=v.vision_delay_s_;
  check(!v.set_parameter(rclcpp::Parameter("vision_error_delay_s",0.8)).successful && v.vision_delay_s_==old_delay,"persistent failure rolls back settings");
  v.save_fails=false; v.set_parameter(rclcpp::Parameter("drive_speed_mm_s",25));
  check(v.vision_.phase==VisionDelay::Phase::ResetWait && !v.startup_speed_pending_,"resume resets without green auto speed");
  v.set_parameter(rclcpp::Parameter("servo_enable",false)); v.tick(4.67);
  check(v.vision_.phase==VisionDelay::Phase::Suspended && v.sent_speed_==25,"manual cancels visual buffering");

  fake_ns=5000000000LL; Harness n; n.green();
  n.inertial("mode=replay_start;angle=100;speed=-30;raw_angle=1"); n.tick(5.01);
  check(n.sent_speed_==-30 && n.sent_command_==100 && !n.startup_speed_pending_,"inertial bypasses startup and delay");
  n.inertial("mode=finished"); n.tick(5.02);
  check(n.sent_speed_==0 && n.sent_command_==80,"finished inertial holds zero");
  n.inertial("mode=release"); n.tick(5.03);
  check(n.sent_speed_==0 && n.vision_.phase==VisionDelay::Phase::Suspended,"inertial release stays stopped");
  n.set_parameter(rclcpp::Parameter("drive_speed_mm_s",15));
  check(n.vision_.phase==VisionDelay::Phase::ResetWait && !n.startup_speed_pending_,"post-inertial visual reset");

  fake_ns=6000000000LL; Harness s; s.green(); s.tick(6.1);
  s.save_fails=true; s.set_parameter(rclcpp::Parameter("drive_speed_mm_s",0));
  s.tick(9.0); check(s.sent_speed_==0 && !s.startup_speed_pending_,"stop during green cannot restart later");
  fake_ns=10000000000LL; Harness c;
  c.green(); c.startup_speed_pending_=false;
  c.drive_speed_=150; c.running_min_speed_=30; c.speed_error_max_px_=120;
  c.vision_.phase=VisionDelay::Phase::Tracking;
  auto curve_tick = [&](double error,int expected,const char *why) {
    c.error_px_=error; c.vision_.last_received_ns=fake_ns;
    c.tick(fake_ns*1e-9); check(c.sent_speed_==expected,why);
    check(c.drive_speed_==150,"curve speed never overwrites target");
  };
  curve_tick(0,150,"zero error full speed");
  curve_tick(60,90,"half error interpolates speed");
  curve_tick(-60,90,"left-right symmetric");
  curve_tick(120,30,"maximum error minimum speed");
  curve_tick(300,30,"excess error clamped");
  c.drive_speed_=20; check(c.DynamicVisionSpeedLocked()==20,"minimum capped by target");
  c.drive_speed_=0; check(c.DynamicVisionSpeedLocked()==0,"zero never raised to minimum");
  c.drive_speed_=-30; check(c.DynamicVisionSpeedLocked()==-30,"reverse unaffected");
  c.drive_speed_=150; c.servo_enable_=false;
  curve_tick(120,150,"disabled steering bypasses speed reduction");
  c.servo_enable_=true; c.vision_.phase=VisionDelay::Phase::Buffering;
  curve_tick(120,150,"buffering speed unchanged even with old large error");
  c.vision_.Green(fake_ns,1.,0.5);
  curve_tick(120,150,"green wait unchanged");
  c.vision_.Pause(fake_ns); c.drive_speed_=0; c.sent_speed_=0;
  check(!c.set_parameter(rclcpp::Parameter("speed_error_max_px",0.)).successful,"zero divisor rejected");
  check(!c.set_parameter(rclcpp::Parameter("running_min_speed_mm_s",256)).successful,"out-of-range minimum rejected");
  c.save_fails=true;
  check(!c.set_parameter(rclcpp::Parameter("running_min_speed_mm_s",80)).successful && c.running_min_speed_==30,"failed save rolls minimum back");
  c.save_fails=false;
  check(c.set_parameter(rclcpp::Parameter("running_min_speed_mm_s",40)).successful,"integer minimum accepted");
  std::cout<<"Real control callback startup/stop/parameter/manual/inertial/curve-speed tests passed\n";
}
'''
    with tempfile.TemporaryDirectory(prefix='carbot-control-tests-') as temp:
        cpp = Path(temp) / 'control_test.cpp'
        cpp.write_text(header + methods + fields + tests, encoding='utf-8')
        include = str(ROOT / 'src/carbot_control_cpp/src')
        exe = Path(temp) / ('control_test.exe' if os.name == 'nt' else 'control_test')
        if os.name == 'nt':
            compiler = shutil.which('cl.exe')
            if not compiler:
                raise RuntimeError('Run in an MSVC developer environment')
            command = [compiler, '/nologo', '/EHsc', '/utf-8', '/std:c++17', '/I'+include,
                       str(cpp), '/Fe:'+str(exe), '/Fo:'+str(Path(temp)/'control_test.obj')]
        else:
            compiler = shutil.which('c++')
            if not compiler:
                raise RuntimeError('Install a C++17 compiler')
            command = [compiler, '-std=c++17', '-pthread', '-I'+include, str(cpp), '-o', str(exe)]
        subprocess.run(command, check=True, cwd=temp)
        subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    main()
