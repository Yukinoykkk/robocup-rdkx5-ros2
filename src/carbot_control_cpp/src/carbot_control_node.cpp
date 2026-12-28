#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <functional>
#include <iomanip>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <string>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <regex>
#include <time.h>
#include <termios.h>
#include <unistd.h>
#include <vector>
#include "vision_delay.hpp"

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace {

constexpr int kFrameSize = 8;
constexpr int kDiagnosticSize = 18;
constexpr int kBaudRate = 115200;

uint8_t RequestCrc(const std::array<uint8_t, 6> &data)
{
  uint8_t crc = 0;
  for (const uint8_t value : data) {
    crc ^= value;
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint8_t>((crc << 1) ^ ((crc & 0x80U) ? 0x07U : 0U));
    }
  }
  return crc;
}

uint8_t DiagnosticXor(const std::array<uint8_t, kDiagnosticSize> &frame)
{
  uint8_t checksum = 0;
  for (int i = 0; i < 16; ++i) checksum ^= frame[static_cast<size_t>(i)];
  return checksum;
}

template<typename T>
T Clamp(T value, T low, T high)
{
  return std::max(low, std::min(high, value));
}

}  // namespace

class CarbotControlNode final : public rclcpp::Node
{
public:
  CarbotControlNode()
  : Node("carbot_control_cpp"), fd_(-1), camera_ready_(false), stm32_ready_(false),
    last_handshake_(std::chrono::steady_clock::now()), last_open_(std::chrono::steady_clock::time_point::min()),
    last_sample_(std::chrono::steady_clock::time_point::min()), last_step_(std::chrono::steady_clock::time_point::min()),
    command_(80), target_(80), filtered_error_(0.0),
    derivative_(0.0), error_px_(0.0), state_("CENTER")
  {
    device_ = declare_parameter<std::string>("serial_device", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud_rate", kBaudRate);
    drive_speed_ = declare_parameter<int>("drive_speed_mm_s", 100);
    start_speed_ = declare_parameter<int>("start_speed_mm_s", 100);
    green_speed_ = declare_parameter<int>("green_speed_mm_s", start_speed_);
    running_min_speed_ = declare_parameter<int>("running_min_speed_mm_s", 0);
    speed_error_max_px_ = declare_parameter<double>("speed_error_max_px", 120.0);
    green_delay_s_ = declare_parameter<double>("green_delay_s", 0.0);
    vision_delay_s_ = declare_parameter<double>("vision_error_delay_s", 0.0);
    if (green_speed_ < 0 || green_speed_ > 255 || running_min_speed_ < 0 || running_min_speed_ > 255 ||
        !std::isfinite(speed_error_max_px_) || speed_error_max_px_ <= 0.0 || speed_error_max_px_ > 10000.0 ||
        !std::isfinite(green_delay_s_) ||
        !std::isfinite(vision_delay_s_) || green_delay_s_ < 0 || green_delay_s_ > 10 ||
        vision_delay_s_ < 0 || vision_delay_s_ > 10)
      throw std::invalid_argument("invalid green speed or delay configuration");
    servo_enable_ = declare_parameter<bool>("servo_enable", true);
    left_ = declare_parameter<double>("left", 60.0);
    center_ = declare_parameter<double>("center", 80.0);
    right_ = declare_parameter<double>("right", 105.0);
    kp_ = declare_parameter<double>("kp", 0.8);
    kd_ = declare_parameter<double>("kd", 0.03);
    error_scale_ = declare_parameter<double>("error_scale_px", 120.0);
    deadband_ = declare_parameter<double>("deadband_px", 2.0);
    filter_tau_ = declare_parameter<double>("filter_tau", 0.10);
    derivative_tau_ = declare_parameter<double>("derivative_tau", 0.08);
    slew_rate_ = declare_parameter<double>("slew_rate", 60.0);
    persistence_file_ = declare_parameter<std::string>("persistence_file", "");
    InitializeTrafficSigns();
    drive_speed_ = Clamp(drive_speed_, -255, 255);
    start_speed_ = Clamp(start_speed_, 0, 255);
    parameter_callback_ = add_on_set_parameters_callback(
      std::bind(&CarbotControlNode::OnParameters, this, std::placeholders::_1));

    sample_sub_ = create_subscription<std_msgs::msg::String>(
      "/road_vision/timed_control_sample", rclcpp::QoS(1024).reliable(),
      std::bind(&CarbotControlNode::OnTimedSample, this, std::placeholders::_1));
    camera_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/road_vision/camera_alive", 1, [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) { camera_ready_.store(true); last_camera_ns_.store(MonoNs()); }
      });
    vision_gate_pub_ = create_publisher<std_msgs::msg::String>(
      "/visual_steering/vision_gate", rclcpp::QoS(1).reliable().transient_local());
    vision_.Pause(MonoNs(), VisionDelay::Phase::WaitGreen);
    PublishVisionGateLocked();
    remote_sub_ = create_subscription<std_msgs::msg::String>(
      "/visual_steering/remote_command", 10,
      std::bind(&CarbotControlNode::OnRemoteCommand, this, std::placeholders::_1));
    green_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/road_vision/green_light_start", 1,
      std::bind(&CarbotControlNode::OnGreenLightStart, this, std::placeholders::_1));
    inertial_sub_ = create_subscription<std_msgs::msg::String>(
      "/inertial/control", 10,
      std::bind(&CarbotControlNode::OnInertialControl, this, std::placeholders::_1));
    inertial_select_pub_ = create_publisher<std_msgs::msg::String>("/inertial/select_path", 10);
    inertial_auto_replay_pub_ = create_publisher<std_msgs::msg::String>("/inertial/auto_replay", 10);
    yolo_sub_ = create_subscription<std_msgs::msg::String>(
      "/road_vision/yolo_detections", 10,
      std::bind(&CarbotControlNode::OnYoloDetections, this, std::placeholders::_1));
    status_pub_ = create_publisher<std_msgs::msg::String>("/visual_steering/status", 1);
    tx_command_pub_ = create_publisher<std_msgs::msg::String>("/visual_steering/tx_command", 50);
    inertial_cancel_pub_ = create_publisher<std_msgs::msg::String>("/inertial/cancel", 10);
    actual_speed_pub_ = create_publisher<std_msgs::msg::Float32>(
      "/wheel_odometry/actual_speed_mm_s", 10);
    tx_timer_ = create_wall_timer(20ms, std::bind(&CarbotControlNode::SendTick, this));
    drive_speed_ = 0;
    set_parameter(rclcpp::Parameter("drive_speed_mm_s", 0));
    reader_ = std::thread(&CarbotControlNode::ReadLoop, this);
    RCLCPP_INFO(get_logger(), "C++ control transport: device=%s baud=%d tx=50Hz", device_.c_str(), baud_);
  }

  ~CarbotControlNode() override
  {
    stopping_.store(true);
    if (reader_.joinable()) reader_.join();
    std::lock_guard<std::mutex> lock(io_mutex_);
    SendFrameLocked(80, 0);
    CloseLocked();
  }

private:
  using Clock = std::chrono::steady_clock;

  rcl_interfaces::msg::SetParametersResult OnParameters(
    const std::vector<rclcpp::Parameter> &params)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const int previous_speed = drive_speed_;
    const bool previous_servo = servo_enable_;
    const double previous_delay = vision_delay_s_;
    auto members = std::tie(drive_speed_, start_speed_, green_speed_, running_min_speed_, speed_error_max_px_, green_delay_s_, vision_delay_s_,
      servo_enable_, left_, center_, right_, kp_, kd_, error_scale_, deadband_, filter_tau_, derivative_tau_, slew_rate_);
    const auto before = std::make_tuple(drive_speed_, start_speed_, green_speed_, running_min_speed_, speed_error_max_px_, green_delay_s_, vision_delay_s_,
      servo_enable_, left_, center_, right_, kp_, kd_, error_scale_, deadband_, filter_tau_, derivative_tau_, slew_rate_);
    bool speed_set = false, servo_set = false;
    auto reject = [&](const std::string &reason) { members = before; return Reject(reason); };
    try {
      for (const auto &parameter : params) {
        const auto &name = parameter.get_name();
        if (name == "drive_speed_mm_s") {
          const int value = parameter.as_int();
          if (value < -255 || value > 255) return reject("drive_speed_mm_s must be -255..255");
          if (servo_enable_ && !start_gate_open_ && value != 0) return reject("waiting for green light start");
          if (servo_enable_ && (inertial_mode_ == "replay" || inertial_mode_ == "finished"))
            return reject("inertial owns control; use Stop inertial first");
          drive_speed_ = value; speed_set = true;
        } else if (name == "start_speed_mm_s" || name == "green_speed_mm_s" || name == "running_min_speed_mm_s") {
          const int value = parameter.as_int();
          if (value < 0 || value > 255) return reject(name + " must be 0..255");
          if (name == "start_speed_mm_s") start_speed_ = value;
          else if (name == "green_speed_mm_s") green_speed_ = value;
          else running_min_speed_ = value;
        } else if (name == "speed_error_max_px") {
          const double value = parameter.as_double();
          if (!std::isfinite(value) || value <= 0.0 || value > 10000.0)
            return reject("speed_error_max_px must be finite and 0..10000");
          speed_error_max_px_ = value;
        } else if (name == "green_delay_s" || name == "vision_error_delay_s") {
          if (previous_speed != 0 || sent_speed_ != 0 || vision_.Active() || !inertial_mode_.empty())
            return reject("stop the vehicle and leave inertial mode before changing delays");
          const double value = parameter.as_double();
          if (!std::isfinite(value) || value < 0.0 || value > 10.0) return reject(name + " must be finite, 0..10 seconds");
          if (name == "green_delay_s") green_delay_s_ = value; else vision_delay_s_ = value;
        } else if (name == "servo_enable") {
          const bool requested_auto = parameter.as_bool();
          if (requested_auto && (inertial_mode_ == "replay" || inertial_mode_ == "finished"))
            return reject("inertial owns control; use Stop inertial first");
          servo_enable_ = requested_auto; servo_set = true;
        } else if (name.rfind("traffic_signs.", 0) == 0) {
          const auto dot = name.find('.', 14); if (dot == std::string::npos) return reject("invalid traffic sign parameter");
          const std::string sign_name = name.substr(14, dot - 14), field = name.substr(dot + 1);
          auto it = std::find_if(traffic_signs_.begin(), traffic_signs_.end(), [&](const auto &s) { return s.name == sign_name; });
          if (it == traffic_signs_.end()) return reject("unknown traffic sign");
          if (field == "wait_disappear") it->wait_disappear = parameter.as_bool();
          else {
            const int value = parameter.as_int();
            if (value < 0 || ((field == "valid_frames" || field == "disappear_frames") && value < 1)) return reject("invalid traffic sign integer");
          if (field == "x_min") it->x_min = value; else if (field == "x_max") it->x_max = value;
          else if (field == "y_min") it->y_min = value; else if (field == "y_max") it->y_max = value;
          else if (field == "valid_frames") it->valid_required = value; else if (field == "disappear_frames") it->disappear_required = value;
          else if (field == "min_area_px2" && (it->name == "barrier" || it->name == "xin")) it->min_area_px2 = value;
            else return reject("unknown traffic sign field");
          }
          if (it->x_min > it->x_max || it->y_min > it->y_max) return reject("traffic sign range invalid");
        } else if (name == "left") left_ = parameter.as_double();
        else if (name == "center") center_ = parameter.as_double();
        else if (name == "right") right_ = parameter.as_double();
        else if (name == "kp") kp_ = parameter.as_double();
        else if (name == "kd") kd_ = parameter.as_double();
        else if (name == "error_scale_px") error_scale_ = parameter.as_double();
        else if (name == "deadband_px") deadband_ = parameter.as_double();
        else if (name == "filter_tau") filter_tau_ = parameter.as_double();
        else if (name == "derivative_tau") derivative_tau_ = parameter.as_double();
        else if (name == "slew_rate") slew_rate_ = parameter.as_double();
      }
      for (const double value : {left_, center_, right_, kp_, kd_, error_scale_, deadband_, filter_tau_, derivative_tau_, slew_rate_, speed_error_max_px_})
        if (!std::isfinite(value)) return reject("steering parameters must be finite");
      if (!(60.0 <= left_ && left_ < center_ && center_ < right_ && right_ <= 105.0))
        return reject("require 60 <= left < center < right <= 105");
      if (error_scale_ <= 0.0 || slew_rate_ <= 0.0 || filter_tau_ < 0.0 || derivative_tau_ < 0.0 || deadband_ < 0.0 || running_min_speed_ < 0 || running_min_speed_ > 255)
        return reject("invalid steering parameter range");
      // Runtime speed is intentionally not persisted. In particular, the stop
      // button must not depend on the filesystem being writable.
      const bool persistent_change = std::any_of(params.begin(), params.end(),
        [](const rclcpp::Parameter &p) { return p.get_name() != "drive_speed_mm_s"; });
      if (persistent_change && !persistence_file_.empty()) SavePersistentLocked();
    } catch (const std::exception &error) { return reject(error.what()); }
    // Only commit control/session side effects after validation AND persistence.
    if (speed_set || servo_set) inertial_hold_ = false;
    const bool entering_remote = previous_servo && !servo_enable_;
    const bool leaving_remote = !previous_servo && servo_enable_;
    if (entering_remote) {
      // Remote takeover is exclusive: cancel visual and inertial ownership
      // before the next 50 Hz frame uses the manual command and speed.
      inertial_mode_.clear();
      inertial_queue_.clear();
      inertial_launch_pending_ = false;
      inertial_resume_pending_ = false;
      inertial_hold_ = false;
      manual_command_ = center_;
      startup_speed_pending_ = false;
      SuspendVisionLocked();
      if (inertial_cancel_pub_) {
        std_msgs::msg::String cancel;
        cancel.data = "remote_override";
        inertial_cancel_pub_->publish(cancel);
      }
    } else if (leaving_remote) {
      manual_command_ = center_;
      SuspendVisionLocked();
      if (start_gate_open_ && drive_speed_ != 0) RestartVisionLocked();
    } else if (speed_set && drive_speed_ == 0) {
      startup_speed_pending_ = false;
      if (vision_.phase != VisionDelay::Phase::Fault) SuspendVisionLocked();
      else ResetSteeringLocked();
    } else if (speed_set && drive_speed_ != 0 && servo_enable_ && inertial_mode_.empty() &&
               (vision_.phase == VisionDelay::Phase::Suspended || vision_.phase == VisionDelay::Phase::Fault)) {
      RestartVisionLocked();
    } else if (previous_delay != vision_delay_s_) SuspendVisionLocked();
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
  }

  rcl_interfaces::msg::SetParametersResult Reject(const std::string &reason)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = false;
    result.reason = reason;
    return result;
  }

  void SavePersistentLocked()
  {
    const std::string temp = persistence_file_ + ".tmp";
    std::ofstream output(temp, std::ios::trunc);
    if (!output) throw std::runtime_error("open " + temp);
    output << "/visual_steering:\n  ros__parameters:\n"
           << "    start_speed_mm_s: " << start_speed_ << "\n"
           << "    green_speed_mm_s: " << green_speed_ << "\n"
           << "    running_min_speed_mm_s: " << running_min_speed_ << "\n"
           << std::fixed << std::setprecision(6)
           << "    speed_error_max_px: " << speed_error_max_px_ << "\n"
           << std::fixed << std::setprecision(6)
           << "    green_delay_s: " << green_delay_s_ << "\n"
           << "    vision_error_delay_s: " << vision_delay_s_ << "\n"
           << "    servo_enable: " << (servo_enable_ ? "true" : "false") << "\n"
           << std::fixed << std::setprecision(6)
           << "    left: " << left_ << "\n"
           << "    center: " << center_ << "\n"
           << "    right: " << right_ << "\n"
           << "    kp: " << kp_ << "\n"
           << "    kd: " << kd_ << "\n"
           << "    error_scale_px: " << error_scale_ << "\n"
           << "    deadband_px: " << deadband_ << "\n"
           << "    filter_tau: " << filter_tau_ << "\n"
           << "    derivative_tau: " << derivative_tau_ << "\n"
           << "    slew_rate: " << slew_rate_ << "\n";
    for (const auto &s : traffic_signs_) {
      output << "    traffic_signs." << s.name << ".x_min: " << s.x_min << "\n"
             << "    traffic_signs." << s.name << ".x_max: " << s.x_max << "\n"
             << "    traffic_signs." << s.name << ".y_min: " << s.y_min << "\n"
             << "    traffic_signs." << s.name << ".y_max: " << s.y_max << "\n"
             << "    traffic_signs." << s.name << ".valid_frames: " << s.valid_required << "\n"
             << "    traffic_signs." << s.name << ".wait_disappear: " << (s.wait_disappear ? "true" : "false") << "\n"
             << "    traffic_signs." << s.name << ".disappear_frames: " << s.disappear_required << "\n";
      if (s.name == "barrier" || s.name == "xin")
        output << "    traffic_signs." << s.name << ".min_area_px2: " << s.min_area_px2 << "\n";
    }
    output.close();
    if (!output) throw std::runtime_error("write persistent parameter file");
    if (std::rename(temp.c_str(), persistence_file_.c_str()) != 0) {
      throw std::runtime_error("rename persistent parameter file");
    }
  }

  static int64_t MonoNs()
  {
    timespec value{};
    clock_gettime(CLOCK_MONOTONIC, &value);
    return static_cast<int64_t>(value.tv_sec) * 1000000000LL + value.tv_nsec;
  }

  void ResetSteeringLocked()
  {
    command_ = target_ = center_; filtered_error_ = derivative_ = error_px_ = 0.0;
    last_sample_ = last_step_ = Clock::time_point::min(); last_applied_generated_ns_ = 0;
  }

  void PublishVisionGateLocked()
  {
    if (!vision_gate_pub_) return;
    const std::string gate = std::to_string(vision_.session) + " " + vision_.Gate();
    const int64_t now = MonoNs();
    const int64_t repeat_ns = vision_.phase == VisionDelay::Phase::ResetWait ? 200000000LL : 1000000000LL;
    if (gate == last_vision_gate_ && now - last_gate_publish_ns_ < repeat_ns) return;
    last_vision_gate_ = gate;
    last_gate_publish_ns_ = now;
    std_msgs::msg::String message; message.data = gate; vision_gate_pub_->publish(message);
  }

  void SuspendVisionLocked()
  {
    startup_speed_pending_ = false;
    vision_.Pause(MonoNs(), start_gate_open_ ? VisionDelay::Phase::Suspended : VisionDelay::Phase::WaitGreen);
    ResetSteeringLocked(); PublishVisionGateLocked();
  }

  void RestartVisionLocked()
  {
    vision_.Reset(MonoNs(), vision_delay_s_);
    ResetSteeringLocked(); PublishVisionGateLocked();
  }

  void OnTimedSample(const std_msgs::msg::String::SharedPtr msg)
  {
    std::istringstream input(msg->data);
    std::string kind, trailing; uint64_t session = 0;
    if (!(input >> kind >> session)) return;
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (kind == "ready") {
      std::string backend;
      if (!(input >> backend) || (input >> trailing) || (backend != "cpp" && backend != "python")) return;
      if (session == vision_.session) {
        scan_backend_ = backend; vision_.Ready(session, MonoNs());
      }
    } else if (kind == "sample") {
      VisionDelay::Sample sample{}; int valid = 0, held = 0;
      if (!(input >> sample.sequence >> sample.generated_ns >> sample.error >> valid >> held) ||
          (input >> trailing) || (valid != 0 && valid != 1) || (held != 0 && held != 1)) {
        if (session == vision_.session && vision_.Active()) vision_.Fail("malformed_vision_sample");
        return;
      }
      sample.valid = valid == 1; sample.held = held == 1;
      vision_.Push(session, sample, MonoNs());
    }
  }

  void ApplyDelayedSampleLocked(const VisionDelay::Sample &sample)
  {
    const double error = sample.error;
    const bool valid = sample.valid, held = sample.held;
    const int64_t generated_ns = sample.generated_ns;
    if (!valid || !std::isfinite(error)) {
      last_sample_ = Clock::time_point::min();
      derivative_ = 0.0;
      state_ = "HOLD_INVALID";
      return;
    }
    if (held) {
      last_sample_ = Clock::time_point::min();
      derivative_ = 0.0;
      state_ = "HOLD";
      return;
    }
    const double dt = last_sample_ == Clock::time_point::min() ? 0.0 :
      (generated_ns - last_applied_generated_ns_) * 1e-9;
    if (dt < 0.0) return;
    const double raw = std::copysign(std::max(0.0, std::abs(error) - deadband_), error);
    const double normalized = raw / error_scale_;
    if (last_sample_ == Clock::time_point::min()) {
      filtered_error_ = normalized;
      derivative_ = 0.0;
    } else {
      const double alpha = dt / (filter_tau_ + dt);
      const double previous = filtered_error_;
      filtered_error_ += alpha * (normalized - filtered_error_);
      const double slope = (filtered_error_ - previous) / std::max(dt, 0.001);
      const double d_alpha = dt / (derivative_tau_ + dt);
      derivative_ += d_alpha * (slope - derivative_);
    }
    last_sample_ = Clock::now();
    last_applied_generated_ns_ = generated_ns;
    error_px_ = error;
    const double effort = Clamp(-(kp_ * filtered_error_ + kd_ * derivative_), -1.0, 1.0);
    const double span = effort >= 0.0 ? right_ - center_ : center_ - left_;
    target_ = Clamp(center_ + effort * span, left_, right_);
    state_ = "TRACK";
  }

  int DynamicVisionSpeedLocked() const
  {
    if (drive_speed_ <= 0) return drive_speed_;
    const int target_speed = Clamp(drive_speed_, 0, 255);
    const int minimum_speed = std::min(running_min_speed_, target_speed);
    const double magnitude = std::abs(error_px_);
    const double ratio = Clamp(1.0 - magnitude / speed_error_max_px_, 0.0, 1.0);
    return static_cast<int>(std::lround(minimum_speed + (target_speed - minimum_speed) * ratio));
  }

  void OnRemoteCommand(const std_msgs::msg::String::SharedPtr msg)
  {
    if (msg->data == "up" || msg->data == "down") {
      const int delta = msg->data == "up" ? 30 : -30;
      const auto result = set_parameter(rclcpp::Parameter(
        "drive_speed_mm_s", Clamp(static_cast<int>(get_parameter("drive_speed_mm_s").as_int()) + delta, -255, 255)));
      if (!result.successful) {
        RCLCPP_WARN(get_logger(), "Remote speed update failed: %s", result.reason.c_str());
      }
      return;
    }
    if (msg->data != "left" && msg->data != "right") return;
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!servo_enable_) {
      inertial_hold_ = false;
      if (msg->data == "left") manual_command_ += 5.0;
      else manual_command_ -= 5.0;
      manual_command_ = Clamp(manual_command_, left_, right_);
      return;
    }
    if (inertial_mode_ == "replay" || inertial_mode_ == "finished") return;
  }

  void OnGreenLightStart(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg->data) return;
    int green_speed = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!servo_enable_ || start_gate_open_) return;
      start_gate_open_ = true; green_speed = green_speed_;
    }
    const auto result = set_parameter(rclcpp::Parameter("drive_speed_mm_s", green_speed));
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!result.successful) {
      start_gate_open_ = false;
      SuspendVisionLocked();
      RCLCPP_ERROR(get_logger(), "Could not apply green speed: %s", result.reason.c_str());
      return;
    }
    // t0 is successful application of the green speed, NOT physical wheel motion.
    green_t0_ns_ = MonoNs(); startup_speed_ = start_speed_;
    ResetTrafficSignsLocked();
    startup_speed_pending_ = true;
    vision_.Green(green_t0_ns_, green_delay_s_, vision_delay_s_);
    manual_command_ = center_; ResetSteeringLocked(); PublishVisionGateLocked();
    RCLCPP_INFO(get_logger(), "Green start: speed=%d wait=%.3fs visual_delay=%.3fs", green_speed, green_delay_s_, vision_delay_s_);
  }

  struct TrafficSign {
    std::string name, path;
    int x_min{0}, x_max{640}, y_min{0}, y_max{479};
    int valid_required{1}, disappear_required{1}, min_area_px2{0}, valid_count{0}, disappear_count{0};
    bool wait_disappear{false}, armed{false}, rearm_blocked{false};
  };

  void InitializeTrafficSigns()
  {
    const std::array<const char *, 7> names{{"go_straight", "turn_left", "turn_right", "u_turn", "park", "barrier", "xin"}};
    for (size_t i = 0; i < traffic_signs_.size(); ++i) {
      auto &s = traffic_signs_[i];
      const std::string p = std::string("traffic_signs.") + names[i];
      s.x_min = declare_parameter<int>(p + ".x_min", 0);
      s.x_max = declare_parameter<int>(p + ".x_max", 640);
      s.y_min = declare_parameter<int>(p + ".y_min", 0);
      s.y_max = declare_parameter<int>(p + ".y_max", 479);
      s.valid_required = declare_parameter<int>(p + ".valid_frames", 3);
      s.wait_disappear = declare_parameter<bool>(p + ".wait_disappear", false);
      s.disappear_required = declare_parameter<int>(p + ".disappear_frames", 3);
      if (std::string(names[i]) == "barrier" || std::string(names[i]) == "xin")
        s.min_area_px2 = declare_parameter<int>(p + ".min_area_px2", 0);
    }
  }

  void ResetTrafficSignsLocked()
  {
    triggered_signs_.clear();
    inertial_queue_.clear();
    inertial_launch_pending_ = false;
    inertial_resume_pending_ = false;
    for (auto &sign : traffic_signs_) {
      sign.valid_count = sign.disappear_count = 0; sign.armed = false; sign.rearm_blocked = false;
    }
  }

  void QueueInertialPathLocked(const TrafficSign &sign)
  {
    if (sign.path == "barrier") {
      if (obstacle_action_queued_) return;
      // Reserve the single automatic obstacle action at enqueue time.
      // Failure, cancellation and detector resets do not release it.
      obstacle_action_queued_ = true;
    }
    inertial_queue_.push_back(sign.path);
    triggered_signs_.push_back(sign.name);
  }

  void DispatchNextInertialLocked()
  {
    if (inertial_queue_.empty() || !inertial_mode_.empty() || inertial_launch_pending_) return;
    inertial_launch_pending_ = true;
    inertial_launch_time_ = Clock::now();
    std_msgs::msg::String selected; selected.data = inertial_queue_.front(); inertial_select_pub_->publish(selected);
    std_msgs::msg::String replay; replay.data = inertial_queue_.front(); inertial_auto_replay_pub_->publish(replay);
  }

  void OnYoloDetections(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!servo_enable_ || !start_gate_open_ || !inertial_mode_.empty() || inertial_launch_pending_) return;
    std::array<bool, 7> seen{};
    for (size_t i = 0; i < traffic_signs_.size(); ++i) {
      const auto &sign = traffic_signs_[i];
      const std::string key = "\"name\"";
      size_t pos = 0;
      while ((pos = msg->data.find(key, pos)) != std::string::npos) {
        const size_t value_begin = msg->data.find('\"', msg->data.find(':', pos) + 1);
        const size_t value_end = value_begin == std::string::npos ? std::string::npos : msg->data.find('\"', value_begin + 1);
        if (value_begin == std::string::npos || value_end == std::string::npos || msg->data.substr(value_begin + 1, value_end - value_begin - 1) != sign.name) { pos += key.size(); continue; }
        const size_t object_begin = msg->data.rfind('{', pos);
        const size_t object_end = msg->data.find('}', pos);
        const std::string object = object_begin == std::string::npos || object_end == std::string::npos ? "" : msg->data.substr(object_begin, object_end - object_begin);
        const auto x_pos = object.find("\"center_x\":"); const auto y_pos = object.find("\"center_y\":");
        const auto area_pos = object.find("\"area_px2\":");
        if (x_pos != std::string::npos && y_pos != std::string::npos) {
          try {
            const double x = std::stod(object.substr(x_pos + 11)); const double y = std::stod(object.substr(y_pos + 11));
            double area = 0.0;
            if (area_pos != std::string::npos) area = std::stod(object.substr(area_pos + 11));
            const bool in_region = x >= sign.x_min && x <= sign.x_max && y >= sign.y_min && y <= sign.y_max;
            const bool area_ok = sign.name != "barrier" && sign.name != "xin" || area >= sign.min_area_px2;
            seen[i] = seen[i] || (in_region && area_ok);
          } catch (...) {}
        }
        pos += key.size();
      }
    }
    for (size_t i = 0; i < traffic_signs_.size(); ++i) {
      auto &sign = traffic_signs_[i];
      if (sign.rearm_blocked) {
        if (!seen[i]) sign.rearm_blocked = false;
        sign.valid_count = sign.disappear_count = 0;
        sign.armed = false;
        continue;
      }
      if (sign.wait_disappear && sign.armed) {
        if (seen[i]) {
          sign.disappear_count = 0;
        } else {
          ++sign.disappear_count;
          if (sign.disappear_count >= sign.disappear_required) {
            sign.armed = false;
            sign.rearm_blocked = true;
            sign.disappear_count = 0;
            QueueInertialPathLocked(sign);
          }
        }
        continue;
      }
      if (!seen[i]) {
        sign.valid_count = sign.disappear_count = 0;
        sign.armed = false;
        continue;
      }
      ++sign.valid_count;
      if (sign.valid_count < sign.valid_required) continue;
      if (sign.wait_disappear) {
        sign.armed = true;
        sign.disappear_count = 0;
      } else {
        sign.rearm_blocked = true;
        sign.valid_count = 0;
        QueueInertialPathLocked(sign);
      }
    }
    DispatchNextInertialLocked();
  }

  void OnInertialControl(const std_msgs::msg::String::SharedPtr msg)
  {
    std::string mode; int angle = 80, speed = 0; bool raw_angle = false;
    std::stringstream input(msg->data); std::string field;
    while (std::getline(input, field, ';')) {
      const auto split = field.find('='); if (split == std::string::npos) continue;
      try {
        const std::string key = field.substr(0, split);
        const std::string value = field.substr(split + 1);
        if (key == "mode") mode = value;
        else if (key == "angle") angle = std::stoi(value);
        else if (key == "speed") speed = std::stoi(value);
        else if (key == "raw_angle") raw_angle = value == "1";
      } catch (const std::exception &) { return; }
    }
    if (mode != "record" && mode != "replay" && mode != "replay_start" && mode != "finished" && mode != "release" && mode != "resume") return;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!servo_enable_) return;
    }
    if (mode == "resume") {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!inertial_launch_pending_) {
        if (inertial_mode_.empty()) return;
        inertial_mode_.clear(); inertial_hold_ = false; ResetSteeringLocked();
        if (start_gate_open_ && drive_speed_ != 0 && servo_enable_) RestartVisionLocked();
        return;
      }
      if (!inertial_resume_pending_) {
        // The first resume is emitted while the path node is still FINISHED.
        // Wait for its next resume after it has returned to IDLE.
        inertial_resume_pending_ = true;
        inertial_mode_ = "finished"; inertial_hold_ = true; ResetSteeringLocked();
        return;
      }
      if (!inertial_queue_.empty()) inertial_queue_.pop_front();
      inertial_launch_pending_ = false;
      inertial_resume_pending_ = false;
      inertial_mode_.clear(); inertial_hold_ = false; ResetSteeringLocked();
      if (!inertial_queue_.empty()) DispatchNextInertialLocked();
      else if (start_gate_open_ && drive_speed_ != 0 && servo_enable_) RestartVisionLocked();
      return;
    }
    if (mode == "release") {
      { std::lock_guard<std::mutex> lock(state_mutex_); inertial_mode_.clear(); inertial_queue_.clear(); inertial_launch_pending_ = false; inertial_resume_pending_ = false; }
      set_parameter(rclcpp::Parameter("drive_speed_mm_s", 0));
      std::lock_guard<std::mutex> lock(state_mutex_);
      drive_speed_ = 0; manual_command_ = command_ = center_; inertial_hold_ = false;
      return;
    }
    if (mode == "finished") {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (inertial_mode_ != "finished") SuspendVisionLocked();
      inertial_mode_ = "finished"; inertial_hold_ = true;
      inertial_queue_.clear();
      inertial_launch_pending_ = false;
      inertial_resume_pending_ = false;
      manual_command_ = command_ = center_;
      last_inertial_command_ = Clock::now();
      return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!start_gate_open_) {
      std_msgs::msg::String cancel; cancel.data = "waiting_for_green_light"; inertial_cancel_pub_->publish(cancel); return;
    }
    if (mode == "replay_start") {
      SuspendVisionLocked();
      inertial_hold_ = false; inertial_resume_pending_ = false; inertial_mode_ = "replay"; mode = "replay";
    }
    if (mode == "record" && (inertial_mode_ == "replay" || inertial_mode_ == "finished")) return;
    if (mode == "replay" && (inertial_hold_ || inertial_mode_ != "replay")) return;
    if (inertial_mode_ != mode) SuspendVisionLocked();
    inertial_hold_ = false;
    inertial_mode_ = mode;
    const double mapped = angle < 80 ? center_ + (angle - 80) * (center_ - left_) / 20.0 :
      center_ + (angle - 80) * (right_ - center_) / 25.0;
    inertial_angle_ = raw_angle ? Clamp(angle, 60, 105) :
      static_cast<int>(std::lround(Clamp(mapped, left_, right_)));
    inertial_speed_ = Clamp(speed, -255, 255); last_inertial_command_ = Clock::now();
  }

  int StepCommandLocked(const Clock::time_point now)
  {
    const double dt = last_step_ == Clock::time_point::min() ? 0.0 :
      Clamp(std::chrono::duration<double>(now - last_step_).count(), 0.0, 0.1);
    last_step_ = now;
    command_ += Clamp(target_ - command_, -slew_rate_ * dt, slew_rate_ * dt);
    command_ = Clamp(command_, left_, right_);
    return static_cast<int>(std::lround(command_));
  }

  bool ConfigureLocked()
  {
    if (fd_ >= 0) return true;
    const auto now = Clock::now();
    if (last_open_ != Clock::time_point::min() && now - last_open_ < 2s) return false;
    last_open_ = now;
    const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    termios tty{};
    if (tcgetattr(fd, &tty) != 0) { ::close(fd); return false; }
    cfmakeraw(&tty);
    speed_t speed = B115200;
    if (baud_ == 9600) speed = B9600;
    else if (baud_ == 230400) speed = B230400;
    else if (baud_ != 115200) { ::close(fd); return false; }
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag |= CLOCAL | CREAD;
    if (tcsetattr(fd, TCSANOW, &tty) != 0) { ::close(fd); return false; }
    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    uart_open_.store(true);
    rx_buffer_.clear();
    stm32_ready_.store(false);
    last_handshake_ = now;
    SendFrameLocked(80, 0);
    RCLCPP_INFO(get_logger(), "Opened STM32 UART %s", device_.c_str());
    return true;
  }

  void CloseLocked()
  {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    uart_open_.store(false);
    stm32_ready_.store(false);
    last_handshake_ = Clock::now();
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (vision_.Active()) {
      vision_.Fail("uart_disconnected"); startup_speed_pending_ = false; PublishVisionGateLocked();
    }
  }

  bool SendFrameLocked(int command, int speed)
  {
    if (fd_ < 0) return false;
    command = Clamp(command, 60, 105);
    const int signed_speed = Clamp(speed, -255, 255);
    const int direction = signed_speed < 0 ? 1 : 0;
    speed = std::abs(signed_speed);
    std::array<uint8_t, kFrameSize> frame{
      static_cast<uint8_t>(speed), static_cast<uint8_t>(direction), static_cast<uint8_t>(command), 0xA5, 0x5A, 0x01, 0, 0};
    std::array<uint8_t, 6> request{};
    std::copy_n(frame.begin(), 6, request.begin());
    frame[6] = RequestCrc(request);
    frame[7] = 0x7D;
    const ssize_t written = ::write(fd_, frame.data(), frame.size());
    if (written != static_cast<ssize_t>(frame.size())) { CloseLocked(); return false; }
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    sent_command_ = command;
    sent_speed_ = signed_speed;
    if (tx_command_pub_) {
      std_msgs::msg::String message;
      message.data = "speed=" + std::to_string(signed_speed) + ";angle=" +
        std::to_string(command) + ";stamp_ns=" +
        std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()) +
        ";sequence=" + std::to_string(++tx_sequence_) + ";mode=" + (inertial_mode_.empty() ? "-" : inertial_mode_) +
        ";ready=" + (stm32_ready_.load() && start_gate_open_ ? "1" : "0");
      tx_command_pub_->publish(message);
    }
    return true;
  }

  void SendTick()
  {
    std::lock_guard<std::mutex> io_lock(io_mutex_);
    if (!ConfigureLocked()) return;
    const auto now = Clock::now();
    bool switch_start_speed = false, stop_visual = false;
    int cruise_speed = 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (inertial_launch_pending_ && inertial_mode_.empty() &&
          now - inertial_launch_time_ > 3s) {
        inertial_queue_.clear();
        inertial_launch_pending_ = false;
        inertial_resume_pending_ = false;
        if (start_gate_open_ && drive_speed_ != 0 && servo_enable_) RestartVisionLocked();
      }
      if (servo_enable_ && inertial_mode_.empty() && vision_.Active()) {
        const auto previous_session = vision_.session;
        const int64_t mono = MonoNs();
        vision_.Advance(mono);
        if (vision_.session != previous_session) ResetSteeringLocked();
        const auto sample = vision_.Pop(mono);
        if (sample) {
          ApplyDelayedSampleLocked(*sample);
          if (vision_.phase == VisionDelay::Phase::Tracking && startup_speed_pending_) {
            startup_speed_pending_ = false; switch_start_speed = true; cruise_speed = startup_speed_;
          }
        }
      }
      if (servo_enable_ && vision_.phase == VisionDelay::Phase::Fault && inertial_mode_.empty()) {
        startup_speed_pending_ = false; ResetSteeringLocked(); stop_visual = drive_speed_ != 0;
      }
      PublishVisionGateLocked();
    }
    // Do not call parameter services while holding state_mutex_.
    if (switch_start_speed) {
      const auto result = set_parameter(rclcpp::Parameter("drive_speed_mm_s", cruise_speed));
      if (!result.successful) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        vision_.Fail("cannot_apply_start_speed"); stop_visual = true;
      }
    }
    if (stop_visual) {
      const auto result = set_parameter(rclcpp::Parameter("drive_speed_mm_s", 0));
      if (!result.successful) {
        RCLCPP_ERROR(get_logger(), "Could not save zero speed: %s", result.reason.c_str());
      }
    }
    int command = static_cast<int>(std::lround(center_)), speed = 0;
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      const bool remote_control = !servo_enable_;
      const bool automatic_control = servo_enable_ && start_gate_open_ &&
        (camera_ready_.load() || !inertial_mode_.empty());
      if (stm32_ready_.load() && (remote_control || automatic_control)) {
        const bool inertial_fresh = !inertial_mode_.empty() && now - last_inertial_command_ < 300ms;
        if (remote_control) {
          command = static_cast<int>(std::lround(manual_command_));
          speed = drive_speed_;
        } else if (inertial_hold_ || (!inertial_mode_.empty() && !inertial_fresh)) {
          command = static_cast<int>(std::lround(center_)); speed = 0;
        } else if (inertial_fresh && inertial_mode_ == "replay") {
          command = inertial_angle_; speed = inertial_speed_;
        } else if (inertial_fresh && inertial_mode_ == "record") {
          command = static_cast<int>(std::lround(manual_command_)); speed = drive_speed_;
        } else if (vision_.phase == VisionDelay::Phase::Fault) {
          command = static_cast<int>(std::lround(center_)); speed = 0;
        } else if (vision_.Active()) {
          const bool tracking = vision_.phase == VisionDelay::Phase::Tracking && servo_enable_;
          command = tracking && servo_enable_
            ? StepCommandLocked(now) : static_cast<int>(std::lround(center_));
          speed = tracking ? DynamicVisionSpeedLocked() : drive_speed_;
        } else {
          command = servo_enable_ ? static_cast<int>(std::lround(center_)) : static_cast<int>(std::lround(manual_command_));
          speed = drive_speed_;
        }
      }
    }
    if (!stm32_ready_.load() && now - last_handshake_ >= 200ms) {
      SendFrameLocked(command, 0); last_handshake_ = now;
    } else if (!SendFrameLocked(command, speed)) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (vision_.Active()) { vision_.Fail("uart_write_failed"); startup_speed_pending_ = false; PublishVisionGateLocked(); }
    }
    PublishStatus();
  }

  void ReadLoop()
  {
    while (!stopping_.load()) {
      int local_fd = -1;
      {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (fd_ < 0) ConfigureLocked();
        local_fd = fd_;
      }
      if (local_fd < 0) { std::this_thread::sleep_for(20ms); continue; }
      pollfd event{local_fd, POLLIN, 0};
      if (::poll(&event, 1, 50) <= 0) continue;
      if (event.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        std::lock_guard<std::mutex> lock(io_mutex_); CloseLocked(); continue;
      }
      std::array<uint8_t, 256> data{};
      const ssize_t count = ::read(local_fd, data.data(), data.size());
      if (count <= 0) continue;
      std::lock_guard<std::mutex> lock(io_mutex_);
      rx_buffer_.insert(rx_buffer_.end(), data.begin(), data.begin() + count);
      ParseDiagnosticsLocked();
    }
  }

  void ParseDiagnosticsLocked()
  {
    while (rx_buffer_.size() >= kDiagnosticSize) {
      auto start = rx_buffer_.end();
      for (auto it = rx_buffer_.begin(); it + 1 < rx_buffer_.end(); ++it) {
        if (*it == 0xA5 && *(it + 1) == 0x5A) {
          start = it;
          break;
        }
      }
      if (start == rx_buffer_.end()) {
        const bool keep_partial_header = !rx_buffer_.empty() && rx_buffer_.back() == 0xA5;
        if (keep_partial_header) {
          rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.end() - 1);
        } else {
          rx_buffer_.clear();
        }
        return;
      }
      rx_buffer_.erase(rx_buffer_.begin(), start);
      if (rx_buffer_.size() < kDiagnosticSize) return;
      std::array<uint8_t, kDiagnosticSize> frame{};
      std::copy_n(rx_buffer_.begin(), kDiagnosticSize, frame.begin());
      if (frame[17] != 0x7D || frame[16] != DiagnosticXor(frame)) {
        rx_buffer_.erase(rx_buffer_.begin());
        continue;
      }
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + kDiagnosticSize);
      stm32_ready_.store(true);
      last_rx_count_ = (static_cast<uint16_t>(frame[2]) << 8) | frame[3];
      last_request_angle_ = frame[4];
      last_theoretical_angle_ = frame[5];
      const int16_t actual_speed = static_cast<int16_t>(
        (static_cast<uint16_t>(frame[10]) << 8) | frame[11]);
      last_actual_speed_mm_s_ = actual_speed;
      std_msgs::msg::Float32 speed_message;
      speed_message.data = static_cast<float>(actual_speed);
      actual_speed_pub_->publish(speed_message);
    }
  }

  void PublishStatus()
  {
    std_msgs::msg::String message;
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::ostringstream out;
    out << "{\"link_state\":\"" << (!uart_open_.load() ? "UART_OFFLINE" :
      (!stm32_ready_.load() ? "WAIT_STM32" : (!camera_ready_.load() ? "WAIT_CAMERA" : "RUNNING")))
      << "\",\"camera_ready\":" << (camera_ready_.load() ? "true" : "false")
      << ",\"command\":" << sent_command_ << ",\"speed\":" << sent_speed_
      << ",\"base_speed\":" << drive_speed_
      << ",\"inertial_mode\":\"" << inertial_mode_ << "\",\"inertial_parked\":" << (inertial_hold_ ? "true" : "false")
      << ",\"start_speed_mm_s\":" << start_speed_
      << ",\"green_speed_mm_s\":" << green_speed_
      << ",\"running_min_speed_mm_s\":" << running_min_speed_
      << ",\"speed_error_max_px\":" << speed_error_max_px_
      << ",\"green_delay_s\":" << green_delay_s_
      << ",\"vision_error_delay_s\":" << vision_delay_s_
      << ",\"vision_phase\":\"" << vision_.Name() << "\""
      << ",\"scan_backend\":\"" << scan_backend_ << "\""
      << ",\"vision_session\":" << vision_.session
      << ",\"vision_queue_size\":" << vision_.queue.size()
      << ",\"vision_received_sequence\":" << vision_.received_sequence
      << ",\"vision_applied_sequence\":" << vision_.applied_sequence
      << ",\"vision_applied_age_s\":" << vision_.applied_age_s
      << ",\"green_remaining_s\":" << vision_.GreenRemaining(MonoNs())
      << ",\"vision_error\":\"" << vision_.error << "\""
      << ",\"applied_error_px\":" << error_px_
      << ",\"control_mode\":\"" << (servo_enable_ ? "AUTO_VISION" : "REMOTE") << "\""
      << ",\"steering_source\":\"" << (servo_enable_ ?
        (inertial_mode_.empty() ? "VISION" : "INERTIAL") : "REMOTE") << "\""
      << ",\"speed_source\":\"" << (servo_enable_ ?
        (inertial_mode_.empty() ? "VISION_TARGET" : "INERTIAL") : "REMOTE") << "\""
      << ",\"start_gate_open\":" << (start_gate_open_ ? "true" : "false")
      << ",\"manual_command\":" << manual_command_
      << ",\"servo_enable\":" << (servo_enable_ ? "true" : "false")
      << ",\"triggered_signs\":[";
    for (size_t i = 0; i < triggered_signs_.size(); ++i) {
      if (i) out << ',';
      out << "\"" << triggered_signs_[i] << "\"";
    }
    out << "]"
      << ",\"target\":" << target_ << ",\"state\":\"" << state_ << "\""
      << ",\"rx_count\":" << last_rx_count_
      << ",\"request_angle\":" << static_cast<int>(last_request_angle_)
      << ",\"theoretical_angle\":" << static_cast<int>(last_theoretical_angle_) << "}";
    message.data = out.str();
    status_pub_->publish(message);
  }

    std::string device_;
  std::string persistence_file_;
  int baud_, drive_speed_, start_speed_, green_speed_, running_min_speed_;
  double green_delay_s_, vision_delay_s_, speed_error_max_px_;
  VisionDelay vision_;
  std::string last_vision_gate_, scan_backend_{"unknown"};
  bool startup_speed_pending_{false};
  int startup_speed_{0};
  int64_t green_t0_ns_{0}, last_applied_generated_ns_{0}, last_gate_publish_ns_{0};
  std::atomic<int64_t> last_camera_ns_{0};
  bool servo_enable_;
  double left_, center_, right_, kp_, kd_, error_scale_, deadband_;
  double filter_tau_, derivative_tau_, slew_rate_;
  int fd_;
  std::vector<uint8_t> rx_buffer_;
  std::mutex io_mutex_, state_mutex_;
  std::thread reader_;
  std::atomic<bool> stopping_{false}, uart_open_{false}, camera_ready_, stm32_ready_;
  bool start_gate_open_{false};
  std::string inertial_mode_;
  bool inertial_hold_{false};
  int inertial_angle_{80}, inertial_speed_{0};
  Clock::time_point last_inertial_command_{Clock::time_point::min()};
  Clock::time_point last_handshake_, last_open_, last_sample_, last_step_;
  double command_, target_, manual_command_{80.0}, filtered_error_, derivative_, error_px_;
  int sent_command_{80}, sent_speed_{0};
  std::string state_;
  uint16_t last_rx_count_{0};
  uint8_t last_request_angle_{80}, last_theoretical_angle_{80};
  int16_t last_actual_speed_mm_s_{0};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sample_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr camera_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr vision_gate_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr remote_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr green_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr inertial_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr yolo_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr inertial_select_pub_, inertial_auto_replay_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tx_command_pub_;
  unsigned long long tx_sequence_{0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr inertial_cancel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr actual_speed_pub_;
  rclcpp::TimerBase::SharedPtr tx_timer_;
  // Separate detector state per class; both obstacle classes replay the same path.
  std::array<TrafficSign, 7> traffic_signs_{{
    {"go_straight", "straight"}, {"turn_left", "left"}, {"turn_right", "right"},
    {"u_turn", "u_turn"}, {"park", "park"}, {"barrier", "barrier"}, {"xin", "barrier"}}};
  std::vector<std::string> triggered_signs_;
  std::deque<std::string> inertial_queue_;
  bool obstacle_action_queued_{false};  // Reset only by restarting the control node.
  bool inertial_launch_pending_{false}, inertial_resume_pending_{false};
  Clock::time_point inertial_launch_time_{Clock::time_point::min()};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CarbotControlNode>());
  rclcpp::shutdown();
  return 0;
}
