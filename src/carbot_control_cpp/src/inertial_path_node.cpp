#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <filesystem>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace {
constexpr double kPi = 3.14159265358979323846;
double WrapPi(double v) {
  while (v > kPi) v -= 2.0 * kPi;
  while (v < -kPi) v += 2.0 * kPi;
  return v;
}
double Clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
}

class InertialPathNode final : public rclcpp::Node {
public:
  InertialPathNode() : Node("inertial_path"), last_time_(Clock::now()) {
    path_file_ = declare_parameter<std::string>("path_file", "/root/tros_ws/config/inertial_path");
    selected_path_ = declare_parameter<std::string>("selected_path", "straight");
    if (!ValidPathName(selected_path_)) selected_path_ = "straight";
    path_file_ += "." + selected_path_ + ".json";
    sample_distance_ = declare_parameter<double>("sample_distance_m", 0.05);
    replay_speed_ = declare_parameter<int>("inertial_replay_speed_mm_s", 40);
    speed_file_ = declare_parameter<std::string>("speed_file", "/root/tros_ws/config/inertial_speed.txt");
    { std::ifstream saved(speed_file_); int speed;
      if (saved >> speed && speed >= 1 && speed <= 255) {
        replay_speed_ = speed;
        set_parameter(rclcpp::Parameter("inertial_replay_speed_mm_s", speed));
      }
    }
    heading_gain_ = declare_parameter<double>("heading_gain_servo_per_rad", 10.0);
    lookahead_base_ = declare_parameter<double>("lookahead_base_m", 0.03);
    lookahead_time_ = declare_parameter<double>("lookahead_time_s", 0.5);
    tuning_file_ = declare_parameter<std::string>("tuning_file", "/root/tros_ws/config/inertial_tuning.txt");
    { std::ifstream saved(tuning_file_); double gain, base, time;
      if (saved >> gain >> base >> time && std::isfinite(gain) && gain > 0 && gain <= 100 &&
          std::isfinite(base) && base >= 0 && base <= 0.5 && std::isfinite(time) && time >= 0 && time <= 3) {
        heading_gain_ = gain; lookahead_base_ = base; lookahead_time_ = time;
        set_parameter(rclcpp::Parameter("heading_gain_servo_per_rad", gain));
        set_parameter(rclcpp::Parameter("lookahead_base_m", base));
        set_parameter(rclcpp::Parameter("lookahead_time_s", time));
      }
    }
    parameter_callback_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &params) {
      rcl_interfaces::msg::SetParametersResult result; result.successful = true;
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto &p : params) {
        const auto name = p.get_name();
        if (name == "heading_gain_servo_per_rad" || name == "lookahead_base_m" || name == "lookahead_time_s") {
          const double upper = name == "heading_gain_servo_per_rad" ? 100.0 : (name == "lookahead_base_m" ? 0.5 : 3.0);
          if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE || !std::isfinite(p.as_double()) ||
              p.as_double() < 0 || p.as_double() > upper || (name == "heading_gain_servo_per_rad" && p.as_double() == 0)) {
            result.successful = false; result.reason = "invalid inertial gain/lookahead range"; return result;
          }
          if (mode_ == Mode::Replaying) { result.successful = false; result.reason = "tune before replay"; return result; }
          double gain = heading_gain_, base = lookahead_base_, time = lookahead_time_;
          if (name == "heading_gain_servo_per_rad") gain = p.as_double();
          else if (name == "lookahead_base_m") base = p.as_double();
          else time = p.as_double();
          try {
            std::filesystem::create_directories(std::filesystem::path(tuning_file_).parent_path());
            const auto temp = tuning_file_ + ".tmp";
            std::ofstream out(temp); out << std::setprecision(17) << gain << ' ' << base << ' ' << time << '\n'; out.close();
            if (!out || std::rename(temp.c_str(), tuning_file_.c_str()) != 0) throw std::runtime_error("cannot save inertial tuning");
            heading_gain_ = gain; lookahead_base_ = base; lookahead_time_ = time;
          } catch (const std::exception &e) { result.successful = false; result.reason = e.what(); return result; }
          continue;
        }
        if (name != "inertial_replay_speed_mm_s") continue;
        if (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER || p.as_int() < 1 || p.as_int() > 255) {
          result.successful = false; result.reason = "replay speed must be an integer 1..255 mm/s"; return result;
        }
        if (mode_ == Mode::Replaying) {
          result.successful = false; result.reason = "change replay speed before replay"; return result;
        }
        try {
          std::filesystem::create_directories(std::filesystem::path(speed_file_).parent_path());
          const auto temporary = speed_file_ + ".tmp";
          std::ofstream out(temporary); out << p.as_int() << '\n'; out.close();
          if (!out || std::rename(temporary.c_str(), speed_file_.c_str()) != 0) throw std::runtime_error("cannot save replay speed");
          replay_speed_ = static_cast<int>(p.as_int());
        } catch (const std::exception &e) { result.successful = false; result.reason = e.what(); return result; }
      }
      return result;
    });
    heading_deadband_ = declare_parameter<double>("heading_deadband_rad", 0.03);
    max_servo_delta_ = declare_parameter<double>("max_servo_delta", 18.0);
    imu_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "/inertial/attitude", 10, std::bind(&InertialPathNode::OnImu, this, std::placeholders::_1));
    speed_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/wheel_odometry/actual_speed_mm_s", 10, std::bind(&InertialPathNode::OnSpeed, this, std::placeholders::_1));
    control_pub_ = create_publisher<std_msgs::msg::String>("/inertial/control", 10);
    tx_sub_ = create_subscription<std_msgs::msg::String>("/visual_steering/tx_command", 100,
      std::bind(&InertialPathNode::OnTxCommand, this, std::placeholders::_1));
    select_sub_ = create_subscription<std_msgs::msg::String>("/inertial/select_path", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { SelectPath(msg->data); });
    cancel_sub_ = create_subscription<std_msgs::msg::String>("/inertial/cancel", 10,
      [this](const std_msgs::msg::String::SharedPtr) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (IsTimed() && (mode_ == Mode::Recording || mode_ == Mode::Replaying)) {
          FailTimed("control_rejected");
        } else if (mode_ == Mode::Replaying) { mode_ = Mode::Idle; completed_ = false; }
      });
    status_pub_ = create_publisher<std_msgs::msg::String>("/inertial/path_status", 10);
    start_srv_ = create_service<std_srvs::srv::Trigger>("/inertial_path/start_recording",
      std::bind(&InertialPathNode::StartRecording, this, std::placeholders::_1, std::placeholders::_2));
    end_srv_ = create_service<std_srvs::srv::Trigger>("/inertial_path/end_recording",
      std::bind(&InertialPathNode::EndRecording, this, std::placeholders::_1, std::placeholders::_2));
    replay_srv_ = create_service<std_srvs::srv::Trigger>("/inertial_path/replay",
      std::bind(&InertialPathNode::Replay, this, std::placeholders::_1, std::placeholders::_2));
    auto_replay_sub_ = create_subscription<std_msgs::msg::String>(
      "/inertial/auto_replay", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
        if (!ValidPathName(msg->data)) return;
        SelectPath(msg->data);
        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
        auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
        Replay(request, response);
      });
    stop_srv_ = create_service<std_srvs::srv::Trigger>("/inertial_path/stop",
      std::bind(&InertialPathNode::Stop, this, std::placeholders::_1, std::placeholders::_2));
    timer_ = create_wall_timer(20ms, std::bind(&InertialPathNode::Tick, this));
    LoadPath();
  }

private:
  using Clock = std::chrono::steady_clock;
  struct Point { double distance_m; double yaw_rad; };
  struct Segment { int speed; int servo; double duration; };
  enum class Mode { Idle, Recording, Replaying, Finished };

  bool IsTimed() const {
    return selected_path_ == "straight" || selected_path_ == "left" || selected_path_ == "right" ||
      selected_path_ == "u_turn" || selected_path_ == "park" || selected_path_ == "barrier";
  }
  static long long NowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
  }
  bool TxFresh() const { return tx_ready_ && NowNs() >= tx_stamp_ && NowNs() - tx_stamp_ < 300000000LL; }
  void FailTimed(const std::string &reason) {
    error_ = reason; mode_ = Mode::Finished; completed_ = false;
    PublishControlLocked("finished", 80, 0);
  }
  void OnTxCommand(const std_msgs::msg::String::SharedPtr msg) {
    int speed, servo, ready; long long stamp; unsigned long long sequence;
    char mode[24]{};
    // Empty ordinary mode is represented by '-' on the wire.
    if (std::sscanf(msg->data.c_str(), "speed=%d;angle=%d;stamp_ns=%lld;sequence=%llu;mode=%23[^;];ready=%d",
        &speed, &servo, &stamp, &sequence, mode, &ready) != 6 ||
        speed < -255 || speed > 255 || servo < 60 || servo > 105) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const bool gap = tx_stamp_ != 0 && (sequence != tx_sequence_ + 1 || stamp <= tx_stamp_ || stamp - tx_stamp_ >= 300000000LL);
    tx_stamp_ = stamp; tx_sequence_ = sequence; tx_ready_ = ready == 1;
    if (!IsTimed() || (mode_ != Mode::Recording && mode_ != Mode::Replaying)) return;
    if (stamp < action_start_ns_) return;
    if (gap || !TxFresh()) { FailTimed("command_stream_interrupted"); return; }
    if (mode_ == Mode::Replaying && std::string(mode) == "replay" && timed_index_ < segments_.size()) {
      const auto &expected = segments_[timed_index_];
      if (stamp >= segment_request_ns_ && speed == expected.speed && servo == expected.servo) {
        segment_confirmed_ = true;
        if (!replay_started_) { replay_started_ = true; action_start_ns_ = stamp; }
      }
    }
    if (mode_ != Mode::Recording || std::string(mode) != "record") return;
    last_published_angle_ = servo; recorded_speed_ = speed;
    if (segments_.empty()) {
      segments_.push_back({speed, servo, 0.0}); segment_start_ns_ = stamp;
    } else if (segments_.back().speed != speed || segments_.back().servo != servo) {
      segments_.back().duration = (stamp - segment_start_ns_) * 1e-9;
      segments_.push_back({speed, servo, 0.0}); segment_start_ns_ = stamp;
    }
    segments_.back().duration = (stamp - segment_start_ns_) * 1e-9;
    timed_total_ = 0.0;
    for (const auto &segment : segments_) timed_total_ += segment.duration;
    if (segments_.size() > 30000 || timed_total_ > 600.0) FailTimed("recording_limit_600_seconds");
  }

  static bool ValidPathName(const std::string &name) {
    return name == "straight" || name == "left" || name == "right" || name == "u_turn" || name == "park" || name == "barrier";
  }
  void SelectPath(const std::string &name) {
    if (!ValidPathName(name)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != Mode::Idle) return;
    selected_path_ = name;
    const auto base = path_file_.substr(0, path_file_.find_last_of("."));
    path_file_ = base.substr(0, base.find_last_of(".")) + "." + selected_path_ + ".json";
    LoadPath();
  }
  void OnImu(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isfinite(msg->vector.z)) { have_imu_ = false; return; }
    yaw_ = msg->vector.z; have_imu_ = true; imu_time_ = Clock::now();
  }
  void OnSpeed(const std_msgs::msg::Float32::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_mm_s_ = std::isfinite(msg->data) ? msg->data : 0.0;
    speed_time_ = Clock::now(); have_speed_ = std::isfinite(msg->data);
  }
  void Reply(const std_srvs::srv::Trigger::Response::SharedPtr &r, bool ok, const std::string &text) {
    r->success = ok; r->message = text;
  }
  void StartRecording(const std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr r) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != Mode::Idle) { Reply(r, false, "use Stop inertial before recording again"); return; }
    if (!SensorsFresh()) { Reply(r, false, "IMU or wheel feedback is not ready"); return; }
    if (IsTimed()) {
      if (!TxFresh()) { Reply(r, false, "wait for green light and fresh serial commands"); return; }
      segments_.clear(); timed_total_ = timed_elapsed_ = 0.0; timed_index_ = 0;
      error_.clear(); completed_ = false; mode_ = Mode::Recording;
      action_start_ns_ = NowNs(); segment_start_ns_ = 0;
      recorded_speed_ = 0; last_published_angle_ = 80.0;
      PublishControlLocked("record", 80, 0);
      Reply(r, true, "timed recording started; remote control remains active"); return;
    }
    points_.clear(); record_distance_ = 0.0; record_x_ = record_y_ = 0.0;
    reference_yaw_ = yaw_; mode_ = Mode::Recording; last_time_ = Clock::now();
    points_.push_back({0.0, 0.0}); completed_ = false;
    PublishControlLocked("record", 80, 0);
    last_published_angle_ = 80.0; Reply(r, true, "recording started; current heading is zero");
  }
  void EndRecording(const std_srvs::srv::Trigger::Request::SharedPtr,
                    std_srvs::srv::Trigger::Response::SharedPtr r) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != Mode::Recording) { Reply(r, false, "not recording"); return; }
    if (IsTimed()) {
      if (!SensorsFresh() || !TxFresh() || segments_.empty()) {
        FailTimed("recording_not_valid"); Reply(r, false, "recording invalid; previous file retained"); return;
      }
      // Both nodes use the same host's steady clock. End the final held command
      // at the stop request, retaining even a final segment with only one frame.
      segments_.back().duration = (NowNs() - segment_start_ns_) * 1e-9;
      timed_total_ = 0.0;
      for (const auto &segment : segments_) timed_total_ += segment.duration;
      if (timed_total_ > 600.0) { FailTimed("recording_limit_600_seconds"); Reply(r, false, error_); return; }
      mode_ = Mode::Idle; PublishControlLocked("release", 80, 0);
      if (segments_.empty()) { LoadPath(); Reply(r, false, "recording too short; previous file retained"); return; }
      try { SavePath(); Reply(r, true, "timed path saved; vehicle stopped and centered"); }
      catch (const std::exception &e) { LoadPath(); Reply(r, false, e.what()); }
      return;
    }
    if (record_distance_ > 0.01 && (points_.empty() || record_distance_ - points_.back().distance_m > 0.000001))
      points_.push_back({record_distance_, UnwrappedRelativeYaw()});
    mode_ = Mode::Idle; PublishControlLocked("release", 80, 0);
    if (record_distance_ <= 0.01) { LoadPath(); Reply(r, false, "path too short; previous saved path retained"); return; }
    try { SavePath(); Reply(r, true, "latest path saved; vehicle stopped and centered"); }
    catch (const std::exception &e) { LoadPath(); Reply(r, false, e.what()); }
  }
  void Replay(const std_srvs::srv::Trigger::Request::SharedPtr,
              std_srvs::srv::Trigger::Response::SharedPtr r) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != Mode::Idle) { Reply(r, false, "use Stop inertial before replaying again"); return; }
    LoadPath();
    if (IsTimed()) {
      if (segments_.empty()) { Reply(r, false, "no valid timed path; record " + selected_path_ + " again"); return; }
      if (!SensorsFresh() || !TxFresh()) { Reply(r, false, "wait for sensors, green light and serial commands"); return; }
      mode_ = Mode::Replaying; completed_ = false; error_.clear();
      timed_elapsed_ = 0.0; timed_index_ = 0; action_start_ns_ = NowNs();
      segment_request_ns_ = action_start_ns_; replay_started_ = segment_confirmed_ = false;
      last_published_angle_ = segments_.front().servo;
      PublishControlLocked("replay_start", segments_.front().servo, segments_.front().speed);
      Reply(r, true, "timed replay started using recorded speed and servo commands"); return;
    }
    if (points_.empty() || points_.back().distance_m <= 0.01) { Reply(r, false, "no recorded path"); return; }
    if (!SensorsFresh()) { Reply(r, false, "IMU or wheel feedback is not ready"); return; }
    replay_distance_ = 0.0; replay_reference_yaw_ = yaw_; mode_ = Mode::Replaying;
    completed_ = false; last_published_angle_ = 80.0;
    last_time_ = Clock::now(); PublishControlLocked("replay_start", 80, replay_speed_);
    Reply(r, true, "replay started from current heading");
  }
  bool SensorsFresh() const {
    const auto now = Clock::now();
    return have_imu_ && have_speed_ && now - imu_time_ < 500ms && now - speed_time_ < 500ms;
  }
  void Stop(const std_srvs::srv::Trigger::Request::SharedPtr,
            std_srvs::srv::Trigger::Response::SharedPtr r) {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_ = Mode::Idle; completed_ = false;
    if (IsTimed()) { LoadPath(); error_.clear(); }
    last_published_angle_ = 80.0; heading_error_ = 0.0; steering_saturated_ = false;
    PublishControlLocked("release", 80, 0);
    Reply(r, true, "inertial released; ordinary speed reset to zero");
  }
  double UnwrappedRelativeYaw() const { return WrapPi(yaw_ - reference_yaw_); }
  double InterpolateYaw(double distance) const {
    if (points_.empty()) return 0.0;
    if (distance <= points_.front().distance_m) return points_.front().yaw_rad;
    for (size_t i = 1; i < points_.size(); ++i) {
      if (distance <= points_[i].distance_m) {
        const auto &a = points_[i - 1]; const auto &b = points_[i];
        const double t = (distance - a.distance_m) / std::max(1e-6, b.distance_m - a.distance_m);
        return a.yaw_rad + t * WrapPi(b.yaw_rad - a.yaw_rad);
      }
    }
    return points_.back().yaw_rad;
  }
  void Tick() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    const double dt = Clamp(std::chrono::duration<double>(now - last_time_).count(), 0.0, 0.1);
    last_time_ = now;
    if ((mode_ == Mode::Recording || mode_ == Mode::Replaying) && !SensorsFresh()) {
      mode_ = Mode::Finished; completed_ = false; PublishControlLocked("finished", 80, 0);
      if (IsTimed()) error_ = "sensor_feedback_stale";
    }
    if (IsTimed()) {
      if ((mode_ == Mode::Recording || mode_ == Mode::Replaying) && !TxFresh())
        FailTimed("command_stream_interrupted");
      if (mode_ == Mode::Recording) {
        if (NowNs() - action_start_ns_ > 600000000000LL) FailTimed("recording_limit_600_seconds");
        else PublishControlLocked("record", 80, 0);
      } else if (mode_ == Mode::Replaying) {
        if (!replay_started_) {
          if (NowNs() - action_start_ns_ >= 300000000LL) FailTimed("replay_start_not_confirmed");
          else PublishControlLocked("replay", segments_.front().servo, segments_.front().speed);
          PublishStatusLocked(); return;
        }
        timed_elapsed_ = (NowNs() - action_start_ns_) * 1e-9;
        double end = 0.0; size_t next_index = 0;
        while (next_index < segments_.size()) {
          end += segments_[next_index].duration;
          if (timed_elapsed_ < end) break;
          ++next_index;
        }
        if (next_index > timed_index_ + 1 || (next_index > timed_index_ && !segment_confirmed_)) {
          FailTimed("replay_timing_overrun_unconfirmed_segment");
          PublishStatusLocked(); return;
        }
        if (next_index == segments_.size()) {
          mode_ = Mode::Finished; completed_ = true;
          timed_index_ = next_index;
          timed_elapsed_ = timed_total_; PublishControlLocked("resume", 80, 0);
        } else {
          if (next_index != timed_index_) {
            timed_index_ = next_index; segment_confirmed_ = false; segment_request_ns_ = NowNs();
          }
          const auto &segment = segments_[timed_index_];
          last_published_angle_ = segment.servo;
          PublishControlLocked("replay", segment.servo, segment.speed);
        }
      } else if (mode_ == Mode::Finished) { PublishControlLocked(completed_ ? "resume" : "finished", 80, 0); if (completed_) mode_ = Mode::Idle; }
      PublishStatusLocked(); return;
    }
    const double ds = std::max(0.0, speed_mm_s_) * 0.001 * dt;
    if (mode_ == Mode::Recording) {
      const double rel = UnwrappedRelativeYaw();
      record_x_ += std::sin(rel) * ds; record_y_ += std::cos(rel) * ds; record_distance_ += ds;
      if (points_.empty() || record_distance_ - points_.back().distance_m >= sample_distance_)
        points_.push_back({record_distance_, rel});
      PublishControlLocked("record", 80, 0);
    } else if (mode_ == Mode::Replaying) {
      replay_distance_ += ds;
      if (replay_distance_ >= points_.back().distance_m) {
        mode_ = Mode::Finished; completed_ = true; PublishControlLocked("resume", 80, 0);
      } else {
        // Plan from commanded forward speed: preview exists even before wheels move.
        lookahead_distance_ = lookahead_base_ + replay_speed_ * 0.001 * lookahead_time_;
        const double preview_s = std::min(points_.back().distance_m, replay_distance_ + lookahead_distance_);
        target_relative_yaw_ = InterpolateYaw(preview_s);
        const double target = replay_reference_yaw_ + target_relative_yaw_;
        double error = WrapPi(target - yaw_);
        if (std::abs(error) < heading_deadband_) error = 0.0;
        heading_error_ = error;
        const double requested = 80.0 + heading_gain_ * error;
        const double command = Clamp(requested, 60.0, 105.0);
        steering_saturated_ = requested < 60.0 || requested > 105.0;
        const double limited = Clamp(command, last_published_angle_ - max_servo_delta_, last_published_angle_ + max_servo_delta_);
        last_published_angle_ = Clamp(limited, 60.0, 105.0);
        PublishControlLocked("replay", last_published_angle_, replay_speed_);
      }
    } else if (mode_ == Mode::Finished) {
      last_published_angle_ = 80.0; steering_saturated_ = false;
      PublishControlLocked("resume", 80, 0);
    }
    PublishStatusLocked();
  }
  void PublishControlLocked(const std::string &mode, double angle, int speed) {
    if (mode == "finished" || mode == "release") {
      last_published_angle_ = 80.0; heading_error_ = 0.0; steering_saturated_ = false;
    }
    std_msgs::msg::String msg; std::ostringstream out;
    out << "mode=" << mode << ";angle=" << static_cast<int>(std::lround(angle)) << ";speed=" << speed;
    if (IsTimed() && (mode == "replay" || mode == "replay_start")) out << ";raw_angle=1";
    msg.data = out.str(); control_pub_->publish(msg);
  }
  void PublishStatusLocked() {
    std_msgs::msg::String msg; std::ostringstream out;
    const char *mode = mode_ == Mode::Recording ? "RECORDING" : (mode_ == Mode::Replaying ? "REPLAYING" : (mode_ == Mode::Finished ? "FINISHED" : "IDLE"));
    out << std::fixed << std::setprecision(3) << "{\"mode\":\"" << mode << "\",\"path_exists\":"
        << ((IsTimed() ? !segments_.empty() : !points_.empty()) ? "true" : "false") << ",\"point_count\":" << points_.size()
        << ",\"record_distance_m\":" << record_distance_ << ",\"replay_distance_m\":" << replay_distance_
        << ",\"yaw_rad\":" << yaw_ << ",\"speed_mm_s\":" << speed_mm_s_
        << ",\"replay_speed_mm_s\":" << replay_speed_ << ",\"completed\":" << (completed_ ? "true" : "false")
        << ",\"target_relative_yaw_deg\":" << target_relative_yaw_ * 180.0 / kPi
        << ",\"current_relative_yaw_deg\":" << WrapPi(yaw_ - replay_reference_yaw_) * 180.0 / kPi
        << ",\"heading_error_deg\":" << heading_error_ * 180.0 / kPi
        << ",\"lookahead_distance_m\":" << lookahead_distance_
        << ",\"servo_command\":" << last_published_angle_
        << ",\"steering_saturated\":" << (steering_saturated_ ? "true" : "false")
        << ",\"selected_path\":\"" << selected_path_ << "\",\"path_length_m\":" << (points_.empty() ? 0.0 : points_.back().distance_m)
        << ",\"path_type\":\"" << (IsTimed() ? "timed" : "distance_yaw") << "\""
        << ",\"segment_count\":" << segments_.size() << ",\"total_duration_s\":" << timed_total_
        << ",\"elapsed_s\":" << timed_elapsed_ << ",\"segment_index\":" << timed_index_
        << ",\"target_speed_mm_s\":" << (IsTimed() && mode_ == Mode::Recording ? recorded_speed_ :
          (IsTimed() && mode_ == Mode::Replaying && timed_index_ < segments_.size() ? segments_[timed_index_].speed : 0))
        << ",\"error\":\"" << error_ << "\"}";
    msg.data = out.str(); status_pub_->publish(msg);
  }
  void SavePath() const {
    std::filesystem::create_directories(std::filesystem::path(path_file_).parent_path());
    const auto temporary = path_file_ + ".tmp";
    std::ofstream out(temporary, std::ios::trunc); if (!out) throw std::runtime_error("cannot open path file");
    if (IsTimed()) {
      out << "{\n  \"type\": \"timed\",\n  \"version\": 1,\n  \"segments\": [\n";
      for (size_t i = 0; i < segments_.size(); ++i) {
        const auto &s = segments_[i];
        out << "    {\"speed_mm_s\": " << s.speed << ", \"servo\": " << s.servo
            << ", \"duration_s\": " << std::setprecision(17) << s.duration << "}"
            << (i + 1 == segments_.size() ? "\n" : ",\n");
      }
      out << "  ]\n}\n"; out.close();
      if (!out || std::rename(temporary.c_str(), path_file_.c_str()) != 0) throw std::runtime_error("cannot save timed path file");
      return;
    }
    out << "{\n  \"points\": [\n";
    for (size_t i = 0; i < points_.size(); ++i)
      out << "    {\"distance_m\": " << std::setprecision(9) << points_[i].distance_m
          << ", \"relative_yaw_rad\": " << points_[i].yaw_rad << "}" << (i + 1 == points_.size() ? "\n" : ",\n");
    out << "  ]\n}\n";
    out.close();
    if (!out || std::rename(temporary.c_str(), path_file_.c_str()) != 0) throw std::runtime_error("cannot save path file");
  }
  void LoadPath() {
    points_.clear(); segments_.clear(); timed_total_ = timed_elapsed_ = 0.0; timed_index_ = 0; error_.clear();
    std::ifstream in(path_file_); if (!in) return;
    if (IsTimed()) {
      try { LoadTimed(in); }
      catch (const std::exception &) { segments_.clear(); timed_total_ = 0.0; error_ = "invalid_or_legacy_timed_file_record_again"; }
      return;
    }
    std::string line; while (std::getline(in, line)) {
      double d = 0.0, y = 0.0;
      if (std::sscanf(line.c_str(), " {\"distance_m\": %lf, \"relative_yaw_rad\": %lf", &d, &y) == 2 &&
          std::isfinite(d) && std::isfinite(y) && d >= 0.0 && (points_.empty() || d > points_.back().distance_m)) points_.push_back({d, y});
    }
  }

  static void Expect(std::istream &in, const std::string &token) {
    in >> std::ws;
    for (const char c : token) if (in.get() != c) throw std::runtime_error("invalid timed file");
  }
  void LoadTimed(std::istream &in) {
    Expect(in, "{"); Expect(in, "\"type\""); Expect(in, ":"); Expect(in, "\"timed\"");
    Expect(in, ","); Expect(in, "\"version\""); Expect(in, ":");
    int version = 0; if (!(in >> version) || version != 1) throw std::runtime_error("unknown version");
    Expect(in, ","); Expect(in, "\"segments\""); Expect(in, ":"); Expect(in, "[");
    for (;;) {
      Segment s{};
      Expect(in, "{"); Expect(in, "\"speed_mm_s\""); Expect(in, ":"); in >> s.speed;
      Expect(in, ","); Expect(in, "\"servo\""); Expect(in, ":"); in >> s.servo;
      Expect(in, ","); Expect(in, "\"duration_s\""); Expect(in, ":"); in >> s.duration;
      Expect(in, "}");
      if (!in || s.speed < -255 || s.speed > 255 || s.servo < 60 || s.servo > 105 ||
          !std::isfinite(s.duration) || s.duration <= 0.0 || s.duration > 600.0 || segments_.size() >= 30000)
        throw std::runtime_error("invalid timed segment");
      timed_total_ += s.duration;
      if (timed_total_ > 600.0) throw std::runtime_error("timed path too long");
      segments_.push_back(s); in >> std::ws;
      if (in.peek() == ']') break;
      Expect(in, ",");
    }
    Expect(in, "]"); Expect(in, "}"); in >> std::ws;
    if (!in.eof()) throw std::runtime_error("trailing timed file data");
  }

  std::mutex mutex_; std::string path_file_, selected_path_; double sample_distance_, heading_gain_, heading_deadband_, max_servo_delta_;
  std::vector<Segment> segments_; std::string error_;
  double timed_total_{0.0}, timed_elapsed_{0.0}; size_t timed_index_{0};
  long long tx_stamp_{0}, action_start_ns_{0}, segment_start_ns_{0};
  long long segment_request_ns_{0}; bool replay_started_{false}, segment_confirmed_{false}; int recorded_speed_{0};
  unsigned long long tx_sequence_{0}; bool tx_ready_{false};
  double lookahead_base_{0.03}, lookahead_time_{0.5}, lookahead_distance_{0.0};
  double target_relative_yaw_{0.0}, heading_error_{0.0}; bool steering_saturated_{false};
  std::string tuning_file_;
  int replay_speed_; double yaw_{0.0}, speed_mm_s_{0.0}, reference_yaw_{0.0}, replay_reference_yaw_{0.0};
  double record_distance_{0.0}, replay_distance_{0.0}, record_x_{0.0}, record_y_{0.0}, last_published_angle_{80.0};
  bool have_imu_{false}; Mode mode_{Mode::Idle}; Clock::time_point last_time_; std::vector<Point> points_;
  bool have_speed_{false}, completed_{false}; std::string speed_file_;
  Clock::time_point imu_time_{}, speed_time_{};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cancel_sub_, select_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tx_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_pub_, status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr auto_replay_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, end_srv_, replay_srv_, stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<InertialPathNode>()); rclcpp::shutdown(); return 0; }
