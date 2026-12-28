#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

class WheelOdometryNode final : public rclcpp::Node
{
public:
  WheelOdometryNode()
  : Node("wheel_odometry"), active_(false), distance_m_(0.0), speed_mm_s_(0.0),
    last_sample_(std::chrono::steady_clock::now())
  {
    speed_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/wheel_odometry/actual_speed_mm_s", rclcpp::QoS(20),
      std::bind(&WheelOdometryNode::OnSpeed, this, std::placeholders::_1));
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/wheel_odometry/status", rclcpp::QoS(10));
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/wheel_odometry/start", std::bind(&WheelOdometryNode::Start, this,
      std::placeholders::_1, std::placeholders::_2));
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "/wheel_odometry/stop", std::bind(&WheelOdometryNode::Stop, this,
      std::placeholders::_1, std::placeholders::_2));
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/wheel_odometry/reset", std::bind(&WheelOdometryNode::Reset, this,
      std::placeholders::_1, std::placeholders::_2));
    status_timer_ = create_wall_timer(100ms, std::bind(&WheelOdometryNode::PublishStatus, this));
    RCLCPP_INFO(get_logger(), "Wheel odometry ready; use /wheel_odometry/start to begin integration");
  }

private:
  using Clock = std::chrono::steady_clock;

  void OnSpeed(const std_msgs::msg::Float32::SharedPtr message)
  {
    const auto now = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isfinite(message->data)) {
      feedback_ok_ = false;
      have_baseline_ = false;
      return;
    }
    const double dt = std::chrono::duration<double>(now - last_sample_).count();
    const bool can_integrate = have_baseline_ && dt > 0.0 && dt < kFeedbackTimeoutS;
    last_sample_ = now;
    have_feedback_ = true;
    feedback_ok_ = true;
    have_baseline_ = true;
    speed_mm_s_ = message->data;
    if (active_ && can_integrate) {
      distance_m_ += speed_mm_s_ * 0.001 * dt;
    }
  }

  void Start(const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    distance_m_ = 0.0;
    have_baseline_ = false;
    active_ = true;
    response->success = true;
    response->message = "odometry integration started and distance reset";
  }

  void Stop(const std_srvs::srv::Trigger::Request::SharedPtr,
            std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
    response->success = true;
    response->message = "odometry integration stopped";
  }

  void Reset(const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    distance_m_ = 0.0;
    have_baseline_ = false;
    response->success = true;
    response->message = "odometry distance reset to zero";
  }

  void PublishStatus()
  {
    bool active, have_feedback, feedback_valid;
    double distance, speed, feedback_age_s;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active = active_; distance = distance_m_; speed = speed_mm_s_;
      have_feedback = have_feedback_;
      feedback_age_s = have_feedback ?
        std::chrono::duration<double>(Clock::now() - last_sample_).count() : -1.0;
      feedback_valid = have_feedback && feedback_ok_ &&
        feedback_age_s >= 0.0 && feedback_age_s < kFeedbackTimeoutS;
    }
    std_msgs::msg::String message;
    std::ostringstream out;
    out << std::fixed << std::setprecision(6)
        << "{\"active\":" << (active ? "true" : "false")
        << ",\"feedback_valid\":" << (feedback_valid ? "true" : "false")
        << ",\"feedback_age_s\":";
    if (have_feedback) out << feedback_age_s;
    else out << "null";
    out
        << ",\"actual_speed_mm_s\":" << speed
        << ",\"distance_m\":" << distance << "}";
    message.data = out.str();
    status_pub_->publish(message);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "active=%s feedback=%s age=%.3f s actual_speed=%.1f mm/s distance=%.3f m",
      active ? "true" : "false",
      feedback_valid ? "VALID" : (have_feedback ? "STALE_OR_INVALID" : "WAITING"),
      feedback_age_s, speed, distance);
  }

  std::mutex mutex_;
  bool active_;
  static constexpr double kFeedbackTimeoutS = 0.5;
  bool have_feedback_{false}, feedback_ok_{false}, have_baseline_{false};
  double distance_m_, speed_mm_s_;
  Clock::time_point last_sample_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, stop_srv_, reset_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
