#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

extern "C" {
#include "rdk_imu_module.h"
#include "bmi088_regs.h"
}

using namespace std::chrono_literals;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDpsToRad = kPi / 180.0;

double Clamp(double value, double low, double high)
{
  return std::max(low, std::min(high, value));
}

double WrapPi(double value)
{
  while (value > kPi) value -= 2.0 * kPi;
  while (value < -kPi) value += 2.0 * kPi;
  return value;
}
}  // namespace

class ImuAttitudeNode final : public rclcpp::Node
{
public:
  ImuAttitudeNode()
  : Node("imu_attitude"), stopping_(false), ready_(false), calibrating_(true),
    roll_(0.0), pitch_(0.0), yaw_(0.0), gyro_bias_x_(0.0), gyro_bias_y_(0.0),
    gyro_bias_z_(0.0), q0_(1.0), q1_(0.0), q2_(0.0), q3_(0.0)
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "gyro_link");
    calibration_duration_s_ = declare_parameter<double>("calibration_duration_s", 3.0);
    stationary_threshold_rad_s_ = declare_parameter<double>("stationary_gyro_threshold_rad_s", 0.08);
    two_kp_ = declare_parameter<double>("two_kp", 1.0);
    two_ki_ = declare_parameter<double>("two_ki", 0.0);
    publish_period_ms_ = declare_parameter<int>("publish_period_ms", 20);

    attitude_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      "/inertial/attitude", rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/inertial/status", rclcpp::QoS(10));
    publish_timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(5, publish_period_ms_)),
      std::bind(&ImuAttitudeNode::Publish, this));

    worker_ = std::thread(&ImuAttitudeNode::ReadLoop, this);
    RCLCPP_INFO(get_logger(), "Independent BMI088 attitude worker started");
  }

  ~ImuAttitudeNode() override
  {
    stopping_.store(true);
    if (worker_.joinable()) worker_.join();
  }

private:
  void ReadLoop()
  {
    imu_state state = RDK_IMU_Get_Initial_State();
    imu_data data = RDK_IMU_Get_Initial_Data();
    rdk_imu_error error = RDK_IMU_All_Device_Scan(&state);
    if (error != RDK_IMU_OK) {
      SetError("BMI088 device scan failed: " + std::to_string(static_cast<int>(error)));
      return;
    }
    RDK_IMU_Accel_Reset(&state);
    RDK_IMU_Gyro_Reset(&state);
    error = RDK_IMU_Gyro_Pwr_Set(&state, GYRO_LPM1_NORMAL);
    error = static_cast<rdk_imu_error>(error | RDK_IMU_Gyro_Config(
      &state, GYRO_RANGE_2000DPS, GYRO_ODR_200HZ_BANDWIDTH_64HZ));
    error = static_cast<rdk_imu_error>(error | RDK_IMU_Accel_Pwr_Set(&state, ACC_PWR_ON));
    error = static_cast<rdk_imu_error>(error | RDK_IMU_Accel_Config(
      &state, ACC_RANGE_24G, ACC_BWP_NORMAL, ACC_ODR_200_HZ));
    if (error != RDK_IMU_OK) {
      SetError("BMI088 configuration failed: " + std::to_string(static_cast<int>(error)));
      return;
    }

    uint64_t last_timestamp = 0;
    auto calibration_start = std::chrono::steady_clock::now();
    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    uint64_t samples = 0;
    while (!stopping_.load()) {
      if (RDK_IMU_Read(&state, &data) != RDK_IMU_OK) {
        SetError("BMI088 read failed");
        std::this_thread::sleep_for(2ms);
        continue;
      }
      const uint64_t timestamp = data.angvel.timestamp ? data.angvel.timestamp : data.sys_timestamp;
      if (timestamp == 0 || timestamp == last_timestamp) {
        std::this_thread::sleep_for(1ms);
        continue;
      }
      double dt = last_timestamp == 0 ? 0.0 :
        static_cast<double>(timestamp - last_timestamp) * 1e-6;
      last_timestamp = timestamp;
      dt = Clamp(dt, 0.0001, 0.05);

      // The RDK C library negates accelerometer samples; dev_ws negates them
      // once more before publishing. Keep the same effective sensor frame.
      const double ax = -static_cast<double>(data.accel.x);
      const double ay = -static_cast<double>(data.accel.y);
      const double az = -static_cast<double>(data.accel.z);
      const double gx = static_cast<double>(data.angvel.x) * kDpsToRad;
      const double gy = static_cast<double>(data.angvel.y) * kDpsToRad;
      const double gz = static_cast<double>(data.angvel.z) * kDpsToRad;

      if (calibrating_.load()) {
        const double norm = std::sqrt(gx * gx + gy * gy + gz * gz);
        if (norm <= stationary_threshold_rad_s_) {
          sum_x += gx; sum_y += gy; sum_z += gz; ++samples;
        } else {
          calibration_start = std::chrono::steady_clock::now();
          sum_x = sum_y = sum_z = 0.0; samples = 0;
        }
        const double elapsed = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - calibration_start).count();
        if (elapsed >= calibration_duration_s_ && samples >= 120) {
          std::lock_guard<std::mutex> lock(mutex_);
          gyro_bias_x_ = sum_x / static_cast<double>(samples);
          gyro_bias_y_ = sum_y / static_cast<double>(samples);
          gyro_bias_z_ = sum_z / static_cast<double>(samples);
          calibrating_.store(false);
          ready_.store(true);
          status_error_.clear();
          RCLCPP_INFO(get_logger(), "BMI088 gyro bias calibrated with %llu samples",
            static_cast<unsigned long long>(samples));
        }
        continue;
      }

      const double corrected_gx = gx - gyro_bias_x_;
      const double corrected_gy = gy - gyro_bias_y_;
      const double corrected_gz = gz - gyro_bias_z_;
      UpdateMahony(corrected_gx, corrected_gy, corrected_gz, ax, ay, az, dt);
      const double current_yaw = std::atan2(
        2.0 * (q0_ * q3_ + q1_ * q2_), 1.0 - 2.0 * (q2_ * q2_ + q3_ * q3_));
      {
        std::lock_guard<std::mutex> lock(mutex_);
        roll_ = std::atan2(2.0 * (q0_ * q1_ + q2_ * q3_), 1.0 - 2.0 * (q1_ * q1_ + q2_ * q2_));
        pitch_ = std::asin(Clamp(2.0 * (q0_ * q2_ - q3_ * q1_), -1.0, 1.0));
        // The quaternion starts at identity after the one-time boot calibration,
        // so this is the relative yaw used by the later inertial navigation code.
        yaw_ = WrapPi(current_yaw);
      }
      if (!ready_.load()) ready_.store(true);
    }
  }

  void UpdateMahony(double gx, double gy, double gz, double ax, double ay, double az, double dt)
  {
    const double norm = std::sqrt(ax * ax + ay * ay + az * az);
    if (norm > 1e-6) {
      ax /= norm; ay /= norm; az /= norm;
      const double halfvx = q1_ * q3_ - q0_ * q2_;
      const double halfvy = q0_ * q1_ + q2_ * q3_;
      const double halfvz = q0_ * q0_ - 0.5 + q3_ * q3_;
      const double halfex = ay * halfvz - az * halfvy;
      const double halfey = az * halfvx - ax * halfvz;
      const double halfez = ax * halfvy - ay * halfvx;
      if (two_ki_ > 0.0) {
        integral_x_ += two_ki_ * halfex * dt;
        integral_y_ += two_ki_ * halfey * dt;
        integral_z_ += two_ki_ * halfez * dt;
        gx += integral_x_; gy += integral_y_; gz += integral_z_;
      } else {
        integral_x_ = integral_y_ = integral_z_ = 0.0;
      }
      gx += two_kp_ * halfex; gy += two_kp_ * halfey; gz += two_kp_ * halfez;
    }
    gx *= 0.5 * dt; gy *= 0.5 * dt; gz *= 0.5 * dt;
    const double qa = q0_, qb = q1_, qc = q2_;
    q0_ += -qb * gx - qc * gy - q3_ * gz;
    q1_ += qa * gx + qc * gz - q3_ * gy;
    q2_ += qa * gy - qb * gz + q3_ * gx;
    q3_ += qa * gz + qb * gy - qc * gx;
    const double qnorm = std::sqrt(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_);
    if (qnorm > 1e-9) { q0_ /= qnorm; q1_ /= qnorm; q2_ /= qnorm; q3_ /= qnorm; }
  }

  void Publish()
  {
    double roll, pitch, yaw;
    std::string error;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      roll = roll_; pitch = pitch_; yaw = yaw_; error = status_error_;
    }
    geometry_msgs::msg::Vector3Stamped msg;
    msg.header.stamp = get_clock()->now(); msg.header.frame_id = frame_id_;
    msg.vector.x = roll; msg.vector.y = pitch; msg.vector.z = yaw;
    attitude_pub_->publish(msg);
    std_msgs::msg::String status;
    std::ostringstream out;
    out << "{\"ready\":" << (ready_.load() ? "true" : "false")
        << ",\"calibrating\":" << (calibrating_.load() ? "true" : "false")
        << ",\"roll\":" << roll << ",\"pitch\":" << pitch
        << ",\"yaw\":" << yaw << ",\"error\":\"" << error << "\"}";
    status.data = out.str(); status_pub_->publish(status);
  }

  void SetError(const std::string &error)
  {
    std::lock_guard<std::mutex> lock(mutex_); status_error_ = error; ready_.store(false);
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
  }

  std::string frame_id_, status_error_;
  double calibration_duration_s_{3.0}, stationary_threshold_rad_s_{0.08};
  double two_kp_{1.0}, two_ki_{0.0}; int publish_period_ms_{20};
  std::atomic<bool> stopping_, ready_, calibrating_;
  std::thread worker_; std::mutex mutex_;
  double roll_, pitch_, yaw_, gyro_bias_x_, gyro_bias_y_, gyro_bias_z_;
  double q0_, q1_, q2_, q3_, integral_x_{0.0}, integral_y_{0.0}, integral_z_{0.0};
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr attitude_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<ImuAttitudeNode>());
  rclcpp::shutdown(); return 0;
}
