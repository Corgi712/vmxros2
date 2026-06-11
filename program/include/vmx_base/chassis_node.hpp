#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <tf2_ros/transform_broadcaster.h>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Quaternion.h"

#include "VMXPi.h"
#include "servo.h"
#include "titan.h"

using namespace std::chrono_literals;

class ChassisNode : public rclcpp::Node {
public:
  ChassisNode(std::shared_ptr<VMXPi> vmx) : Node("chassis_node"), vmx_(vmx) {
    can_id_ = declare_parameter<int>("titan.can_id", 42);
    motor_freq_ = declare_parameter<int>("titan.motor_freq", 15600);
    dist_per_tick_mm_ = declare_parameter<double>("titan.dist_per_tick_mm", 0.42742756);
    pid_type_ = declare_parameter<int>("titan.pid_type", 0);

    front_left_motor_port_ = declare_parameter<int>("chassis.front_left_motor_port", 0);
    front_right_motor_port_ = declare_parameter<int>("chassis.front_right_motor_port", 2);
    rear_left_motor_port_ = declare_parameter<int>("chassis.rear_left_motor_port", 3);
    rear_right_motor_port_ = declare_parameter<int>("chassis.rear_right_motor_port", 1);
    left_motor_port_ = declare_parameter<int>("chassis.left_motor_port", front_left_motor_port_);
    right_motor_port_ = declare_parameter<int>("chassis.right_motor_port", front_right_motor_port_);
    wheel_base_mm_ = declare_parameter<double>("chassis.wheel_base_mm", 280.0);
    max_linear_speed_mmps_ = declare_parameter<double>("chassis.max_linear_speed_mmps", 1000.0);
    invert_front_left_ = declare_parameter<bool>("chassis.invert_front_left", false);
    invert_front_right_ = declare_parameter<bool>("chassis.invert_front_right", true);
    invert_rear_left_ = declare_parameter<bool>("chassis.invert_rear_left", false);
    invert_rear_right_ = declare_parameter<bool>("chassis.invert_rear_right", true);
    invert_left_ = declare_parameter<bool>("chassis.invert_left", false);
    invert_right_ = declare_parameter<bool>("chassis.invert_right", false);

    cmd_timeout_sec_ = declare_parameter<double>("chassis.cmd_timeout_sec", 0.3);
    startup_test_duty_ = declare_parameter<double>("chassis.startup_test_duty", 0.0);
    startup_test_sec_ = declare_parameter<double>("chassis.startup_test_sec", 0.0);

    enable_odom_ = declare_parameter<bool>("chassis.enable_odom", true);
    enable_titan_ = declare_parameter<bool>("chassis.enable_titan", true);
    enable_servo_ = declare_parameter<bool>("chassis.enable_servo", false);

    linear_ki_ = declare_parameter<double>("position.linear_ki", 0.0);
    linear_kd_ = declare_parameter<double>("position.linear_kd", 0.0);
    angular_kp_ = declare_parameter<double>("position.angular_kp", 1.2);
    angular_ki_ = declare_parameter<double>("position.angular_ki", 0.0);
    angular_kd_ = declare_parameter<double>("position.angular_kd", 0.0);
    position_tolerance_mm_ = declare_parameter<double>("position.tolerance_mm", 5.0);
    heading_tolerance_rad_ = declare_parameter<double>("position.tolerance_rad", 0.05);

    servo_port_ = declare_parameter<int>("servo.port", 4);
    servo_min_deg_ = declare_parameter<int>("servo.min_deg", 0);
    servo_max_deg_ = declare_parameter<int>("servo.max_deg", 180);

    odom_topic_ = declare_parameter<std::string>("topics.odom", "/odom");
    odom_frame_ = declare_parameter<std::string>("frames.odom", "odom");
    base_frame_ = declare_parameter<std::string>("frames.base", "base_link");
    encoder_rate_hz_ = declare_parameter<double>("chassis.encoder_rate_hz", 50.0);
    if (encoder_rate_hz_ < 1.0) {
      encoder_rate_hz_ = 1.0;
    }

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::SensorDataQoS(), std::bind(&ChassisNode::OnCmdVel, this, std::placeholders::_1));

    servo_sub_ = create_subscription<std_msgs::msg::Float64>(
      "/servo/cmd_deg", 10, std::bind(&ChassisNode::OnServoCmd, this, std::placeholders::_1));

    if (enable_odom_) {
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 20);
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    } else {
      RCLCPP_WARN(get_logger(), "Odometry disabled by parameter chassis.enable_odom=false");
    }

    last_cmd_time_ = now();
    last_odom_time_ = now();
    const auto control_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / encoder_rate_hz_));
    control_timer_ = create_wall_timer(control_period, std::bind(&ChassisNode::OnControlTick, this));
    
    if (enable_titan_) {
      try {
        titan_ = std::make_shared<studica_driver::Titan>(
          static_cast<uint8_t>(can_id_),
          static_cast<uint16_t>(motor_freq_),
          static_cast<float>(dist_per_tick_mm_),
          vmx_);
        titan_->Enable(true);
        titan_->SetPIDType(static_cast<uint8_t>(std::clamp(pid_type_, 0, 1)));
        
        VMXChannelIndex first_flex_dio_idx;
        [[maybe_unused]] uint8_t num_flex_channels = vmx_->io.GetNumChannelsByType(VMXChannelType::FlexDIO, first_flex_dio_idx);

        // 建立各個輪子的 A/B 相通道資訊
        VMXChannelInfo fl_chA(first_flex_dio_idx + 0, VMXChannelCapability::EncoderAInput);
        VMXChannelInfo fl_chB(first_flex_dio_idx + 1, VMXChannelCapability::EncoderBInput);
        VMXChannelInfo fr_chA(first_flex_dio_idx + 2, VMXChannelCapability::EncoderAInput);
        VMXChannelInfo fr_chB(first_flex_dio_idx + 3, VMXChannelCapability::EncoderBInput);
        VMXChannelInfo rl_chA(first_flex_dio_idx + 4, VMXChannelCapability::EncoderAInput);
        VMXChannelInfo rl_chB(first_flex_dio_idx + 5, VMXChannelCapability::EncoderBInput);
        VMXChannelInfo rr_chA(first_flex_dio_idx + 6, VMXChannelCapability::EncoderAInput);
        VMXChannelInfo rr_chB(first_flex_dio_idx + 7, VMXChannelCapability::EncoderBInput);

        EncoderConfig enc_cfg(EncoderConfig::EncoderEdge::x4);

        if (!vmx_->io.ActivateDualchannelResource(fl_chA, fl_chB, &enc_cfg, fl_encoder_handle_, &vmx_err_)) {
          RCLCPP_ERROR(get_logger(), "左前輪白色插殼編碼器啟用失敗！錯誤碼: %d", vmx_err_);
        }
        if (!vmx_->io.ActivateDualchannelResource(fr_chA, fr_chB, &enc_cfg, fr_encoder_handle_, &vmx_err_)) {
          RCLCPP_ERROR(get_logger(), "右前輪白色插殼編碼器啟用失敗！錯誤碼: %d", vmx_err_);
        }
        if (!vmx_->io.ActivateDualchannelResource(rl_chA, rl_chB, &enc_cfg, rl_encoder_handle_, &vmx_err_)) {
          RCLCPP_ERROR(get_logger(), "左後輪白色插殼編碼器啟用失敗！錯誤碼: %d", vmx_err_);
        }
        if (!vmx_->io.ActivateDualchannelResource(rr_chA, rr_chB, &enc_cfg, rr_encoder_handle_, &vmx_err_)) {
          RCLCPP_ERROR(get_logger(), "右後輪白色插殼編碼器啟用失敗！錯誤碼: %d", vmx_err_);
        }
      } catch (...) {
        titan_.reset();
        RCLCPP_ERROR(get_logger(), "Titan init failed, chassis motor control disabled.");
      }
    } else {
      RCLCPP_WARN(get_logger(), "Titan disabled by parameter chassis.enable_titan=false");
    }

    if (enable_servo_) {
      try {
        servo_ = std::make_shared<studica_driver::Servo>(
          static_cast<VMXChannelIndex>(servo_port_),
          studica_driver::ServoType::Standard,
          -150,
          150,
          vmx_);
      } catch (...) {
        servo_.reset();
        RCLCPP_ERROR(get_logger(), "Servo init failed, steering disabled.");
      }
    } else {
      RCLCPP_WARN(get_logger(), "Servo disabled by parameter chassis.enable_servo=false");
    }
    
    if (titan_ && std::abs(startup_test_duty_) > 1e-6 && startup_test_sec_ > 0.0) {
      startup_test_end_time_ = now() + rclcpp::Duration::from_seconds(startup_test_sec_);
      last_left_cmd_ = std::clamp(startup_test_duty_, -1.0, 1.0);
      last_right_cmd_ = std::clamp(startup_test_duty_, -1.0, 1.0);
      last_cmd_time_ = now();
      RCLCPP_WARN(get_logger(), "startup motor test active: duty=%.3f duration=%.3fs", last_left_cmd_, startup_test_sec_);
      SetDriveSpeeds(last_left_cmd_, last_right_cmd_);
    }

    RCLCPP_INFO(get_logger(), "chassis_node ready: /cmd_vel + /servo/cmd_deg + /odom");
  }

  ~ChassisNode() override {
    try {
      if (titan_) {
        StopMotors();
        titan_->Enable(false);
      }
    } catch (...) {
    }
  }

private:
  void OnTargetXYZ(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
    if (!rclcpp::ok()) return;
    if (!titan_) return;
    target_x_ = msg->vector.x;
    target_y_ = msg->vector.y;
    target_yaw_ = msg->vector.z;
    position_target_active_ = true;
    last_cmd_time_ = now();

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "cmd_xyz rx: x=%.3f y=%.3f z=%.3f",
      msg->vector.x, msg->vector.y, msg->vector.z);
  }

  void OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!rclcpp::ok()) return;
    if (!titan_) return;
    position_target_active_ = false;
    double target_linear  = msg->linear.x; 
    double target_angular = msg->angular.z;
    double wheel_separation_m = wheel_base_mm_ / 1000.0;
    
    const double left_mps = target_linear - target_angular * (wheel_separation_m * 0.5);
    const double right_mps = target_linear + target_angular * (wheel_separation_m * 0.5);
    double max_wheel_speed_mps = max_linear_speed_mmps_ / 1000.0;
    if (max_wheel_speed_mps < 0.001) max_wheel_speed_mps = 1.0;
    double left_cmd = std::clamp(left_mps / max_wheel_speed_mps, -1.0, 1.0);
    double right_cmd = std::clamp(right_mps / max_wheel_speed_mps, -1.0, 1.0);
    last_left_cmd_ = left_cmd;
    last_right_cmd_ = right_cmd;
    last_cmd_time_ = now();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "cmd_vel rx: linear.x=%.3f angular.z=%.3f -> left=%.3f right=%.3f", msg->linear.x, msg->angular.z, left_cmd, right_cmd);
    SetDriveSpeeds(left_cmd, right_cmd);
  }

  void OnServoCmd(const std_msgs::msg::Float64::SharedPtr msg) {
    if (!rclcpp::ok()) return;
    if (!servo_) return;
    const int clamped = std::clamp(static_cast<int>(std::lround(msg->data)), servo_min_deg_, servo_max_deg_);
    servo_->SetAngle(clamped);
  }

  void OnControlTick() {
    static int tick_count = 0;
    if (++tick_count % 50 == 0) {
      RCLCPP_WARN(get_logger(), "DEBUG: OnControlTick called #%d", tick_count);
    }
    if (!rclcpp::ok()) return;
    
    const auto stamp = now();

    double dt = (stamp - last_odom_time_).seconds();
    if (dt <= 0.0) {
      dt = 1.0 / encoder_rate_hz_;
    }

    double left_dist = 0.0;
    double right_dist = 0.0;
    bool hardware_read_success = false;
    if (titan_) {
      try {
        int32_t fl_ticks = 0, fr_ticks = 0, rl_ticks = 0, rr_ticks = 0;

        vmx_->io.Encoder_GetCount(fl_encoder_handle_, fl_ticks, &vmx_err_);
        vmx_->io.Encoder_GetCount(fr_encoder_handle_, fr_ticks, &vmx_err_);
        vmx_->io.Encoder_GetCount(rl_encoder_handle_, rl_ticks, &vmx_err_);
        vmx_->io.Encoder_GetCount(rr_encoder_handle_, rr_ticks, &vmx_err_);

        double front_left_dist  = static_cast<double>(fl_ticks) * dist_per_tick_mm_;
        double rear_left_dist   = static_cast<double>(rl_ticks) * dist_per_tick_mm_;
        double front_right_dist = static_cast<double>(fr_ticks) * dist_per_tick_mm_;
        double rear_right_dist  = static_cast<double>(rr_ticks) * dist_per_tick_mm_;
        
        if (invert_front_left_)  front_left_dist  = -front_left_dist;
        if (invert_rear_left_)   rear_left_dist   = -rear_left_dist;
        if (invert_front_right_) front_right_dist = -front_right_dist;
        if (invert_rear_right_)  rear_right_dist  = -rear_right_dist;
        
        left_dist = 0.5 * (front_left_dist + rear_left_dist);
        right_dist = 0.5 * (front_right_dist + rear_right_dist);
        hardware_read_success = true; // 硬體讀取成功
      } catch (const std::exception &e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Failed to read VMX encoder count: %s (使用安全防禦模式，里程計設為0)", e.what());
      }
    }

    if (!odom_initialized_) {
      odom_initialized_ = true;
      last_left_dist_ = left_dist;
      last_right_dist_ = right_dist;
      last_odom_time_ = stamp;
      return;
    }

    const double d_left_raw = left_dist - last_left_dist_;
    const double d_right_raw = right_dist - last_right_dist_;
    last_left_dist_ = left_dist;
    last_right_dist_ = right_dist;

    const double d_left = d_left_raw * 2.0;
    const double d_right = d_right_raw * 2.0;

    const double d_center = 0.5 * (d_left + d_right);
    const double d_theta = (std::abs(wheel_base_mm_) > 1e-9) ? ((d_right - d_left) / wheel_base_mm_) : 0.0;
    const double heading_mid = yaw_ + 0.5 * d_theta;

    x_ += d_center * std::cos(heading_mid);
    y_ += d_center * std::sin(heading_mid);
    yaw_ += d_theta;

    const bool startup_test_active = startup_test_end_time_.nanoseconds() > 0 && stamp < startup_test_end_time_;
    const bool timed_out = (stamp - last_cmd_time_).seconds() > cmd_timeout_sec_;

    if (startup_test_active) {
      if (std::abs(last_left_cmd_) > 1e-6 || std::abs(last_right_cmd_) > 1e-6) {
        SetDriveSpeeds(last_left_cmd_, last_right_cmd_);
      }
    } else if (startup_test_end_time_.nanoseconds() > 0 && stamp >= startup_test_end_time_) {
      startup_test_end_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_left_cmd_ = 0.0;
      last_right_cmd_ = 0.0;
      RCLCPP_WARN(get_logger(), "startup motor test complete; stopping motors");
      StopMotors();
    } else if (position_target_active_) {
      const double dx = target_x_ - x_;
      const double dy = target_y_ - y_;
      const double distance_error = std::hypot(dx, dy);
      const double path_heading = (distance_error > 1e-9) ? std::atan2(dy, dx) : yaw_;
      const double steering_error = NormalizeAngle(path_heading - yaw_);
      const double heading_error = NormalizeAngle(target_yaw_ - yaw_);
      const double angular_error = (distance_error > position_tolerance_mm_) ? steering_error : heading_error;

      linear_error_integral_ = std::clamp(linear_error_integral_ + distance_error * dt, -integral_limit_, integral_limit_);
      angular_error_integral_ = std::clamp(angular_error_integral_ + angular_error * dt, -integral_limit_, integral_limit_);

      const double linear_error_derivative = (dt > 1e-9) ? ((distance_error - last_linear_error_) / dt) : 0.0;
      const double angular_error_derivative = (dt > 1e-9) ? ((angular_error - last_angular_error_) / dt) : 0.0;

      double linear_cmd_mmps = (linear_kp_ * distance_error) + (linear_ki_ * linear_error_integral_) + (linear_kd_ * linear_error_derivative);
      double angular_cmd_radps = (angular_kp_ * angular_error) + (angular_ki_ * angular_error_integral_) + (angular_kd_ * angular_error_derivative);

      if (distance_error <= position_tolerance_mm_ && std::abs(heading_error) <= heading_tolerance_rad_) {
        position_target_active_ = false;
        linear_error_integral_ = 0.0;
        angular_error_integral_ = 0.0;
        last_linear_error_ = 0.0;
        last_angular_error_ = 0.0;
        last_left_cmd_ = 0.0;
        last_right_cmd_ = 0.0;
        StopMotors();
      } else {
        linear_cmd_mmps = std::clamp(linear_cmd_mmps, -max_linear_speed_mmps_, max_linear_speed_mmps_);
        angular_cmd_radps = std::clamp(angular_cmd_radps, -4.0, 4.0);

        const double left_mmps = linear_cmd_mmps - 0.5 * wheel_base_mm_ * angular_cmd_radps;
        const double right_mmps = linear_cmd_mmps + 0.5 * wheel_base_mm_ * angular_cmd_radps;

        double left_cmd = (max_linear_speed_mmps_ > 1e-6) ? (left_mmps / max_linear_speed_mmps_) : 0.0;
        double right_cmd = (max_linear_speed_mmps_ > 1e-6) ? (right_mmps / max_linear_speed_mmps_) : 0.0;

        left_cmd = std::clamp(left_cmd, -1.0, 1.0);
        right_cmd = std::clamp(right_cmd, -1.0, 1.0);

        last_left_cmd_ = left_cmd;
        last_right_cmd_ = right_cmd;
        SetDriveSpeeds(left_cmd, right_cmd);
      }

      last_linear_error_ = distance_error;
      last_angular_error_ = angular_error;
    } else if (timed_out && (std::abs(last_left_cmd_) > 1e-6 || std::abs(last_right_cmd_) > 1e-6)) {
      last_left_cmd_ = 0.0;
      last_right_cmd_ = 0.0;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "cmd_vel timeout after %.3fs; stopping motors", cmd_timeout_sec_);
      StopMotors();
    }

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_ / 1000.0;
    odom.pose.pose.position.y = y_ / 1000.0;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    if (dt > 1e-9) {
      odom.twist.twist.linear.x = (d_center / dt) / 1000.0;
      odom.twist.twist.angular.z = d_theta / dt;
    }
    
    try {
      if (odom_pub_) {
        odom_pub_->publish(odom);
      }
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Failed to publish odometry: %s", e.what());
    }

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = odom.child_frame_id;
      transform.transform.translation.x = odom.pose.pose.position.x;
      transform.transform.translation.y = odom.pose.pose.position.y;
      transform.transform.translation.z = odom.pose.pose.position.z;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }

    last_odom_time_ = stamp;
  }

  static double NormalizeAngle(double angle) {
    constexpr double kPi = 3.14159265358979323846;
    while (angle > kPi)  angle -= 2.0 * kPi;
    while (angle < -kPi) angle += 2.0 * kPi;
    return angle;
  }

  void SetMotorSpeed(int motor_port, double command, bool invert) {
    if (motor_port < 0 || motor_port > 3) return;
    double speed = command;
    if (invert) speed = -speed;
    titan_->SetSpeed(static_cast<uint8_t>(motor_port), speed);
  }

  void SetDriveSpeeds(double left_cmd, double right_cmd) {
    if (invert_left_)  left_cmd = -left_cmd;
    if (invert_right_) right_cmd = -right_cmd;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "SetDriveSpeeds applied: left=%.3f right=%.3f", left_cmd, right_cmd);
    SetMotorSpeed(front_left_motor_port_, left_cmd, invert_front_left_);
    SetMotorSpeed(rear_left_motor_port_, left_cmd, invert_rear_left_);
    SetMotorSpeed(front_right_motor_port_, right_cmd, invert_front_right_);
    SetMotorSpeed(rear_right_motor_port_, right_cmd, invert_rear_right_);
  }

  void StopMotors() {
    SetMotorSpeed(front_left_motor_port_, 0.0, false);
    SetMotorSpeed(rear_left_motor_port_, 0.0, false);
    SetMotorSpeed(front_right_motor_port_, 0.0, false);
    SetMotorSpeed(rear_right_motor_port_, 0.0, false);
  }

  int can_id_{};
  int motor_freq_{};
  int pid_type_{};
  double dist_per_tick_mm_{};
  int front_left_motor_port_{};
  int front_right_motor_port_{};
  int rear_left_motor_port_{};
  int rear_right_motor_port_{};
  int left_motor_port_{};
  int right_motor_port_{};
  int servo_port_{};
  int servo_min_deg_{};
  int servo_max_deg_{};
  bool invert_left_{};
  bool invert_right_{};
  bool invert_front_left_{};
  bool invert_front_right_{};
  bool invert_rear_left_{};
  bool invert_rear_right_{};
  bool enable_titan_{true};
  bool enable_servo_{false};
  double wheel_base_mm_{};
  double max_linear_speed_mmps_{};
  double cmd_timeout_sec_{};
  double startup_test_duty_{};
  double startup_test_sec_{};
  double encoder_rate_hz_{};
  bool enable_odom_{true};

  std::string target_topic_;
  double linear_kp_{};
  double linear_ki_{};
  double linear_kd_{};
  double angular_kp_{};
  double angular_ki_{};
  double angular_kd_{};
  double position_tolerance_mm_{};
  double heading_tolerance_rad_{};
  double integral_limit_{100000.0};
  double target_x_{0.0};
  double target_y_{0.0};
  double target_yaw_{0.0};
  bool position_target_active_{false};
  double linear_error_integral_{0.0};
  double angular_error_integral_{0.0};
  double last_linear_error_{0.0};
  double last_angular_error_{0.0};

  std::string odom_topic_;
  std::string odom_frame_;
  std::string base_frame_;

  double last_left_cmd_{0.0};
  double last_right_cmd_{0.0};
  rclcpp::Time last_cmd_time_;
  rclcpp::Time last_odom_time_;
  rclcpp::Time startup_test_end_time_;
  bool odom_initialized_{false};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double last_left_dist_{0.0};
  double last_right_dist_{0.0};

  std::shared_ptr<VMXPi> vmx_;
  std::shared_ptr<studica_driver::Titan> titan_;
  std::shared_ptr<studica_driver::Servo> servo_;

  VMXResourceHandle fl_encoder_handle_{0};
  VMXResourceHandle fr_encoder_handle_{0};
  VMXResourceHandle rl_encoder_handle_{0};
  VMXResourceHandle rr_encoder_handle_{0};
  VMXErrorCode vmx_err_;

  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr position_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr servo_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};