#pragma once

#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Quaternion.h"

#include "VMXPi.h"
#include "bno055.h"
#include "ultrasonic.h"

using namespace std::chrono_literals;

class SensorsNode : public rclcpp::Node {
public:
  SensorsNode(std::shared_ptr<VMXPi> vmx) : Node("sensors_node"), vmx_(vmx) {
    imu_topic_ = declare_parameter<std::string>("topics.imu", "/imu/data");
    ultrasonic_topic_ = declare_parameter<std::string>("topics.ultrasonic", "/ultrasonic_distance");
    base_frame_ = declare_parameter<std::string>("frames.base", "base_link");

    ultrasonic_ping_ = declare_parameter<int>("ultrasonic.ping", 8);
    ultrasonic_echo_ = declare_parameter<int>("ultrasonic.echo", 9);

    sensor_rate_hz_ = declare_parameter<double>("sensors.rate_hz", 50.0);
    enable_bno055_ = declare_parameter<bool>("enable_bno055", true);
    enable_ultrasonic_ = declare_parameter<bool>("enable_ultrasonic", false);
    bno055_address_ = declare_parameter<int>("bno055.address", 0x28);
    bno055_force_init_ = declare_parameter<bool>("bno055_force_init", false);
    if (sensor_rate_hz_ < 1.0) {
      sensor_rate_hz_ = 1.0;
    }

    if (enable_bno055_) {
      try {
        bno_ = std::make_shared<studica_driver::BNO055>(vmx_, static_cast<uint8_t>(bno055_address_));
        RCLCPP_INFO(get_logger(), "BNO055 config: address=0x%02X force_init=%s", bno055_address_, bno055_force_init_ ? "true" : "false");
        if (!bno_->Init()) {
          bno_.reset();
          RCLCPP_WARN(get_logger(), "External BNO055 init failed, IMU publishing disabled.");
        } else {
          RCLCPP_INFO(get_logger(), "External BNO055 initialized at I2C address 0x%02X", bno_->GetAddress());
        }
      } catch (...) {
        bno_.reset();
        RCLCPP_ERROR(get_logger(), "BNO055 driver exception, IMU publishing disabled.");
      }
    } else {
      RCLCPP_WARN(get_logger(), "BNO055 disabled by parameter sensors.enable_bno055=false");
    }

    if (enable_ultrasonic_) {
      try {
        ultrasonic_ = std::make_shared<studica_driver::Ultrasonic>(
          static_cast<VMXChannelIndex>(ultrasonic_ping_),
          static_cast<VMXChannelIndex>(ultrasonic_echo_),
          vmx_);
      } catch (...) {
        ultrasonic_.reset();
        RCLCPP_ERROR(get_logger(), "Ultrasonic driver exception, ultrasonic publishing disabled.");
      }
    } else {
      RCLCPP_WARN(get_logger(), "Ultrasonic disabled by parameter sensors.enable_ultrasonic=false");
    }

    if (enable_bno055_) {
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 20);
    }
    if (enable_ultrasonic_) {
      ultrasonic_pub_ = create_publisher<std_msgs::msg::Float64>(ultrasonic_topic_, 20);
    }
    if (enable_bno055_ || enable_ultrasonic_) {
      const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / sensor_rate_hz_));
      timer_ = create_wall_timer(period, std::bind(&SensorsNode::OnTimer, this));
    }

    RCLCPP_INFO(get_logger(), "sensors_node ready: IMU + ultrasonic (%0.1f Hz)", sensor_rate_hz_);
  }

private:
  static double Deg2Rad(double deg) {
    return deg * M_PI / 180.0;
  }

  void OnTimer() {
    if (!rclcpp::ok()) {
      return;
    }
    const auto stamp = now();

    PublishImu(stamp);
    PublishUltrasonic();
  }

  void PublishImu(const rclcpp::Time &stamp) {
    if (!bno_) {
      return;
    }
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = base_frame_;

    double w, x, y, z;
    if (bno_->GetQuaternion(w, x, y, z)) {
      msg.orientation.w = w;
      msg.orientation.x = x;
      msg.orientation.y = y;
      msg.orientation.z = z;
    }

    double gx, gy, gz;
    if (bno_->GetGyro(gx, gy, gz)) {
      msg.angular_velocity.x = Deg2Rad(gx);
      msg.angular_velocity.y = Deg2Rad(gy);
      msg.angular_velocity.z = Deg2Rad(gz);
    }

    double ax, ay, az;
    if (bno_->GetLinearAccel(ax, ay, az)) {
      msg.linear_acceleration.x = ax;
      msg.linear_acceleration.y = ay;
      msg.linear_acceleration.z = az;
    }

    try {
      if (imu_pub_) {
        imu_pub_->publish(msg);
      }
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Failed to publish IMU message: %s", e.what());
    }
  }

  void PublishUltrasonic() {
    if (!ultrasonic_) {
      return;
    }
    ultrasonic_->Ping();
    std_msgs::msg::Float64 msg;
    msg.data = static_cast<double>(ultrasonic_->GetDistanceMM()) / 1000.0;
    try {
      if (ultrasonic_pub_) {
        ultrasonic_pub_->publish(msg);
      }
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Failed to publish ultrasonic message: %s", e.what());
    }
  }
  int ultrasonic_ping_{};
  int ultrasonic_echo_{};
  bool enable_bno055_{false};
  bool enable_ultrasonic_{false};
  bool bno055_force_init_{false};
  double sensor_rate_hz_{};
  int bno055_address_{0x28};

  std::string imu_topic_;
  std::string ultrasonic_topic_;
  std::string base_frame_;

  VMXResourceHandle i2c_res_handle_{0};
  VMXErrorCode vmx_err_;

  std::shared_ptr<VMXPi> vmx_;
  std::shared_ptr<studica_driver::BNO055> bno_;
  std::shared_ptr<studica_driver::Ultrasonic> ultrasonic_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr ultrasonic_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
