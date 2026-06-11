#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "VMXPi.h"

#include "vmx_base/chassis_node.hpp"
#include "vmx_base/sensors_node.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  // 1. 初始化單一 VMXPi 例項
  auto vmx = std::make_shared<VMXPi>(true, 50);
  if (!vmx->IsOpen()) {
    RCLCPP_ERROR(rclcpp::get_logger("vmx_node"),
      "VMXPi open failed. Please run with sudo (or configure permissions) and ensure pigpio resources are available.");
    rclcpp::shutdown();
    return 1;
  }

  // 2. 將這同一個硬體例項傳遞給 Chassis 和 Sensors 節點
  auto chassis_node = std::make_shared<ChassisNode>(vmx);
  auto sensors_node = std::make_shared<SensorsNode>(vmx);

  // 3. 使用多執行緒 Executor 讓兩個節點同時運作
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(chassis_node);
  executor.add_node(sensors_node);

  RCLCPP_INFO(rclcpp::get_logger("vmx_node"), "Starting VMX base with chassis and sensors...");
  executor.spin();

  rclcpp::shutdown();
  return 0;
}