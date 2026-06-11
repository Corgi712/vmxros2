cmake_minimum_required(VERSION 3.8)
project(vmx_base)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(DRIVER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/drivers")

if(NOT VMXPI_INCLUDE_DIR)
  unset(VMXPI_INCLUDE_DIR CACHE)
  find_path(VMXPI_INCLUDE_DIR
    NAMES VMXPi.h
    HINTS
      /usr/local/include
      /usr/local/include/vmxpi
      ENV VMXPI_INCLUDE_DIR
    PATH_SUFFIXES
      vmxpi
  )
endif()

if(NOT VMXPI_HAL_LIB)
  unset(VMXPI_HAL_LIB CACHE)
  find_library(VMXPI_HAL_LIB
    NAMES vmxpi_hal_cpp
    HINTS
      /usr/local/lib/vmxpi
      ENV VMXPI_LIBRARY_DIR
  )
endif()

if(NOT STUDICA_DRIVERS_LIB)
  unset(STUDICA_DRIVERS_LIB CACHE)
  find_library(STUDICA_DRIVERS_LIB
    NAMES studica_drivers
    HINTS
      /usr/local/lib/studica_drivers
      ENV STUDICA_DRIVERS_LIBRARY_DIR
  )
endif()

if(NOT VMXPI_INCLUDE_DIR)
  message(FATAL_ERROR "VMXPi.h not found. Set VMXPI_INCLUDE_DIR to the directory containing VMXPi.h")
endif()

if(NOT VMXPI_HAL_LIB)
  message(FATAL_ERROR "libvmxpi_hal_cpp.so not found. Set VMXPI_HAL_LIB to the full library path or VMXPI_LIBRARY_DIR to its directory")
endif()

if(NOT STUDICA_DRIVERS_LIB)
  message(FATAL_ERROR "libstudica_drivers.so not found. Set STUDICA_DRIVERS_LIB to the full library path or STUDICA_DRIVERS_LIBRARY_DIR to its directory")
endif()

add_library(vmx_drivers STATIC
  ${DRIVER_DIR}/Sub_VIs/titan.cpp
  ${DRIVER_DIR}/Action/servo.cpp
  ${DRIVER_DIR}/Sub_VIs/pwm.cpp
  ${DRIVER_DIR}/Sensors/imu.cpp
  ${DRIVER_DIR}/Sensors/bno055.cpp
  ${DRIVER_DIR}/Sensors/ultrasonic.cpp
  ${DRIVER_DIR}/Sub_VIs/i2c.cpp
)

set(DRIVER_INCLUDE_DIRS
  ${DRIVER_DIR}
  ${DRIVER_DIR}/Sub_VIs
  ${DRIVER_DIR}/Sensors
  ${DRIVER_DIR}/Action
)

target_include_directories(vmx_drivers PRIVATE 
  ${DRIVER_INCLUDE_DIRS}
  ${VMXPI_INCLUDE_DIR}
)

add_executable(vmx_node
  src/vmx_node.cpp
)

# add_executable(bno055_test
#   src/bno055_test.cpp
# )
# 
# target_include_directories(bno055_test PRIVATE 
#   ${DRIVER_INCLUDE_DIRS}
#   ${VMXPI_INCLUDE_DIR}
#   include
# )
# 
# ament_target_dependencies(bno055_test
#   rclcpp
# )
# 
# target_link_libraries(bno055_test
#   vmx_drivers
#   ${VMXPI_HAL_LIB}
#   ${STUDICA_DRIVERS_LIB}
# )
# 
# set_target_properties(bno055_test PROPERTIES
#   BUILD_RPATH "$<TARGET_FILE_DIR:bno055_test>"
# )
# 
# install(TARGETS bno055_test
#   DESTINATION lib/${PROJECT_NAME}
# )


target_include_directories(vmx_node PRIVATE 
  ${DRIVER_INCLUDE_DIRS}
  ${VMXPI_INCLUDE_DIR}
  include
)

ament_target_dependencies(vmx_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

target_link_libraries(vmx_node
  vmx_drivers
  ${VMXPI_HAL_LIB}
  ${STUDICA_DRIVERS_LIB}
)

set_target_properties(vmx_node PROPERTIES
  BUILD_RPATH "$<TARGET_FILE_DIR:vmx_node>"
)

install(TARGETS vmx_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
