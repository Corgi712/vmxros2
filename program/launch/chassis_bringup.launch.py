import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_name = 'vmx_base'
    config_file = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'nodes_params.yaml'
    )

    # 宣告要使用的 Launch 變數
    enable_titan = LaunchConfiguration('enable_titan')
    enable_servo = LaunchConfiguration('enable_servo')
    enable_bno055 = LaunchConfiguration('enable_bno055')
    enable_ultrasonic = LaunchConfiguration('enable_ultrasonic')
    chassis_enable_odom = LaunchConfiguration('chassis.enable_odom') # 👈 【新增 1】接收外層傳進來的名稱

    vmx_node = Node(
        package=pkg_name,
        executable='vmx_node',
        output='screen',
        parameters=[
            config_file,
            {
                'enable_titan': enable_titan,
                'enable_servo': enable_servo,
                'enable_bno055': enable_bno055,
                'enable_ultrasonic': enable_ultrasonic,
                'chassis.enable_odom': chassis_enable_odom,  # 👈 【新增 2】真正把參數塞進 C++ 節點內！
            },
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('enable_titan', default_value='true'),
        DeclareLaunchArgument('enable_servo', default_value='true'),
        DeclareLaunchArgument('enable_bno055', default_value='true'),
        DeclareLaunchArgument('enable_ultrasonic', default_value='true'),
        DeclareLaunchArgument('chassis.enable_odom', default_value='true'), # 👈 【新增 3】給予預設值為 true
        vmx_node
    ])