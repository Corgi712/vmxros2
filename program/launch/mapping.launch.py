import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    pkg_share = get_package_share_directory('vmx_base')
    slam_params_default = os.path.join(pkg_share, 'config', 'slam_toolbox_vmx.yaml')
    lidar_params_default = os.path.join(pkg_share, 'config', 'ydlidar_vmx.yaml')
    chassis_bringup_launch = os.path.join(pkg_share, 'launch', 'chassis_bringup.launch.py')

    use_lidar = LaunchConfiguration('use_lidar')
    lidar_params_file = LaunchConfiguration('lidar_params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('lidar_params_file', default_value=lidar_params_default),
        DeclareLaunchArgument('slam_params_file', default_value=slam_params_default),
        
        # 啟動底盤節點
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(chassis_bringup_launch),
            launch_arguments={
                'enable_titan': 'true',
                'enable_servo': 'false',
                'enable_bno055': 'false',
                'enable_ultrasonic': 'false',
                # 【關鍵修正 1】：強制底盤發布里程計話題和 TF 座標變換！
                'chassis.enable_odom': 'true', 
            }.items(),
        ),
        
        # 啟動激光雷達
        LifecycleNode(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            emulate_tty=True,
            namespace='/',
            parameters=[lidar_params_file],
            condition=IfCondition(use_lidar),
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser_publisher',
            arguments=['0', '0', '0.2', '0', '0', '0', 'base_link', 'laser_frame']
        ),

        # 啟動SLAM
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params_file],
        ),
    ])