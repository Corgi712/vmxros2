import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node # 🛠️ 修正：引入 LifecycleNode


def generate_launch_description():
    pkg_share = get_package_share_directory('vmx_base')
    nav2_share = get_package_share_directory('nav2_bringup')

    chassis_launch = os.path.join(pkg_share, 'launch', 'chassis_bringup.launch.py')
    nav2_bringup_launch = os.path.join(nav2_share, 'launch', 'bringup_launch.py')

    nav2_params_default = os.path.join(pkg_share, 'config', 'nav2_params_vmx.yaml')
    lidar_params_default = os.path.join(pkg_share, 'config', 'ydlidar_vmx.yaml')
    
    # 🛠️ 修正 1：預設地圖直接指向你剛剛千辛萬苦存下來的完美地圖
    map_default = '/home/vmx/map.yaml'

    use_lidar = LaunchConfiguration('use_lidar')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=map_default),
        DeclareLaunchArgument('params_file', default_value=nav2_params_default),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('lidar_params_file', default_value=lidar_params_default),
        DeclareLaunchArgument('enable_titan', default_value='true'),
        DeclareLaunchArgument('enable_servo', default_value='false'),
        DeclareLaunchArgument('enable_bno055', default_value='true'),
        DeclareLaunchArgument('enable_ultrasonic', default_value='false'),

        # 🏎️ 1. 啟動底盤
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(chassis_launch),
            launch_arguments={
                'enable_titan': LaunchConfiguration('enable_titan'),
                'enable_servo': LaunchConfiguration('enable_servo'),
                'enable_bno055': LaunchConfiguration('enable_bno055'),
                'enable_ultrasonic': LaunchConfiguration('enable_ultrasonic'),
            }.items(),
        ),

        # 📡 2. 啟動激光雷達（改回 LifecycleNode 確保雷達順利啟動發射點雲）
        LifecycleNode(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            emulate_tty=True,
            namespace='/',
            parameters=[LaunchConfiguration('lidar_params_file')],
            condition=IfCondition(use_lidar),
        ),

        # 📐 3. 🛠️ 修正 2：補上建圖時一模一樣的雷達靜態座標轉換（高度0.2m）
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser_publisher',
            arguments=['0', '0', '0.2', '0', '0', '0', 'base_link', 'laser_frame']
        ),

        # 🧠 4. 啟動 Nav2 導航
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_bringup_launch),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'params_file': LaunchConfiguration('params_file'),
                'autostart': LaunchConfiguration('autostart'),
            }.items(),
        ),
    ])