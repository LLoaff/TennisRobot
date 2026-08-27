from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.actions import IncludeLaunchDescription,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('map_make'),
        'config'
    )
    robot_descrip_launch = IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                            os.path.join(
                                    get_package_share_directory("tennisCar_description"),
                                    "launch",
                                    "description.launch.py"
                    )
            )
    )
    lidar_launch = IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                            os.path.join(
                                    get_package_share_directory("turn_on_wit_robot"),
                                    "launch",
                                    "wit_lidar.launch.py"
                    )
            )
    )
    return LaunchDescription([
        robot_descrip_launch,
        lidar_launch,
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': False}],
            arguments=[
                '-configuration_directory', config_dir,
                '-configuration_basename', 'tenniscar_2d.lua'
            ],
            remappings=[
                ('scan', '/scan'),
                ('odom', '/odom'),
            ]
        ),

        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': False}],
            arguments=[
                '-resolution', '0.05',
                '-publish_period_sec', '1.0'
            ]
        ),
        Node(
            package='odom_pub',
            executable="estimate"
        ),
        Node(
            package='turn_on_wit_robot',
            executable="base_node"
        )
    ])