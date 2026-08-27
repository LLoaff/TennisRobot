from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.actions import IncludeLaunchDescription,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_path = get_package_share_directory("map_make")
    param_path = os.path.join(pkg_path,"config","slam_tool_config.yaml")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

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
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=param_path,
            description="Full path to the slam_toolbox yaml config file",
        ),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time},
            ],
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