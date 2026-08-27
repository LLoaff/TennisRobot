import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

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
        
        camera_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                        os.path.join(
                                get_package_share_directory("turn_on_wit_robot"),
                                "launch",
                                "wit_camera.launch.py"
                        )
                )
        )

        nav_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                        os.path.join(
                                get_package_share_directory("local_planner_wit"),
                                "launch",
                                "bringup.launch.py"
                        )
                )
        )

        base_node = Node(
                package='turn_on_wit_robot',
                executable='base_node',
        )

        ball_detect = Node(
                package='ball_detect',
                executable='detect',
        )

        return LaunchDescription([
            robot_descrip_launch,
            lidar_launch,
            base_node,
            camera_launch,
            ball_detect,
        #     nav_launch
        # TimerAction(
        #         period = 1.0,
        #         actions=[simulate_node]
        # )
        
        # detect_node,
        ])