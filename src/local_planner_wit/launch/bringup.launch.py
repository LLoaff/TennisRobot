import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    jie_pkg_dir = get_package_share_directory('jie_ware_ros2')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(jie_pkg_dir, 'launch', 'bringup.launch.py')
            )
        )
    ])