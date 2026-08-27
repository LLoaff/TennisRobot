import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
import yaml


LAUNCH_CONFIG_FILE = 'lidar_loc_nav2_launch.yaml'


def _load_launch_config(pkg_dir, nav2_bringup_dir):
    launch_config_path = os.path.join(pkg_dir, 'config', LAUNCH_CONFIG_FILE)
    with open(launch_config_path, 'r') as launch_config_file:
        launch_config = yaml.safe_load(launch_config_file)

    launch_args = launch_config['launch_args']
    launch_args['map'] = os.path.join(pkg_dir, launch_args['map'])
    launch_args['params_file'] = os.path.join(pkg_dir, launch_args['params_file'])
    launch_args['rviz_config'] = os.path.join(nav2_bringup_dir, launch_args['rviz_config'])

    return launch_args


def generate_launch_description():
    pkg_dir = get_package_share_directory('jie_ware_ros2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    launch_config = _load_launch_config(pkg_dir, nav2_bringup_dir)

    namespace = LaunchConfiguration('namespace')
    map_yaml_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    base_frame = LaunchConfiguration('base_frame')
    odom_frame = LaunchConfiguration('odom_frame')
    laser_frame = LaunchConfiguration('laser_frame')
    laser_topic = LaunchConfiguration('laser_topic')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml_file}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

    lifecycle_nodes = ['map_server']

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value=launch_config['namespace'],
        description='Top-level namespace')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=launch_config['map'],
        description='Full path to map yaml file to load')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value=launch_config['use_sim_time'],
        description='Use simulation clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=launch_config['params_file'],
        description='Full path to the ROS2 parameters file')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value=launch_config['autostart'],
        description='Automatically startup lifecycle nodes')

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition',
        default_value=launch_config['use_composition'],
        description='Use composed Nav2 bringup if true')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn',
        default_value=launch_config['use_respawn'],
        description='Whether to respawn if a node crashes')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level',
        default_value=launch_config['log_level'],
        description='Log level')

    declare_base_frame_cmd = DeclareLaunchArgument(
        'base_frame',
        default_value=launch_config['base_frame'],
        description='Robot base frame used by lidar_loc')

    declare_odom_frame_cmd = DeclareLaunchArgument(
        'odom_frame',
        default_value=launch_config['odom_frame'],
        description='Odometry frame used by lidar_loc')

    declare_laser_frame_cmd = DeclareLaunchArgument(
        'laser_frame',
        default_value=launch_config['laser_frame'],
        description='Laser frame used by lidar_loc')

    declare_laser_topic_cmd = DeclareLaunchArgument(
        'laser_topic',
        default_value=launch_config['laser_topic'],
        description='LaserScan topic used by lidar_loc')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz',
        default_value=launch_config['use_rviz'],
        description='Start RViz')

    declare_rviz_config_cmd = DeclareLaunchArgument(
        'rviz_config',
        default_value=launch_config['rviz_config'],
        description='Full path to the RViz config file')

    localization_group = GroupAction([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings),
        Node(
            package='jie_ware_ros2',
            executable='lidar_loc',
            name='lidar_loc',
            output='screen',
            parameters=[configured_params,
                        {'use_sim_time': use_sim_time},
                        {'base_frame': base_frame},
                        {'odom_frame': odom_frame},
                        {'laser_frame': laser_frame},
                        {'laser_topic': laser_topic}],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[{'use_sim_time': use_sim_time},
                        {'autostart': autostart},
                        {'node_names': lifecycle_nodes}])
    ])



    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={'namespace': namespace,
                          'use_sim_time': use_sim_time,
                          'autostart': autostart,
                          'params_file': params_file,
                          'use_composition': use_composition,
                          'use_respawn': use_respawn,
                          'container_name': 'nav2_container',
                          'log_level': log_level}.items())
    odom_node = Node(
        package='odom_pub',
        executable='estimate',
    )
    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-d', rviz_config])

    ld = LaunchDescription()
    ld.add_action(odom_node)
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_base_frame_cmd)
    ld.add_action(declare_odom_frame_cmd)
    ld.add_action(declare_laser_frame_cmd)
    ld.add_action(declare_laser_topic_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_rviz_config_cmd)
    ld.add_action(localization_group)
    ld.add_action(navigation_launch)
    ld.add_action(rviz_node)

    return ld
