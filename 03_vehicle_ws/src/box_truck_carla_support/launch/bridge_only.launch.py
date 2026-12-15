"""Parked bridge and TF check; actuation disabled by default."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('box_truck_carla_support')
    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', share, '/urdf/complete.urdf.xacro'
    ]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('map_path', default_value=str(Path.home() / 'autoware_data/maps/Town01')),
        DeclareLaunchArgument('allow_actuation', default_value='false'),
        DeclareLaunchArgument('use_light_weight_sensor_mapping', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(Path(share) / 'launch/truck_bridge.launch.xml')),
            launch_arguments={
                'map_path': LaunchConfiguration('map_path'),
                'allow_actuation': LaunchConfiguration('allow_actuation'),
                'use_light_weight_sensor_mapping': LaunchConfiguration('use_light_weight_sensor_mapping'),
            }.items()),
    ])
