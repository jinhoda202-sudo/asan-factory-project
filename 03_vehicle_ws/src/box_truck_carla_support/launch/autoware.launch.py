"""Second-stage full Autoware launcher. Run only after the parked check."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    own = Path(get_package_share_directory('box_truck_carla_support'))
    aw = Path(get_package_share_directory('autoware_launch'))
    return LaunchDescription([
        DeclareLaunchArgument('map_path', default_value=str(Path.home() / 'autoware_data/maps/Town01')),
        DeclareLaunchArgument('data_path', default_value=str(Path.home() / 'autoware_data/ml_models')),
        DeclareLaunchArgument('rviz', default_value='true'),
        GroupAction([IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(own / 'launch/truck_bridge.launch.xml')),
            launch_arguments={'map_path': LaunchConfiguration('map_path'),
                              'allow_actuation': 'true',
                              'use_light_weight_sensor_mapping': 'false'}.items())]),
        GroupAction([IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(aw / 'launch/e2e_simulator.launch.xml')),
            launch_arguments={
                'map_path': LaunchConfiguration('map_path'),
                'data_path': LaunchConfiguration('data_path'),
                'rviz': LaunchConfiguration('rviz'),
                'vehicle_model': 'box_truck',
                'sensor_model': 'box_truck_sensor_kit',
                'simulator_type': 'carla',
                'launch_simulator_interface': 'false',
                'launch_vehicle_interface': 'false',
            }.items())]),
    ])
