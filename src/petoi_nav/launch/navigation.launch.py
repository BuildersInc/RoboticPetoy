import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('petoi_nav'), 'config')
    default_params = os.path.join(config, 'navigation.yaml')
    params = LaunchConfiguration('params_file')
    overrides = {
        'camera': {'device': ParameterValue(LaunchConfiguration('camera_device'), value_type=str)},
        'localization': {'aruco.marker_id': ParameterValue(LaunchConfiguration('marker_id'), value_type=int)},
    }
    nodes = ['camera', 'calibration', 'localization', 'grid_manager', 'planner', 'motion_controller', 'navigator', 'auto', 'gripper']
    return LaunchDescription([
        # large shared-memory segments: otherwise most camera images are lost between the nodes
        DeclareLaunchArgument('dds_profile', default_value=os.path.join(config, 'fastdds_large_images.xml'),
                              description="Fast DDS profile ('' = middleware default)"),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', LaunchConfiguration('dds_profile')),
        DeclareLaunchArgument('params_file', default_value=default_params, description='YAML parameter file'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video48',
                              description='camera index or /dev/videoX (python3 find_cameras.py shows which one)'),
        DeclareLaunchArgument('marker_id', default_value='50', description='ArUco marker id on the robot'),
        DeclareLaunchArgument('use_bridge', default_value='true', description='start the Petoi WebSocket bridge'),
        DeclareLaunchArgument('visualization', default_value='true', description='show the OpenCV window'),
        *[Node(package='petoi_nav', executable=f'{name}_node', output='screen',
               parameters=[params, overrides.get(name, {})])
          for name in nodes],
        Node(package='petoi_nav', executable='visualization_node', parameters=[params], output='screen',
             condition=IfCondition(LaunchConfiguration('visualization'))),
        Node(package='petoi_bridge', executable='petoi_subscriber', output='screen',
             condition=IfCondition(LaunchConfiguration('use_bridge'))),
    ])
