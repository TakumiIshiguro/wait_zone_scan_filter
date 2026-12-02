"""wait_zone_scan_filter を単体で起動する (params_file: パラメータファイル、use_sim_time: シミュレーターの時刻を使うか)"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('wait_zone_scan_filter'), 'config',
                                  'wait_zone_scan_filter.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='wait_zone_scan_filter',
            executable='wait_zone_scan_filter',
            name='wait_zone_scan_filter',
            output='screen',
            parameters=[LaunchConfiguration('params_file'), {'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
