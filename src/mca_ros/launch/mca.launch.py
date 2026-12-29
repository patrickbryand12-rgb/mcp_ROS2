"""Starts the MCA node.

  ros2 launch mca_ros mca.launch.py
  ros2 launch mca_ros mca.launch.py time_step:=0.05 use_sim_time:=true
  ros2 launch mca_ros mca.launch.py config_file:=/path/to/my_mca_config.txt
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(get_package_share_directory('mca_ros'), 'config', 'mca_ros.yaml')
    default_mca_config = os.path.join(
        get_package_share_directory('mca_core'), 'config', 'mca_config_final_optimization.txt')

    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=default_mca_config,
                              description='39-line MCA configuration file'),
        DeclareLaunchArgument('time_step', default_value='0.02',
                              description='algorithm time step T in seconds'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='mca_ros',
            executable='mca_node',
            name='mca_node',
            output='screen',
            # the yaml file first, then the launch arguments override it
            parameters=[params_file, {
                'config_file': LaunchConfiguration('config_file'),
                'time_step': LaunchConfiguration('time_step'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
