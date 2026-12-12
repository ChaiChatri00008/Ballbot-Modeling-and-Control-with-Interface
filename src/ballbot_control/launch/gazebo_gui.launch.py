"""
Gazebo simulation + web GUI.

  ros2 launch ballbot_control gazebo_gui.launch.py
  then open  install/ballbot_control/share/ballbot_control/web/ballbot_console.html
  and connect to ws://localhost:9090

= gazebo_sim.launch.py (with safety_supervisor off: gui_bridge owns /motor_enable)
  + rosbridge_websocket (port 9090) + gui_bridge
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource, PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('ballbot_control')
    params = os.path.join(pkg, 'config', 'gui_bridge.yaml')
    port = LaunchConfiguration('port')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'gazebo_sim.launch.py')),
        launch_arguments={'safety_supervisor': 'false'}.items(),
    )
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')),
        launch_arguments={'port': port}.items(),
    )
    gui_bridge = Node(
        package='ballbot_control', executable='gui_bridge.py', name='gui_bridge', output='screen',
        parameters=[params, {'use_sim_time': True,
                             'tilt_limit_deg': ParameterValue(LaunchConfiguration('tilt_limit_deg'), value_type=float)}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='9090', description='rosbridge websocket port'),
        DeclareLaunchArgument('tilt_limit_deg', default_value='20.0',
                              description='gui_bridge auto E-stop tilt [deg] (overrides gui_bridge.yaml)'),
        SetEnvironmentVariable(name='ROS_AUTOMATIC_DISCOVERY_RANGE', value='LOCALHOST'),
        sim,
        rosbridge,
        gui_bridge,
    ])
