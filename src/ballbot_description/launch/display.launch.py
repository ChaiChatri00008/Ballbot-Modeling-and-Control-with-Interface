"""
Display the ballbot in RViz.

  ros2 launch ballbot_description display.launch.py               # demo: GUI sliders + fake odom
  ros2 launch ballbot_description display.launch.py \
       gui:=false fake_odom:=false joint_states_topic:=/wheel_commanded_state   # with real robot / sim

Args
  gui                 true  -> joint_state_publisher_gui (spin wheels by hand)
  fake_odom           true  -> static TF odom->base_link and odom->ball_link (robot standing still)
                      false -> state_estimator must publish them
  joint_states_topic  topic with sensor_msgs/JointState for wheel_1_joint..wheel_3_joint
  rviz                start RViz
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('ballbot_description')
    robot_xacro = os.path.join(pkg, 'urdf', 'ballbot.urdf.xacro')
    ball_xacro = os.path.join(pkg, 'urdf', 'ball.urdf.xacro')
    params_file = os.path.join(pkg, 'config', 'ballbot_params.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'ballbot.rviz')

    with open(params_file) as f:
        r_K = float(yaml.safe_load(f)['ballbot']['r_K'])

    gui = LaunchConfiguration('gui')
    fake_odom = LaunchConfiguration('fake_odom')
    js_topic = LaunchConfiguration('joint_states_topic')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Terminals started from the VS Code snap inherit GTK/GIO paths into /snap/...;
    # rviz2 and joint_state_publisher_gui crash with them (libpthread symbol lookup / GSettings schema error)
    snap_env_fix = [
        UnsetEnvironmentVariable(name=v) for v in (
            'GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE', 'GIO_MODULE_DIR', 'GDK_PIXBUF_MODULE_FILE',
            'GDK_PIXBUF_MODULEDIR', 'LOCPATH', 'GSETTINGS_SCHEMA_DIR')
    ]
    for v in ('XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        orig = os.environ.get(v + '_VSCODE_SNAP_ORIG')
        if orig is not None:
            snap_env_fix.append(SetEnvironmentVariable(name=v, value=orig))

    robot_description = ParameterValue(
        Command(['xacro ', robot_xacro, ' params_file:=', params_file]), value_type=str)
    ball_description = ParameterValue(
        Command(['xacro ', ball_xacro, ' params_file:=', params_file]), value_type=str)

    return LaunchDescription([
        *snap_env_fix,
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('fake_odom', default_value='true'),
        DeclareLaunchArgument('joint_states_topic', default_value='/joint_states'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # robot: base_link -> body_link -> wheel_i_link, imu_link
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': use_sim_time}],
            remappings=[('joint_states', js_topic)],
        ),

        # ball: separate description, single link (no joints -> no TF of its own)
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='ball_state_publisher', namespace='ball', output='screen',
            parameters=[{'robot_description': ball_description,
                         'use_sim_time': use_sim_time}],
        ),

        Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui', condition=IfCondition(gui),
            parameters=[{'robot_description': robot_description}],
            remappings=[('joint_states', js_topic)],
        ),

        # stand-in for state_estimator TF when nothing else publishes it
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='fake_odom_base', condition=IfCondition(fake_odom),
            arguments=['--x', '0', '--y', '0', '--z', str(r_K),
                       '--frame-id', 'odom', '--child-frame-id', 'base_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='fake_odom_ball', condition=IfCondition(fake_odom),
            arguments=['--x', '0', '--y', '0', '--z', str(r_K),
                       '--frame-id', 'odom', '--child-frame-id', 'ball_link'],
        ),

        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_cfg], condition=IfCondition(rviz),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
