import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    AppendEnvironmentVariable,
    UnsetEnvironmentVariable,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description():
    pkg_desc = get_package_share_directory("ballbot_description")
    ballbot_xacro = os.path.join(pkg_desc, "urdf", "ballbot.urdf.xacro")
    ball_xacro = os.path.join(pkg_desc, "urdf", "ball.urdf.xacro")

    ws_share_dir = os.path.dirname(pkg_desc)
    set_gz_resource = SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=ws_share_dir)
    # Isolate DDS to localhost so other machines on the LAN cannot hijack /robot_description or /cmd_vel
    set_ros_local = SetEnvironmentVariable(name="ROS_AUTOMATIC_DISCOVERY_RANGE", value="LOCALHOST")
    # Python Gazebo systems of this package (ballbot_sim_reset: gui_bridge's "Release E-stop")
    set_gz_systems = AppendEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=os.path.join(get_package_share_directory("ballbot_control"), "gz_systems"))

    # Terminals started from the VS Code snap inherit GTK/GIO paths into /snap/...; with them gz sim gui
    # crashes (libpthread symbol lookup error) and ros2_control never comes up -> wheels get no torque.
    snap_env_fix = [
        UnsetEnvironmentVariable(name=v) for v in (
            "GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE", "GIO_MODULE_DIR", "GDK_PIXBUF_MODULE_FILE",
            "GDK_PIXBUF_MODULEDIR", "LOCPATH", "GSETTINGS_SCHEMA_DIR")
    ]
    for v in ("XDG_DATA_DIRS", "XDG_CONFIG_DIRS"):
        orig = os.environ.get(v + "_VSCODE_SNAP_ORIG")
        if orig is not None:
            snap_env_fix.append(SetEnvironmentVariable(name=v, value=orig))

    robot_desc = Command(["xacro '", ballbot_xacro, "'"])
    ball_desc = Command(["xacro '", ball_xacro, "'"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ]),
        # --gui-config: window layout and starting camera view (<camera_pose> in config/gz_gui.config)
        launch_arguments={"gz_args": ["-r empty.sdf --gui-config '", LaunchConfiguration("gui_config"), "'"]}.items(),
    )

    rsp_ballbot = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": ParameterValue(robot_desc, value_type=str), "use_sim_time": True}],
    )
    rsp_ball = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="ball",
        parameters=[{"robot_description": ParameterValue(ball_desc, value_type=str), "use_sim_time": True}],
    )

    spawn_ball = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "/ball/robot_description", "-name", "ball", "-z", "0.090"],
    )
    spawn_ballbot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "/robot_description", "-name", "ballbot", "-z", "0.092"],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
        ],
    )

    controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "wheel_effort_controller",
            "--controller-manager-timeout",
            "30",
        ],
    )

    reset_upright = ExecuteProcess(
        cmd=[
            "gz", "service", "-s", "/world/empty/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", "reset: {model_only: true}",
        ],
        output="screen",
    )

    state_est = Node(package="ballbot_control", executable="state_estimator.py", parameters=[{"use_sim_time": True}])
    lqr_ctrl = Node(package="ballbot_control", executable="lqr_controller.py", parameters=[{"use_sim_time": True}])
    wheel_alloc = Node(package="ballbot_control", executable="wheel_allocation.py", parameters=[{"use_sim_time": True}])
    # gazebo_gui.launch.py sets safety_supervisor:=false because gui_bridge then owns /motor_enable
    safety_sup = Node(package="ballbot_control", executable="safety_supervisor.py", parameters=[{"use_sim_time": True}],
                      condition=IfCondition(LaunchConfiguration("safety_supervisor")))
    mux = Node(package="ballbot_control", executable="cmd_vel_mux.py", parameters=[{"use_sim_time": True}])

    # Strict startup order:
    # Control nodes start at t=0 so numpy/scipy are already warmed up before reset_upright.
    # 1. spawn ball -> 2. spawn ballbot -> 3. activate ros2_control -> 4. reset upright
    on_ball_spawned = RegisterEventHandler(
        event_handler=OnProcessExit(target_action=spawn_ball, on_exit=[spawn_ballbot])
    )
    on_ballbot_spawned = RegisterEventHandler(
        event_handler=OnProcessExit(target_action=spawn_ballbot, on_exit=[controllers_spawner])
    )
    on_controllers_ready = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=controllers_spawner,
            on_exit=[reset_upright],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "gui_config",
            default_value=os.path.join(get_package_share_directory("ballbot_control"), "config", "gz_gui.config"),
            description="Gazebo GUI config file (sets the starting camera view)"),
        DeclareLaunchArgument("safety_supervisor", default_value="true",
                              description="run safety_supervisor (set false when gui_bridge is used)"),
        *snap_env_fix,
        set_gz_resource,
        set_ros_local,
        set_gz_systems,
        gazebo,
        rsp_ballbot,
        rsp_ball,
        spawn_ball,
        bridge,
        state_est,
        lqr_ctrl,
        wheel_alloc,
        safety_sup,
        mux,
        on_ball_spawned,
        on_ballbot_spawned,
        on_controllers_ready,
    ])
