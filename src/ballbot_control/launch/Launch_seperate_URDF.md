import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

def generate_launch_description():
    pkg_desc = get_package_share_directory("ballbot_description")
    # 1. เปลี่ยนเป็นไฟล์ .xacro ทั้งตัวหุ่นและลูกบอล
    ballbot_xacro = os.path.join(pkg_desc, "urdf", "ballbot.urdf.xacro")
    ball_xacro = os.path.join(pkg_desc, "urdf", "ball.urdf.xacro")

    ws_share_dir = os.path.dirname(pkg_desc)
    set_env = SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=ws_share_dir)

    robot_desc = Command(["xacro ", ballbot_xacro])
    ball_desc = Command(["xacro ", ball_xacro])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ]),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    rsp_ballbot = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": ParameterValue(robot_desc, value_type=str), "use_sim_time": True}]
    )

    # เพิ่ม Robot State Publisher ของลูกบอลแยก namespace
    rsp_ball = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        namespace="ball",
        parameters=[{"robot_description": ParameterValue(ball_desc, value_type=str), "use_sim_time": True}]
    )

    # 2. Spawn ทั้งลูกบอลและตัวหุ่นที่ความสูง z = 0.092 (ศูนย์กลางลูกบอล r_K = 0.08998)
    spawn_ball = Node(
        package="ros_gz_sim", executable="create",
        arguments=["-topic", "/ball/robot_description", "-name", "ball", "-z", "0.090"]
    )

    spawn_ballbot = Node(
        package="ros_gz_sim", executable="create",
        arguments=["-topic", "/robot_description", "-name", "ballbot", "-z", "0.094"]
    )

    # 3. Bridge /clock และ /imu/data (ตรงกับ <topic>imu/data</topic> ใน URDF)
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU'
        ]
    )

    # 4. เอา ball_effort_controller ออก เหลือเฉพาะล้อ
    controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "wheel_effort_controller"
        ]
    )
    

    state_est = Node(package="ballbot_control", executable="state_estimator.py", parameters=[{"use_sim_time": True}])
    lqr_ctrl = Node(package="ballbot_control", executable="lqr_controller.py", parameters=[{"use_sim_time": True}])
    wheel_alloc = Node(package="ballbot_control", executable="wheel_allocation.py", parameters=[{"use_sim_time": True}])
    safety_sup = Node(package="ballbot_control", executable="safety_supervisor.py", parameters=[{"use_sim_time": True}])
    mux = Node(package="ballbot_control", executable="cmd_vel_mux.py", parameters=[{"use_sim_time": True}])

    return LaunchDescription([
        set_env, gazebo, rsp_ballbot, rsp_ball,
        spawn_ball, spawn_ballbot, bridge,
        controllers_spawner,
        state_est, lqr_ctrl, wheel_alloc, safety_sup, mux
    ])