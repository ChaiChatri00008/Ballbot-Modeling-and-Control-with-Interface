#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion


def euler_from_quaternion(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else (-1.0 if t2 < -1.0 else t2)
    pitch_y = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)
    return roll_x, pitch_y, yaw_z


class StateEstimator(Node):
    def __init__(self):
        super().__init__('state_estimator')
        self.imu_subscriber = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, qos_profile_sensor_data
        )
        self.joint_state_subscriber = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )

        self.odom_publisher = self.create_publisher(Odometry, '/odom', 10)
        self.pub_state = self.create_publisher(Float64MultiArray, '/ballbot/state', 10)

        self.w = [0.0, 0.0, 0.0]
        self.th_x = 0.0; self.dth_x = 0.0
        self.th_y = 0.0; self.dth_y = 0.0
        self.th_z = 0.0; self.dth_z = 0.0
        self.phi_x = 0.0; self.dphi_x = 0.0
        self.phi_y = 0.0; self.dphi_y = 0.0

        self.last_quat = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        self.r_K = 0.08998
        self.r_W = 0.035
        self.alpha = math.radians(45.08)
        self.dt = 0.005
        self.last_time_ns = None
        self.was_fallen = False

        self.timer = self.create_timer(self.dt, self.publish_state)

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        self.last_quat = q
        roll, pitch, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

        # Plane 1 (Pitch, motion along +X): rotation about +Y
        # Plane 2 (Roll,  motion along -Y): rotation about +X
        # Plane 3 (Yaw):                    rotation about +Z
        # Detect Gazebo world/model reset (sudden orientation jump back to upright)
        if (abs(pitch - self.th_x) > 0.15 or abs(roll - self.th_y) > 0.15) and abs(pitch) < 0.15 and abs(roll) < 0.15:
            self.phi_x = 0.0
            self.phi_y = 0.0
            self.dphi_x = 0.0
            self.dphi_y = 0.0
            self.dth_x = 0.0
            self.dth_y = 0.0
            self.dth_z = 0.0
            self.was_fallen = False

        self.th_x = pitch
        self.th_y = roll
        self.th_z = yaw

        lpf = 0.85
        self.dth_x = lpf * msg.angular_velocity.y + (1.0 - lpf) * self.dth_x
        self.dth_y = lpf * msg.angular_velocity.x + (1.0 - lpf) * self.dth_y
        self.dth_z = lpf * msg.angular_velocity.z + (1.0 - lpf) * self.dth_z

    def joint_state_callback(self, msg: JointState):
        for i, name in enumerate(msg.name):
            if i < len(msg.velocity):
                if name == 'wheel_1_joint':
                    self.w[0] = msg.velocity[i]
                elif name == 'wheel_2_joint':
                    self.w[1] = msg.velocity[i]
                elif name == 'wheel_3_joint':
                    self.w[2] = msg.velocity[i]

        # Kinematic slip residual check:
        # Under no-slip rolling with ball yaw stiction (omega_ball_z = 0):
        #   w1 + w2 + w3 == 3 * (r_K / r_W) * sin(alpha) * dth_z
        # If an unloaded wheel momentarily lifts off and free-spins, this residual spikes.
        expected_w_sum = 3.0 * (self.r_K / self.r_W) * math.sin(self.alpha) * self.dth_z
        slip_residual = abs((self.w[0] + self.w[1] + self.w[2]) - expected_w_sum)

        # Forward Kinematics: wheel angular velocities -> ball angular velocity relative to body
        ratio_inv = self.r_W / self.r_K
        cos_a = math.cos(self.alpha)

        omega_rel_x = ratio_inv * (2.0 * self.w[0] - self.w[1] - self.w[2]) / (3.0 * cos_a)
        omega_rel_y = ratio_inv * (math.sqrt(3.0) * (self.w[1] - self.w[2])) / (3.0 * cos_a)
        omega_rel_x = max(-25.0, min(25.0, omega_rel_x))
        omega_rel_y = max(-25.0, min(25.0, omega_rel_y))

        # Reduce FK trust smoothly during transient wheel slip so free-spinning wheels
        # cannot inject false cross-axis ball velocity spikes into LQR
        slip_trust = 1.0 / (1.0 + (slip_residual / 1.5) ** 2)
        lpf = 0.85 * slip_trust
        # dphi_x = ball angular vel about +Y (Pitch plane), dphi_y = about +X (Roll plane)
        self.dphi_x = lpf * (omega_rel_y + self.dth_x) + (1.0 - lpf) * self.dphi_x
        self.dphi_y = lpf * (omega_rel_x + self.dth_y) + (1.0 - lpf) * self.dphi_y

    def publish_state(self):
        now_ns = self.get_clock().now().nanoseconds
        if self.last_time_ns is None or now_ns <= self.last_time_ns:
            dt = self.dt
        else:
            dt = min(0.05, (now_ns - self.last_time_ns) * 1e-9)
        self.last_time_ns = now_ns

        if abs(self.th_x) > 0.70 or abs(self.th_y) > 0.70:
            self.phi_x = 0.0
            self.phi_y = 0.0
            self.was_fallen = True
        else:
            if self.was_fallen and abs(self.th_x) < 0.17 and abs(self.th_y) < 0.17:
                self.phi_x = 0.0
                self.phi_y = 0.0
                self.was_fallen = False
            self.phi_x += self.dphi_x * dt
            self.phi_y += self.dphi_y * dt

        state_msg = Float64MultiArray()
        state_msg.data = [
            float(self.th_x), float(self.dth_x), float(self.phi_x), float(self.dphi_x),
            float(self.th_y), float(self.dth_y), float(self.phi_y), float(self.dphi_y),
            float(self.th_z), float(self.dth_z)
        ]
        self.pub_state.publish(state_msg)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.r_K * self.phi_x
        odom.pose.pose.position.y = -self.r_K * self.phi_y
        odom.pose.pose.position.z = self.r_K
        odom.pose.pose.orientation = self.last_quat
        odom.twist.twist.linear.x = self.r_K * self.dphi_x
        odom.twist.twist.linear.y = -self.r_K * self.dphi_y
        odom.twist.twist.angular.z = float(self.dth_z)
        self.odom_publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    state_estimator = StateEstimator()
    rclpy.spin(state_estimator)
    state_estimator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
