#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete
from std_msgs.msg import Float64MultiArray, Bool
from geometry_msgs.msg import Twist


class LQRControllerNode(Node):
    def __init__(self):
        super().__init__('lqr_controller')
        self.dt = 0.005  # 200 Hz

        # =====================================================================
        # Linearized Planar State-Space Models matching ballbot.urdf.xacro
        # (3 omniwheels of mass m_W=0.1041 kg at ring_R=0.088, ring_h=0.08776,
        #  joint damping b_w=0.005 Nm/(rad/s), r_K=0.08998, r_W=0.035)
        # =====================================================================

        # 1. Pitch Plane (rotation about +Y, motion along +X): [th_x, dth_x, phi_x, dphi_x]
        A_yz = np.array([
            [   0.0,     1.0,    0.0,    0.0   ],
            [ 187.5808, -2.6538, 0.0,    2.6538],
            [   0.0,     0.0,    0.0,    1.0   ],
            [-251.2487,  4.4469, 0.0,   -4.4469]
        ])
        B_yz = np.array([
            [   0.0   ],
            [-276.0369],
            [   0.0   ],
            [ 462.5553]
        ])
        # Tuned for strong disturbance rejection without wheel lift-off + >25 ms delay margin
        Q_yz = np.diag([150.0, 4.0, 2.5, 7.0])
        R_yz = np.array([[1200.0]])
        self.K_yz = self.compute_dlqr(A_yz, B_yz, Q_yz, R_yz)

        # 2. Roll Plane (rotation about +X, motion along -Y): [th_y, dth_y, phi_y, dphi_y]
        A_xz = A_yz.copy()
        B_xz = B_yz.copy()
        Q_xz = np.diag([150.0, 4.0, 2.5, 7.0])
        R_xz = np.array([[1200.0]])
        self.K_xz = self.compute_dlqr(A_xz, B_xz, Q_xz, R_xz)

        # 3. Yaw Plane (rotation about +Z): [th_z, dth_z]
        # Matches wheel_allocation column 3: u_i = -Tz / (3 sin alpha) -> tau_body_z = -(r_K/r_W) * Tz
        A_xy = np.array([
            [0.0,  1.0   ],
            [0.0, -3.6465]
        ])
        B_xy = np.array([
            [   0.0   ],
            [-188.5920]
        ])
        Q_xy = np.diag([10.0, 2.0])
        R_xy = np.array([[400.0]])
        self.K_xy = self.compute_dlqr(A_xy, B_xy, Q_xy, R_xy)

        self.pos_ref_x = 0.0; self.pos_ref_y = 0.0; self.yaw_ref_z = 0.0
        self.vx_ramp = 0.0; self.vy_ramp = 0.0; self.wz_ramp = 0.0
        self.vx_smooth = 0.0; self.vy_smooth = 0.0; self.wz_smooth = 0.0
        self.vx_raw = 0.0; self.vy_raw = 0.0; self.wz_raw = 0.0
        self.max_accel_xy = 2.5; self.max_accel_z = 1.5; self.smooth_tau = 0.15

        self.x_state = np.zeros(10)
        self.state_initialized = False
        self.motor_enabled = True

        self.sub_state = self.create_subscription(Float64MultiArray, '/ballbot/state', self.state_cb, 10)
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.sub_en = self.create_subscription(Bool, '/motor_enable', self.en_cb, 10)

        self.pub_virtual = self.create_publisher(Twist, '/virtual_accel_cmd', 10)
        self.get_logger().info(
            f"3-Plane LQR Ready | K_yz={np.round(self.K_yz[0], 4)} | K_xy={np.round(self.K_xy[0], 4)}"
        )

    def compute_dlqr(self, A, B, Q, R):
        n, m = A.shape[0], B.shape[1]
        Ad, Bd, _, _, _ = cont2discrete((A, B, np.eye(n), np.zeros((n, m))), self.dt, method='zoh')
        P = solve_discrete_are(Ad, Bd, Q, R)
        return np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)

    def ramp_limit(self, current, target, max_rate):
        diff = target - current
        max_step = max_rate * self.dt
        return current + np.clip(diff, -max_step, max_step)

    def wrap_angle(self, angle):
        return (angle + np.pi) % (2.0 * np.pi) - np.pi

    def state_cb(self, msg: Float64MultiArray):
        if len(msg.data) != 10:
            return
        new_state = np.array(msg.data, dtype=float)
        # Detect Gazebo reset jump back to upright and re-zero references cleanly
        if self.state_initialized:
            jumped_upright = (
                (abs(new_state[0] - self.x_state[0]) > 0.15 or abs(new_state[4] - self.x_state[4]) > 0.15)
                and abs(new_state[0]) < 0.15 and abs(new_state[4]) < 0.15
            )
            if jumped_upright:
                self.pos_ref_x = new_state[2]
                self.pos_ref_y = new_state[6]
                self.yaw_ref_z = new_state[8]
                self.vx_ramp = self.vy_ramp = self.wz_ramp = 0.0
                self.vx_smooth = self.vy_smooth = self.wz_smooth = 0.0
        self.x_state = new_state
        if not self.state_initialized:
            self.pos_ref_x = self.x_state[2]
            self.pos_ref_y = self.x_state[6]
            self.yaw_ref_z = self.x_state[8]
            self.state_initialized = True
        # Run control immediately upon state update to minimize transport latency
        self.control_step()

    def cmd_cb(self, msg: Twist):
        self.vx_raw = msg.linear.x
        self.vy_raw = msg.linear.y
        self.wz_raw = msg.angular.z

    def en_cb(self, msg: Bool):
        if msg.data and not self.motor_enabled:
            self.pos_ref_x = self.x_state[2]
            self.pos_ref_y = self.x_state[6]
            self.yaw_ref_z = self.x_state[8]
            self.vx_ramp = self.vy_ramp = self.wz_ramp = 0.0
            self.vx_smooth = self.vy_smooth = self.wz_smooth = 0.0
        self.motor_enabled = msg.data

    def control_step(self):
        if not self.motor_enabled or not self.state_initialized:
            self.pub_virtual.publish(Twist())
            return

        self.vx_ramp = self.ramp_limit(self.vx_ramp, self.vx_raw, self.max_accel_xy)
        self.vy_ramp = self.ramp_limit(self.vy_ramp, self.vy_raw, self.max_accel_xy)
        self.wz_ramp = self.ramp_limit(self.wz_ramp, self.wz_raw, self.max_accel_z)

        alpha_s = self.dt / (self.smooth_tau + self.dt)
        self.vx_smooth += alpha_s * (self.vx_ramp - self.vx_smooth)
        self.vy_smooth += alpha_s * (self.vy_ramp - self.vy_smooth)
        self.wz_smooth += alpha_s * (self.wz_ramp - self.wz_smooth)

        self.pos_ref_x += self.vx_smooth * self.dt
        self.pos_ref_y += self.vy_smooth * self.dt
        self.yaw_ref_z = self.wrap_angle(self.yaw_ref_z + self.wz_smooth * self.dt)

        # Keep position reference within bounded leash of actual ball angle
        self.pos_ref_x = float(np.clip(self.pos_ref_x, self.x_state[2] - 1.5, self.x_state[2] + 1.5))
        self.pos_ref_y = float(np.clip(self.pos_ref_y, self.x_state[6] - 1.5, self.x_state[6] + 1.5))

        err_yz = np.array([
            self.x_state[0],
            self.x_state[1],
            self.x_state[2] - self.pos_ref_x,
            self.x_state[3] - self.vx_smooth
        ])
        err_xz = np.array([
            self.x_state[4],
            self.x_state[5],
            self.x_state[6] - self.pos_ref_y,
            self.x_state[7] - self.vy_smooth
        ])
        err_xy = np.array([
            self.wrap_angle(self.x_state[8] - self.yaw_ref_z),
            self.x_state[9] - self.wz_smooth
        ])

        Tx = float((-self.K_yz @ err_yz)[0])
        Ty = float((-self.K_xz @ err_xz)[0])
        Tz = float((-self.K_xy @ err_xy)[0])

        cmd_out = Twist()
        cmd_out.linear.x = float(np.clip(Tx, -0.35, 0.35))
        cmd_out.linear.y = float(np.clip(Ty, -0.35, 0.35))
        cmd_out.angular.z = float(np.clip(Tz, -0.25, 0.25))
        self.pub_virtual.publish(cmd_out)


def main(args=None):
    rclpy.init(args=args)
    node = LQRControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
