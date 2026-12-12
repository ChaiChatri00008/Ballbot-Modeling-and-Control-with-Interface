#!/usr/bin/env python3
"""
gui_bridge: glue between the web GUI (web/ballbot_console.html via rosbridge) and the LQR stack.

  GUI  -> /ballbot/command (String), /ballbot/estop (Bool), /goal_pose (PoseStamped, x/y in metres)
  GUI <-  /ballbot/mode (String: IDLE|ARMED|BALANCING|MOVING|ESTOP), /ballbot/pose (turtlesim/Pose, metres)

  /ballbot/state (Float64MultiArray, 10 values from state_estimator)
      [th_x, dth_x, phi_x, dphi_x, th_y, dth_y, phi_y, dphi_y, th_z, dth_z]
  -> /motor_enable (Bool)  : true only in BALANCING / MOVING
  -> /cmd_vel_gui  (Twist) : ball angular velocity [rad/s] while MOVING (cmd_vel_mux -> /cmd_vel -> LQR)

Units: x = x_sign * r_K * phi_x,  y = y_sign * r_K * phi_y  (same convention as state_estimator /odom)
"""
import math
import subprocess
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, Float64MultiArray, String
from turtlesim.msg import Pose

MODES = ('IDLE', 'ARMED', 'BALANCING', 'MOVING', 'ESTOP')


class GuiBridge(Node):
    def __init__(self):
        super().__init__('gui_bridge')
        p = self.declare_parameter
        self.r_K = p('r_K', 0.08998).value
        self.x_sign = p('x_sign', 1.0).value
        self.y_sign = p('y_sign', -1.0).value
        self.max_speed = p('max_speed', 0.20).value            # [m/s]
        self.kp = p('kp', 1.0).value                           # [1/s] goal P-gain
        self.goal_tol = p('goal_tolerance', 0.05).value        # [m]
        self.tilt_limit = math.radians(p('tilt_limit_deg', 20.0).value)
        self.start_tilt = math.radians(p('start_tilt_deg', 5.0).value)
        self.state_timeout = p('state_timeout', 0.5).value     # [s]
        self.safety_settle = p('safety_settle', 1.0).value     # [s] upright time before auto E-stop is armed
        self.start_state = p('start_state', 'BALANCING').value.upper()
        self.sim_reset = p('sim_reset_on_release', True).value
        self.gz_world = p('gz_world', 'empty').value
        self.ball_spawn_z = p('ball_spawn_z', 0.090).value     # = gazebo_sim.launch.py spawn heights
        self.robot_spawn_z = p('robot_spawn_z', 0.092).value
        self.rate = p('rate', 20.0).value

        self.state = None          # latest 10-vector
        self.last_state_t = None   # [s]
        self.mode = 'IDLE'
        self.goal = None
        self.hold = None           # position held after a goal is reached (LQR's own ref lags behind)
        self.upright_since = None  # time robot became upright while active
        self.safety_armed = False
        self.release_at = None     # pending transition after sim reset
        self.last_enable = None
        self.last_enable_pub = 0.0
        self.release_check = None  # deadline for the robot to be upright after a sim release
        self.last_t = None         # detects sim time jumping backwards (Gazebo world reset)
        self.gz = None             # gz-transport handles for the sim reset (created on first release)

        self.pub_mode = self.create_publisher(String, '/ballbot/mode', 10)
        self.pub_pose = self.create_publisher(Pose, '/ballbot/pose', 10)
        self.pub_en = self.create_publisher(Bool, '/motor_enable', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_gui', 10)

        self.create_subscription(Float64MultiArray, '/ballbot/state', self.state_cb, 10)
        self.create_subscription(String, '/ballbot/command', self.command_cb, 10)
        self.create_subscription(Bool, '/ballbot/estop', self.estop_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)

        start = self.start_state if self.start_state in MODES and self.start_state != 'MOVING' else 'IDLE'
        self.set_mode(start)
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(
            f'gui_bridge ready: start={start}, max_speed={self.max_speed} m/s, '
            f'goal_tol={self.goal_tol} m, y_sign={self.y_sign}')

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def active(self):
        return self.mode in ('BALANCING', 'MOVING')

    def tilt(self):
        if self.state is None:
            return None
        return max(abs(self.state[0]), abs(self.state[4]))

    def xy(self):
        return (self.x_sign * self.r_K * self.state[2], self.y_sign * self.r_K * self.state[6])

    def set_mode(self, m, reason=''):
        if m == self.mode and self.last_enable is not None:
            return
        prev, self.mode = self.mode, m
        if m != 'MOVING':
            self.goal = None
        if m != 'BALANCING' or prev != 'MOVING':
            had_cmd = prev == 'MOVING' or (prev == 'BALANCING' and self.hold is not None)
            self.hold = None
            if had_cmd:
                self.pub_cmd.publish(Twist())
        if m in ('BALANCING', 'MOVING') and prev not in ('BALANCING', 'MOVING'):
            self.upright_since = None
            self.safety_armed = False
        msg = f'mode {prev} -> {m}' + (f' ({reason})' if reason else '')
        if m == 'ESTOP':
            self.get_logger().warn(msg)
        elif not ({prev, m} <= {'BALANCING', 'MOVING'}):
            self.get_logger().info(msg)
        self.publish_mode()
        self.publish_enable(force=True)

    def publish_mode(self):
        self.pub_mode.publish(String(data=self.mode))

    def publish_enable(self, force=False):
        en = self.active()
        t = self.now()
        if force or en != self.last_enable or t - self.last_enable_pub >= 0.2:
            self.pub_en.publish(Bool(data=en))
            self.last_enable = en
            self.last_enable_pub = t

    def upright_for_start(self, what):
        tl = self.tilt()
        if tl is None:
            self.get_logger().warn(f'{what} refused: no /ballbot/state yet')
            return False
        if tl > self.start_tilt:
            self.get_logger().warn(
                f'{what} refused: tilt {math.degrees(tl):.1f} deg > {math.degrees(self.start_tilt):.1f} deg')
            return False
        return True

    # ------------------------------------------------------------------ callbacks
    def state_cb(self, msg: Float64MultiArray):
        if len(msg.data) != 10:
            return
        self.state = list(msg.data)
        self.last_state_t = self.now()

    def command_cb(self, msg: String):
        c = msg.data.strip().lower()
        m = self.mode
        if c == 'estop':
            self.do_estop('GUI')
        elif c == 'release_estop':
            self.do_release()
        elif m == 'ESTOP':
            self.get_logger().warn(f'"{c}" ignored: release E-stop first')
        elif c == 'arm':
            if m == 'IDLE' and self.upright_for_start('arm'):
                self.set_mode('ARMED')
        elif c == 'disarm':
            if m in ('ARMED', 'BALANCING', 'MOVING'):
                self.set_mode('IDLE')
        elif c == 'start_balance':
            if m == 'ARMED' and self.upright_for_start('start_balance'):
                self.set_mode('BALANCING')
        elif c == 'stop_balance':
            if self.active():
                self.set_mode('ARMED')
        elif c == 'cancel_goal':
            if m == 'MOVING':
                self.set_mode('BALANCING', 'goal cancelled')
                self.hold = None
                self.pub_cmd.publish(Twist())
        else:
            self.get_logger().warn(f'unknown command "{c}"')

    def estop_cb(self, msg: Bool):
        if msg.data:
            self.do_estop('GUI')
        else:
            self.do_release()

    def goal_cb(self, msg: PoseStamped):
        if not self.active():
            self.get_logger().warn('goal ignored: robot is not balancing')
            return
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.mode = 'MOVING'
        self.publish_mode()
        self.get_logger().info(f'goal x={self.goal[0]:.2f} y={self.goal[1]:.2f}')

    # ------------------------------------------------------------------ E-stop
    def do_estop(self, reason):
        self.release_at = None
        if self.mode != 'ESTOP':
            self.set_mode('ESTOP', reason)

    def do_release(self):
        if self.mode != 'ESTOP' or self.release_at is not None:
            return
        if self.sim_reset:
            self.get_logger().info('E-stop released: putting ball + robot upright at (0, 0) in Gazebo')
            self.release_at = float('inf')   # set when the teleport has finished
            threading.Thread(target=self.sim_teleport, daemon=True).start()
        else:
            self.set_mode('IDLE', 'E-stop released')

    def sim_teleport(self):
        """Put ball + robot upright at (0, 0) at rest. Runs in a thread (gz calls block)."""
        targets = (('ball', self.ball_spawn_z), ('ballbot', self.robot_spawn_z))
        ok = self.gz_reset_at_rest(targets)
        if not ok:
            # fallback: set_pose only moves the models, velocities survive (a rolling ball runs away)
            self.get_logger().warn('ballbot_sim_reset system not available: using gz set_pose (keeps velocities)')
            ok = True
            for name, z in targets:
                cmd = ['gz', 'service', '-s', f'/world/{self.gz_world}/set_pose',
                       '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                       '--req', f"name: '{name}', position: {{x: 0, y: 0, z: {z}}}, orientation: {{w: 1}}"]
                try:
                    r = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
                    ok = ok and 'data: true' in r.stdout
                except (OSError, subprocess.TimeoutExpired) as e:
                    self.get_logger().error(f'gz set_pose {name} failed: {e}')
                    ok = False
            if not ok:
                self.get_logger().error('gz set_pose failed (is Gazebo running? world name = gz_world)')
        if self.release_at == float('inf'):   # not cancelled by a new E-stop meanwhile
            self.release_at = self.now()      # step() switches to BALANCING

    def gz_reset_at_rest(self, targets):
        """Move the models with the ballbot_sim_reset Gazebo system (gz_systems/), which also brings every
        link and joint to rest. Loads the system into the world on first use. False if unavailable."""
        try:
            from gz.transport13 import Node as GzNode
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.entity_pb2 import Entity
            from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
            from gz.msgs10.pose_v_pb2 import Pose_V
        except ImportError:
            return False
        sleep = threading.Event().wait
        base = f'/world/{self.gz_world}/ballbot'
        if self.gz is None:
            g = {'node': GzNode(), 'done': threading.Event(), 'result': False, 'loaded': False}

            def on_done(msg):
                g['result'] = msg.data
                g['done'].set()
            g['node'].subscribe(Boolean, f'{base}/reset_done', on_done)
            g['pub'] = g['node'].advertise(f'{base}/reset', Pose_V)
            self.gz = g
            sleep(1.0)            # a fresh gz node needs a moment of discovery
        g = self.gz

        # topic_list() also lists our own subscription: the system is up if someone publishes reset_done
        def system_up():
            return len(g['node'].topic_info(f'{base}/reset_done')[0]) > 0
        if not g['loaded'] and not system_up():
            req = EntityPlugin_V()
            req.entity.name = self.gz_world
            req.entity.type = Entity.WORLD
            pl = req.plugins.add()
            pl.name = 'gz::sim::systems::PythonSystemLoader'
            pl.filename = 'gz-sim-python-system-loader-system'
            pl.innerxml = '<module_name>ballbot_sim_reset</module_name>'
            for _ in range(5):    # the service may not be discovered yet on the first tries
                ok, r = g['node'].request(f'/world/{self.gz_world}/entity/system/add', req, EntityPlugin_V,
                                          Boolean, 2000)
                if ok and r.data:
                    break
                sleep(0.5)
            else:
                return False
            for _ in range(50):   # wait until the system is up and discovery has seen it
                if system_up():
                    break
                sleep(0.1)
            else:
                return False
            sleep(0.5)            # let the system's subscriber connect to our publisher
            self.get_logger().info('loaded ballbot_sim_reset system into Gazebo')
        g['loaded'] = True

        msg = Pose_V()
        for name, z in targets:
            p = msg.pose.add()
            p.name = name
            p.position.z = z
            p.orientation.w = 1.0
        g['done'].clear()
        for _ in range(3):        # resend if the first message was lost (new pub/sub connection)
            g['pub'].publish(msg)
            if g['done'].wait(1.5):
                break
        else:
            return False
        if not g['result']:
            self.get_logger().error('ballbot_sim_reset: model not found in Gazebo')
        return g['result']

    def send_velocity(self, ex, ey):
        vx, vy = self.kp * ex, self.kp * ey
        v = math.hypot(vx, vy)
        if v > self.max_speed:
            vx, vy = vx * self.max_speed / v, vy * self.max_speed / v
        cmd = Twist()
        cmd.linear.x = self.x_sign * vx / self.r_K
        cmd.linear.y = self.y_sign * vy / self.r_K
        self.pub_cmd.publish(cmd)

    # ------------------------------------------------------------------ main loop
    def step(self):
        t = self.now()
        if self.last_t is not None and t < self.last_t - 0.1:
            # sim time went backwards (Gazebo world reset): restart timeouts from the new clock
            self.get_logger().warn('clock jumped backwards (Gazebo reset?)')
            self.last_state_t = t if self.last_state_t is not None else None
            self.upright_since = None
            self.safety_armed = False
            if self.release_at is not None and self.release_at != float('inf'):
                self.release_at = t
        self.last_t = t

        # finish sim release: robot was just placed upright -> enable LQR at once (it tips over within ~0.3 s)
        if self.release_at is not None and t >= self.release_at:
            self.release_at = None
            self.set_mode('BALANCING', 'E-stop released')
            self.release_check = t + 3.0
        if self.release_check is not None and t > self.release_check:
            self.release_check = None
            if self.active() and not self.safety_armed:
                self.do_estop('robot did not stay upright after release')

        if self.active():
            stale = self.last_state_t is None or t - self.last_state_t > self.state_timeout
            tl = self.tilt()
            if not self.safety_armed and not stale and tl < self.start_tilt:
                if self.upright_since is None:
                    self.upright_since = t
                elif t - self.upright_since >= self.safety_settle:
                    self.safety_armed = True
            if self.safety_armed:
                if stale:
                    self.do_estop('/ballbot/state timeout')
                elif tl > self.tilt_limit:
                    self.do_estop(f'tilt {math.degrees(tl):.1f} deg')

        if self.mode == 'MOVING' and self.goal is not None and self.state is not None:
            x, y = self.xy()
            ex, ey = self.goal[0] - x, self.goal[1] - y
            dist = math.hypot(ex, ey)
            if dist <= self.goal_tol:
                self.get_logger().info(f'goal reached (error {dist * 100:.1f} cm)')
                goal = self.goal
                self.set_mode('BALANCING')
                self.hold = goal
            else:
                self.send_velocity(ex, ey)
        elif self.mode == 'BALANCING' and self.hold is not None and self.state is not None:
            # keep pulling towards the reached goal, otherwise LQR drifts back to its lagging reference
            x, y = self.xy()
            self.send_velocity(self.hold[0] - x, self.hold[1] - y)

        if self.state is not None:
            x, y = self.xy()
            pose = Pose()
            pose.x, pose.y = float(x), float(y)
            pose.theta = float(self.state[8])
            pose.linear_velocity = float(self.r_K * math.hypot(self.state[3], self.state[7]))
            pose.angular_velocity = float(self.state[9])
            self.pub_pose.publish(pose)

        self.publish_enable()
        self.publish_mode()


def main(args=None):
    rclpy.init(args=args)
    node = GuiBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
