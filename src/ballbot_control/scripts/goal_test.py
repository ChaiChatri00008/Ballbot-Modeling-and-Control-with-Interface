#!/usr/bin/env python3
"""
goal_test: random goal-position test for the ballbot in Gazebo.

Sends N random goals to gui_bridge (/goal_pose), waits for each to be reached,
records the motion and plots the position error.

  ros2 launch ballbot_control gazebo_gui.launch.py          # terminal 1
  ros2 run ballbot_control goal_test.py -n 8 --radius 1.0   # terminal 2

Re-plot a saved run without ROS:
  ros2 run ballbot_control goal_test.py --plot <out_dir>/log.csv

Recorded (log.csv), one row per /ballbot/state message (200 Hz):
  t, goal index, goal x/y, odom x/y (gui_bridge convention), ground-truth ball x/y from Gazebo,
  tilt th_x/th_y, yaw, mode
Error:   e_odom = |goal - odom|   (what the controller sees)
         e_true = |goal - ball position in Gazebo|   (real error, incl. odometry drift)
"""
import argparse
import csv
import json
import math
import os
import random
import sys
import time

import numpy as np

TOL_DEFAULT = 0.05


# ====================================================================== recording (ROS)
def run_test(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Float64MultiArray, String

    class GoalTest(Node):
        def __init__(self):
            super().__init__('goal_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.mode = None
            self.state = None
            self.true_xy = None
            self.rows = []
            self.goal_i = -1
            self.goal = (math.nan, math.nan)
            self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 10)
            self.pub_cmd = self.create_publisher(String, '/ballbot/command', 10)
            self.create_subscription(Float64MultiArray, '/ballbot/state', self.state_cb, 50)
            self.create_subscription(String, '/ballbot/mode', self.mode_cb, 10)

        def t(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def mode_cb(self, msg):
            self.mode = msg.data

        def gz_cb(self, msg):
            # gz.transport thread: Pose_V of every model in the world
            for p in msg.pose:
                if p.name == a.ball_name:
                    self.true_xy = (p.position.x, p.position.y)
                    return

        def xy(self):
            s = self.state
            return a.x_sign * a.r_K * s[2], a.y_sign * a.r_K * s[6]

        def state_cb(self, msg):
            if len(msg.data) != 10:
                return
            self.state = list(msg.data)
            x, y = self.xy()
            tx, ty = self.true_xy if self.true_xy else (math.nan, math.nan)
            self.rows.append([self.t(), self.goal_i, self.goal[0], self.goal[1], x, y, tx, ty,
                              self.state[0], self.state[4], self.state[8], self.mode or ''])

        def spin_for(self, sec, until=None):
            # sim-time wait; falls back to wall time if the clock is not running
            t0, w0 = self.t(), time.monotonic()
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.02)
                if t0 == 0.0:          # /clock not received yet: start counting at the first sim time
                    t0 = self.t()
                if until is not None and until():
                    return True
                if self.t() - t0 >= sec or time.monotonic() - w0 >= sec * 5 + 10:
                    return False
            return False

        def send_goal(self, gx, gy):
            m = PoseStamped()
            m.header.frame_id = 'odom'
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y = float(gx), float(gy)
            m.pose.orientation.w = 1.0
            self.pub_goal.publish(m)

        def dist(self):
            x, y = self.xy()
            return math.hypot(self.goal[0] - x, self.goal[1] - y)

    rclpy.init()
    node = GoalTest()
    log = node.get_logger()
    gz_node = None
    if a.ground_truth:
        # ros_gz_bridge drops the model names of Pose_V, so read Gazebo directly
        try:
            from gz.transport13 import Node as GzNode
            from gz.msgs10.pose_v_pb2 import Pose_V
            gz_node = GzNode()
            if not gz_node.subscribe(Pose_V, f'/world/{a.gz_world}/pose/info', node.gz_cb):
                log.warn('could not subscribe to Gazebo pose/info')
        except ImportError as e:
            log.warn(f'gz python bindings not found ({e}): recording odometry only')
    rng = random.Random(a.seed)
    goals, results = [], []
    try:
        log.info('waiting for /ballbot/state and mode BALANCING ...')
        if not node.spin_for(60.0, lambda: node.state is not None and node.mode == 'BALANCING'):
            log.error(f'not ready (mode={node.mode}, state={"ok" if node.state else "none"}); '
                      'is gazebo_gui.launch.py running?')
            return None
        if a.ground_truth and not node.spin_for(5.0, lambda: node.true_xy is not None):
            log.warn('no Gazebo ground truth (check --gz-world / --ball-name); recording odometry only')
        node.spin_for(a.settle)   # let the robot settle after start-up
        node.rows = node.rows[-200:]   # keep 1 s before the first goal

        prev = node.xy()
        for i in range(a.n):
            # random goal inside a disk of radius a.radius, step length in [min_step, max_step]
            for _ in range(1000):
                r = a.radius * math.sqrt(rng.random())
                th = rng.uniform(-math.pi, math.pi)
                g = (round(r * math.cos(th), 3), round(r * math.sin(th), 3))
                if a.min_step <= math.hypot(g[0] - prev[0], g[1] - prev[1]) <= a.max_step:
                    break
            goals.append(g)
            start_xy = node.xy()
            node.goal_i, node.goal = i, g
            t0 = node.t()
            log.info(f'goal {i + 1}/{a.n}: ({g[0]:+.2f}, {g[1]:+.2f})  distance {node.dist():.2f} m')
            node.send_goal(*g)
            node.spin_for(1.0, lambda: node.mode == 'MOVING')
            reached = node.spin_for(a.timeout, lambda: node.mode in ('BALANCING', 'ESTOP'))
            estop = node.mode == 'ESTOP'
            ok = reached and not estop
            t_reach = node.t() - t0 if ok else math.nan
            if ok:
                node.spin_for(a.settle)
            elif not estop:
                node.pub_cmd.publish(String(data='cancel_goal'))
            res = dict(goal=i + 1, gx=g[0], gy=g[1], start_x=start_xy[0], start_y=start_xy[1],
                       path_len=math.hypot(g[0] - start_xy[0], g[1] - start_xy[1]),
                       reached=ok, estop=estop, t_reach=t_reach)
            results.append(res)
            log.info(f'  -> {"reached" if ok else ("E-STOP" if estop else "TIMEOUT")}'
                     + (f' in {t_reach:.1f} s, error now {node.dist() * 100:.1f} cm' if ok else ''))
            if estop:
                log.warn('robot fell: releasing E-stop (Gazebo resets it to (0,0)) and continuing')
                node.pub_cmd.publish(String(data='release_estop'))
                node.spin_for(10.0, lambda: node.mode == 'BALANCING')
                node.spin_for(a.settle)
            prev = node.xy()
            node.goal_i, node.goal = -1, (math.nan, math.nan)
            node.spin_for(0.2)
    except KeyboardInterrupt:
        log.warn('interrupted: saving what was recorded')
        try:
            node.pub_cmd.publish(String(data='cancel_goal'))
        except Exception:
            pass
    finally:
        gz_node = None
        rows = node.rows
        node.destroy_node()
        rclpy.try_shutdown()

    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, 'log.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'goal', 'gx', 'gy', 'x', 'y', 'true_x', 'true_y', 'th_x', 'th_y', 'yaw', 'mode'])
        t0 = rows[0][0] if rows else 0.0
        for r in rows:
            w.writerow([f'{r[0] - t0:.4f}', r[1]] + [f'{v:.5f}' for v in r[2:11]] + [r[11]])
    with open(os.path.join(a.out, 'goals.json'), 'w') as f:
        json.dump(dict(args=vars(a), goals=results), f, indent=2)
    print(f'saved {len(rows)} samples -> {path}')
    return path


# ====================================================================== analysis + plots
def load(path):
    with open(path) as f:
        r = list(csv.DictReader(f))
    d = {k: np.array([float(x[k]) for x in r]) for k in r[0] if k != 'mode'}
    d['goal'] = d['goal'].astype(int)
    d['mode'] = np.array([x['mode'] for x in r])
    return d


def analyse(d, tol, settle_window=1.0):
    """Per-goal metrics from the log."""
    out = []
    has_true = np.isfinite(d['true_x']).any()
    for i in sorted(set(d['goal'][d['goal'] >= 0])):
        m = d['goal'] == i
        t = d['t'][m]
        gx, gy = d['gx'][m][0], d['gy'][m][0]
        e = np.hypot(gx - d['x'][m], gy - d['y'][m])
        et = np.hypot(gx - d['true_x'][m], gy - d['true_y'][m]) if has_true else None
        x0, y0 = d['x'][m][0], d['y'][m][0]
        L = math.hypot(gx - x0, gy - y0)
        # overshoot: how far past the goal along the start->goal direction
        ux, uy = ((gx - x0) / L, (gy - y0) / L) if L > 1e-6 else (0.0, 0.0)
        along = (d['x'][m] - x0) * ux + (d['y'][m] - y0) * uy
        inside = np.nonzero(e <= tol)[0]
        t_reach = t[inside[0]] - t[0] if len(inside) else math.nan
        tail = t >= t[-1] - settle_window
        tilt = np.degrees(np.maximum(np.abs(d['th_x'][m]), np.abs(d['th_y'][m])))
        moving = np.nonzero(d['mode'][m] == 'MOVING')[0]
        row = dict(goal=i + 1, gx=gx, gy=gy, dist=L, t_reach=t_reach,
                   e_final_cm=100 * float(np.mean(e[tail])),
                   overshoot_cm=100 * max(0.0, float(along.max()) - L),
                   e_rms_cm=100 * float(np.sqrt(np.mean(e ** 2))),
                   tilt_max_deg=float(tilt.max()),
                   avg_speed=L / (t[moving[-1]] - t[moving[0]]) if len(moving) > 1 else math.nan)
        if et is not None:
            row['e_true_final_cm'] = 100 * float(np.nanmean(et[tail]))
            row['odom_drift_cm'] = 100 * float(np.nanmean(np.hypot(
                d['x'][m][tail] - d['true_x'][m][tail], d['y'][m][tail] - d['true_y'][m][tail])))
        out.append(row)
    return out


def plot(path, tol=TOL_DEFAULT, show=False):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    d = load(path)
    out_dir = os.path.dirname(os.path.abspath(path))
    stats = analyse(d, tol)
    has_true = np.isfinite(d['true_x']).any()
    t = d['t']
    act = d['goal'] >= 0
    e = np.where(act, np.hypot(d['gx'] - d['x'], d['gy'] - d['y']), np.nan)
    et = np.where(act, np.hypot(d['gx'] - d['true_x'], d['gy'] - d['true_y']), np.nan)

    C_ODOM, C_TRUE, C_GOAL, C_TOL = '#2a6fdb', '#e07b39', '#333333', '#2e9d5b'

    def goal_spans(ax, label=True):
        for i in sorted(set(d['goal'][act])):
            tt = t[d['goal'] == i]
            ax.axvspan(tt[0], tt[-1], color='0.5' if i % 2 else '0.75', alpha=0.12, lw=0)
            if label:
                ax.text(tt[0], 1.0, f' G{i + 1}', transform=ax.get_xaxis_transform(),
                        va='top', ha='left', fontsize=8, color='0.35')

    # ---------- figure 1: overview
    fig = plt.figure(figsize=(15, 10), constrained_layout=True)
    gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.5])

    ax = fig.add_subplot(gs[:2, 0])
    ax.plot(d['x'], d['y'], color=C_ODOM, lw=1.2, label='odometry (controller)')
    if has_true:
        ax.plot(d['true_x'], d['true_y'], color=C_TRUE, lw=1.0, ls='--', label='ground truth (Gazebo)')
    for s in stats:
        ax.add_patch(plt.Circle((s['gx'], s['gy']), tol, color=C_TOL, alpha=0.25, lw=0))
        ax.plot(s['gx'], s['gy'], 'x', color=C_GOAL, ms=8, mew=2)
        ax.annotate(f"G{s['goal']}", (s['gx'], s['gy']), xytext=(6, 6), textcoords='offset points', fontsize=9)
    ax.plot(d['x'][0], d['y'][0], 'o', color=C_ODOM, ms=7, label='start')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title('XY trajectory'); ax.grid(alpha=0.3); ax.legend(loc='best', fontsize=9)

    ax = fig.add_subplot(gs[0, 1])
    goal_spans(ax)
    ax.plot(t, d['x'], color=C_ODOM, lw=1.2, label='x odom')
    ax.plot(t, d['gx'], color=C_GOAL, lw=1.2, ls=':', label='x goal')
    if has_true:
        ax.plot(t, d['true_x'], color=C_TRUE, lw=1.0, ls='--', label='x true')
    ax.set_ylabel('x [m]'); ax.grid(alpha=0.3); ax.legend(loc='lower right', fontsize=8, ncol=3)
    ax.set_title('Position vs goal')

    ax = fig.add_subplot(gs[1, 1], sharex=ax)
    goal_spans(ax, label=False)
    ax.plot(t, d['y'], color=C_ODOM, lw=1.2, label='y odom')
    ax.plot(t, d['gy'], color=C_GOAL, lw=1.2, ls=':', label='y goal')
    if has_true:
        ax.plot(t, d['true_y'], color=C_TRUE, lw=1.0, ls='--', label='y true')
    ax.set_ylabel('y [m]'); ax.grid(alpha=0.3); ax.legend(loc='lower right', fontsize=8, ncol=3)

    ax_e = fig.add_subplot(gs[2, 1], sharex=ax)
    goal_spans(ax_e, label=False)
    ax_e.plot(t, e, color=C_ODOM, lw=1.2, label='|e| odom')
    if has_true:
        ax_e.plot(t, et, color=C_TRUE, lw=1.0, ls='--', label='|e| true')
    ax_e.axhline(tol, color=C_TOL, lw=1, ls='--', label=f'tolerance {tol * 100:.0f} cm')
    ax_e.set_yscale('log'); ax_e.set_ylim(bottom=1e-3)
    ax_e.set_xlabel('time [s]'); ax_e.set_ylabel('distance to goal [m]')
    ax_e.grid(alpha=0.3, which='both'); ax_e.legend(loc='upper right', fontsize=8)
    ax_e.set_title('Position error')

    ax = fig.add_subplot(gs[2, 0], sharex=ax_e)
    goal_spans(ax, label=False)
    ax.plot(t, np.degrees(d['th_x']), lw=1, label='θx (pitch)')
    ax.plot(t, np.degrees(d['th_y']), lw=1, label='θy (roll)')
    ax.set_xlabel('time [s]'); ax.set_ylabel('tilt [deg]')
    ax.set_title('Body tilt'); ax.grid(alpha=0.3); ax.legend(fontsize=8)

    fig.suptitle(f'Ballbot random goal test: {len(stats)} goals  ({os.path.basename(out_dir)})')
    f1 = os.path.join(out_dir, 'goal_test_overview.png')
    fig.savefig(f1, dpi=130)

    # ---------- figure 2: per-goal error
    n = len(stats)
    fig2, axs = plt.subplots(1, 3, figsize=(15, 4.5), constrained_layout=True)
    idx = np.arange(1, n + 1)
    w = 0.38
    ax = axs[0]
    ax.bar(idx - w / 2 if has_true else idx, [s['e_final_cm'] for s in stats], w, color=C_ODOM, label='odom')
    if has_true:
        ax.bar(idx + w / 2, [s['e_true_final_cm'] for s in stats], w, color=C_TRUE, label='true')
    ax.axhline(tol * 100, color=C_TOL, ls='--', lw=1, label='tolerance')
    ax.set_title('Steady-state error (last 1 s)'); ax.set_ylabel('cm'); ax.set_xlabel('goal')
    ax.set_xticks(idx); ax.legend(fontsize=8); ax.grid(alpha=0.3, axis='y')

    ax = axs[1]
    ax.bar(idx, [s['overshoot_cm'] for s in stats], color='#8e5ad8')
    ax.set_title('Overshoot along path'); ax.set_ylabel('cm'); ax.set_xlabel('goal')
    ax.set_xticks(idx); ax.grid(alpha=0.3, axis='y')

    ax = axs[2]
    ax.scatter([s['dist'] for s in stats], [s['t_reach'] for s in stats], color=C_ODOM, zorder=3)
    for s in stats:
        ax.annotate(f"G{s['goal']}", (s['dist'], s['t_reach']), xytext=(4, 4),
                    textcoords='offset points', fontsize=8)
    ax.set_title(f'Time to reach {tol * 100:.0f} cm vs distance')
    ax.set_xlabel('distance [m]'); ax.set_ylabel('time [s]'); ax.grid(alpha=0.3)
    f2 = os.path.join(out_dir, 'goal_test_errors.png')
    fig2.savefig(f2, dpi=130)

    # ---------- figure 3: error curves of all goals overlaid, time from goal start
    fig3, ax = plt.subplots(figsize=(9, 5), constrained_layout=True)
    cmap = plt.get_cmap('viridis')
    for k, i in enumerate(sorted(set(d['goal'][act]))):
        m = d['goal'] == i
        ax.plot(t[m] - t[m][0], e[m], color=cmap(k / max(1, n - 1)), lw=1.2, label=f'G{i + 1}')
    ax.axhline(tol, color=C_TOL, ls='--', lw=1)
    ax.set_xlabel('time since goal sent [s]'); ax.set_ylabel('|e| odom [m]')
    ax.set_title('Error convergence per goal'); ax.grid(alpha=0.3)
    ax.legend(fontsize=8, ncol=2)
    f3 = os.path.join(out_dir, 'goal_test_convergence.png')
    fig3.savefig(f3, dpi=130)

    # ---------- summary table
    keys = ['goal', 'gx', 'gy', 'dist', 't_reach', 'avg_speed', 'e_final_cm', 'e_rms_cm', 'overshoot_cm',
            'tilt_max_deg'] + (['e_true_final_cm', 'odom_drift_cm'] if has_true else [])
    lines = ['  '.join(f'{k:>14}' for k in keys)]
    for s in stats:
        lines.append('  '.join(f'{s[k]:>14.3f}' if isinstance(s[k], float) else f'{s[k]:>14}' for k in keys))
    def col(k):
        return np.array([s[k] for s in stats], dtype=float)
    lines.append('')
    lines.append(f'mean final error (odom): {np.nanmean(col("e_final_cm")):.2f} cm, '
                 f'max {np.nanmax(col("e_final_cm")):.2f} cm')
    if has_true:
        lines.append(f'mean final error (true): {np.nanmean(col("e_true_final_cm")):.2f} cm, '
                     f'max {np.nanmax(col("e_true_final_cm")):.2f} cm')
        lines.append(f'mean odometry drift    : {np.nanmean(col("odom_drift_cm")):.2f} cm')
    lines.append(f'mean overshoot         : {np.nanmean(col("overshoot_cm")):.2f} cm')
    lines.append(f'mean time to reach     : {np.nanmean(col("t_reach")):.2f} s '
                 f'({int(np.isfinite(col("t_reach")).sum())}/{n} reached)')
    lines.append(f'max tilt               : {np.nanmax(col("tilt_max_deg")):.2f} deg')
    txt = '\n'.join(lines)
    with open(os.path.join(out_dir, 'summary.txt'), 'w') as f:
        f.write(txt + '\n')
    print(txt)
    print(f'\nplots: {f1}\n       {f2}\n       {f3}')
    if show:
        plt.show()


# ====================================================================== main
def main():
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv)[1:]
    except ImportError:
        argv = sys.argv[1:]
    p = argparse.ArgumentParser(description='Random goal test for the ballbot sim')
    p.add_argument('-n', type=int, default=8, help='number of goals')
    p.add_argument('--radius', type=float, default=1.0, help='goals lie within this distance of (0,0) [m]')
    p.add_argument('--min-step', type=float, default=0.3, help='min distance between consecutive goals [m]')
    p.add_argument('--max-step', type=float, default=1.5, help='max distance between consecutive goals [m]')
    p.add_argument('--seed', type=int, default=None, help='random seed (default: random)')
    p.add_argument('--timeout', type=float, default=30.0, help='max sim time per goal [s]')
    p.add_argument('--settle', type=float, default=3.0, help='hold time after a goal is reached [s]')
    p.add_argument('--tol', type=float, default=TOL_DEFAULT, help='goal tolerance for metrics [m]')
    p.add_argument('--out', default=None, help='output folder (default ./test_results/goal_test/<date>)')
    p.add_argument('--no-ground-truth', dest='ground_truth', action='store_false',
                   help='do not read the ball pose from Gazebo')
    p.add_argument('--gz-world', default='empty')
    p.add_argument('--ball-name', default='ball', help='Gazebo model used as ground truth')
    p.add_argument('--r-K', dest='r_K', type=float, default=0.08998)
    p.add_argument('--x-sign', type=float, default=1.0)
    p.add_argument('--y-sign', type=float, default=-1.0)
    p.add_argument('--plot', metavar='CSV', help='only plot an existing log.csv')
    p.add_argument('--show', action='store_true', help='open plot windows')
    a = p.parse_args(argv)

    if a.plot:
        plot(a.plot, a.tol, a.show)
        return
    if a.seed is None:
        a.seed = random.randrange(1_000_000)
    if a.out is None:
        a.out = os.path.abspath(os.path.join('test_results', 'goal_test', time.strftime('%Y%m%d_%H%M%S')))
    path = run_test(a)
    if path:
        plot(path, a.tol, a.show)


if __name__ == '__main__':
    main()
