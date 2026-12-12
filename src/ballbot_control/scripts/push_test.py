#!/usr/bin/env python3
"""
push_test: disturbance-rejection test for the ballbot in Gazebo.

Pushes the balancing robot with a horizontal force pulse at the body centre of mass, at N force
levels (default 10..80 N in 8 steps), and measures whether and how fast it returns to steady state.

  ros2 launch ballbot_control gazebo_gui.launch.py                 # terminal 1
  ros2 run ballbot_control push_test.py --duration 0.01            # terminal 2
  ros2 run ballbot_control push_test.py --plot <out_dir>/log.csv   # re-plot without ROS

Push: Gazebo ApplyLinkWrench system (added to the running world at start-up), persistent wrench on
the model's base_link (= body, merged by the fixed joint), cleared after --duration seconds of sim time.
Impulse = F * duration.

Per level:
  1. wait until the robot is in steady state (tilt < --tilt-ss, ball speed < --speed-ss for --hold s)
  2. push, record --window s
  3. if it fell (gui_bridge E-stop, tilt > 20 deg): release E-stop (Gazebo puts it upright at (0,0))
Metrics (time from push start):
  t_balance : back in steady state (tilt + speed small, and stays so)
  t_return  : additionally back within --pos-tol of the pre-push position (ground truth)
"""
import argparse
import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import time

import numpy as np


# ====================================================================== recording (ROS + gz)
def run_test(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import Float64MultiArray, String
    from gz.transport13 import Node as GzNode
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
    from gz.msgs10.entity_wrench_pb2 import EntityWrench
    from gz.msgs10.pose_v_pb2 import Pose_V

    class PushTest(Node):
        def __init__(self):
            super().__init__('push_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.mode = None
            self.state = None
            self.true_xy = None
            self.robot_pose = None   # (x, y, z) of the robot model in Gazebo
            self.gz_t = 0.0
            self.rec = None          # list while recording
            self.pub_cmd = self.create_publisher(String, '/ballbot/command', 10)
            self.create_subscription(Float64MultiArray, '/ballbot/state', self.state_cb, 50)
            self.create_subscription(String, '/ballbot/mode', lambda m: setattr(self, 'mode', m.data), 10)

        def t(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def tilt(self):
            return max(abs(self.state[0]), abs(self.state[4])) if self.state else math.inf

        def speed(self):
            return a.r_K * math.hypot(self.state[3], self.state[7]) if self.state else math.inf

        def state_cb(self, msg):
            if len(msg.data) != 10:
                return
            self.state = list(msg.data)
            if self.rec is not None:
                tx, ty = self.true_xy if self.true_xy else (math.nan, math.nan)
                s = self.state
                ox, oy = self.odom_xy()
                self.rec.append([self.t(), s[0], s[4], s[1], s[5], self.speed(), tx, ty, ox, oy, s[8],
                                 self.mode or ''])

        def odom_xy(self):
            # same convention as gui_bridge / state_estimator /odom
            return a.r_K * self.state[2], -a.r_K * self.state[6]

        def gz_pose_cb(self, msg):
            for p in msg.pose:
                if p.name == a.ball_name:
                    self.true_xy = (p.position.x, p.position.y)
                elif p.name == a.model:
                    self.robot_pose = (p.position.x, p.position.y, p.position.z)

        def gz_clock_cb(self, msg):
            self.gz_t = msg.sim.sec + msg.sim.nsec * 1e-9

        def spin_for(self, sec, until=None):
            t0, w0 = self.t(), time.monotonic()
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
                if t0 == 0.0 or self.t() < t0:   # no /clock yet, or sim restarted
                    t0 = self.t()
                if until is not None and until():
                    return True
                if self.t() - t0 >= sec or time.monotonic() - w0 >= sec * 5 + 10:
                    return False
            return False

        def wait_steady(self, timeout):
            """True once tilt + speed have been small for a.hold seconds."""
            since = [None]

            def ok():
                if self.mode != 'BALANCING':
                    since[0] = None
                    return False
                if self.tilt() < math.radians(a.tilt_ss) and self.speed() < a.speed_ss:
                    if since[0] is None:
                        since[0] = self.t()
                    return self.t() - since[0] >= a.hold
                since[0] = None
                return False
            return self.spin_for(timeout, ok)

        def sane(self):
            # robot still sitting on its ball (a hard fall + teleport can separate them)
            if not self.true_xy or not self.robot_pose:
                return False
            rx, ry, rz = self.robot_pose
            return math.hypot(rx - self.true_xy[0], ry - self.true_xy[1]) < 0.05 and rz > 0.05

        def release(self):
            self.get_logger().info('  reset: E-stop + release (Gazebo puts the robot upright at (0,0))')
            if self.mode != 'ESTOP':
                self.pub_cmd.publish(String(data='estop'))
                self.spin_for(2.0, lambda: self.mode == 'ESTOP')
            self.pub_cmd.publish(String(data='release_estop'))
            self.spin_for(15.0, lambda: self.mode == 'BALANCING')
            return self.wait_steady(20.0) and self.sane()

    class Sim:
        """--launch: own gazebo_gui.launch.py and restart it after every fall (clean initial state)."""
        def __init__(self):
            self.proc = None
            self.n = 0

        @staticmethod
        def gz_pids():
            r = subprocess.run(['pgrep', '-f', '^gz sim'], capture_output=True, text=True)
            return {int(x) for x in r.stdout.split()}

        def start(self):
            self.n += 1
            self.gz_before = self.gz_pids()
            logf = open(os.path.join(a.out, f'sim_{self.n}.log'), 'w')
            self.proc = subprocess.Popen(['ros2', 'launch', 'ballbot_control', 'gazebo_gui.launch.py',
                                          f'tilt_limit_deg:={a.fall_deg}'],
                                         stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)

        def stop(self):
            if self.proc is None:
                return
            try:
                pg = os.getpgid(self.proc.pid)
                os.killpg(pg, signal.SIGINT)
            except ProcessLookupError:
                pg = None
            try:
                self.proc.wait(20)
            except subprocess.TimeoutExpired:
                pass
            try:
                if pg is not None:
                    os.killpg(pg, signal.SIGKILL)   # gz sim sometimes ignores SIGINT
            except ProcessLookupError:
                pass
            self.proc.wait()
            # gz sim can leave its own session and survive the launch: kill the ones this run started
            for pid in self.gz_pids() - self.gz_before:
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            time.sleep(2.0)

    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = PushTest()
    log = node.get_logger()
    gz = GzNode()
    world = f'/world/{a.gz_world}'
    gz.subscribe(Pose_V, f'{world}/pose/info', node.gz_pose_cb)
    gz.subscribe(Clock, f'{world}/clock', node.gz_clock_cb)
    pubs = {}      # advertised after the first check below (our own publisher would show up in the topic list)
    link = {'id': None}
    sim = Sim() if a.launch else None

    def setup_gz(fresh_world):
        """find the body link id and load ApplyLinkWrench into the world (once per sim run)."""
        # fixed joints are merged in SDF: body_link -> base_link
        out = subprocess.run(['gz', 'model', '-m', a.model, '-l'], capture_output=True, text=True,
                             timeout=10).stdout
        m = re.search(r'Link \[(\d+)\]\s*\n\s*- Name: ' + re.escape(a.link), out)
        if not m:
            log.error(f'link {a.model}::{a.link} not found in Gazebo')
            return False
        link['id'] = int(m.group(1))
        # only once per world: a second copy would apply every push twice
        if fresh_world or not pubs:
            topics = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True,
                                    timeout=10).stdout.split()
        else:
            topics = [f'{world}/wrench/persistent']   # same world as before: already loaded
        if fresh_world or f'{world}/wrench/persistent' not in topics:
            req = EntityPlugin_V()
            req.entity.name = a.gz_world
            req.entity.type = Entity.WORLD
            p = req.plugins.add()
            p.name = 'gz::sim::systems::ApplyLinkWrench'
            p.filename = 'gz-sim-apply-link-wrench-system'
            ok = False
            for _ in range(5):   # the first request can fail while gz discovery is still running
                ok, r = gz.request(f'{world}/entity/system/add', req, EntityPlugin_V, Boolean, 3000)
                ok = ok and r.data
                if ok:
                    break
                time.sleep(1.0)
            if not ok:
                log.error('could not add ApplyLinkWrench system to the world')
                return False
            log.info('added ApplyLinkWrench system to the world')
        if not pubs:
            pubs['w'] = gz.advertise(f'{world}/wrench/persistent', EntityWrench)
            pubs['clr'] = gz.advertise(f'{world}/wrench/clear', Entity)
        time.sleep(1.0)
        return True

    def bring_up():
        """(re)start the sim if we own it, wait for a robot standing still, prepare the push."""
        if sim is not None:
            sim.stop()
            node.state = node.mode = node.true_xy = node.robot_pose = None
            log.info(f'starting simulation (run {sim.n + 1}) ...')
            sim.start()
        if not node.spin_for(90.0, lambda: node.state is not None and node.mode == 'BALANCING'
                             and node.sane()):
            log.error('no robot balancing in Gazebo: is gazebo_gui.launch.py running?')
            return False
        if sim is not None:
            node.spin_for(5.0)   # spawn -> controllers -> reset upright: let start-up finish
        if not node.wait_steady(90.0) or not node.sane():
            if sim is not None:
                log.error('robot did not settle after start-up')
                return False
            # e.g. a goal hold in gui_bridge keeps it moving
            if not node.release():
                log.error('robot not in a clean state (fell through floor / lost its ball?): '
                          'restart the sim, or use --launch')
                return False
        return setup_gz(fresh_world=sim is not None)

    def push(force):
        ux, uy = math.cos(math.radians(a.dir)), math.sin(math.radians(a.dir))
        w = EntityWrench()
        w.entity.id = link['id']
        w.wrench.force.x, w.wrench.force.y = force * ux, force * uy
        e = Entity()
        e.id = link['id']
        t_start = node.gz_t
        pubs['w'].publish(w)
        while node.gz_t - t_start < a.duration:      # gz clock runs at 1 kHz
            time.sleep(0.0002)
        pubs['clr'].publish(e)
        return t_start, node.gz_t - t_start

    forces = np.linspace(a.fmin, a.fmax, a.levels)
    rows, results = [], []
    try:
        log.info('waiting for the robot to balance ...')
        if not bring_up():
            raise KeyboardInterrupt

        for k, F in enumerate(forces):
            for rep in range(a.repeats):
                if node.mode != 'BALANCING' or not node.wait_steady(60.0):
                    log.error('robot not in steady state before the push, stopping')
                    raise KeyboardInterrupt
                x0, y0 = node.true_xy if node.true_xy else (math.nan, math.nan)
                ox0, oy0 = node.odom_xy()
                node.rec = []
                node.spin_for(a.pre)
                t_push = node.t()
                gz_t0, dur = push(F)
                fell = node.spin_for(a.window, lambda: node.mode == 'ESTOP'
                                     or node.tilt() > math.radians(a.fall_deg))
                if fell:
                    node.spin_for(0.5)       # a bit of the fall for the plot
                rec, node.rec = node.rec, None
                lvl = k + 1
                for r in rec:
                    rows.append([lvl, rep + 1, F, dur, r[0] - t_push] + r[1:6]
                                + [r[6] - x0, r[7] - y0, r[8] - ox0, r[9] - oy0, r[10], r[11]])
                early = [max(abs(r[1]), abs(r[2])) for r in rec if 0.0 <= r[0] - t_push <= 0.5]
                kick = math.degrees(max(early)) if early else 0.0
                res = dict(level=lvl, rep=rep + 1, force=float(F), duration=dur, impulse=float(F) * dur,
                           fell=bool(fell), tilt_first_0p5s_deg=kick)
                if kick < 0.2 and not fell:
                    log.warn(f'  push had almost no effect (tilt {kick:.2f} deg): is ApplyLinkWrench loaded?')
                results.append(res)
                log.info(f'level {lvl}/{len(forces)} F={F:.0f} N x {dur * 1000:.0f} ms '
                         f'(impulse {F * dur:.2f} N s): ' + ('FELL' if fell else 'stayed up'))
                last = k == len(forces) - 1 and rep == a.repeats - 1
                if fell and not last:
                    if sim is not None:
                        ok = bring_up()
                    else:
                        ok = node.release() and setup_gz(fresh_world=False)
                    if not ok:
                        log.error('could not bring the robot back after the fall '
                                  '(the E-stop release can leave Gazebo broken: use --launch)')
                        raise KeyboardInterrupt
    except KeyboardInterrupt:
        log.warn('stopped: saving what was recorded')
    finally:
        if link['id'] is not None and pubs:
            e = Entity()
            e.id = link['id']
            pubs['clr'].publish(e)
        if sim is not None and not a.keep_sim:
            sim.stop()
        node.destroy_node()
        rclpy.try_shutdown()

    if not rows:
        return None
    path = os.path.join(a.out, 'log.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['level', 'rep', 'force', 'duration', 't', 'th_x', 'th_y', 'dth_x', 'dth_y', 'speed',
                    'dx', 'dy', 'odom_dx', 'odom_dy', 'yaw', 'mode'])
        for r in rows:
            w.writerow(r[:3] + [f'{r[3]:.4f}', f'{r[4]:.4f}'] + [f'{v:.5f}' for v in r[5:15]] + [r[15]])
    with open(os.path.join(a.out, 'pushes.json'), 'w') as f:
        json.dump(dict(args=vars(a), pushes=results), f, indent=2)
    print(f'saved {len(rows)} samples -> {path}')
    return path


# ====================================================================== analysis + plots
def load(path):
    with open(path) as f:
        r = list(csv.DictReader(f))
    d = {k: np.array([float(x[k]) for x in r]) for k in r[0] if k != 'mode'}
    d['mode'] = np.array([x['mode'] for x in r])
    return d


def first_time_staying(t, ok):
    """first time from which `ok` stays true until the end (nan if not true at the end)."""
    if len(ok) == 0 or not ok[-1]:
        return math.nan
    bad = np.nonzero(~ok)[0]
    return float(t[bad[-1] + 1]) if len(bad) else float(t[0])


def analyse(d, a):
    out = []
    keys = sorted(set(zip(d['level'].astype(int), d['rep'].astype(int))))
    for lvl, rep in keys:
        m = (d['level'] == lvl) & (d['rep'] == rep)
        t = d['t'][m]
        after = t >= 0
        tilt = np.degrees(np.maximum(np.abs(d['th_x'][m]), np.abs(d['th_y'][m])))
        disp = np.hypot(d['dx'][m], d['dy'][m])
        speed = d['speed'][m]
        fell = bool((tilt > a.fall_deg).any() or (d['mode'][m] == 'ESTOP').any())
        steady = (tilt < a.tilt_ss) & (speed < a.speed_ss)
        ta, sa = t[after], steady[after]
        t_tilt = math.nan if fell else first_time_staying(ta, tilt[after] < a.tilt_rec)
        t_bal = math.nan if fell else first_time_staying(ta, sa)
        t_ret = math.nan if fell else first_time_staying(ta, sa & (disp[after] < a.pos_tol))
        tail = after & (t >= t[-1] - 1.0)
        odisp = np.hypot(d['odom_dx'][m], d['odom_dy'][m])
        yaw = d['yaw'][m]
        dyaw = np.degrees(np.angle(np.exp(1j * (yaw - yaw[0]))))
        out.append(dict(level=lvl, rep=rep, force=float(d['force'][m][0]), duration=float(d['duration'][m][0]),
                        impulse=float(d['force'][m][0] * d['duration'][m][0]), fell=fell,
                        t_tilt=t_tilt, t_balance=t_bal, t_return=t_ret,
                        tilt_max_deg=float(tilt[after].max()),
                        disp_max_cm=100 * float(np.nanmax(disp[after])),
                        final_offset_cm=math.nan if fell else 100 * float(np.nanmean(disp[tail])),
                        final_offset_odom_cm=math.nan if fell else 100 * float(np.mean(odisp[tail])),
                        yaw_change_deg=math.nan if fell else float(np.mean(dyaw[tail])),
                        speed_max=float(speed[after].max())))
    return out


def plot(path, a, show=False):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    d = load(path)
    out_dir = os.path.dirname(os.path.abspath(path))
    st = analyse(d, a)
    forces = np.array([s['force'] for s in st])
    cmap = plt.get_cmap('plasma')
    fmin, fmax = forces.min(), max(forces.max(), forces.min() + 1)

    def color(F):
        return cmap(0.05 + 0.8 * (F - fmin) / (fmax - fmin))

    # ---------- per-run time series (runs that fell are cut at the moment they fell)
    cdir, sdir = math.cos(math.radians(a.dir)), math.sin(math.radians(a.dir))
    runs = []
    for s in st:
        m = (d['level'] == s['level']) & (d['rep'] == s['rep'])
        t = d['t'][m]
        tilt_abs = np.degrees(np.maximum(np.abs(d['th_x'][m]), np.abs(d['th_y'][m])))
        end = len(t)
        if s['fell']:
            bad = np.nonzero((t >= 0) & ((tilt_abs > a.fall_deg) | (d['mode'][m] == 'ESTOP')))[0]
            if len(bad):
                end = bad[0] + 1
        runs.append(dict(s=s, t=t[:end], cut=end < len(t),
                         tilt=np.degrees(d['th_x'][m] * cdir + d['th_y'][m] * sdir)[:end],
                         disp=100 * np.hypot(d['dx'][m], d['dy'][m])[:end],
                         speed=d['speed'][m][:end]))
    ups = [r for r in runs if not r['s']['fell']] or runs
    tmax_up = lambda k: max(np.abs(r[k][r['t'] >= 0]).max() for r in ups)
    ylim_tilt = min(a.fall_deg, 1.15 * max(2.0, tmax_up('tilt')))
    ylim_disp = 1.15 * max(5.0, tmax_up('disp'))
    ylim_speed = 1.1 * max(0.05, tmax_up('speed'))
    title_tail = (f'pulse {d["duration"][0] * 1000:.0f} ms at body CoM, direction {a.dir:.0f}°, '
                  f'fall/E-stop at {a.fall_deg:g}°')

    def style(ax):
        ax.axvline(0, color='0.3', lw=0.8)
        ax.grid(alpha=0.3); ax.minorticks_on(); ax.grid(which='minor', alpha=0.1)

    # ---------- figure 1: first seconds after the push, one row per force level
    zoom = 2.5
    F_levels = sorted(set(forces))
    nF = len(F_levels)
    fig, axs = plt.subplots(nF, 3, figsize=(16, 1.9 * nF + 1.4), sharex=True, constrained_layout=True,
                            squeeze=False)
    for i, F in enumerate(F_levels):
        rr = [r for r in runs if r['s']['force'] == F]
        n_fell = sum(r['s']['fell'] for r in rr)
        c = color(F)
        for r in rr:
            s, t = r['s'], r['t']
            kw = dict(color=c if not s['fell'] else '#c0392b', lw=1.6 if not s['fell'] else 1.2,
                      ls='-' if not s['fell'] else '--')
            for j, k in enumerate(('tilt', 'disp', 'speed')):
                axs[i, j].plot(t, r[k], **kw)
                if r['cut']:
                    axs[i, j].plot(t[-1], r[k][-1], 'x', color='#c0392b', ms=9, mew=2)
            if not s['fell'] and math.isfinite(s['t_tilt']) and s['t_tilt'] <= zoom:
                axs[i, 0].plot(s['t_tilt'], np.interp(s['t_tilt'], t, r['tilt']), '^', color=c, ms=9,
                               mec='k', mew=0.7)
        # summary text per row
        up = [r['s'] for r in rr if not r['s']['fell']]
        if up:
            txt0 = (f"max {np.mean([u['tilt_max_deg'] for u in up]):.1f}°  "
                    f"t_tilt {np.nanmean([u['t_tilt'] for u in up]):.2f} s")
            txt1 = f"max {np.mean([u['disp_max_cm'] for u in up]):.1f} cm"
            txt2 = f"peak {np.mean([u['speed_max'] for u in up]):.2f} m/s"
            if len(rr) > 1:
                txt0 = 'mean of survivors: ' + txt0
        else:
            txt0 = txt1 = txt2 = ''
        if n_fell:
            txt0 = (txt0 + '\n' if txt0 else '') + f'FELL {n_fell}/{len(rr)}'
        for j, txt in enumerate((txt0, txt1, txt2)):
            if txt:
                axs[i, j].text(0.99, 0.95, txt, transform=axs[i, j].transAxes, ha='right', va='top',
                               fontsize=9, color='#c0392b' if (j == 0 and n_fell and not up) else '0.15',
                               bbox=dict(fc='white', ec='0.8', alpha=0.85, boxstyle='round,pad=0.25'))
        axs[i, 0].axhspan(-a.tilt_rec, a.tilt_rec, color='#2e9d5b', alpha=0.15, lw=0)
        axs[i, 0].axhline(0, color='0.5', lw=0.6)
        axs[i, 0].set_ylim(-ylim_tilt, ylim_tilt)
        axs[i, 1].axhspan(0, 100 * a.pos_tol, color='#2e9d5b', alpha=0.15, lw=0)
        axs[i, 1].set_ylim(0, ylim_disp)
        axs[i, 2].axhline(a.speed_ss, color='#2e9d5b', ls='--', lw=1)
        axs[i, 2].set_ylim(0, ylim_speed)
        axs[i, 0].set_ylabel(f'{F:.0f} N', fontsize=13, fontweight='bold', color=c, rotation=0,
                             ha='right', va='center', labelpad=12)
        for j in range(3):
            style(axs[i, j])
    axs[0, 0].set_xlim(-0.2, zoom)
    axs[0, 0].set_title(f'tilt along push [deg]  (band ±{a.tilt_rec:g}°, ▲ = t_tilt)')
    axs[0, 1].set_title(f'distance from pre-push point [cm]  (band {100 * a.pos_tol:g} cm)')
    axs[0, 2].set_title(f'ball speed [m/s]  (-- {a.speed_ss:g} m/s)')
    for j in range(3):
        axs[-1, j].set_xlabel('time since push [s]')
    fig.suptitle(f'Push response, first {zoom:g} s — one row per force (red dashed, x = fell)\n{title_tail}',
                 fontsize=12)
    f1 = os.path.join(out_dir, 'push_response.png')
    fig.savefig(f1, dpi=120)

    # ---------- figure 2: metrics vs force
    fig2, axs = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
    up = np.array([not s['fell'] for s in st])
    F = forces
    def col(k):
        return np.array([s[k] for s in st], dtype=float)
    ax = axs[0, 0]
    ax.plot(F[up], col('t_tilt')[up], '^-', color='#2e9d5b', lw=2, label=f'tilt back within ±{a.tilt_rec:g}°')
    ax.plot(F[up], col('t_balance')[up], 'o-', color='#2a6fdb', label='at rest (tilt + speed steady)')
    ax.plot(F[up], col('t_return')[up], 's-', color='#e07b39', label=f'back within {a.pos_tol * 100:.0f} cm')
    if (~up).any():
        ax.plot(F[~up], np.zeros((~up).sum()), 'x', color='#c0392b', ms=10, mew=2.5, label='fell')
    ax.set_title('Recovery time'); ax.set_xlabel('push force [N]'); ax.set_ylabel('time [s]')
    ax.legend(fontsize=8); ax.grid(alpha=0.3)

    ax = axs[0, 1]
    ax.bar(F, col('tilt_max_deg'), width=(fmax - fmin) / max(1, len(set(F))) * 0.7,
           color=[color(f) if u else '#c0392b' for f, u in zip(F, up)])
    ax.axhline(a.fall_deg, color='#c0392b', ls='--', lw=1, label=f'fall limit {a.fall_deg:.0f}°')
    ax.set_ylim(0, a.fall_deg * 1.6)
    ax.set_title('Max tilt'); ax.set_xlabel('push force [N]'); ax.set_ylabel('deg'); ax.legend(fontsize=8)
    ax.grid(alpha=0.3, axis='y')

    ax = axs[1, 0]
    ax.plot(F[up], col('disp_max_cm')[up], 'o-', color='#8e5ad8', label='max displacement')
    ax.plot(F[up], col('final_offset_cm')[up], 's-', color='#2e9d5b', label='final offset (true)')
    ax.plot(F[up], col('final_offset_odom_cm')[up], 'd--', color='#2a6fdb', label='final offset (odometry)')
    ax.axhline(a.pos_tol * 100, color='0.4', ls='--', lw=1, label='tolerance')
    ax.set_title('Displacement from pre-push point'); ax.set_xlabel('push force [N]'); ax.set_ylabel('cm')
    ax.legend(fontsize=8); ax.grid(alpha=0.3)

    ax = axs[1, 1]
    ax.plot(col('impulse')[up], col('speed_max')[up], 'o-', color='#2a6fdb', label='stayed up')
    if (~up).any():
        ax.plot(col('impulse')[~up], col('speed_max')[~up], 'x', color='#c0392b', ms=9, mew=2.5, label='fell')
    ax.set_title('Peak ball speed vs impulse'); ax.set_xlabel('impulse F·Δt [N s]'); ax.set_ylabel('m/s')
    ax.legend(fontsize=8); ax.grid(alpha=0.3)
    fig2.suptitle('Push recovery vs force level')
    f2 = os.path.join(out_dir, 'push_metrics.png')
    fig2.savefig(f2, dpi=130)

    # ---------- summary
    keys = ['level', 'rep', 'force', 'impulse', 'fell', 't_tilt', 't_balance', 't_return', 'tilt_max_deg',
            'disp_max_cm', 'final_offset_cm', 'final_offset_odom_cm', 'yaw_change_deg', 'speed_max']
    lines = ['  '.join(f'{k:>15}' for k in keys)]
    for s in st:
        lines.append('  '.join(f'{s[k]:>15.3f}' if isinstance(s[k], float) else f'{str(s[k]):>15}' for k in keys))
    ok = [s for s in st if not s['fell']]
    lines.append('')
    lines.append(f'stayed up: {len(ok)}/{len(st)} pushes'
                 + (f', largest force survived {max(s["force"] for s in ok):.0f} N' if ok else ''))
    fallen = [s for s in st if s['fell']]
    if fallen:
        lines.append(f'smallest force that knocked it over: {min(s["force"] for s in fallen):.0f} N')
    lines.append(f't_tilt = tilt stays within ±{a.tilt_rec}° from then on (balance recovered)')
    lines.append(f't_balance: at rest = tilt < {a.tilt_ss}° and ball speed < {a.speed_ss} m/s; '
                 f'return = also within {a.pos_tol * 100:.0f} cm of the pre-push point')
    txt = '\n'.join(lines)
    with open(os.path.join(out_dir, 'summary.txt'), 'w') as f:
        f.write(txt + '\n')
    print(txt)
    print(f'\nplots: {f1}\n       {f2}')
    if show:
        plt.show()


# ====================================================================== main
def main():
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv)[1:]
    except ImportError:
        argv = sys.argv[1:]
    p = argparse.ArgumentParser(description='Push-recovery test for the ballbot sim')
    p.add_argument('--fmin', type=float, default=10.0, help='smallest force [N]')
    p.add_argument('--fmax', type=float, default=80.0, help='largest force [N]')
    p.add_argument('--levels', type=int, default=8, help='number of force levels')
    p.add_argument('--duration', type=float, default=0.01, help='push pulse length [s] (sim time)')
    p.add_argument('--dir', type=float, default=0.0, help='push direction in the world XY plane [deg], 0 = +x')
    p.add_argument('--repeats', type=int, default=1, help='pushes per level')
    p.add_argument('--window', type=float, default=12.0, help='recording time after the push [s]')
    p.add_argument('--pre', type=float, default=0.5, help='recording time before the push [s]')
    p.add_argument('--tilt-ss', type=float, default=0.5, help='steady state: tilt below this [deg]')
    p.add_argument('--tilt-rec', type=float, default=1.0, help='balance recovered: tilt stays below this [deg]')
    p.add_argument('--speed-ss', type=float, default=0.01, help='steady state: ball speed below this [m/s]')
    p.add_argument('--pos-tol', type=float, default=0.02, help='return: within this of the pre-push point [m]')
    p.add_argument('--hold', type=float, default=3.0, help='steady for this long before pushing [s]')
    p.add_argument('--fall-deg', type=float, default=20.0,
                   help='fallen above this tilt; with --launch also gui_bridge tilt_limit_deg (auto E-stop)')
    p.add_argument('--out', default=None, help='output folder (default ./test_results/push_test/<date>)')
    p.add_argument('--gz-world', default='empty')
    p.add_argument('--model', default='ballbot')
    p.add_argument('--link', default='base_link', help='link pushed (body_link is merged into base_link)')
    p.add_argument('--ball-name', default='ball')
    p.add_argument('--r-K', dest='r_K', type=float, default=0.08998)
    p.add_argument('--launch', action='store_true',
                   help='start gazebo_gui.launch.py itself and restart it after every fall '
                        '(do not run another sim at the same time)')
    p.add_argument('--keep-sim', action='store_true', help='with --launch: leave the sim running at the end')
    p.add_argument('--plot', metavar='CSV', help='only plot an existing log.csv')
    p.add_argument('--show', action='store_true', help='open plot windows')
    a = p.parse_args(argv)

    if a.plot:
        plot(a.plot, a, a.show)
        return
    if a.out is None:
        a.out = os.path.abspath(os.path.join('test_results', 'push_test', time.strftime('%Y%m%d_%H%M%S')))
    path = run_test(a)
    if path:
        plot(path, a, a.show)
    sys.stdout.flush()
    os._exit(0)   # gz.transport threads abort the interpreter at normal exit


if __name__ == '__main__':
    main()
