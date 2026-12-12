#!/usr/bin/env python3
"""Save the current Gazebo camera view as the starting view.

Run while Gazebo is open, after moving the camera where you want it:
    python3 src/ballbot_control/scripts/save_camera_pose.py

It reads /gui/camera/pose and writes it into <camera_pose> of config/gz_gui.config
(the file gazebo_sim.launch.py / gazebo_gui.launch.py pass to Gazebo with --gui-config).
Rebuild ballbot_control afterwards, or launch with gui_config:=<path to that file>.
"""
import math
import os
import re
import subprocess
import sys

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'gz_gui.config')


def main():
    try:
        out = subprocess.run(['gz', 'topic', '-e', '-t', '/gui/camera/pose', '-n', '1'],
                             capture_output=True, text=True, timeout=5).stdout
    except subprocess.TimeoutExpired:
        out = ''
    if not out:
        sys.exit('no camera pose received: is Gazebo (with its GUI) running?')

    def block(name):
        m = re.search(name + r'\s*\{([^}]*)\}', out)
        vals = dict(re.findall(r'(\w+):\s*(-?[\d.eE+-]+)', m.group(1))) if m else {}
        return vals

    p, q = block('position'), block('orientation')
    px, py, pz = (float(p.get(k, 0.0)) for k in 'xyz')
    qx, qy, qz = (float(q.get(k, 0.0)) for k in 'xyz')
    qw = float(q.get('w', 1.0))
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    pose = f'{px:.3f} {py:.3f} {pz:.3f} {roll:.3f} {pitch:.3f} {yaw:.3f}'

    path = os.path.normpath(CONFIG)
    with open(path) as f:
        text = f.read()
    new, n = re.subn(r'<camera_pose>[^<]*</camera_pose>', f'<camera_pose>{pose}</camera_pose>', text, count=1)
    if n == 0:
        sys.exit(f'no <camera_pose> found in {path}')
    with open(path, 'w') as f:
        f.write(new)
    print(f'saved <camera_pose>{pose}</camera_pose>\n  -> {path}')
    print('rebuild to use it: colcon build --packages-select ballbot_control')


if __name__ == '__main__':
    main()
