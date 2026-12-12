#!/usr/bin/env python3
"""
Generate the ballbot data-flow diagram as hand-placed SVG (tight grid layout, orthogonal arrows).

  python3 make_diagrams.py          -> dataflow.svg (+ dataflow.png if google-chrome is installed)

Edit the node / edge tables below and re-run.
"""
import os
import shutil
import subprocess
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = "'Noto Sans', 'DejaVu Sans', Arial, sans-serif"
MONO = "'Noto Sans Mono', 'DejaVu Sans Mono', monospace"

# group colours: (fill, stroke)
COL = {
    'input':  ('#dff1df', '#3c8d3c'),
    'ctrl':   ('#dbe6f7', '#2f5fa8'),
    'safety': ('#f8dcd7', '#b5483a'),
    'sim':    ('#ebebeb', '#666666'),
    'desc':   ('#f6ecd5', '#a7781c'),
    'ext':    ('#ffffff', '#999999'),
}
EDGE = {'ctrl': '#2f5fa8', 'cmd': '#3c8d3c', 'safe': '#b5483a', 'sim': '#666666', 'hw': '#999999'}


class Svg:
    def __init__(self, w, h):
        self.w, self.h, self.out = w, h, []
        self.defs = set()

    def add(self, s):
        self.out.append(s)

    def marker(self, color):
        mid = 'a' + color.strip('#')
        if mid not in self.defs:
            self.defs.add(mid)
            self.out.insert(0, f'<defs><marker id="{mid}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
                               f'markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" '
                               f'fill="{color}"/></marker></defs>')
        return mid

    def text(self, x, y, s, size=11, weight='normal', color='#222', anchor='middle', font=FONT, bg=False):
        lines = s.split('\n')
        for i, ln in enumerate(lines):
            yy = y + i * (size + 2)
            if bg:
                w = len(ln) * size * 0.6 + 4
                x0 = x - w / 2 if anchor == 'middle' else (x - 2 if anchor == 'start' else x - w + 2)
                self.add(f'<rect x="{x0:.1f}" y="{yy - size + 1:.1f}" width="{w:.1f}" height="{size + 3}" fill="white" opacity="0.92"/>')
            self.add(f'<text x="{x:.1f}" y="{yy:.1f}" font-family="{font}" font-size="{size}" font-weight="{weight}" '
                     f'fill="{color}" text-anchor="{anchor}">{escape(ln)}</text>')

    def box(self, x, y, w, h, title, sub='', group='ctrl', dash=None, shape='rect'):
        fill, stroke = COL[group]
        da = f' stroke-dasharray="{dash}"' if dash else ''
        if shape == 'cyl':
            e = 7
            self.add(f'<path d="M{x},{y + e} v{h - 2 * e} a{w / 2},{e} 0 0 0 {w},0 v{-(h - 2 * e)}" fill="{fill}" stroke="{stroke}" stroke-width="1.3"/>')
            self.add(f'<ellipse cx="{x + w / 2}" cy="{y + e}" rx="{w / 2}" ry="{e}" fill="{fill}" stroke="{stroke}" stroke-width="1.3"/>')
        else:
            self.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{stroke}" stroke-width="1.3"{da}/>')
        n = sub.count('\n') + 1 if sub else 0
        ty = y + h / 2 - (n * 12) / 2 + 4 + (3 if shape == 'cyl' else 0)
        self.text(x + w / 2, ty, title, 12.5, 'bold')
        if sub:
            self.text(x + w / 2, ty + 14, sub, 10, color='#444')

    def path(self, pts, color, dash=None, width=1.4, both=False, arrow=True):
        m = self.marker(color)
        d = 'M' + ' L'.join(f'{x:.1f},{y:.1f}' for x, y in pts)
        da = f' stroke-dasharray="{dash}"' if dash else ''
        me = f' marker-end="url(#{m})"' if arrow else ''
        ms = f' marker-start="url(#{m})"' if both else ''
        self.add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round"{da}{me}{ms}/>')

    def save(self, name):
        body = '\n'.join(self.out)
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
               f'viewBox="0 0 {self.w} {self.h}">\n<rect width="100%" height="100%" fill="white"/>\n{body}\n</svg>\n')
        p = os.path.join(HERE, name)
        with open(p, 'w') as f:
            f.write(svg)
        return p


# =====================================================================================  data flow
def dataflow():
    W, H, GX, GY, X0, Y0 = 200, 58, 150, 44, 16, 48
    X = lambda c: X0 + c * (W + GX)
    Y = lambda r: Y0 + r * (H + GY)
    cx = lambda c: X(c) + W / 2
    cy = lambda r: Y(r) + H / 2
    s = Svg(X(3) + W + 16, Y(4) + H + 40)
    s.text(X0, 28, 'ballbot_control — data flow', 18, 'bold', anchor='start')
    s.text(X0 + 290, 28, 'arrow label = topic   ·   200 Hz control loop in blue', 11, color='#666', anchor='start')

    D = '6,4'
    # nodes ------------------------------------------------------------------------------------
    s.box(X(0), Y(0), W, H, 'Web GUI', 'ballbot_console.html', 'ext')
    s.box(X(1), Y(0), W, H, 'command_interface', 'keyboard  W A S D Q E', 'input')
    s.box(X(0), Y(1), W, H, 'rosbridge_websocket', 'ws://localhost:9090', 'input', D)
    s.box(X(1), Y(1), W, H, 'cmd_vel_mux', '', 'input')
    s.box(X(0), Y(2), W, H, 'gui_bridge', 'state machine · m ↔ rad\ngoal control · E-stop', 'input', D)
    s.box(X(1), Y(2), W, H, 'lqr_controller', '3 planar DLQR\npitch · roll · yaw', 'ctrl')
    s.box(X(2), Y(2), W, H, 'wheel_allocation', 'torques → 3 wheels\nclip ±2.5 N·m', 'ctrl')
    s.box(X(3), Y(2), W, H, 'wheel_effort_controller', 'ros2_control · effort', 'sim')
    s.box(X(0), Y(3), W, H, 'safety_supervisor', 'tilt > 40° → off\ntilt < 10° → on', 'safety', D)
    s.box(X(2), Y(3), W, H, 'MCU (real robot)', 'not used in sim', 'ext', '2,3')
    s.box(X(3), Y(3), W, H, 'Gazebo physics', 'ballbot + ball · IMU', 'sim', shape='cyl')
    s.box(X(1), Y(4), W, H, 'state_estimator', 'IMU + wheel FK\n→ 10-state vector', 'ctrl')
    s.box(X(2), Y(4), W, H, 'ros_gz_bridge', '/clock · /imu/data', 'sim')
    s.box(X(3), Y(4), W, H, 'joint_state_broadcaster', 'ros2_control', 'sim')

    # launch-file note (c0, r4)
    lx, ly = X(0), Y(4)
    s.add(f'<rect x="{lx}" y="{ly - 6}" width="{W}" height="{H + 12}" rx="8" fill="#fafafa" stroke="#bbb"/>')
    s.text(lx + 10, ly + 10, 'dashed box = only in one launch:', 10, 'bold', anchor='start')
    s.text(lx + 10, ly + 25, 'gazebo_sim: + safety_supervisor', 10, anchor='start')
    s.text(lx + 10, ly + 39, 'gazebo_gui: + rosbridge, gui_bridge', 10, anchor='start')

    # legend (c2..c3, r0..r1)
    gx, gy, gw, gh = X(2), Y(0), X(3) + W - X(2), Y(1) + H - Y(0)
    s.add(f'<rect x="{gx}" y="{gy}" width="{gw}" height="{gh}" rx="8" fill="#fafafa" stroke="#bbb"/>')
    s.text(gx + 14, gy + 22, 'Legend', 12.5, 'bold', anchor='start')
    rows = [('ctrl', 'feedback / control loop'), ('cmd', 'velocity commands'),
            ('safe', 'motor enable / safety'), ('sim', 'Gazebo internal')]
    for i, (k, t) in enumerate(rows):
        yy = gy + 46 + i * 22
        s.path([(gx + 14, yy - 4), (gx + 54, yy - 4)], EDGE[k])
        s.text(gx + 62, yy, t, 11, anchor='start')
    boxes = [('ctrl', 'estimation / control'), ('input', 'command input'), ('safety', 'safety'), ('sim', 'sim / ros2_control')]
    for i, (k, t) in enumerate(boxes):
        yy = gy + 46 + i * 22
        f, st = COL[k]
        s.add(f'<rect x="{gx + 290}" y="{yy - 13}" width="26" height="16" rx="4" fill="{f}" stroke="{st}"/>')
        s.text(gx + 324, yy, t, 11, anchor='start')
    s.text(gx + 14, gy + gh - 10, '⚠ do not run command_interface together with the web GUI (both publish /cmd_vel_gui)',
           10, color='#8a5a00', anchor='start')

    # edges ------------------------------------------------------------------------------------
    C, G, R, S, Hh = EDGE['ctrl'], EDGE['cmd'], EDGE['safe'], EDGE['sim'], EDGE['hw']
    # input
    s.path([(cx(0), Y(0) + H), (cx(0), Y(1))], G, D, both=True)
    s.text(cx(0) + 6, Y(0) + H + 26, 'websocket JSON', 9.5, font=MONO, anchor='start', color=G)
    s.path([(X(0) + 60, Y(1) + H), (X(0) + 60, Y(2))], G, D)
    s.path([(X(0) + 140, Y(2)), (X(0) + 140, Y(1) + H)], G, D)
    s.text(X(0) + W + 6, Y(1) + H - 8,
           '↓ /goal_pose\n↓ /ballbot/command\n↓ /ballbot/estop\n↑ /ballbot/mode\n↑ /ballbot/pose', 9.5, font=MONO, anchor='start', color=G)
    s.path([(cx(1), Y(0) + H), (cx(1), Y(1))], G)
    s.text(cx(1) + 6, Y(0) + H + 26, '/cmd_vel_gui', 9.5, font=MONO, anchor='start', color=G)
    gbx = X(1) - 22
    s.path([(X(0) + W, Y(2) + 12), (gbx, Y(2) + 12), (gbx, Y(1) + 42), (X(1), Y(1) + 42)], G, D)
    s.text(gbx - 4, Y(1) + 36, '/cmd_vel_gui', 9.5, font=MONO, anchor='end', color=G)
    s.path([(cx(1), Y(1) + H), (cx(1), Y(2))], G, width=1.8)
    s.text(cx(1) + 6, Y(1) + H + 26, '/cmd_vel', 9.5, font=MONO, anchor='start', color=G)
    # gui_bridge -> lqr motor enable
    s.path([(X(0) + W, cy(2) + 4), (X(1), cy(2) + 4)], R, D)
    s.text(X(0) + W + 54, cy(2) + 20, '/motor_enable', 9.5, font=MONO, anchor='start', color=R)
    # control loop
    s.path([(X(1) + W, cy(2)), (X(2), cy(2))], C, width=2)
    s.text((X(1) + W + X(2)) / 2, cy(2) - 18, '/virtual_accel_cmd\n(Tx, Ty, Tz)', 9.5, font=MONO, color=C)
    s.path([(X(2) + W, cy(2)), (X(3), cy(2))], C, width=2)
    s.text((X(2) + W + X(3)) / 2, cy(2) - 18, '/wheel_effort_\ncontroller/commands', 9.5, font=MONO, color=C)
    s.text((X(2) + W + X(3)) / 2, cy(2) + 18, '[N·m] × 3', 9.5, font=MONO, color=C)
    s.path([(cx(2), Y(2) + H), (cx(2), Y(3))], Hh, '2,3')
    s.text(cx(2) + 6, Y(2) + H + 26, '/wheel_cmd', 9.5, font=MONO, anchor='start', color=Hh)
    s.path([(cx(3), Y(2) + H), (cx(3), Y(3))], S, width=2)
    s.path([(cx(3), Y(3) + H), (cx(3), Y(4))], S)
    s.path([(X(3) + 30, Y(3) + H - 2), (X(3) + 30, Y(3) + H + 20), (cx(2), Y(3) + H + 20), (cx(2), Y(4))], S)
    s.path([(X(2), cy(4) - 8), (X(1) + W, cy(4) - 8)], C)
    s.text((X(1) + W + X(2)) / 2, cy(4) - 14, '/imu/data', 9.5, font=MONO, color=C)
    jy = Y(4) + H + 16
    s.path([(cx(3), Y(4) + H), (cx(3), jy), (X(1) + W + 40, jy), (X(1) + W + 40, cy(4) + 14), (X(1) + W, cy(4) + 14)], C)
    s.text(X(2) + W + 20, jy - 4, '/joint_states', 9.5, font=MONO, color=C)
    # est -> lqr (through the empty c1/r3 cell)
    s.path([(cx(1) + 30, Y(4)), (cx(1) + 30, Y(2) + H)], C, width=2)
    s.text(cx(1) + 36, Y(3) + 20, '/ballbot/state\nFloat64MultiArray[10]', 9.5, font=MONO, anchor='start', color=C)
    # safety
    s.path([(X(0) + W, cy(3) - 6), (X(1) + 30, cy(3) - 6), (X(1) + 30, Y(2) + H)], R, D)
    s.text(X(1) + 36, cy(3) + 10, '/motor_enable', 9.5, font=MONO, anchor='start', color=R)
    sy = Y(4) + H + 30
    s.path([(cx(2) + 40, Y(4) + H), (cx(2) + 40, sy), (X(0) + W + 22, sy), (X(0) + W + 22, cy(3) + 12), (X(0) + W, cy(3) + 12)], R, D)
    s.text(X(1) + W - 20, sy - 4, '/imu/data', 9.5, font=MONO, color=R)
    # est -> gui_bridge
    ex = X(0) + W + 48
    s.path([(X(1), cy(4)), (ex, cy(4)), (ex, Y(2) + H - 8), (X(0) + W, Y(2) + H - 8)], C, D)
    s.text(ex + 6, cy(4) - 8, '/ballbot/state', 9.5, font=MONO, anchor='start', color=C)
    return s.save('dataflow.svg'), s.w, s.h


# =====================================================================================  ROS architecture
# node box = coloured card: name + description, then white Publisher / Subscriber / ... sections
ARCH_COL = {
    'sim':   ('#fbd5d8', '#d9737d'),   # Gazebo / hardware side
    'ctrl':  ('#d8f3dc', '#5aaa68'),   # estimation / control / safety
    'iface': ('#dde2fa', '#6f7fd0'),   # user interface / tools
    'none':  ('#ffffff', '#999999'),   # not in the repo yet
}
THAI = "'Noto Sans', 'Noto Sans Thai', 'DejaVu Sans', sans-serif"
LINE, SEC_T, PAD, DLINE = 15, 20, 10, 15


def head_h(desc):
    return 30 + DLINE * (desc.count('\n') + 1) + 6


def node_h(desc, sections):
    return head_h(desc) + sum(SEC_T + LINE * len(items) + 10 + 8 for _, items in sections) + PAD - 8


class N:
    """placed node box: x, y, w, h + edge helpers"""
    def __init__(self, x, y, w, h):
        self.x, self.y, self.w, self.h = x, y, w, h
        self.r, self.b, self.cx = x + w, y + h, x + w / 2


def arch_node(s, x, y, w, name, desc, sections, group, dash=None):
    fill, stroke = ARCH_COL[group]
    h = node_h(desc, sections)
    da = f' stroke-dasharray="{dash}"' if dash else ''
    s.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{fill}" stroke="{stroke}" stroke-width="1.4"{da}/>')
    s.text(x + 10, y + 19, name, 13, 'bold', anchor='start', font=MONO)
    for i, ln in enumerate(desc.split('\n')):
        s.text(x + 10, y + 37 + i * DLINE, ln, 10.5, color='#444', anchor='start', font=THAI)
    yy = y + head_h(desc)
    for title, items in sections:
        s.text(x + 10, yy + 14, title, 11, 'bold', anchor='start', font=THAI)
        ih = LINE * len(items) + 10
        s.add(f'<rect x="{x + 10}" y="{yy + SEC_T}" width="{w - 20}" height="{ih}" rx="3" fill="white" stroke="#ccc"/>')
        for i, it in enumerate(items):
            s.text(x + 18, yy + SEC_T + 17 + i * LINE, it, 11, anchor='start', font=MONO)
        yy += SEC_T + ih + 8
    return N(x, y, w, h)


def lbl(s, x, y, t, anchor='middle', color='#111'):
    s.text(x, y, t, 11, 'bold', color, anchor, MONO, bg=True)


def note(s, x, y, t, anchor='start'):
    s.text(x, y, t, 9.5, color='#555', anchor=anchor, font=THAI)


def ros_architecture():
    W, GAP = 310, 150
    C1, C2, C3, C4 = (40 + i * (W + GAP) for i in range(4))   # column x
    TOP, VG = 80, 80                                          # first row y, vertical gap
    K, D, GR = '#222', '6,4', '#888'
    s = Svg(C4 + W + 40, 2000)
    s.text(C1, 34, 'Ballbot — ROS 2 architecture', 18, 'bold', anchor='start')
    s.text(C1, 54, 'node / topic ตามโค้ดปัจจุบันใน ballbot_control  ·  ros2 launch ballbot_control gazebo_gui.launch.py',
           11, color='#666', anchor='start', font=THAI)

    # ---------------------------------------------------------------- column 4: RViz, rsp, Gazebo, wheel_allocation
    rviz = arch_node(s, C4, TOP, W, 'RViz (เปิดเองเมื่อต้องการ)', 'แสดงโมเดล 3 มิติของหุ่น ล้อหมุนตามของจริง\nไม่ได้รันใน gazebo_sim / gazebo_gui', [
        ('Subscriber', ['/robot_description', '/tf', '/tf_static'])], 'none', D)
    rsp = arch_node(s, C4, rviz.b + VG, W, 'robot_state_publisher', 'อ่าน URDF กับสถานะล้อ แล้วคำนวณ TF ของ\nแต่ละชิ้นส่วน และแจก URDF ให้ Gazebo / RViz', [
        ('Publisher', ['/tf', '/tf_static', '/robot_description']),
        ('Subscriber', ['/joint_states'])], 'iface')
    gz = arch_node(s, C4, rsp.b + VG + 10, W, 'Gazebo sim + ros2_control', 'จำลองฟิสิกส์ของหุ่นและลูกบอล\n• ส่งค่า IMU และสถานะล้อออกมา\n• รับแรงบิดล้อไปขับล้อ\n• สร้างหุ่นจาก /robot_description ตอนเริ่ม', [
        ('Publisher', ['/imu/data', '/joint_states', '/clock']),
        ('Subscriber', ['/wheel_effort_controller/commands', '/robot_description (ตอน spawn)'])], 'sim')
    wa = arch_node(s, C4, gz.b + VG + 20, W, 'wheel_allocation', 'แปลงแรงบิด Tx, Ty, Tz เป็นแรงบิดล้อ omni\nทั้ง 3 ล้อ จำกัดไม่เกิน ±2.5 N·m', [
        ('Publisher', ['/wheel_effort_controller/commands', '/wheel_cmd']),
        ('Subscriber', ['/virtual_accel_cmd'])], 'ctrl')

    # ---------------------------------------------------------------- column 3: safety, state_estimator, lqr
    ss = arch_node(s, C3, rsp.y + 20, W, 'safety_supervisor', 'ตัดมอเตอร์เมื่อหุ่นเอียงเกิน 40°\nและเปิดคืนเมื่อเอียงน้อยกว่า 10°  (เฉพาะ gazebo_sim)', [
        ('Publisher', ['/motor_enable']),
        ('Subscriber', ['/imu/data'])], 'ctrl', D)
    se = arch_node(s, C3, gz.y + 20, W, 'state_estimator', 'รวมค่า IMU กับมุมล้อ แล้วคำนวณ state 10 ค่า\n(มุมเอียง ความเร็ว ตำแหน่งลูกบอล) ส่งออก 200 Hz', [
        ('Publisher', ['/ballbot/state', '/odom']),
        ('Subscriber', ['/imu/data', '/joint_states'])], 'ctrl')
    lqr = arch_node(s, C3, wa.y - 10, W, 'lqr_controller', 'ใช้ LQR คำนวณแรงบิด Tx, Ty, Tz ให้หุ่น\nทรงตัวและวิ่งตามความเร็วที่สั่ง (200 Hz)', [
        ('Publisher', ['/virtual_accel_cmd']),
        ('Subscriber', ['/ballbot/state', '/cmd_vel', '/motor_enable'])], 'ctrl')

    # ---------------------------------------------------------------- column 2: gui_bridge, cmd_vel_mux
    gb = arch_node(s, C2, rsp.y, W, 'gui_bridge', 'ตัวกลางระหว่าง Web GUI กับระบบควบคุม\n• โหมด IDLE / ARMED / BALANCING / MOVING / ESTOP\n• แปลงจุดหมายเป็นความเร็ว\n• E-stop เองเมื่อเอียง > 20° หรือ state ขาดหาย', [
        ('Publisher', ['/cmd_vel_gui', '/motor_enable', '/ballbot/mode', '/ballbot/pose']),
        ('Subscriber', ['/ballbot/state', '/goal_pose', '/ballbot/command', '/ballbot/estop']),
        ('gz service (reset ใน sim)', ['/world/empty/set_pose'])], 'iface', D)
    mux = arch_node(s, C2, lqr.y + 30, W, 'cmd_vel_mux', 'รับคำสั่งความเร็วจากผู้ใช้ (/cmd_vel_gui)\nแล้วส่งต่อให้ LQR (/cmd_vel)', [
        ('Publisher', ['/cmd_vel']),
        ('Subscriber', ['/cmd_vel_gui'])], 'iface')

    # ---------------------------------------------------------------- column 1: Web GUI, rosbridge, command_interface
    web = arch_node(s, C1, TOP + 40, W, 'Web GUI', 'หน้าเว็บสั่งหุ่น: คลิกบนแผนที่ให้หุ่นวิ่งไปจุดนั้น\nมีปุ่ม E-stop แสดงตำแหน่งกับสถานะของหุ่น', [
        ('Publisher', ['/goal_pose', '/ballbot/command', '/ballbot/estop']),
        ('Subscriber', ['/ballbot/mode', '/ballbot/pose'])], 'iface')
    rb = arch_node(s, C1, gb.y + 130, W, 'rosbridge_websocket', 'แปลง ROS topic ↔ WebSocket JSON\nให้หน้าเว็บคุยกับ ROS ได้  (เฉพาะ gazebo_gui)', [
        ('Server', ['ws://localhost:9090'])], 'iface', D)
    ci = arch_node(s, C1, mux.y, W, 'command_interface', 'สั่งหุ่นด้วยคีย์บอร์ด (รันเองใน terminal)', [
        ('Publisher', ['/cmd_vel_gui']),
        ('Input (คีย์บอร์ด)', ['W A S D  Q E  Space'])], 'iface')

    # ---------------------------------------------------------------- edges
    bx = C2 + W + 20                                # x of the grey /motor_enable bus
    def hx(a, b, y, label, dy=-8, **kw):            # horizontal arrow a -> b at height y
        x0, x1 = (a.r, b.x) if a.x < b.x else (a.x, b.r)
        s.path([(x0, y), (x1, y)], K, **kw)
        lbl(s, (x0 + x1) / 2, y + dy, label)

    def vx(a, b, x, label, lx=8, ly=None, **kw):     # vertical arrow a -> b at x
        y0, y1 = (a.b, b.y) if a.y < b.y else (a.y, b.b)
        s.path([(x, y0), (x, y1)], K, **kw)
        lbl(s, x + lx, (y0 + y1) / 2 + 4 if ly is None else ly, label, 'start' if lx >= 0 else 'end')

    # column 4
    vx(rsp, rviz, C4 + 150, '/tf\n/tf_static\n/robot_description', ly=rviz.b + 22, dash=D)
    vx(gz, rsp, C4 + 90, '/joint_states', lx=-8, ly=gz.y - 22)
    vx(rsp, gz, C4 + 230, '/robot_description', lx=-8, ly=rsp.b + 26)
    vx(wa, gz, C4 + 150, '/wheel_effort_controller/\ncommands', ly=gz.b + 32, width=1.8)
    # /wheel_cmd stub (real robot)
    s.path([(C4 + 60, wa.b), (C4 + 60, wa.b + 28)], K, D)
    lbl(s, C4 + 68, wa.b + 20, '/wheel_cmd', 'start')
    note(s, C4 + 150, wa.b + 20, '→ MCU หุ่นจริง (ยังไม่มีใน repo)')
    # Gazebo -> safety_supervisor, state_estimator
    y = ss.y + ss.h - 30
    gx = C3 + W + 60
    s.path([(gz.x, gz.y + 50), (gx, gz.y + 50), (gx, y), (ss.r, y)], K)
    lbl(s, gx + 6, (gz.y + 50 + y) / 2, '/imu/data', 'start')
    y = se.b - 45
    s.path([(gz.x, y), (se.r, y)], K, width=1.8)
    lbl(s, (gz.x + se.r) / 2 - 15, y - 22, '/imu/data\n/joint_states')
    # state_estimator -> lqr, -> gui_bridge
    vx(se, lqr, C3 + 230, '/ballbot/state', width=1.8)
    y, ex = se.y + 60, C2 + 260                     # gui_bridge ends above state_estimator: elbow up into its bottom
    s.path([(se.x, y), (ex, y), (ex, gb.b)], K)
    lbl(s, (se.x + bx) / 2, y - 8, '/ballbot/state')
    # /odom stub
    y = se.y + 95
    s.path([(se.x, y), (se.x - 30, y)], K, D, arrow=False)
    note(s, se.x - 34, y - 2, '/odom → Web GUI', 'end')
    note(s, se.x - 34, y + 11, '(เลือกใช้ได้)', 'end')
    # lqr -> wheel_allocation
    hx(lqr, wa, lqr.y + 60, '/virtual_accel_cmd', width=1.8)
    # /motor_enable bus: gui_bridge + safety_supervisor -> lqr (grey)
    yg, ys = gb.y + 40, ss.y + 40
    s.path([(gb.r, yg), (bx, yg)], GR, D, width=1.6, arrow=False)
    s.path([(ss.x, ys), (bx, ys)], GR, D, width=1.6, arrow=False)
    s.add(f'<circle cx="{bx}" cy="{ys}" r="3.5" fill="{GR}"/>')
    yl = lqr.b - 30
    s.path([(bx, yg), (bx, yl), (lqr.x, yl)], GR, D, width=1.6)
    ym = mux.y - 90
    lbl(s, bx - 8, ym, '/motor_enable', 'end', GR)
    note(s, bx - 8, ym + 16, 'gazebo_sim: safety_supervisor', 'end')
    note(s, bx - 8, ym + 30, 'gazebo_gui: gui_bridge', 'end')
    # gui_bridge -> cmd_vel_mux, mux -> lqr, command_interface -> mux
    vx(gb, mux, C2 + 150, '/cmd_vel_gui')
    hx(mux, lqr, mux.y + 75, '/cmd_vel', width=1.8)
    hx(ci, mux, ci.y + 50, '/cmd_vel_gui')
    # gui_bridge <-> rosbridge
    y1, y2 = rb.y + 25, rb.y + 75
    hx(rb, gb, y1, '/goal_pose\n/ballbot/command\n/ballbot/estop', dy=-36)
    hx(gb, rb, y2, '/ballbot/mode\n/ballbot/pose', dy=18)
    # rosbridge <-> Web GUI
    s.path([(C1 + 150, web.b), (C1 + 150, rb.y)], K, D, both=True)
    note(s, C1 + 158, (web.b + rb.y) / 2 + 4, 'WebSocket JSON')

    # ---------------------------------------------------------------- legend
    ly = max(n.b for n in (wa, lqr, mux, ci)) + 50
    s.add(f'<rect x="{C1}" y="{ly}" width="{C4 + W - C1}" height="80" rx="6" fill="#fafafa" stroke="#bbb"/>')
    s.text(C1 + 14, ly + 22, 'Legend', 12.5, 'bold', anchor='start')
    items = [('sim', 'Gazebo / ros2_control'), ('ctrl', 'estimation · control · safety'),
             ('iface', 'interface / tools')]
    for i, (k, t) in enumerate(items):
        f, st = ARCH_COL[k]
        xx = C1 + 14 + i * 300
        s.add(f'<rect x="{xx}" y="{ly + 34}" width="26" height="16" rx="3" fill="{f}" stroke="{st}"/>')
        s.text(xx + 34, ly + 47, t, 11, anchor='start')
    s.add(f'<rect x="{C1 + 914}" y="{ly + 34}" width="26" height="16" rx="3" fill="white" stroke="#777" stroke-dasharray="4,3"/>')
    s.text(C1 + 948, ly + 47, 'กรอบประ = รันเฉพาะบาง launch / เปิดเอง', 11, anchor='start', font=THAI)
    s.text(C1 + 14, ly + 68, 'เส้นทึบหนา = ลูปควบคุม 200 Hz  ·  เส้นประ = ใช้เฉพาะบาง launch  ·  '
           'เส้นเทา = /motor_enable  ·  gazebo_sim: + safety_supervisor  ·  gazebo_gui: + rosbridge, gui_bridge (ปิด safety_supervisor)',
           10.5, color='#555', anchor='start', font=THAI)
    s.h = ly + 80 + 20
    return s.save('ros_architecture.svg'), s.w, s.h


def to_png(svg, w, h, scale=2):
    chrome = shutil.which('google-chrome') or shutil.which('chromium')
    if not chrome:
        print('google-chrome not found: PNG skipped')
        return
    png = svg[:-4] + '.png'
    html = svg[:-4] + '.tmp.html'
    with open(html, 'w') as f:
        f.write(f'<html><body style="margin:0"><img src="{os.path.basename(svg)}" width="{w}" height="{h}"></body></html>')
    subprocess.run([chrome, '--headless=new', '--disable-gpu', '--hide-scrollbars', f'--force-device-scale-factor={scale}',
                    f'--window-size={w},{h}', f'--screenshot={png}', 'file://' + html],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    os.remove(html)
    print('wrote', png)


if __name__ == '__main__':
    for f in (dataflow, ros_architecture):
        p, w, h = f()
        print('wrote', p)
        to_png(p, w, h)
