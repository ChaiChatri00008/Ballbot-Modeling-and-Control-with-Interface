import numpy as np
import matplotlib.pyplot as plt
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

# =====================================================================
# 1. กำหนดเมทริกซ์ A (10x10) และ B (10x3)
# State: [th_x, dth_x, phi_x, dphi_x, th_y, dth_y, phi_y, dphi_y, th_z, dth_z]
# =====================================================================
A_num = np.array([
    [   0.0,      1.0,  0.0,  0.0,    0.0,      0.0,  0.0,  0.0,  0.0,  0.0],
    [ 162.6364,   0.0,  0.0,  0.0,    0.0,      0.0,  0.0,  0.0,  0.0,  0.0],
    [   0.0,      0.0,  0.0,  1.0,    0.0,      0.0,  0.0,  0.0,  0.0,  0.0],
    [-215.7869,   0.0,  0.0,  0.0,    0.0,      0.0,  0.0,  0.0,  0.0,  0.0],
    [   0.0,      0.0,  0.0,  0.0,    0.0,      1.0,  0.0,  0.0,  0.0,  0.0],
    [   0.0,      0.0,  0.0,  0.0,  162.6364,   0.0,  0.0,  0.0,  0.0,  0.0],
    [   0.0,      0.0,  0.0,  0.0,    0.0,      0.0,  0.0,  1.0,  0.0,  0.0],
    [   0.0,      0.0,  0.0,  0.0, -215.7869,   0.0,  0.0,  0.0,  0.0,  0.0],
    [   0.0,      0.0,  0.0,  0.0,    0.0,      0.0,  0.0,  0.0,  0.0,  1.0],
    [   0.0,      0.0,  0.0,  0.0,    0.0,      0.0,  0.0,  0.0,  0.0,  0.0]
])

B_num = np.array([
    [   0.0,       0.0,       0.0   ],
    [-310.569,     0.0,       0.0   ],
    [   0.0,       0.0,       0.0   ],
    [ 532.9865,    0.0,       0.0   ],
    [   0.0,       0.0,       0.0   ],
    [   0.0,    -310.569,     0.0   ],
    [   0.0,       0.0,       0.0   ],
    [   0.0,     532.9865,    0.0   ],
    [   0.0,       0.0,       0.0   ],
    [   0.0,       0.0,     -81.4754]
])

dt = 0.01          # 100 Hz
sim_time = 12.0    # 12 วินาที
steps = int(sim_time / dt)
time = np.linspace(0, sim_time, steps)

C_num = np.eye(10)
D_num = np.zeros((10, 3))
Ad, Bd, Cd, Dd, _ = cont2discrete((A_num, B_num, C_num, D_num), dt, method='zoh')

# =====================================================================
# 2. จูนเมทริกซ์ Q, R ใหม่เพื่อลด Overshoot และทำให้กราฟสมูทขึ้น
# =====================================================================
# เพิ่มน้ำหนัก phi (ตำแหน่ง) และ dphi (ความเร็ว) เพื่อให้เกาะเส้นประได้ดีขึ้นและเบรกนุ่มนวล
Q = np.diag([
    600.0, 120.0, 120.0,  80.0,   # แกน X: [th_x, dth_x, phi_x, dphi_x]
    600.0, 120.0, 120.0,  80.0,   # แกน Y: [th_y, dth_y, phi_y, dphi_y]
     40.0,  15.0                  # แกน Z: [th_z, dth_z]
])

# ปรับ R ให้เหมาะสมเพื่อความสมูทของแรงบิด
R = np.diag([120.0, 120.0, 80.0])

P = solve_discrete_are(Ad, Bd, Q, R)
K = np.linalg.inv(R + Bd.T @ P @ Bd) @ (Bd.T @ P @ Ad)

# =====================================================================
# 3. ตั้งค่าเริ่มต้น และ Setpoint Filter แบบ S-Curve (ตาม ETH Thesis บทที่ 7.1)
# =====================================================================
x_true = np.zeros((10, steps))

# ตั้งมุมเอียงเริ่มต้นเล็กน้อย (หรือตั้งเป็น 0.0 หากต้องการดูเฉพาะความสมูทตอนกด WASD)
x_true[0, 0] = np.radians(1.0)   # Pitch เริ่มต้น +1.0 deg
x_true[4, 0] = np.radians(-1.0)  # Roll เริ่มต้น -1.0 deg

x_ref_history = np.zeros((10, steps))
u_virtual_history = np.zeros((3, steps))
u_motor_history = np.zeros((3, steps))

alpha = np.radians(70)
allocation_matrix = np.array([
    [ 2/(3*np.cos(alpha)),  0,                            1/(3*np.sin(alpha))],
    [-1/(3*np.cos(alpha)),  np.sqrt(3)/(3*np.cos(alpha)), 1/(3*np.sin(alpha))],
    [-1/(3*np.cos(alpha)), -np.sqrt(3)/(3*np.cos(alpha)), 1/(3*np.sin(alpha))]
])

def get_wasd_command(t):
    """จำลองการกดคีย์บอร์ด WASD ส่งค่าความเร็วเป้าหมาย (vx_rad, vy_rad, wz_rad)"""
    if t < 3.0:
        return 0.0, 0.0, 0.0       # 0-3s: ทรงตัวนิ่ง
    elif 3.0 <= t < 5.0:
        return 1.0, 0.0, 0.0       # 3-5s: กด 'W' เดินหน้า
    elif 5.0 <= t < 6.0:
        return 0.0, 0.0, 0.0       # 5-6s: ปล่อยปุ่ม หยุดทรงตัว
    elif 6.0 <= t < 8.0:
        return 0.0, 0.8, 0.0       # 6-8s: กด 'D' สไลด์ขวา
    elif 8.0 <= t < 10.0:
        return -0.6, -0.6, 0.5     # 8-10s: กด 'S'+'A' ถอยเฉียง + หมุนตัว
    else:
        return 0.0, 0.0, 0.0       # 10-12s: หยุดนิ่ง

# ตัวแปรสำหรับ Ramp Rate Limiter + Second-Order Smoothing (ขจัดหนามแหลม Torque)
pos_ref_x, pos_ref_y, yaw_ref_z = 0.0, 0.0, 0.0
vx_ramp, vy_ramp, wz_ramp = 0.0, 0.0, 0.0
vx_smooth, vy_smooth, wz_smooth = 0.0, 0.0, 0.0

max_accel_xy = 2.0  # จำกัดความเร่งสูงสุดในการออกตัว/เบรก (rad/s^2)
max_accel_z  = 1.5  # จำกัดความเร่งการหมุน Yaw (rad/s^2)
smooth_tau   = 0.15 # ค่าเวลาหน่วงความโค้งมน (S-curve time constant)

def ramp_limit(current, target, max_rate, dt):
    diff = target - current
    max_step = max_rate * dt
    return current + np.clip(diff, -max_step, max_step)

# =====================================================================
# 4. ลูปจำลองการทำงาน (Simulation Loop)
# =====================================================================
for k in range(steps - 1):
    t_now = time[k]
    
    # ขั้นที่ 1: แปลงคำสั่ง WASD ให้เป็น Ramp (ตาม ETH Thesis Fig. 7.1)
    vx_raw, vy_raw, wz_raw = get_wasd_command(t_now)
    vx_ramp = ramp_limit(vx_ramp, vx_raw, max_accel_xy, dt)
    vy_ramp = ramp_limit(vy_ramp, vy_raw, max_accel_xy, dt)
    wz_ramp = ramp_limit(wz_ramp, wz_raw, max_accel_z, dt)
    
    # ขั้นที่ 2: ลบเหลี่ยมมุมของ Ramp ให้เป็นโค้ง S-Curve ที่ไร้รอยหักมุม
    alpha_s = dt / (smooth_tau + dt)
    vx_smooth += alpha_s * (vx_ramp - vx_smooth)
    vy_smooth += alpha_s * (vy_ramp - vy_smooth)
    wz_smooth += alpha_s * (wz_ramp - wz_smooth)
    
    # อินทิเกรตความเร็วแบบ Trapezoidal เพื่อเป็นตำแหน่งอ้างอิง
    pos_ref_x += vx_smooth * dt
    pos_ref_y += vy_smooth * dt
    yaw_ref_z += wz_smooth * dt
    
    x_ref = np.array([
        0.0, 0.0, pos_ref_x, vx_smooth,
        0.0, 0.0, pos_ref_y, vy_smooth,
        yaw_ref_z, wz_smooth
    ])
    x_ref_history[:, k] = x_ref

    # คำนวณ LQR Control: u = -K * (x - x_ref)
    error = x_true[:, k] - x_ref
    u_virtual = -K @ error
    u_virtual = np.clip(u_virtual, -5.0, 5.0)
    u_virtual_history[:, k] = u_virtual
    
    # แปลงเป็นแรงบิดมอเตอร์จริง 3 ตัว
    u_motor_history[:, k] = allocation_matrix @ u_virtual
    
    # อัปเดตสถานะของหุ่นยนต์
    x_true[:, k+1] = Ad @ x_true[:, k] + Bd @ u_virtual

x_ref_history[:, -1] = x_ref_history[:, -2]
u_virtual_history[:, -1] = u_virtual_history[:, -2]
u_motor_history[:, -1] = u_motor_history[:, -2]

# =====================================================================
# 5. พล็อตกราฟผลลัพธ์
# =====================================================================
plt.figure(figsize=(14, 10))

# กราฟ 1: การเคลื่อนที่ตามคำสั่ง WASD (Position Tracking)
plt.subplot(2, 2, 1)
plt.plot(time, x_true[2, :], 'b-', linewidth=2, label='Actual X (phi_x)')
plt.plot(time, x_ref_history[2, :], 'b--', alpha=0.7, label='Commanded X (WASD)')
plt.plot(time, x_true[6, :], 'darkorange', linewidth=2, label='Actual Y (phi_y)')
plt.plot(time, x_ref_history[6, :], 'r--', alpha=0.7, label='Commanded Y (WASD)')
plt.title('Position Tracking (Smooth S-Curve + Tuned LQR)')
plt.xlabel('Time (s)')
plt.ylabel('Ball Rotation Position (rad)')
plt.legend()
plt.grid(True)

# กราฟ 2: มุมเอียงของตัวหุ่นยนต์ (Tilt Angle)
plt.subplot(2, 2, 2)
plt.plot(time, np.degrees(x_true[0, :]), label='Pitch (th_x)')
plt.plot(time, np.degrees(x_true[4, :]), label='Roll (th_y)')
plt.axhline(y=0, color='k', linestyle='--', label='Upright (0 deg)')
plt.title('Body Tilt Angle (Smooth Leaning & Braking)')
plt.xlabel('Time (s)')
plt.ylabel('Angle (degrees)')
plt.legend()
plt.grid(True)

# กราฟ 3: แรงบิดเสมือนจาก LQR (Virtual Torques)
plt.subplot(2, 2, 3)
plt.plot(time, u_virtual_history[0, :], label='Tx (Pitch)')
plt.plot(time, u_virtual_history[1, :], label='Ty (Roll)')
plt.plot(time, u_virtual_history[2, :], label='Tz (Yaw)')
plt.title('Virtual Torques (Spike-Free Smooth Output)')
plt.xlabel('Time (s)')
plt.ylabel('Torque (Nm)')
plt.legend()
plt.grid(True)

# กราฟ 4: แรงบิดมอเตอร์จริงทั้ง 3 ตัว
plt.subplot(2, 2, 4)
plt.plot(time, u_motor_history[0, :], label='Motor 1')
plt.plot(time, u_motor_history[1, :], label='Motor 2')
plt.plot(time, u_motor_history[2, :], label='Motor 3')
plt.title('Actual Motor Torques (After Omniwheel Allocation)')
plt.xlabel('Time (s)')
plt.ylabel('Torque (Nm)')
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()