import os
import sympy as sp
import numpy as np
from scipy.linalg import solve_continuous_are, solve_discrete_are, block_diag
from scipy.signal import cont2discrete

# =====================================================================
# STEP 1: กำหนดตัวแปรสัญลักษณ์ (Symbols) สำหรับ Planar Model
# =====================================================================
m_K, m_A, m_W_tot = sp.symbols('m_K m_A m_W_tot', positive=True)
r_K, r_W = sp.symbols('r_K r_W', positive=True)
l, h_W, g, alpha = sp.symbols('l h_W g alpha', positive=True)
I_K, I_A_eff, I_W_eff = sp.symbols('I_K I_A_eff I_W_eff', positive=True)
I_z_eff, b_eff, b_z_eff = sp.symbols('I_z_eff b_eff b_z_eff', nonnegative=True)

# พิกัดทั่วไป (Generalized Coordinates) และความเร็ว (Velocities)
varphi_x, vartheta_x, dvarphi_x, dvartheta_x = sp.symbols('varphi_x vartheta_x dvarphi_x dvartheta_x', real=True)
varphi_y, vartheta_y, dvarphi_y, dvartheta_y = sp.symbols('varphi_y vartheta_y dvarphi_y dvartheta_y', real=True)
varphi_z, vartheta_z, dvarphi_z, dvartheta_z = sp.symbols('varphi_z vartheta_z dvarphi_z dvartheta_z', real=True)

# แรงบิดอินพุตเสมือน (Virtual Torques)
T_x, T_y, T_z = sp.symbols('T_x T_y T_z', real=True)

# =====================================================================
# STEP 2: คำนวณสมการ Manipulator Equation ทั้ง 3 ระนาบ (ตรงตาม URDF จริง 3 ล้อ)
# =====================================================================
# หมายเหตุสำคัญ:
#   - ใน ballbot.urdf.xacro มีล้อ Omniwheel 3 ล้อ แต่ละล้อมวล m_W วางบนวงแหวนรัศมี R_ring ที่ความสูง h_W
#   - ดังนั้นมวลรวมของล้อคือ m_W_tot = 3 * m_W ที่ความสูง CoM = h_W (ไม่ใช่ 1 * m_W ที่ r_K + r_W)
#   - โมเมนต์ความเฉื่อยรวมของตัวหุ่น + ล้อทั้ง 3 (แบบ rigid) รอบศูนย์กลางลูกบอลคือ I_A_eff
#   - โมเมนต์ความเฉื่อยการหมุนรอบเพลาเสมือนตาม ETH Thesis Eq. (2.34) คือ I_W_eff = (3/2) * cos^2(alpha) * I_W
#   - แรงหน่วงที่ข้อต่อล้อ (URDF damping b_w = 0.005) สะท้อนผ่านอัตราทดเป็น b_eff = b_w * (3/2) * cos^2(alpha) * (r_K/r_W)^2

gamma = m_A * l + m_W_tot * h_W
m_tot = m_K + m_A + m_W_tot

# --- 2.1 ระนาบ yz (Pitch) ---
# พลังงานจลน์รวม (Ball + Upper rigid body+3 wheels + Extra relative wheel spin)
# โดย I_A_eff = (I_A + m_A * l^2) + I_wheels_about_ball_center (รวม +I_W_eff * dvartheta^2 อยู่แล้ว)
T_K_yz = sp.Rational(1, 2) * (m_K * r_K**2 + I_K) * dvarphi_x**2
T_up_yz = sp.Rational(1, 2) * (m_A + m_W_tot) * (r_K * dvarphi_x)**2 + \
          gamma * r_K * sp.cos(vartheta_x) * dvarphi_x * dvartheta_x + \
          sp.Rational(1, 2) * I_A_eff * dvartheta_x**2
T_spin_extra_yz = sp.Rational(1, 2) * I_W_eff * (
    (r_K / r_W)**2 * (dvarphi_x - dvartheta_x)**2
    - 2 * (r_K / r_W) * (dvarphi_x - dvartheta_x) * dvartheta_x
)

T_yz = sp.simplify(T_K_yz + T_up_yz + T_spin_extra_yz)
V_yz = sp.simplify(gamma * g * sp.cos(vartheta_x))

q_yz = sp.Matrix([varphi_x, vartheta_x])
dq_yz = sp.Matrix([dvarphi_x, dvartheta_x])

M_yz = sp.hessian(T_yz, dq_yz)
C_yz = sp.Matrix([
    sp.simplify(sp.diff(M_yz[0, 0], vartheta_x)*dvarphi_x*dvartheta_x + sp.diff(M_yz[0, 1], vartheta_x)*dvartheta_x**2 - sp.diff(T_yz, varphi_x)),
    sp.simplify(sp.diff(M_yz[1, 0], vartheta_x)*dvarphi_x*dvartheta_x + sp.diff(M_yz[1, 1], vartheta_x)*dvartheta_x**2 - sp.diff(T_yz, vartheta_x))
])
G_yz = sp.Matrix([sp.diff(V_yz, q) for q in q_yz])

# Non-potential forces: Virtual work ของมอเตอร์ + Viscous damping ที่เพลาล้อ
# จาก ETH Eq. (2.17)+(2.18): f_motor = [(r_K/r_W)*T_x, -(r_K/r_W)*T_x]^T
f_NP_yz = sp.Matrix([
    (r_K / r_W) * T_x - b_eff * (dvarphi_x - dvartheta_x),
    -(r_K / r_W) * T_x + b_eff * (dvarphi_x - dvartheta_x)
])

# --- 2.2 ระนาบ xz (Roll) อาศัยความสมมาตรทางกล ---
sub_xz = {
    varphi_x: varphi_y, vartheta_x: vartheta_y,
    dvarphi_x: dvarphi_y, dvartheta_x: dvartheta_y,
    T_x: T_y
}
M_xz = M_yz.subs(sub_xz)
C_xz = C_yz.subs(sub_xz)
G_xz = G_yz.subs(sub_xz)
f_NP_xz = f_NP_yz.subs(sub_xz)

print("=== 1. แสดงสมการ Manipulator Equation ทั้ง 3 ระนาบ (ตรงตาม URDF จริง 3 ล้อ) ===")
print("Plane yz (Pitch):")
print(M_yz)
print(C_yz)
print(G_yz)
print(f_NP_yz)

print("Plane xz (Roll):")
print(M_xz)
print(C_xz)
print(G_xz)
print(f_NP_xz)

# --- 2.3 ระนาบ xy (Yaw) ภายใต้เงื่อนไขลูกบอลไม่หมุนปั่นกับพื้น (dvarphi_z = 0) ---
# สอดคล้องกับ wheel_allocation.py คอลัมน์ 3: u_i = -Tz / (3 * sin(alpha))
# ซึ่งให้แรงบิดปฏิกิริยาบนตัวหุ่นรอบแกน Z = -(r_K / r_W) * T_z
ddvartheta_z_noslip = (-(r_K / r_W) * T_z - b_z_eff * dvartheta_z) / I_z_eff

# =====================================================================
# STEP 3: Linearization รอบจุดสมดุล (vartheta = 0) -> State-Space A, B
# =====================================================================
eq_point = {
    vartheta_x: 0, dvartheta_x: 0, varphi_x: 0, dvarphi_x: 0,
    vartheta_y: 0, dvartheta_y: 0, varphi_y: 0, dvarphi_y: 0,
    vartheta_z: 0, dvartheta_z: 0, varphi_z: 0, dvarphi_z: 0,
    T_x: 0, T_y: 0, T_z: 0
}

# 3.1 Plane yz (Pitch) -> [vartheta_x, dvartheta_x, varphi_x, dvarphi_x]
q_ddot_yz = M_yz.LUsolve(f_NP_yz - C_yz - G_yz)
x_yz_sym = sp.Matrix([vartheta_x, dvartheta_x, varphi_x, dvarphi_x])
u_yz_sym = sp.Matrix([T_x])
f_yz_sym = sp.Matrix([dvartheta_x, q_ddot_yz[1], dvarphi_x, q_ddot_yz[0]])

A_yz_sym = sp.simplify(f_yz_sym.jacobian(x_yz_sym).subs(eq_point))
B_yz_sym = sp.simplify(f_yz_sym.jacobian(u_yz_sym).subs(eq_point))

# 3.2 Plane xz (Roll) -> [vartheta_y, dvartheta_y, varphi_y, dvarphi_y]
q_ddot_xz = M_xz.LUsolve(f_NP_xz - C_xz - G_xz)
x_xz_sym = sp.Matrix([vartheta_y, dvartheta_y, varphi_y, dvarphi_y])
u_xz_sym = sp.Matrix([T_y])
f_xz_sym = sp.Matrix([dvartheta_y, q_ddot_xz[1], dvarphi_y, q_ddot_xz[0]])

A_xz_sym = sp.simplify(f_xz_sym.jacobian(x_xz_sym).subs(eq_point))
B_xz_sym = sp.simplify(f_xz_sym.jacobian(u_xz_sym).subs(eq_point))

# 3.3 Plane xy (Yaw) -> [vartheta_z, dvartheta_z]
x_xy_sym = sp.Matrix([vartheta_z, dvartheta_z])
u_xy_sym = sp.Matrix([T_z])
f_xy_sym = sp.Matrix([dvartheta_z, ddvartheta_z_noslip])

A_xy_sym = sp.simplify(f_xy_sym.jacobian(x_xy_sym).subs(eq_point))
B_xy_sym = sp.simplify(f_xy_sym.jacobian(u_xy_sym).subs(eq_point))

# =====================================================================
# STEP 4: โหลดพารามิเตอร์จาก ballbot_params.yaml และคำนวณ Inertia 3 ล้อจริง
# =====================================================================
def load_ballbot_params():
    default_yaml = os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "ballbot_description", "config", "ballbot_params.yaml"
    ))
    p = {
        "m_K": 0.280, "m_A": 2.6069, "m_W": 0.1041,
        "r_K": 0.08998, "r_W": 0.035, "l": 0.1493,
        "alpha_deg": 45.08,
        "wheel_ring_radius": 0.08800,
        "wheel_plane_height": 0.08776,
        "wheel_beta_deg": [0.0, 120.0, 240.0],
        "I_K": 1.511e-03, "I_A": 0.009118,
        "I_W": 5.708e-05, "I_A_xy": 0.010060, "I_W_perp": 3.918e-05,
        "wheel_damping": 0.005,  # ตรงกับ <dynamics damping="0.005"/> ใน ballbot.urdf.xacro
    }
    if os.path.exists(default_yaml):
        try:
            import yaml
            with open(default_yaml, "r") as f:
                data = yaml.safe_load(f).get("ballbot", {})
            p.update(data)
            print(f"[INFO] โหลดพารามิเตอร์จาก {default_yaml} สำเร็จ")
        except Exception as e:
            print(f"[WARN] อ่าน YAML ไม่สำเร็จ ({e}) -> ใช้ค่า Default")
    return p

cfg = load_ballbot_params()
alpha_rad = float(np.radians(cfg["alpha_deg"]))
R_ring = cfg["wheel_ring_radius"]
h_ring = cfg["wheel_plane_height"]
rK_val, rW_val = cfg["r_K"], cfg["r_W"]
b_w_val = cfg.get("wheel_damping", 0.005)

# คำนวณ Inertia Tensor ของล้อทั้ง 3 รอบจุดศูนย์กลางลูกบอล (Parallel Axis + Rotation)
I_wheels_xx = 0.0
I_wheels_zz = 0.0
for b_deg in cfg["wheel_beta_deg"]:
    b = np.radians(b_deg)
    pos = np.array([R_ring * np.cos(b), R_ring * np.sin(b), h_ring])
    I_pa = cfg["m_W"] * (np.dot(pos, pos) * np.eye(3) - np.outer(pos, pos))
    ca, sa = np.cos(alpha_rad - np.pi / 2), np.sin(alpha_rad - np.pi / 2)
    cb, sb = np.cos(b), np.sin(b)
    Ry = np.array([[ca, 0, sa], [0, 1, 0], [-sa, 0, ca]])
    Rz = np.array([[cb, -sb, 0], [sb, cb, 0], [0, 0, 1]])
    Rot = Rz @ Ry
    I_local = np.diag([cfg["I_W_perp"], cfg["I_W_perp"], cfg["I_W"]])
    I_base = Rot @ I_local @ Rot.T + I_pa
    I_wheels_xx += I_base[0, 0]
    I_wheels_zz += I_base[2, 2]

I_A_eff_val = cfg["I_A"] + cfg["m_A"] * cfg["l"]**2 + I_wheels_xx
I_W_eff_val = 1.5 * (np.cos(alpha_rad)**2) * cfg["I_W"]
b_eff_val = b_w_val * 1.5 * (np.cos(alpha_rad)**2) * (rK_val / rW_val)**2

I_z_eff_val = (
    cfg["I_A_xy"] + I_wheels_zz
    + 3.0 * cfg["I_W"] * ((rK_val / rW_val * np.sin(alpha_rad))**2 + 2.0 * (rK_val / rW_val) * np.sin(alpha_rad)**2)
)
b_z_eff_val = 3.0 * b_w_val * ((rK_val / rW_val) * np.sin(alpha_rad))**2

param_values = {
    m_K: float(cfg["m_K"]),
    m_A: float(cfg["m_A"]),
    m_W_tot: float(3.0 * cfg["m_W"]),
    r_K: float(rK_val),
    r_W: float(rW_val),
    l: float(cfg["l"]),
    h_W: float(h_ring),
    g: 9.81,
    alpha: float(alpha_rad),
    I_K: float(cfg["I_K"]),
    I_A_eff: float(I_A_eff_val),
    I_W_eff: float(I_W_eff_val),
    I_z_eff: float(I_z_eff_val),
    b_eff: float(b_eff_val),
    b_z_eff: float(b_z_eff_val),
}

def eval_ab(A_s, B_s):
    return (
        np.array(A_s.subs(param_values).evalf(), dtype=float),
        np.array(B_s.subs(param_values).evalf(), dtype=float),
    )

def check_ctrb_obsv(A, B, plane_name):
    n = A.shape[0]
    C = np.eye(n)
    ctrb = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    obsv = np.vstack([C @ np.linalg.matrix_power(A, i) for i in range(n)])
    rc = np.linalg.matrix_rank(ctrb)
    ro = np.linalg.matrix_rank(obsv)
    print(f"  [{plane_name}] States: {n} | Controllability: {rc}/{n} | Observability: {ro}/{n}")
    return rc == n and ro == n

A_yz, B_yz = eval_ab(A_yz_sym, B_yz_sym)
A_xz, B_xz = eval_ab(A_xz_sym, B_xz_sym)
A_xy, B_xy = eval_ab(A_xy_sym, B_xy_sym)

np.set_printoptions(precision=4, suppress=True, linewidth=120)
print("\n=== 1. เมทริกซ์ A และ B แยก 3 ระนาบ (Exact 3-Wheel URDF Model) ===")
print("A_yz (Pitch 4x4):\n", A_yz)
print("B_yz (Pitch 4x1):\n", B_yz.T)
print("\nA_xy (Yaw 2x2):\n", A_xy)
print("B_xy (Yaw 2x1):\n", B_xy.T)

print("\n=== 2. ผลการตรวจสอบ Controllability & Observability ===")
check_ctrb_obsv(A_yz, B_yz, "yz-Plane (Pitch)")
check_ctrb_obsv(A_xz, B_xz, "xz-Plane (Roll) ")
check_ctrb_obsv(A_xy, B_xy, "xy-Plane (Yaw)  ")

# =====================================================================
# STEP 5: คำนวณ Gain LQR (Discrete-time @ 200 Hz) ที่จูนและทดสอบแล้วใน Gazebo
# =====================================================================
dt = 0.005
freq_hz = int(round(1.0 / dt))

# State Pitch/Roll: [vartheta, dvartheta, varphi, dvarphi]
Q_yz = np.diag([150.0, 4.0, 2.5, 7.0])
R_yz = np.array([[1200.0]])

Q_xz = np.diag([150.0, 4.0, 2.5, 7.0])
R_xz = np.array([[1200.0]])

# State Yaw: [vartheta_z, dvartheta_z]
Q_xy = np.diag([10.0, 2.0])
R_xy = np.array([[400.0]])

def design_plane_lqr(A, B, Q, R, dt):
    n, m = A.shape[0], B.shape[1]
    P_c = solve_continuous_are(A, B, Q, R)
    K_c = np.linalg.solve(R, B.T @ P_c)

    Ad, Bd, _, _, _ = cont2discrete((A, B, np.eye(n), np.zeros((n, m))), dt, method='zoh')
    P_d = solve_discrete_are(Ad, Bd, Q, R)
    K_d = np.linalg.solve(R + Bd.T @ P_d @ Bd, Bd.T @ P_d @ Ad)

    eig_c = np.linalg.eigvals(A - B @ K_c)
    eig_d = np.linalg.eigvals(Ad - Bd @ K_d)
    return K_c, K_d, Ad, Bd, eig_c, eig_d

K_yz_c, K_yz_d, Ad_yz, Bd_yz, eig_yz_c, eig_yz_d = design_plane_lqr(A_yz, B_yz, Q_yz, R_yz, dt)
K_xz_c, K_xz_d, Ad_xz, Bd_xz, eig_xz_c, eig_xz_d = design_plane_lqr(A_xz, B_xz, Q_xz, R_xz, dt)
K_xy_c, K_xy_d, Ad_xy, Bd_xy, eig_xy_c, eig_xy_d = design_plane_lqr(A_xy, B_xy, Q_xy, R_xy, dt)

print(f"\n=== 3. ผลลัพธ์ LQR Gain Matrix (Discrete-time @ {freq_hz} Hz) ===")
print(f"K_yz_d (Pitch) : {K_yz_d[0]} | |eig_d| max = {np.max(np.abs(eig_yz_d)):.5f}")
print(f"K_xz_d (Roll)  : {K_xz_d[0]} | |eig_d| max = {np.max(np.abs(eig_xz_d)):.5f}")
print(f"K_xy_d (Yaw)   : {K_xy_d[0]} | |eig_d| max = {np.max(np.abs(eig_xy_d)):.5f}")

K_total_d = block_diag(K_yz_d, K_xz_d, K_xy_d)
print("\nK_total_d (Block-Diagonal 3x10):\n", K_total_d)
