# ballbot_description

URDF ของ ballbot แบบล้อ omni 3 ล้อ ทุกค่าอ่านมาจาก `config/ballbot_params.yaml` (ไฟล์เดียวที่ต้องแก้)

## Build & Run

```bash
cd ~/ros2_ws/src && cp -r <path>/ballbot_description .
cd ~/ros2_ws && colcon build --packages-select ballbot_description && source install/setup.bash

# demo: เลื่อน slider หมุนล้อได้, หุ่นยืนนิ่งที่ odom
ros2 launch ballbot_description display.launch.py

# ใช้กับหุ่นจริง (state_estimator ส่ง TF, MCU ส่ง joint state)
ros2 launch ballbot_description display.launch.py \
     gui:=false fake_odom:=false joint_states_topic:=/wheel_commanded_state
```

## ตรวจ URDF

```bash
xacro src/ballbot_description/urdf/ballbot.urdf.xacro > /tmp/ballbot.urdf
check_urdf /tmp/ballbot.urdf
urdf_to_graphviz /tmp/ballbot.urdf      # ได้ PDF ของ tree ไว้แนบรายงาน
```

## Tree

```
base_link            (ศูนย์กลางบอล, ไม่มี inertia: KDL ไม่รองรับ root ที่มี inertia)
└─ base_to_body (fixed)
   body_link         m_A, I_A ที่ CM สูง l จากศูนย์บอล, visual: plate + column + stepper 3 ตัว
   ├─ wheel_1_joint (continuous) → wheel_1_link   β = 0°
   ├─ wheel_2_joint (continuous) → wheel_2_link   β = 120°
   ├─ wheel_3_joint (continuous) → wheel_3_link   β = 240°
   └─ imu_joint (fixed) → imu_link
ball_link            ไฟล์แยก (ball.urdf.xacro) เพราะบอลแค่สัมผัสล้อ ไม่ได้ต่อด้วย joint
```

แกนล้อ i ใน `base_link`:  a_i = (−cosα·cosβ_i, −cosα·sinβ_i, sinα)  ชี้เข้าหาแกนหุ่นและเอียงขึ้น
ทิศบวกของ joint = หมุนตามกฎมือขวารอบ a_i → **`wheel_allocation.py` และเฟิร์มแวร์ต้องใช้ทิศเดียวกัน**

## Meshes

`meshes/body.stl`, `meshes/omni_wheel.stl`, `meshes/ball.stl` แปลงจาก `FullCAD_and_Ball.STEP` (หน่วยเมตร)
- `body.stl` อยู่ใน frame `base_link` (origin = ศูนย์บอล)
- `omni_wheel.stl` อยู่ใน frame ของ `wheel_1_joint` (z = แกนเพลา) ใช้ซ้ำทั้ง 3 ล้อ
- ใช้เป็น visual เท่านั้น ส่วน collision เป็นรูปทรงพื้นฐานเสมอ
- `use_mesh:=false` เพื่อกลับไปใช้รูปทรงพื้นฐาน
- ถ้าแก้ CAD ต้องสร้าง mesh ใหม่

## เชื่อมกับ ROS 2 graph ของระบบ

| ใคร | ต้องทำ |
|---|---|
| `ballbot_mcu_node` | `/wheel_commanded_state` (JointState) ใช้ชื่อ `wheel_1_joint`, `wheel_2_joint`, `wheel_3_joint` |
| `state_estimator` | ส่ง TF `odom → base_link` = (x, y, r_K) + orientation ของ body จาก IMU |
| `state_estimator` | ส่ง TF `odom → ball_link` = (x, y, r_K) + การหมุนของบอล (identity ก็ได้ถ้ายังไม่คำนวณ) |
| IMU | `header.frame_id = imu_link` |

## TODO ก่อนส่งงาน

- [ ] แทน `m_A`, `l`, `I_A`, `I_A_xy` ด้วยค่าจาก SolidWorks Mass Properties (รวมแบตเตอรี่และบอร์ด)
- [ ] ใส่ตำแหน่ง IMU จริง (`imu_xyz`, `imu_rpy`)
- [ ] `wheel_width`, `wheel_max_velocity`, `wheel_max_effort` ตามของจริง
- [ ] ถ้าจะใช้ Gazebo: เพิ่ม rotor inertia ของ stepper เข้า `I_W`; ตอนนี้ล้อทับบอลอยู่ ~0.7 มม. ตามค่า CAD (|c| = 0.1243 < r_K + r_W = 0.1250)
