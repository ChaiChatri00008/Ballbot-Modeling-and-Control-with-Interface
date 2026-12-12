# Ballbot — Modeling, Control & Web GUI

หุ่น ballbot ล้อ omni 3 ล้อ ทรงตัวบนลูกบอลด้วย LQR จำลองใน Gazebo (ROS 2 Jazzy) และสั่งงานผ่าน Web GUI หรือคีย์บอร์ด
เอกสารนี้รวมคู่มือใช้งาน, รายละเอียด Web GUI กับผลการทดสอบ, ที่มาของแบบจำลองพลศาสตร์ และการออกแบบระบบควบคุมไว้ในไฟล์เดียว

## ผู้จัดทำ

- Chatri Ngerndee 67340500008
- Thawat Khumphaen 67340500019
- Pakin Saksitpitak 67340500060

## สารบัญ

- [ส่วนที่ 1 — คู่มือใช้งาน](#ส่วนที่-1--คู่มือใช้งาน)
  - [เริ่มเร็ว](#เริ่มเร็ว)
  - [1.1 ติดตั้งและ build](#11-ติดตั้งและ-build)
    - [Dependency (ROS 2 Jazzy)](#dependency-ros-2-jazzy)
    - [Build](#build)
    - [โครงสร้าง repo](#โครงสร้าง-repo)
  - [1.2 วิธีรัน](#12-วิธีรัน)
    - [1.2.1 Web GUI](#121-web-gui)
    - [1.2.2 Gazebo + คีย์บอร์ด](#122-gazebo--คีย์บอร์ด)
    - [1.2.3 ดูโมเดลใน RViz](#123-ดูโมเดลใน-rviz)
  - [1.3 Data flow](#13-data-flow)
    - [ROS architecture](#ros-architecture)
    - [Data flow](#data-flow)
  - [1.4 แก้พารามิเตอร์](#14-แก้พารามิเตอร์)
  - [1.5 แก้ปัญหา](#15-แก้ปัญหา)
  - [1.6 รายละเอียด URDF](#16-รายละเอียด-urdf)
    - [Tree](#tree)
    - [ตรวจ URDF](#ตรวจ-urdf)
    - [Meshes](#meshes)
    - [เชื่อมกับหุ่นจริง](#เชื่อมกับหุ่นจริง)
- [ส่วนที่ 2 — Web GUI และผลการทดสอบ](#ส่วนที่-2--web-gui-และผลการทดสอบ)
  - [2.1 ไฟล์](#21-ไฟล์)
  - [2.2 ติดตั้งและรัน](#22-ติดตั้งและรัน)
  - [2.3 Topic ที่เกี่ยวกับ GUI](#23-topic-ที่เกี่ยวกับ-gui)
    - [GUI ↔ gui_bridge](#gui--gui_bridge)
    - [gui_bridge ↔ ระบบเดิม](#gui_bridge--ระบบเดิม)
    - [GUI อ่านตรงจาก Gazebo](#gui-อ่านตรงจาก-gazebo)
  - [2.4 การแปลงหน่วย](#24-การแปลงหน่วย)
  - [2.5 สถานะและปุ่มใน GUI](#25-สถานะและปุ่มใน-gui)
  - [2.6 พารามิเตอร์ (`config/gui_bridge.yaml`)](#26-พารามิเตอร์-configgui_bridgeyaml)
  - [2.7 ใช้กับหุ่นจริง](#27-ใช้กับหุ่นจริง)
  - [2.8 ข้อจำกัดที่ควรรู้](#28-ข้อจำกัดที่ควรรู้)
  - [2.9 แก้ปัญหา](#29-แก้ปัญหา)
  - [2.10 ทดสอบสุ่มเป้าหมาย + กราฟ error (`scripts/goal_test.py`)](#210-ทดสอบสุ่มเป้าหมาย--กราฟ-error-scriptsgoal_testpy)
    - [ผลการทดสอบ (seed 42, 8 เป้า, รัศมี 1 m)](#ผลการทดสอบ-seed-42-8-เป้า-รัศมี-1-m)
  - [2.11 ทดสอบผลักหุ่น (`scripts/push_test.py`)](#211-ทดสอบผลักหุ่น-scriptspush_testpy)
    - [ผลการทดสอบ (10–80 N 8 ระดับ, ระดับละ 3 ครั้ง, พัลส์ 10 ms ทิศ +x)](#ผลการทดสอบ-1080-n-8-ระดับ-ระดับละ-3-ครั้ง-พัลส์-10-ms-ทิศ-x)
- [ส่วนที่ 3 — Dynamic Modeling & State-Space](#ส่วนที่-3--dynamic-modeling--state-space)
  - [3.1 System Overview & Modeling Strategy](#31-system-overview--modeling-strategy)
    - [แนวคิดการลดรูป (Planar Decoupling)](#แนวคิดการลดรูป-planar-decoupling)
    - [จุดเด่นที่ปรับปรุงให้ตรงกับหุ่นจริง (Exact 3-Wheel URDF Alignment)](#จุดเด่นที่ปรับปรุงให้ตรงกับหุ่นจริง-exact-3-wheel-urdf-alignment)
  - [3.2 System Assumptions](#32-system-assumptions)
  - [3.3 Physical Parameters (from CAD & URDF)](#33-physical-parameters-from-cad--urdf)
  - [3.4 Kinematics & Energy Formulation (Lagrangian)](#34-kinematics--energy-formulation-lagrangian)
    - [3.4.1 พิกัดทั่วไปและเงื่อนไขการกลิ้ง (Coordinates & Constraints)](#341-พิกัดทั่วไปและเงื่อนไขการกลิ้ง-coordinates--constraints)
    - [3.4.2 สมการพลังงานในระนาบ yz (Kinetic & Potential Energy)](#342-สมการพลังงานในระนาบ-yz-kinetic--potential-energy)
  - [3.5 Manipulator Equations (Nonlinear Dynamics)](#35-manipulator-equations-nonlinear-dynamics)
    - [3.5.1 ระนาบ Pitch (yz) และ Roll (xz)](#351-ระนาบ-pitch-yz-และ-roll-xz)
    - [3.5.2 ระนาบ Yaw (xy)](#352-ระนาบ-yaw-xy)
  - [3.6 Linearization & State-Space Model (ẋ = Ax + Bu)](#36-linearization--state-space-model-dotvecx--avecx--bu)
    - [3.6.1 ขั้นตอนที่ 1: จัดรูปสมการหาความเร่ง (Isolate Accelerations)](#361-ขั้นตอนที่-1-จัดรูปสมการหาความเร่ง-isolate-accelerations)
    - [3.6.2 ขั้นตอนที่ 2: สร้าง Nonlinear State-Space](#362-ขั้นตอนที่-2-สร้าง-nonlinear-state-space)
    - [3.6.3 ขั้นตอนที่ 3: การประมาณค่าเชิงเส้นด้วย Jacobian รอบจุดสมดุล](#363-ขั้นตอนที่-3-การประมาณค่าเชิงเส้นด้วย-jacobian-รอบจุดสมดุล)
    - [3.6.4 ขั้นตอนที่ 4: เมทริกซ์ State-Space รูปสัญลักษณ์ (Symbolic Form)](#364-ขั้นตอนที่-4-เมทริกซ์-state-space-รูปสัญลักษณ์-symbolic-form)
    - [3.6.5 ขั้นตอนที่ 5: เมทริกซ์ State-Space เชิงตัวเลข (Numerical Matrices)](#365-ขั้นตอนที่-5-เมทริกซ์-state-space-เชิงตัวเลข-numerical-matrices)
    - [3.6.6 ผลการตรวจสอบ Controllability & Observability](#366-ผลการตรวจสอบ-controllability--observability)
  - [3.7 How to Run Verification Script](#37-how-to-run-verification-script)
  - [3.8 References](#38-references)
- [ส่วนที่ 4 — ระบบควบคุม (`ballbot_control`)](#ส่วนที่-4--ระบบควบคุม-ballbot_control)
  - [4.1 Inertia calculation](#41-inertia-calculation)
  - [4.2 Continuous to Discrete](#42-continuous-to-discrete)
  - [4.3 Find K gain (LQR)](#43-find-k-gain-lqr)
    - [สิ่งที่ต้องมีก่อนหา K](#สิ่งที่ต้องมีก่อนหา-k)
    - [ตั้ง Q, R ด้วย Bryson's rule](#ตั้ง-q-r-ด้วย-brysons-rule)
    - [Cost function](#cost-function)
    - [แก้สมการหา K (`compute_dlqr`)](#แก้สมการหา-k-compute_dlqr)
    - [ค่า K ที่ได้](#ค่า-k-ที่ได้)
  - [4.4 Control diagram](#44-control-diagram)
  - [4.5 Virtual torque → omniwheel torque](#45-virtual-torque--omniwheel-torque)
    - [Allocation matrix ในโค้ด (β = 0)](#allocation-matrix-ในโค้ด-β--0)
  - [4.6 คำสั่งจากคีย์บอร์ด](#46-คำสั่งจากคีย์บอร์ด)
  - [4.7 Nodes](#47-nodes)
  - [4.8 State vector](#48-state-vector)
  - [4.9 การจูน](#49-การจูน)
  - [4.10 ข้อจำกัดที่ทราบ](#410-ข้อจำกัดที่ทราบ)
  - [4.11 อ้างอิง](#411-อ้างอิง)

---

# ส่วนที่ 1 — คู่มือใช้งาน

หุ่น ballbot ล้อ omni 3 ล้อ ทรงตัวบนลูกบอลด้วย LQR จำลองใน Gazebo และสั่งงานผ่าน Web GUI หรือคีย์บอร์ด

- **`ballbot_description`**: URDF, mesh, พารามิเตอร์ (`config/ballbot_params.yaml`), RViz
- **`ballbot_control`**: state estimator, LQR, wheel allocation, safety, Web GUI, launch ของ Gazebo

---

## เริ่มเร็ว

```bash
source /opt/ros/jazzy/setup.bash
cd /home/pakin/Ballbot-Modeling-and-Control-with-Interface
colcon build --packages-select ballbot_description ballbot_control
source install/setup.bash

ros2 launch ballbot_control gazebo_gui.launch.py
xdg-open install/ballbot_control/share/ballbot_control/web/ballbot_console.html
```

เปิดหน้าเว็บแล้ว แถบบนต้องขึ้น 🟢 **Link OK** และ 🟢 **Balancing** จากนั้น **คลิกบนแผนที่** หุ่นจะวิ่งไปจุดนั้น

> ก่อน launch ใหม่ทุกครั้ง ให้ปิด Gazebo ตัวเก่าก่อน: `pkill -9 -f "gz sim"`

---

## 1.1 ติดตั้งและ build

### Dependency (ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-rosbridge-suite ros-jazzy-turtlesim \
  liburdfdom-tools python3-numpy python3-scipy python3-yaml
```

หรือ `rosdep install --from-paths src --ignore-src -r -y` (รันที่ root ของ repo)

### Build

workspace คือตัว repo เอง: `/home/pakin/Ballbot-Modeling-and-Control-with-Interface`

```bash
source /opt/ros/jazzy/setup.bash
cd /home/pakin/Ballbot-Modeling-and-Control-with-Interface
colcon build --packages-select ballbot_description ballbot_control
source install/setup.bash
```

- **ทุก terminal ใหม่** ต้อง source สองไฟล์นี้ก่อน: `/opt/ros/jazzy/setup.bash` และ `install/setup.bash` ของ repo
- แก้ไฟล์ใน `config/`, `urdf/`, `launch/`, `scripts/`, `web/` แล้วต้อง build ใหม่
  ถ้า build ครั้งแรกด้วย `--symlink-install` แก้ไฟล์ Python, yaml หรือ xacro แล้วไม่ต้อง build ซ้ำ

### โครงสร้าง repo

```
Ballbot-Modeling-and-Control-with-Interface/      <- colcon workspace
├─ README.md                            เอกสารนี้
├─ docs/                                รูปประกอบส่วนที่ 3 (modeling/), ส่วนที่ 4 (control/) และคลิปสาธิต (media/)
├─ test_results/                        ผลทดสอบ goal_test/ และ push_test/
├─ eth-7943-01-1.pdf                    วิทยานิพนธ์ต้นฉบับ (Fankhauser & Gwerder, 2010)
└─ src/
   ├─ ballbot_description/              URDF/xacro, meshes, params, RViz, display.launch.py
   ├─ ballbot_control/                  node ควบคุม, launch ของ Gazebo, Web GUI, docs/
   ├─ Equation_derive/                  เอกสาร derive สมการ
   └─ New Manipulation and State_space/ สคริปต์ Python ออกแบบ state-space / LQR (ไม่ใช่ ROS package)
```

---

## 1.2 วิธีรัน

| อยากทำอะไร | คำสั่ง | หัวข้อ |
|---|---|---|
| สั่งหุ่นในซิมด้วยเมาส์ผ่านเบราว์เซอร์ **(แนะนำ)** | `ros2 launch ballbot_control gazebo_gui.launch.py` | [1.2.1](#121-web-gui) |
| สั่งหุ่นในซิมด้วยคีย์บอร์ด | `ros2 launch ballbot_control gazebo_sim.launch.py` + `command_interface.py` | [1.2.2](#122-gazebo--คีย์บอร์ด) |
| ดูโมเดลอย่างเดียว ไม่จำลองฟิสิกส์ | `ros2 launch ballbot_description display.launch.py` | [1.2.3](#123-ดูโมเดลใน-rviz) |

> ซิมจำกัดการสื่อสาร ROS ไว้ในเครื่องเดียว (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)
> terminal อื่นที่จะสั่ง `ros2 topic ...` กับซิม ต้อง `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` ก่อน

### 1.2.1 Web GUI

<video src="docs/media/demo_web_gui.mp4" poster="docs/media/demo_web_gui_poster.png" controls preload="metadata" width="100%"></video>

คลิปสาธิต (1:40): [`docs/media/demo_web_gui.mp4`](docs/media/demo_web_gui.mp4) (ถ้าวิดีโอไม่แสดง ให้เปิดจากลิงก์นี้)

```bash
ros2 launch ballbot_control gazebo_gui.launch.py
xdg-open /home/pakin/Ballbot-Modeling-and-Control-with-Interface/install/ballbot_control/share/ballbot_control/web/ballbot_console.html
```

1. รอ log ขึ้น `Configured and activated wheel_effort_controller` (ประมาณ 10 s)
2. หน้าเว็บต่อ `ws://localhost:9090` ให้เอง แถบบนต้องขึ้น 🟢 **Link OK** ถ้าขึ้น **Demo** แปลว่ายังต่อไม่ได้
3. คลิกบนแผนที่ หุ่นจะวิ่งไปจุดนั้น กด `Esc` เพื่อยกเลิก
4. หุ่นล้ม: กด **Emergency Stop** แล้วกดอีกครั้งเพื่อ Release หุ่นจะถูกวางตั้งตรงที่ (0, 0) แล้วทรงตัวต่อ

| ข้อควรรู้ | |
|---|---|
| ห้ามรัน `command_interface.py` พร้อมกัน | คีย์บอร์ดจะเขียนทับคำสั่งจาก GUI |
| `safety_supervisor` ถูกปิดใน launch นี้ | `gui_bridge` ตรวจหุ่นล้มแทน (เอียง > 20° → E-Stop) |
| ปุ่ม **Demo** | ใช้หุ่นจำลองในเบราว์เซอร์ ไม่ต้องรัน ROS |

รายละเอียดทั้งหมดของ GUI: [ส่วนที่ 2](#ส่วนที่-2--web-gui-และผลการทดสอบ)

### 1.2.2 Gazebo + คีย์บอร์ด

<video src="docs/media/demo_gazebo_keyboard.mp4" poster="docs/media/demo_gazebo_keyboard_poster.png" controls preload="metadata" width="100%"></video>

คลิปสาธิต (1:25): [`docs/media/demo_gazebo_keyboard.mp4`](docs/media/demo_gazebo_keyboard.mp4) (ถ้าวิดีโอไม่แสดง ให้เปิดจากลิงก์นี้)

**Terminal 1** เปิดซิม:

```bash
ros2 launch ballbot_control gazebo_sim.launch.py
```

**Terminal 2** เปิดคีย์บอร์ด:

```bash
source /opt/ros/jazzy/setup.bash
source /home/pakin/Ballbot-Modeling-and-Control-with-Interface/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run ballbot_control command_interface.py
```

| ปุ่ม | คำสั่ง |
|---|---|
| `W` / `S` | เดินหน้า / ถอยหลัง |
| `A` / `D` | สไลด์ซ้าย / ขวา |
| `Q` / `E` | หมุนซ้าย / ขวา |
| `Space` | หยุด ทรงตัวอยู่กับที่ |
| `Ctrl+C` | ออก |

- หุ่นเอียงเกิน 40° `safety_supervisor` จะตัดมอเตอร์ และเปิดคืนเมื่อเอียงไม่เกิน 10°
- ส่งคำสั่งโดยไม่ใช้คีย์บอร์ด: `ros2 topic pub -r 10 /cmd_vel_gui geometry_msgs/msg/Twist "{linear: {x: 0.5}}"`
- วางหุ่นกลับตั้งตรงที่ (0, 0):
  ```bash
  for m in "ball 0.090" "ballbot 0.092"; do set -- $m
    gz service -s /world/empty/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
       --req "name: '$1', position: {x: 0, y: 0, z: $2}, orientation: {w: 1}"
  done
  ```

<details>
<summary>launch นี้เปิดอะไรบ้าง</summary>

1. Gazebo Sim (`empty.sdf`) + `robot_state_publisher` ของหุ่น และของบอล (namespace `/ball`)
2. node ควบคุม: `state_estimator`, `lqr_controller`, `wheel_allocation`, `safety_supervisor`, `cmd_vel_mux`
3. spawn บอล → spawn หุ่น → เปิด controller `joint_state_broadcaster` + `wheel_effort_controller`
4. bridge `/clock` และ `/imu/data` จาก Gazebo มา ROS

argument: `safety_supervisor:=false` ปิด safety_supervisor (ใช้เมื่อมี gui_bridge)
`gui_config:=<ไฟล์>` เลือกไฟล์ตั้งค่า GUI ของ Gazebo (ค่าเริ่มต้น `ballbot_control/config/gz_gui.config`)

**มุมกล้องตอนเปิด Gazebo:** กำหนดที่ `<camera_pose>x y z roll pitch yaw</camera_pose>` ใน `src/ballbot_control/config/gz_gui.config`
(ตอนนี้ `-1.6 -1.6 1.2 0 0.4 0.785` คือมองหุ่นเฉียงจากด้านหน้าซ้าย) แก้แล้วต้อง build ใหม่
เมนู "Save client configuration" ของ Gazebo ไม่บันทึกมุมที่หมุนกล้องไว้ ให้หมุนกล้องไปมุมที่ต้องการตอนซิมเปิดอยู่
แล้วรัน `python3 src/ballbot_control/scripts/save_camera_pose.py` จาก root ของ repo สคริปต์จะเขียนมุมปัจจุบันลงไฟล์ให้ แล้ว build ใหม่
</details>

### 1.2.3 ดูโมเดลใน RViz

```bash
# เลื่อน slider หมุนล้อได้ หุ่นยืนนิ่ง
ros2 launch ballbot_description display.launch.py

# คู่กับ Gazebo (เปิดซิมไว้ก่อน): ล้อหมุนตามซิม แต่ตัวหุ่นใน RViz อยู่กับที่
ros2 launch ballbot_description display.launch.py gui:=false use_sim_time:=true

# หุ่นจริง (state_estimator ส่ง TF, MCU ส่ง joint state)
ros2 launch ballbot_description display.launch.py \
     gui:=false fake_odom:=false joint_states_topic:=/wheel_commanded_state
```

| argument | default | ความหมาย |
|---|---|---|
| `gui` | `true` | เปิด slider หมุนล้อ (`joint_state_publisher_gui`) |
| `fake_odom` | `true` | ส่ง TF `odom → base_link`, `odom → ball_link` แบบคงที่ (หุ่นยืนนิ่ง) |
| `joint_states_topic` | `/joint_states` | topic `JointState` ของ `wheel_1_joint` … `wheel_3_joint` |
| `rviz` | `true` | เปิด RViz พร้อม `rviz/ballbot.rviz` |
| `use_sim_time` | `false` | ตั้ง `true` เมื่อใช้คู่กับ Gazebo |

---

## 1.3 Data flow

### ROS architecture

แต่ละกล่องคือ node พร้อม topic ที่ publish / subscribe ลูกศรคือ topic ที่ส่งระหว่าง node

![ballbot ROS architecture](src/ballbot_control/docs/ros_architecture.svg)

### Data flow

ลูกศรคือ topic ที่ส่งระหว่าง node วงลูปควบคุม 200 Hz เป็นสีน้ำเงิน

![ballbot_control data flow](src/ballbot_control/docs/dataflow.svg)

<details>
<summary>ตาราง topic ทั้งหมด</summary>

| topic | type | จาก → ถึง |
|---|---|---|
| `/cmd_vel_gui` | `geometry_msgs/Twist` | `command_interface` หรือ `gui_bridge` → `cmd_vel_mux` |
| `/cmd_vel` | `geometry_msgs/Twist` | `cmd_vel_mux` → `lqr_controller` |
| `/imu/data` | `sensor_msgs/Imu` | Gazebo (bridge) → `state_estimator`, `safety_supervisor` |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` → `state_estimator` |
| `/ballbot/state` | `std_msgs/Float64MultiArray` | `state_estimator` → `lqr_controller`, `gui_bridge` |
| `/odom` | `nav_msgs/Odometry` | `state_estimator` |
| `/motor_enable` | `std_msgs/Bool` | `safety_supervisor` หรือ `gui_bridge` → `lqr_controller` |
| `/virtual_accel_cmd` | `geometry_msgs/Twist` | `lqr_controller` → `wheel_allocation` (Tx, Ty, Tz) |
| `/wheel_effort_controller/commands` | `std_msgs/Float64MultiArray` | `wheel_allocation` → Gazebo (effort [N·m], clip ±2.5) |
| `/wheel_cmd` | `std_msgs/Float64MultiArray` | `wheel_allocation` → MCU หุ่นจริง |
| `/ballbot/mode`, `/ballbot/pose` | `String`, `turtlesim/Pose` | `gui_bridge` → Web GUI |
| `/goal_pose`, `/ballbot/command`, `/ballbot/estop` | `PoseStamped`, `String`, `Bool` | Web GUI → `gui_bridge` |

</details>

ตรวจระหว่างรัน:

```bash
ros2 node list
ros2 control list_controllers      # ต้องเห็น wheel_effort_controller  active
ros2 topic echo /ballbot/state
ros2 topic hz /imu/data
```

แก้รูป: แก้ตาราง node / เส้นใน [`ballbot_control/docs/make_diagrams.py`](src/ballbot_control/docs/make_diagrams.py) แล้วรัน
`python3 make_diagrams.py` ในโฟลเดอร์ `docs/` (ได้ `dataflow` และ `ros_architecture` ทั้ง `.svg` และ `.png` สำหรับใส่รายงาน)

---

## 1.4 แก้พารามิเตอร์

| ต้องการแก้ | ไฟล์ |
|---|---|
| ค่าทางกายภาพ (มวล, รัศมี, มุมล้อ, inertia) | `ballbot_description/config/ballbot_params.yaml` (URDF อ่านจากไฟล์นี้) |
| ความเร็ว / ทิศแกน / เงื่อนไข E-Stop ของ GUI | `ballbot_control/config/gui_bridge.yaml` |
| controller ของ ros2_control (200 Hz, effort) | `ballbot_description/config/controllers.yaml` |

> **ค่าที่ hard-code ซ้ำในโค้ด:** ถ้าแก้ `ballbot_params.yaml` ต้องแก้ไฟล์เหล่านี้ตามด้วย
> - `state_estimator.py`: `r_K`, `r_W`, `alpha`
> - `wheel_allocation.py`: `alpha`, `max_effort`
> - `lqr_controller.py`: เมทริกซ์ A, B และน้ำหนัก Q, R
>   (คำนวณ A, B ใหม่ได้ด้วย `New Manipulation and State_space/Manipulator_with_StateSpace.py`)

---

## 1.5 แก้ปัญหา

| อาการ | สาเหตุ / วิธีแก้ |
|---|---|
| หุ่นไม่ขยับ / ล้มทันทีหลัง launch | controller ไม่ขึ้น: log ต้องมี `Configured and activated wheel_effort_controller` ถ้าไม่มี ให้ดูสองข้อถัดไป |
| launch ใหม่แล้วหุ่นไม่ตอบสนอง | Gazebo ตัวเก่าค้างอยู่หลัง Ctrl+C: `pkill -9 -f "gz sim"` แล้ว launch ใหม่ |
| `symbol lookup error ... /snap/core20/...libpthread` | terminal จาก VS Code (snap) launch ล้างตัวแปรให้แล้ว ถ้ายังเจอ ให้รันจาก terminal ปกติ (Ctrl+Alt+T) |
| หน้าเว็บขึ้น **Demo** หุ่นในซิมไม่ตาม | ยังไม่ได้ต่อ rosbridge: ตรวจว่ารัน `gazebo_gui.launch.py` (ไม่ใช่ `gazebo_sim`) แล้วกด Reload |
| `ros2 topic ...` ไม่เห็น topic ของซิม | `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| กดปุ่ม Reset ใน Gazebo แล้ว GUI ขึ้น ESTOP | เวลาซิมย้อนกลับ: ใช้ E-Stop → Release ในหน้าเว็บแทนปุ่ม Reset |
| หน้าต่าง "ros2 has stopped unexpectedly" | node ถูกปิดแรงๆ ไม่ใช่ปัญหาของโค้ด กด Don't send |
| ตำแหน่งบนแผนที่ไม่ตรงกับ Gazebo | ตำแหน่งมาจาก odometry จึงคลาดได้หลายเซนติเมตร |

---

## 1.6 รายละเอียด URDF

### Tree

```
base_link            ศูนย์กลางบอล ไม่มี inertia (KDL ไม่รองรับ root ที่มี inertia)
└─ base_to_body (fixed)
   body_link         m_A, I_A ที่ CM สูง l จากศูนย์บอล  visual: plate + column + stepper 3 ตัว
   ├─ wheel_1_joint (continuous) → wheel_1_link   β = 0°
   ├─ wheel_2_joint (continuous) → wheel_2_link   β = 120°
   ├─ wheel_3_joint (continuous) → wheel_3_link   β = 240°
   └─ imu_joint (fixed) → imu_link
ball_link            ไฟล์แยก (ball.urdf.xacro) เพราะบอลแค่สัมผัสล้อ ไม่ได้ต่อด้วย joint
```

- แกนล้อ i ใน `base_link`: a_i = (−cosα·cosβ_i, −cosα·sinβ_i, sinα) ชี้เข้าหาแกนหุ่นและเอียงขึ้น
- ทิศบวกของ joint = หมุนตามกฎมือขวารอบ a_i → **`wheel_allocation.py` และเฟิร์มแวร์ต้องใช้ทิศเดียวกัน**

### ตรวจ URDF

```bash
cd /home/pakin/Ballbot-Modeling-and-Control-with-Interface
xacro src/ballbot_description/urdf/ballbot.urdf.xacro > /tmp/ballbot.urdf
check_urdf /tmp/ballbot.urdf
urdf_to_graphviz /tmp/ballbot.urdf      # ได้ PDF ของ tree ไว้แนบรายงาน
```

### Meshes

`meshes/body.stl`, `omni_wheel.stl`, `ball.stl` แปลงจาก `FullCAD_and_Ball.STEP` (หน่วยเมตร)

- `body.stl` อยู่ใน frame `base_link` (origin = ศูนย์บอล)
- `omni_wheel.stl` อยู่ใน frame ของ `wheel_1_joint` (z = แกนเพลา) ใช้ซ้ำทั้ง 3 ล้อ
- ใช้เป็น visual เท่านั้น collision เป็นรูปทรงพื้นฐานเสมอ (`use_mesh:=false` เพื่อปิด mesh)
- ถ้าแก้ CAD ต้องสร้าง mesh ใหม่

### เชื่อมกับหุ่นจริง

| ใคร | ต้องทำ |
|---|---|
| `ballbot_mcu_node` | ส่ง `/wheel_commanded_state` (JointState) ชื่อ `wheel_1_joint`, `wheel_2_joint`, `wheel_3_joint` |
| `state_estimator` | ส่ง TF `odom → base_link` = (x, y, r_K) + orientation ของ body จาก IMU *(ยังไม่ได้ทำ)* |
| `state_estimator` | ส่ง TF `odom → ball_link` = (x, y, r_K) + การหมุนของบอล *(ยังไม่ได้ทำ)* |
| IMU | `header.frame_id = imu_link` |

---

# ส่วนที่ 2 — Web GUI และผลการทดสอบ

เอกสารนี้อธิบายว่า `web/ballbot_console.html` ต่อกับ node ใน `ballbot_control` อย่างไร

---

## 2.1 ไฟล์

| ไฟล์ | ทำอะไร |
|---|---|
| `scripts/gui_bridge.py` | ตัวกลางระหว่าง GUI กับ LQR |
| `config/gui_bridge.yaml` | พารามิเตอร์ของ gui_bridge |
| `launch/gazebo_gui.launch.py` | `gazebo_sim.launch.py` (ปิด safety_supervisor) + rosbridge + gui_bridge |
| `web/ballbot_console.html` | หน้าเว็บ GUI (ไฟล์เดียว ไม่ใช้ library ภายนอก) |
| `gz_systems/ballbot_sim_reset.py` | system ของ Gazebo (Python) ที่ gui_bridge โหลดตอน Release ครั้งแรก: วางบอลและหุ่นที่ (0, 0) และหยุดความเร็วทุก link / joint |
| `launch/gazebo_sim.launch.py` | เพิ่ม argument `safety_supervisor` (default `true`) |
| `CMakeLists.txt`, `package.xml` | ติดตั้ง `gui_bridge.py`, `config/`, `web/` และเพิ่ม dependency `turtlesim`, `rosbridge_server` |

ทำไมต้องปิด `safety_supervisor` ตอนใช้ GUI: ทั้ง `safety_supervisor` และ `gui_bridge` publish `/motor_enable`
ถ้าเปิดพร้อมกัน สองตัวจะเขียนทับกัน เช่นกด E-Stop แล้ว safety_supervisor ส่ง `true` กลับ
ตอนใช้ GUI ให้ `gui_bridge` ตรวจหุ่นล้มแทน (ดู [2.5](#25-สถานะและปุ่มใน-gui))

---

## 2.2 ติดตั้งและรัน

```bash
sudo apt install ros-jazzy-rosbridge-suite ros-jazzy-turtlesim

source /opt/ros/jazzy/setup.bash
cd /home/pakin/Ballbot-Modeling-and-Control-with-Interface
colcon build --symlink-install --packages-select ballbot_description ballbot_control
source install/setup.bash

ros2 launch ballbot_control gazebo_gui.launch.py          # เปลี่ยน port: port:=9091
```

จากนั้น
1. เปิดไฟล์นี้ในเบราว์เซอร์
   ```bash
   xdg-open /home/pakin/Ballbot-Modeling-and-Control-with-Interface/install/ballbot_control/share/ballbot_control/web/ballbot_console.html
   ```
2. หน้าเว็บต่อ `ws://localhost:9090` ให้เองทันที (ถ้า rosbridge ยังไม่ขึ้น จะลองใหม่ทุก 2 s)
   ไม่ต้องกด Connect ถ้าแถบบนยังขึ้น **Demo** แปลว่ายังต่อไม่ได้
3. badge ซ้ายบนควรขึ้น 🟢 **Link OK** และ 🟢 **Balancing** เพราะในซิม LQR ทรงตัวตั้งแต่เริ่ม
4. **คลิกบนแผนที่** หุ่นจะวิ่งไปจุดนั้น หรือพิมพ์ x, y แล้วกด Send goal กด `Esc` เพื่อยกเลิก

ปุ่ม **Demo** ใช้หุ่นจำลองในเบราว์เซอร์ ไม่ต้องรัน ROS (หรือเปิด `ballbot_console.html?demo`)
ต่อ rosbridge เครื่องอื่น: เปิด `ballbot_console.html?ws=ws://<ip>:9090` หรือแก้ช่อง URL แล้วกด Connect

> **ห้ามรัน `command_interface.py` (คีย์บอร์ด WASD) พร้อมกับ GUI**
> มันส่ง `/cmd_vel_gui` ทุก 0.1 s ตลอดเวลา จะเขียนทับคำสั่งจาก GUI

เปิด GUI จากเครื่องอื่นใน LAN: ใช้ `ws://<ip ของเครื่องที่รัน sim>:9090` และเปิด port 9090 ใน firewall
DDS ยังจำกัดไว้ที่ localhost เหมือนเดิม เพราะ rosbridge คุยผ่าน websocket ไม่ได้ผ่าน DDS

---

## 2.3 Topic ที่เกี่ยวกับ GUI

### GUI ↔ gui_bridge

| Topic | Type | ทิศ | ความหมาย |
|---|---|---|---|
| `/ballbot/command` | std_msgs/String | GUI → bridge | arm, disarm, start_balance, stop_balance, cancel_goal, estop, release_estop |
| `/ballbot/estop` | std_msgs/Bool | GUI → bridge | true = หยุดฉุกเฉิน, false = ปลด |
| `/goal_pose` | geometry_msgs/PoseStamped | GUI → bridge | ตำแหน่งเป้าหมาย x, y [m] ใน frame `odom` (ไม่ใช้ orientation) |
| `/ballbot/mode` | std_msgs/String | bridge → GUI | IDLE / ARMED / BALANCING / MOVING / ESTOP (20 Hz) |
| `/ballbot/pose` | turtlesim/msg/Pose | bridge → GUI | x, y [m], theta = yaw [rad], ความเร็ว (20 Hz) |

### gui_bridge ↔ ระบบเดิม

| Topic | Type | ทิศ | ความหมาย |
|---|---|---|---|
| `/ballbot/state` | std_msgs/Float64MultiArray | state_estimator → bridge | อ่าน th_x, th_y (มุมเอียง), phi_x, phi_y (ตำแหน่ง), th_z (yaw) |
| `/motor_enable` | std_msgs/Bool | bridge → lqr_controller | true เฉพาะ BALANCING / MOVING (ส่งทุก 0.2 s และทุกครั้งที่เปลี่ยน) |
| `/cmd_vel_gui` | geometry_msgs/Twist | bridge → cmd_vel_mux → `/cmd_vel` | ความเร็วลูกบอล **rad/s** ส่งเฉพาะตอน MOVING (ส่ง 0 หนึ่งครั้งเมื่อออกจาก MOVING) |

### GUI อ่านตรงจาก Gazebo

| Topic | Type | ใช้ใน GUI |
|---|---|---|
| `/imu/data` | sensor_msgs/Imu | Attitude, กราฟ, Link OK |
| `/joint_states` | sensor_msgs/JointState | ความเร็ว `wheel_1_joint` … `wheel_3_joint` |
| `/odom` | nav_msgs/Odometry | ตำแหน่ง (ทางเลือก เลือกได้ใต้แผนที่) |
| `/rosout` | rcl_interfaces/Log | Event log (log ของทุก node รวม gui_bridge) |

ในซิมไม่มี `/battery_state` ช่อง Battery จึงขึ้น N/A แต่ไม่บล็อกการ Arm

---

## 2.4 การแปลงหน่วย

ลูกบอลกลิ้งไม่ไถล (v = ω · r_K) จึงได้

```
x [m]   = x_sign · r_K · phi_x          x_sign = +1
y [m]   = y_sign · r_K · phi_y          y_sign = −1   (หมุนรอบแกน +x → ลูกบอลไปทาง −y)
cmd_vel.linear.x [rad/s] = x_sign · vx [m/s] / r_K
cmd_vel.linear.y [rad/s] = y_sign · vy [m/s] / r_K          r_K = 0.08998 m
```

สูตรเดียวกับ `/odom` ของ `state_estimator` และตรงกับคีย์บอร์ดเดิม: ปุ่ม `a` (สไลด์ซ้าย = +y) ส่ง `vy = −2.5`

ตัวควบคุมตำแหน่ง: `v = kp · (goal − pos)` จำกัดขนาดไม่เกิน `max_speed`
ถึงเป้าเมื่อห่างไม่เกิน `goal_tolerance` (5 cm) แล้วกลับเป็น BALANCING

**ตรวจทิศครั้งแรก:** คลิกเป้าหมายด้านซ้ายของหุ่นบนแผนที่ (+y)
- ถ้าหุ่นวิ่งไปทางขวา หรือเส้นทางบนแผนที่วิ่งหนีเป้าหมาย ให้แก้เป็น `y_sign: 1.0` ใน `config/gui_bridge.yaml`
- แกน x ก็ทดสอบแบบเดียวกัน
- ถ้า build ด้วย `--symlink-install` ไม่ต้อง build ใหม่ แค่รัน launch ใหม่

`max_speed: 0.20` m/s เท่ากับ 2.2 rad/s ใกล้กับคีย์บอร์ดเดิม (2.5 rad/s)
`lqr_controller` ยัง ramp และ smooth คำสั่งซ้ำอีกชั้น (`max_accel_xy = 2.5` rad/s², `smooth_tau = 0.15` s)

---

## 2.5 สถานะและปุ่มใน GUI

| ปุ่ม / เหตุการณ์ | ผลใน gui_bridge | ผลกับ LQR |
|---|---|---|
| เริ่มรันในซิม | เริ่มที่ `BALANCING` (`start_state`) | `/motor_enable = true` |
| คลิกแผนที่ / Send goal | → `MOVING` วิ่งไปเป้า แล้วกลับ `BALANCING` เมื่อห่างไม่เกิน 5 cm | `/cmd_vel_gui` |
| Cancel / Esc | → `BALANCING` | ส่งความเร็วศูนย์ |
| Stop balance | → `ARMED` | `/motor_enable = false` (หุ่นในซิมจะล้ม) |
| Disarm | → `IDLE` | `/motor_enable = false` |
| Emergency Stop | → `ESTOP` | `/motor_enable = false` |
| เอียงเกิน 20° ขณะทรงตัว | → `ESTOP` อัตโนมัติ | `/motor_enable = false` |
| `/ballbot/state` หายเกิน 0.5 s ขณะทรงตัว | → `ESTOP` อัตโนมัติ | `/motor_enable = false` |
| Release E-Stop (ในซิม) | วางบอลและหุ่นตั้งตรงที่ (0, 0) และหยุดนิ่ง ด้วย `gz_systems/ballbot_sim_reset.py` แล้ว → `BALANCING` ทันที (ถ้าไม่ตั้งตรงภายใน 3 s → `ESTOP` อีกครั้ง) | `/motor_enable = true` |
| Release E-Stop (หุ่นจริง) | → `IDLE` | ต้องกด Arm → Start balance เอง |
| Arm → Start balance | ใช้กับหุ่นจริง (เอียงต้องไม่เกิน 5°) | `/motor_enable = true` ตอน Start balance |

- ระบบเดิมไม่มีโหมด "ARMED" แยก: `ARMED` ใน GUI จึงยังไม่เปิด LQR
- การตรวจล้มอัตโนมัติเริ่มทำงานหลังหุ่นตั้งตรง (< 5°) ต่อเนื่อง 1 s (`safety_settle`)
  ช่วง spawn หุ่นอาจเอียงก่อนถูก reset ให้ตั้งตรง จึงต้องรอ ไม่อย่างนั้นจะเข้า ESTOP ทันทีตอนเริ่ม
- ขณะอยู่ใน `ESTOP` ระบบรับเฉพาะคำสั่ง release คำสั่งอื่นจะถูกปฏิเสธ (มีข้อความใน Event log)

---

## 2.6 พารามิเตอร์ (`config/gui_bridge.yaml`)

| พารามิเตอร์ | default | ความหมาย |
|---|---|---|
| `r_K` | 0.08998 | รัศมีลูกบอล [m] (ต้องตรงกับ `ballbot_params.yaml`) |
| `x_sign`, `y_sign` | 1.0, −1.0 | ทิศแกน (ดู [2.4](#24-การแปลงหน่วย)) |
| `max_speed` | 0.20 | ความเร็วสูงสุดตอนวิ่งไปเป้า [m/s] |
| `kp` | 1.0 | gain ของตัวควบคุมตำแหน่ง [1/s] |
| `goal_tolerance` | 0.05 | ระยะถือว่าถึงเป้า [m] (ต้องเท่ากับ `goalTolM` ในไฟล์ html) |
| `tilt_limit_deg` | 20 | เอียงเกินนี้ → ESTOP |
| `start_tilt_deg` | 5 | เงื่อนไขมุมเอียงของ arm / start_balance / release |
| `state_timeout` | 0.5 | `/ballbot/state` หายเกินนี้ → ESTOP [s] |
| `safety_settle` | 1.0 | ต้องตั้งตรงนานเท่านี้ก่อนเริ่มตรวจล้ม [s] |
| `start_state` | BALANCING | สถานะเริ่มต้น (หุ่นจริงใช้ `IDLE`) |
| `sim_reset_on_release` | true | release แล้ว reset model ใน Gazebo |
| `gz_world` | empty | ชื่อ world ที่ใช้ใน `gz service` |
| `ball_spawn_z`, `robot_spawn_z` | 0.090, 0.092 | ความสูงที่วางบอล / หุ่นตอน release ในซิม (= ความสูง spawn ใน `gazebo_sim.launch.py`) |
| `rate` | 20 | ความถี่ loop [Hz] |

---

## 2.7 ใช้กับหุ่นจริง

แก้ `config/gui_bridge.yaml`:
```yaml
start_state: "IDLE"            # ต้องกด Arm -> Start balance เอง
sim_reset_on_release: false    # ไม่มี gz บนหุ่นจริง
```
รันโดยไม่ใช้ Gazebo: `state_estimator`, `lqr_controller`, `wheel_allocation`, `cmd_vel_mux`, rosbridge และ gui_bridge
**ห้ามรัน `safety_supervisor` พร้อม gui_bridge** (ดู [2.1](#21-ไฟล์))

```bash
ros2 run ballbot_control state_estimator.py &
ros2 run ballbot_control lqr_controller.py &
ros2 run ballbot_control wheel_allocation.py &
ros2 run ballbot_control cmd_vel_mux.py &
ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
ros2 run ballbot_control gui_bridge.py --ros-args \
    --params-file /home/pakin/Ballbot-Modeling-and-Control-with-Interface/install/ballbot_control/share/ballbot_control/config/gui_bridge.yaml \
    -p start_state:=IDLE -p sim_reset_on_release:=false
```

ปุ่ม E-Stop บนเว็บต้องพึ่ง WiFi หุ่นจริงจึงต้องมี E-Stop ฮาร์ดแวร์ด้วย

---

## 2.8 ข้อจำกัดที่ควรรู้

1. **`lqr_controller.py` เริ่มด้วย `motor_enabled = True`** ไม่รอคำสั่ง ซึ่งเหมาะกับซิม
   บนหุ่นจริง gui_bridge (`start_state: IDLE`) จะส่ง `false` ทันทีที่เริ่ม แต่ระหว่างที่ gui_bridge ยังไม่ขึ้น LQR ยังสั่งมอเตอร์อยู่
2. **`state_estimator.py` รีเซ็ต `phi` เป็น 0 เมื่อเอียงเกิน 0.70 rad (40°)** ตำแหน่งบนแผนที่จึงกระโดดกลับ (0,0) เมื่อหุ่นล้ม
3. **ตำแหน่ง `phi` วัดในแกนของตัวหุ่น** ถ้าหุ่นหมุน yaw ไปมาก ตำแหน่งบนแผนที่จะเพี้ยน
   ปัญหานี้ไม่ค่อยเกิด เพราะ LQR คุม yaw ให้คงที่ และ gui_bridge ไม่สั่งหมุน
4. `state_estimator` ส่ง `/odom` แต่ไม่ส่ง TF `odom → base_link`
5. ตำแหน่งบนแผนที่มาจาก odometry (อินทิเกรตความเร็วล้อ) จึงคลาดจากตำแหน่งจริงใน Gazebo ได้หลายเซนติเมตร และสะสมมากขึ้นเมื่อวิ่งไปมา
6. ปุ่ม Reset ใน Gazebo GUI ทำให้เวลาซิมย้อนกลับ gui_bridge จะรีเซ็ตตัวจับเวลาให้เอง แต่ควรใช้ E-Stop → Release ในเว็บแทน

---

## 2.9 แก้ปัญหา

| อาการ | ตรวจ |
|---|---|
| หน้าต่าง "ros2 has stopped unexpectedly" | เกิดเมื่อ node ถูกปิดแรงๆ (เช่น `pkill -9`) ไม่ใช่ปัญหาของโค้ด กด Don't send |
| หุ่นไม่ขยับเลย / ล้มทันที | ใน log ต้องมี `Configured and activated wheel_effort_controller` ถ้าไม่มี ล้อจะไม่ได้แรงบิด ดูสองข้อถัดไป |
| `gz sim gui: symbol lookup error ... /snap/core20/...libpthread` | terminal เปิดจาก VS Code แบบ snap: `gazebo_sim.launch.py` ล้างตัวแปร GTK/GIO ของ snap ให้แล้ว ถ้ายังเจอ ให้รันจาก terminal ปกติ (Ctrl+Alt+T) |
| รันซ้ำแล้วหุ่นไม่ตอบสนอง / มีหุ่นซ้อน | Gazebo ตัวเก่าค้างอยู่หลังกด Ctrl+C: `pkill -9 -f "gz sim"` แล้วค่อย launch ใหม่ |
| Connecting… ค้าง | rosbridge รันหรือยัง: `ros2 node list \| grep rosbridge` |
| No IMU data | `ros2 topic hz /imu/data` (มาจาก ros_gz_bridge) |
| no pose | `ros2 topic hz /ballbot/pose` และ `ros2 topic hz /ballbot/state` |
| Event log: `rosbridge: … turtlesim` | ยังไม่ได้ติดตั้ง `ros-jazzy-turtlesim` |
| คลิกแล้วหุ่นไม่ขยับ | สถานะต้องเป็น Balancing / `ros2 topic echo /cmd_vel` / ปิด command_interface |
| กด E-Stop แล้ว LQR ยังทำงาน | มี `safety_supervisor` รันอยู่: `ros2 node list` (ต้องไม่มี) |
| หุ่นวิ่งกลับทิศ | แก้ `x_sign` / `y_sign` (ดู [2.4](#24-การแปลงหน่วย)) |
| `ros2 topic …` ไม่เห็น topic ของ sim | `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` ใน terminal นั้น |

ทดสอบ bridge ด้วยมือ:
```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /ballbot/mode
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: odom}, pose: {position: {x: 0.5, y: 0.0}}}"
ros2 topic echo /cmd_vel_gui
ros2 topic pub --once /ballbot/command std_msgs/msg/String "{data: estop}"
ros2 topic pub --once /ballbot/command std_msgs/msg/String "{data: release_estop}"
```

---

## 2.10 ทดสอบสุ่มเป้าหมาย + กราฟ error (`scripts/goal_test.py`)

สุ่มเป้าหมาย N จุดในวงกลมรัศมี `--radius` แล้วส่งเข้า `/goal_pose` ทีละจุด รอจน gui_bridge กลับเป็น BALANCING
(ถึงเป้า) แล้วค้างไว้ `--settle` วินาที ก่อนส่งจุดถัดไป ถ้าหุ่นล้ม (ESTOP) จะ release แล้วทำต่อ

```bash
ros2 launch ballbot_control gazebo_gui.launch.py                     # terminal 1
ros2 run ballbot_control goal_test.py -n 8 --radius 1.0 --seed 42    # terminal 2
ros2 run ballbot_control goal_test.py --plot test_results/goal_test/<วันที่>/log.csv   # plot ใหม่จาก log เดิม
```

ผลลัพธ์อยู่ในโฟลเดอร์ `test_results/goal_test/<วันที่>/` (หรือ `--out`):

| ไฟล์ | เนื้อหา |
|---|---|
| `log.csv` | ทุก sample ของ `/ballbot/state` (200 Hz): เป้า, ตำแหน่ง odom, ตำแหน่งจริงจาก Gazebo, มุมเอียง, mode |
| `goal_test_overview.png` | เส้นทาง XY, x/y เทียบเป้า, ระยะห่างจากเป้า (log scale), มุมเอียง |
| `goal_test_errors.png` | error ค้าง (เฉลี่ย 1 s สุดท้าย), overshoot, เวลาถึงเป้าเทียบระยะทาง |
| `goal_test_convergence.png` | error ของทุกเป้าซ้อนกัน นับเวลาจากตอนส่งเป้า |
| `summary.txt`, `goals.json` | ตารางค่าต่อเป้า และค่าที่ใช้รัน |

- `|e| odom` = ระยะจากเป้าตามที่ตัวควบคุมเห็น, `|e| true` = ระยะจากเป้าของลูกบอลจริงใน Gazebo
  (อ่านจาก `/world/empty/pose/info` ผ่าน gz.transport โดยตรง เพราะ ros_gz_bridge ทิ้งชื่อ model) ส่วนต่างคือ odometry drift
- ปิด ground truth: `--no-ground-truth` (script ใช้เวลาซิม `use_sim_time` จึงใช้ได้เฉพาะในซิม)

### ผลการทดสอบ (seed 42, 8 เป้า, รัศมี 1 m)

ถึงเป้าครบ 8/8 ข้อมูลอยู่ที่ [`test_results/goal_test/seed42/`](test_results/goal_test/seed42/)

| เป้า | ระยะทาง (m) | เวลาถึงเป้า (s) | error ค้าง odom (cm) | error ค้างจริง (cm) | overshoot (cm) | เอียงสูงสุด (°) |
|---|---|---|---|---|---|---|
| 1 | 1.45 | 7.28 | 4.58 | 5.66 | 0.00 | 2.80 |
| 2 | 0.80 | 3.92 | 4.00 | 3.10 | 0.79 | 3.18 |
| 3 | 1.35 | 6.85 | 4.49 | 7.84 | 0.00 | 3.45 |
| 4 | 1.35 | 6.49 | 4.62 | 2.93 | 0.00 | 3.16 |
| 5 | 1.11 | 5.43 | 4.59 | 6.10 | 0.00 | 3.05 |
| 6 | 0.54 | 2.83 | 4.14 | 4.32 | 3.07 | 3.20 |
| 7 | 0.91 | 4.49 | 4.38 | 6.51 | 0.21 | 3.25 |
| 8 | 0.38 | 2.20 | 4.08 | 4.88 | 5.45 | 3.46 |
| **เฉลี่ย** | | **4.93** | **4.36** (max 4.62) | **5.17** (max 7.84) | **1.19** | max **3.46** |

- เวลาถึงเป้า ≈ ระยะทาง / 0.2 m/s + ~0.5 s (ความเร็วถูกจำกัดที่ `max_speed` 0.2 m/s)
- error ค้างประมาณ 4–5 cm ใกล้ `goal_tolerance` 5 cm และหลังถึงเป้าหุ่นแกว่งรอบเป้า 0.2–6 cm คาบ ~3 s
  (hold ของ gui_bridge ใช้ kp = 1 ร่วมกับความหน่วงของ LQR)
- odometry drift เฉลี่ย 3.03 cm (ตำแหน่งที่ตัวควบคุมเห็นต่างจากตำแหน่งจริงใน Gazebo)
- ตอนส่งเป้าใหม่ error เพิ่มขึ้นช่วงสั้นๆ ก่อนลด เพราะ ballbot ต้องถอยลูกบอลเพื่อเอียงตัวไปทางเป้าก่อน (non-minimum phase)

#### กราฟภาพรวม (`goal_test_overview.png`)

![goal test overview](test_results/goal_test/seed42/goal_test_overview.png)

- **XY trajectory (ซ้ายบน):** เส้นทางที่หุ่นวิ่งจากจุดเริ่ม (จุดน้ำเงิน) ผ่านเป้า G1–G8 (กากบาท วงเขียว = รัศมี 5 cm)
  เส้นทึบคือตำแหน่งที่ตัวควบคุมคำนวณจาก odometry เส้นประคือตำแหน่งจริงใน Gazebo
  สองเส้นห่างกันประมาณ 3 cm ตลอดทาง คือ odometry drift
- **Position vs goal (ขวาบน 2 ช่อง):** ตำแหน่ง x และ y เทียบเวลา เส้นจุดคือค่าเป้า แถบสีเทาแต่ละช่วงคือเป้าแต่ละจุด
  หุ่นวิ่งเป็นเส้นตรงด้วยความเร็วคงที่ 0.2 m/s แล้วแกว่งเล็กน้อยรอบเป้าก่อนไปเป้าถัดไป
- **Body tilt (ซ้ายล่าง):** มุมเอียงของตัวหุ่น ไม่เกิน ±3.5° ตลอดการทดสอบ ยอดเอียงเกิดตอนเริ่มวิ่งและตอนเบรก
- **Position error (ขวาล่าง):** ระยะจากเป้า (สเกล log) error ลดลงต่อเนื่องจนต่ำกว่าเส้น tolerance 5 cm
  แล้วแกว่งขึ้นลงอยู่ระหว่าง 0.2–6 cm เพราะ hold ของ gui_bridge ดึงหุ่นกลับเข้าเป้าอยู่ตลอด

#### กราฟการลู่เข้าของ error (`goal_test_convergence.png`)

![goal test convergence](test_results/goal_test/seed42/goal_test_convergence.png)

นำ error ของทุกเป้ามาซ้อนกัน โดยนับเวลาจากตอนส่งเป้า
- ช่วง 0–0.7 s แรก error เพิ่มขึ้นเล็กน้อย เพราะหุ่นต้องถอยลูกบอลเพื่อเอียงตัวไปทางเป้าก่อน (non-minimum phase)
- จากนั้น error ลดลงเป็นเส้นตรงขนานกันทุกเป้า ความชันคือความเร็วสูงสุด 0.2 m/s
  เวลาถึงเป้าจึงขึ้นกับระยะทางอย่างเดียว (ประมาณระยะทาง / 0.2 + 0.5 s)
- ทุกเป้าลงมาอยู่ใต้เส้นประ 5 cm ได้ และไม่มี overshoot ขนาดใหญ่

---

## 2.11 ทดสอบผลักหุ่น (`scripts/push_test.py`)

ผลักตัวหุ่น (ที่จุดศูนย์กลางมวลของ body) ในแนวนอนด้วยแรงหลายระดับ (default 10–80 N, 8 ระดับ)
นานระดับละ `--duration` (default 10 ms ตามเวลาซิม) แล้ววัดว่าหุ่นกลับมาทรงตัวได้หรือไม่ และใช้เวลาเท่าไร

```bash
# สคริปต์เปิด gazebo_gui.launch.py เอง และเปิดซิมใหม่ทุกครั้งที่หุ่นล้ม (ห้ามเปิดซิมอื่นค้างไว้)
ros2 run ballbot_control push_test.py --launch
ros2 run ballbot_control push_test.py --launch --fall-deg 60 --repeats 3 --duration 0.02
ros2 run ballbot_control push_test.py --plot test_results/push_test/<วันที่>/log.csv     # plot ใหม่
```

- แรงผลักใช้ system `ApplyLinkWrench` ของ Gazebo ที่สคริปต์โหลดเข้า world ตอนเริ่ม (`empty.sdf` ไม่มี system นี้)
  และผลักที่ `base_link` เพราะ fixed joint ทำให้ `body_link` ถูกรวมเข้า `base_link` ใน SDF
- `--fall-deg` คือเกณฑ์ว่าล้ม และส่งเป็น `tilt_limit_deg:=` ให้ launch ด้วย (มุมที่ gui_bridge สั่ง E-stop)
  ค่า default 20° เท่ากับระบบจริง ถ้าตั้งสูงขึ้น เช่น 60° จะดูได้ว่า LQR รับแรงผลักได้แค่ไหนเมื่อไม่มี safety ตัด
- `--launch` เปิดซิมใหม่ทุกครั้งที่หุ่นล้ม ทุกระดับแรงจึงเริ่มจากสภาพซิมที่สะอาดเท่ากัน
  (ผลในหัวข้อนี้รันด้วย `--launch`) ถ้าไม่ใช้ สคริปต์จะใช้ Release E-stop ของ gui_bridge แทน
- ตัวชี้วัด (นับเวลาจากตอนเริ่มผลัก)
  - `t_tilt`: มุมเอียงกลับเข้า ±1° แล้วไม่ออกอีก (กลับมาทรงตัวได้)
  - `t_balance`: นิ่งสนิท คือเอียงไม่เกิน 0.5° และลูกบอลวิ่งช้ากว่า 0.01 m/s
  - `t_return`: นิ่งสนิทและกลับมาห่างจากจุดเดิมไม่เกิน 2 cm (วัดจากตำแหน่งจริงใน Gazebo)
- ผลลัพธ์: `push_response.png` (2.5 s แรกหลังผลัก แยกแถวตามแรง: มุมเอียง, ระยะจากจุดเดิม, ความเร็ว),
  `push_metrics.png` (เวลากลับมาทรงตัว, มุมเอียงสูงสุด, ระยะที่เคลื่อน, ความเร็วสูงสุดเทียบ impulse), `summary.txt`

### ผลการทดสอบ (10–80 N 8 ระดับ, ระดับละ 3 ครั้ง, พัลส์ 10 ms ทิศ +x)

```bash
ros2 run ballbot_control push_test.py --launch --fall-deg 20 --repeats 3 --out test_results/push_test/repeat10-80_estop20deg
ros2 run ballbot_control push_test.py --launch --fall-deg 60 --repeats 3 --out test_results/push_test/repeat10-80_estop60deg
```

ข้อมูลอยู่ที่ [`test_results/push_test/repeat10-80_estop20deg/`](test_results/push_test/repeat10-80_estop20deg/) (E-stop 20° ค่าปัจจุบันของระบบ)
และ [`test_results/push_test/repeat10-80_estop60deg/`](test_results/push_test/repeat10-80_estop60deg/) (E-stop 60° ไม่มี safety ตัดก่อน)
ตัวเลขในตารางคือค่าเฉลี่ยของครั้งที่รอด ในวงเล็บคือค่าต่ำสุด–สูงสุด

**E-stop 20°**

| แรง (N) | impulse (N·s) | รอด | t_tilt (s) | t_balance (s) | เอียงสูงสุด (°) | ห่างจุดเดิมจริง (cm) |
|---|---|---|---|---|---|---|
| 10 | 0.11 | 3/3 | 0.01 (0.01–0.01) | 5.2 (3.4–8.6) | 0.7 (0.7–0.8) | 7.4 (4.5–9.0) |
| 20 | 0.21 | 3/3 | 0.29 (0.18–0.40) | 3.4 (3.4–3.5)¹ | 1.6 (1.5–1.7) | 8.3 (7.3–8.9) |
| 30 | 0.30 | 3/3 | 0.22 (0.10–0.40) | 3.1 (2.9–3.4)¹ | 1.9 (1.5–2.4) | 6.0 (0.2–9.1) |
| 40 | 0.43 | 3/3 | 0.34 (0.28–0.42) | 3.9 (3.8–4.1) | 3.5 (3.1–3.7) | 8.2 (8.0–8.4) |
| 50 | 0.55 | 3/3 | 0.36 (0.28–0.44) | 3.1 (2.6–3.4) | 5.4 (5.2–5.6) | 8.9 (5.9–10.7) |
| 60 | 0.62 | 3/3 | 0.56 (0.33–0.95) | 3.2 (3.2–3.2)¹ | 8.0 (6.7–10.7) | 12.0 (10.1–15.6) |
| 70 | 0.77 | **2/3** | 1.28 (1.03–1.54) | 4.7 (4.5–4.8) | 11.8 (11.6–12.0) | 9.1 (7.7–10.6) |
| 80 | 0.88 | **0/3** | – | – | – | – |

**E-stop 60°**

| แรง (N) | impulse (N·s) | รอด | t_tilt (s) | t_balance (s) | เอียงสูงสุด (°) | ห่างจุดเดิมจริง (cm) |
|---|---|---|---|---|---|---|
| 10 | 0.11 | 3/3 | 0.03 (0.01–0.06) | 3.3 (3.1–3.4) | 0.7 (0.5–1.0) | 8.9 (8.7–9.0) |
| 20 | 0.21 | 3/3 | 0.40 (0.36–0.43) | 3.4 (3.3–3.5) | 1.7 (1.4–1.8) | 8.7 (8.7–8.7) |
| 30 | 0.31 | 3/3 | 0.22 (0.08–0.40) | 3.1 (2.8–3.4)¹ | 2.0 (1.5–2.4) | 6.7 (2.3–9.1) |
| 40 | 0.41 | 3/3 | 0.29 (0.26–0.33) | 3.3 (3.1–3.4)¹ | 3.0 (2.8–3.0) | 7.4 (4.1–9.7) |
| 50 | 0.53 | 3/3 | 0.40 (0.34–0.47) | 3.5 (3.4–3.6) | 5.3 (4.5–5.8) | 11.0 (10.6–11.5) |
| 60 | 0.66 | 3/3 | 0.75 (0.68–0.88) | 3.5 (2.9–4.1)¹ | 8.0 (7.8–8.2) | 6.0 (2.0–8.4) |
| 70 | 0.77 | 3/3 | 1.83 (0.99–2.86) | 5.0 (4.3–6.0) | 13.2 (11.7–16.0) | 8.9 (3.2–13.2) |
| 80 | 0.85 | **0/3** | – | – | – | – |

- `t_tilt` = มุมเอียงกลับเข้า ±1° แล้วไม่ออกอีก, `t_balance` = นิ่งสนิท (เอียง < 0.5° และลูกบอลช้ากว่า 0.01 m/s)
- ¹ มี 1 ใน 3 ครั้งที่ไม่นิ่งตามเกณฑ์ก่อนจบการบันทึก 12 s (หุ่นเริ่มไหลเองตอนท้าย) จึงเฉลี่ยจาก 2 ครั้ง
- impulse ไม่ตรงกับแรง × 10 ms พอดี เพราะนาฬิกาซิมเดินทีละ 1 ms (พัลส์ยาว 10–11 ms)

สรุป

- **ขีดจำกัด:** 10–60 N (impulse ≤ 0.66 N·s) รอดทุกครั้งทั้งสองแบบ (36/36)
  70 N รอด 2/3 เมื่อใช้ E-stop 20° และ 3/3 เมื่อใช้ E-stop 60° ส่วน 80 N ล้มทุกครั้ง (6/6)
  ขีดจำกัดที่ใช้ได้อย่างมั่นใจจึงอยู่ที่ **60 N** โดย 70 N เป็นช่วงเสี่ยง
- **เอียงเพิ่มตามแรงอย่างสม่ำเสมอ:** ~0.7° ที่ 10 N ไปจนถึง ~12–13° ที่ 70 N และแต่ละครั้งที่แรงเท่ากันได้ค่าใกล้กัน
- **เวลากลับมาทรงตัว:** ที่ 10–50 N มุมเอียงกลับเข้า ±1° ภายใน 0.4 s ส่วนที่ 60 N ใช้ ~0.6–0.8 s และ 70 N ใช้ ~1.3–1.8 s เพราะมุมแกว่งเลยไปอีกฝั่งก่อน
  เวลาจนนิ่งสนิทอยู่ที่ ~3–5 s แทบทุกระดับ เพราะส่วนใหญ่เป็นเวลาที่ลูกบอลค่อยๆ ชะลอจนช้ากว่า 0.01 m/s
- **ลักษณะตอนล้ม:** หุ่นเอียงลงลึกถึง −12° หรือมากกว่าในช่วง 0.1 s แรก แล้ว LQR ดึงกลับแรงเกินจนเหวี่ยงเลยไปฝั่งบวกเกิน 20°
  ที่ 70 N ครั้งที่รอดก็ลงไปถึง −12° เหมือนกันแต่เหวี่ยงกลับแค่ +6° ถึง +9° มุมราว −12° จึงเป็นขอบที่ LQR ยังพอรับได้
- **E-stop 20° กับ 60°:** ผลต่างกันแค่ที่ 70 N (2/3 กับ 3/3) ที่ 70 N หุ่นเหวี่ยงไปถึง +6° ถึง +9° อยู่แล้ว
  E-stop 20° จึงอาจตัดในบางครั้ง แต่มีกรณีล้มแค่ครั้งเดียว จึงยังสรุปไม่ได้ว่าเป็นสาเหตุ
- **ไม่กลับจุดเดิม (`t_return` ไม่เกิดเลย):** หุ่นทรงตัวได้แต่หยุดห่างจุดเดิม 2–16 cm (ส่วนมาก 6–11 cm) เพราะ
  - น้ำหนักตำแหน่งใน LQR ต่ำ (`Q phi = 2.5` เทียบ `R = 1200`) จึงดึงกลับจุดเดิมช้ามาก
  - ล้อลื่นตอนโดนผลัก ตำแหน่งที่ odometry เห็นจึงต่างจากตำแหน่งจริง
- ระยะเวลาพัลส์ 10 ms เป็นค่าที่เลือกเอง ถ้าผลักนานกว่านี้หุ่นจะล้มที่แรงต่ำกว่า
- รอบทดลองแรกที่รันระดับละครั้งเดียว 40 และ 50 N ล้ม (ข้อมูลอยู่ใน `test_results/push_test/old/single10-80_estop20deg/`) แต่เมื่อรันซ้ำแบบนี้รอดทุกครั้ง
  ผลครั้งเดียวจึงเชื่อถือไม่ได้ ต้องดูหลายครั้ง

#### กราฟการตอบสนองหลังโดนผลัก (`push_response.png`, E-stop 20°)

![push response 20 deg](test_results/push_test/repeat10-80_estop20deg/push_response.png)

ขยายช่วง 2.5 s แรกหลังผลัก (t = 0) **แถวละหนึ่งระดับแรง** ในแต่ละแถวมี 3 เส้นซ้อนกัน (3 ครั้ง)
ทุกแถวใช้สเกลแกนตั้งเดียวกัน จึงเทียบขนาดระหว่างแถวได้ตรงๆ ครั้งที่ล้มเป็นเส้นประสีแดงและตัดจบที่จุดล้ม (×)
กล่องมุมขวาบนคือค่าเฉลี่ยของครั้งที่รอด แถบเขียวคือเกณฑ์ที่ใช้วัด

- **คอลัมน์ 1, มุมเอียงในทิศที่ผลัก (แถบ ±1°, ▲ = `t_tilt`):**
  - 10–50 N: 3 เส้นแทบทับกัน หุ่นเอียงลง 1–5° แล้วกลับเข้า ±1° ภายใน 0.4 s โดยไม่แกว่งเลยไปอีกฝั่ง
  - 60 N: เอียงลง 7–11° บางครั้งมีจังหวะลงซ้ำรอบที่สอง และเหวี่ยงเลยไปฝั่งบวกเล็กน้อย
  - 70 N: ลงถึง −12° แล้วเหวี่ยงขึ้นไป +6° ถึง +9° และแกว่งอีกรอบก่อนเข้า ±1° ใน ~1–1.5 s ครั้งที่ล้ม (เส้นประ) เหวี่ยงขึ้นเกินกรอบภายใน 0.2 s
  - 80 N: ทั้ง 3 ครั้งลงเกิน −12° แล้วเหวี่ยงขึ้นเกิน 20° ภายใน 0.3 s
- **คอลัมน์ 2, ระยะจากจุดก่อนผลัก (ตำแหน่งจริงใน Gazebo, แถบ 2 cm):** ช่วงแรกหุ่นถูกผลักออกไป 1–5 cm (70 N ไปถึง ~11 cm)
  จากนั้นทุกเส้นไหลออกจากจุดเดิมต่อช้าๆ ไม่กลับเข้าแถบ 2 cm และไปหยุดที่ 6–11 cm ในราว 4–6 s (ตัวเลขในตาราง)
  ระยะนี้ไม่เพิ่มตามแรง (10 N ไหลไกลพอๆ กับ 70 N) จึงไม่ได้มาจากแรงผลัก แต่มาจากตัวควบคุมที่ไม่ดึงหุ่นกลับจุดเดิม
- **คอลัมน์ 3, ความเร็วลูกบอล:** ยอดความเร็วหลังผลักเพิ่มตามแรง (0.1 m/s ที่ 10 N ถึง ~0.4 m/s ที่ 70 N)
  มีครั้งหนึ่งที่ 60 N พุ่งถึง ~1.3 m/s ซึ่งน่าจะเป็นจังหวะที่ลูกบอลลื่น ครั้งนั้นจึงไถลไกลที่สุด (15.6 cm)
  หลังจากนั้นความเร็วลดลงช้าๆ จนต่ำกว่า 0.01 m/s ที่ 2.5–5 s ทุกแรงใช้เวลาใกล้กัน `t_balance` จึงแทบไม่ขึ้นกับแรง
  บางครั้งหลังนิ่งแล้วหุ่นไหลเองอีก ~0.03 m/s ทั้งที่ไม่มีอะไรผลัก ครั้งนั้นจึงไม่ผ่านเกณฑ์นิ่งสนิท (¹ ในตาราง)

---

# ส่วนที่ 3 — Dynamic Modeling & State-Space

เอกสารนี้สรุปขั้นตอนการสร้างแบบจำลองทางคณิตศาสตร์ (**Dynamic Modeling**) ของหุ่นยนต์ **Ballbot** สำหรับใช้ในการจำลองบน **ROS 2 / Gazebo** และการออกแบบตัวควบคุม **Discrete-Time LQR (200 Hz)** โดยอ้างอิงทฤษฎีจากวิทยานิพนธ์ *ETH Zurich (Fankhauser & Gwerder, 2010)* และปรับปรุงสมการให้ตรงกับโครงสร้าง **3 ล้อจริงตามไฟล์ CAD/URDF** ของโปรเจกต์

> ** ภาพรวม (Modeling Pipeline):**
> ```text
> [1. 3D Robot (CAD/URDF)] ──► [2. แยกเป็น 3 ระนาบอิสระ (Pitch, Roll, Yaw)]
>            │
>            ▼
> [3. พลังงาน (Lagrangian)] ──► [4. Manipulator Eq. (M, C, G, f_NP)]
>            │
>            ▼
> [5. Linearization รอบจุดตั้งตรง] ──► [6. State-Space (A, B) & LQR Gain (K)]
>            │
>            ▼
> [7. Torque Allocation] ──► แปลงแรงบิดเสมือน (Tx, Ty, Tz) ลงสู่มอเตอร์จริง (T1, T2, T3)
> ```

---

## 3.1 System Overview & Modeling Strategy

**Ballbot** คือหุ่นยนต์ที่ทรงตัวบนลูกบอลทรงกลมเพียงลูกเดียว มีพฤติกรรมทางพลศาสตร์คล้าย **ลูกตุ้มผกผัน 3 มิติ (3D Inverted Pendulum)** ซึ่งเป็นระบบที่ไม่เสถียรโดยธรรมชาติ (Inherently Unstable) และมีอินพุตน้อยกว่าองศาอิสระ (Underactuated System)

<!-- 🖼️ พื้นที่ใส่รูปที่ 1 -->
![Ballbot Overview](docs/modeling/BallbotOverview.png)
> **รูปภาพที่ 1:** หุ่นยนต์ Ballbot ของทีมจาก **Gazebo หรือ CAD** องค์ประกอบหลัก 3 ส่วน ได้แก่ **1) ลูกบอล ($K$)**, **2) ชุดล้อ Omniwheel 3 ล้อ ($W$)** และ **3) ลำตัวหุ่นยนต์ส่วนบนพร้อม IMU ($A$)**

### แนวคิดการลดรูป (Planar Decoupling)
แทนที่จะแก้สมการ 3 มิติเต็มรูปแบบซึ่งมีความซับซ้อนสูง เราใช้เทคนิค **แยกคิดเป็น 3 ระนาบ 2 มิติที่ตั้งฉากและเป็นอิสระต่อกัน** และยุบล้อทั้ง 3 ล้อเป็น **"ล้อขับเคลื่อนเสมือน (Virtual Wheel)"** 1 ล้อในแต่ละระนาบ:
1. **ระนาบ $yz$ (Pitch Plane):** การเอียงก้ม-เงย ($\vartheta_x$) และการกลิ้งของลูกบอล ($\varphi_x$) ขับเคลื่อนด้วยแรงบิดเสมือน $T_x$
2. **ระนาบ $`xz`$ (Roll Plane):** การเอียงซ้าย-ขวา ($`\vartheta_y`$) และการกลิ้งของลูกบอล ($`\varphi_y`$) ขับเคลื่อนด้วยแรงบิดเสมือน $`T_y`$ *(สมการเหมือนระนาบ $`yz`$ ทุกประการเพราะโครงสร้างสมมาตร)*
3. **ระนาบ $xy$ (Yaw Plane):** การหมุนตัวหุ่นรอบแกนดิ่ง ($\vartheta_z$) ขับเคลื่อนด้วยแรงบิดเสมือน $T_z$

<!-- 🖼️ พื้นที่ใส่รูปที่ 2 -->
![Planar Decomposition](docs/modeling/planar_3_planes.png)
> **รูปภาพที่ 2:** **3 Planar Models**โลก 3 มิติถูกแตกออกเป็น 3 ระนาบ ($yz, xz, xy$)

### จุดเด่นที่ปรับปรุงให้ตรงกับหุ่นจริง (Exact 3-Wheel URDF Alignment)
เพื่อให้แบบจำลองทางคณิตศาสตร์ตรงกับฟิสิกส์ใน Gazebo มากที่สุด (ลด Sim-to-Math Mismatch) เราได้ปรับปรุงสมการจากเปเปอร์ต้นฉบับใน 3 จุดสำคัญ:
* **ตำแหน่งความสูงล้อจริง ($h_W$):** ล้อ Omniwheel ทั้ง 3 ล้อวางเอียงโอบลูกบอลที่มุม $\alpha = 45.08^\circ$ ทำให้จุดศูนย์ถ่วงของระนาบล้ออยู่ที่ความสูงจริง $h_W = 0.08776\text{ m}$ (ไม่ใช่ $r_K + r_W$ บนยอดลูกบอล)
* **โมเมนต์ความเฉื่อยรวมแบบไม่นับซ้ำ ($I_{A,eff}, I_{W,eff}$):** คำนวณ Inertia Tensor ของล้อทั้ง 3 ล้อรอบศูนย์กลางลูกบอลด้วย Parallel Axis Theorem รวมเข้ากับตัวหุ่นเป็น $I_{A,eff}$ และแยกพจน์การหมุนสัมพัทธ์รอบเพลาล้อด้วย $I_{W,eff} = \frac{3}{2}\cos^2(\alpha)I_W$
* **แรงหน่วงข้อต่อล้อ (Joint Damping):** เพิ่มพจน์ความหนืด $b_w = 0.005\text{ N}\cdot\text{m}\cdot\text{s/rad}$ ที่สะท้อนผ่านอัตราทดล้อเป็น $b_{eff}$ และ $b_{z,eff}$ ให้ตรงกับแท็ก `<dynamics damping="0.005"/>` ในไฟล์ URDF

---

## 3.2 System Assumptions

1. **Rigid Bodies:** ลูกบอล, ล้อ Omniwheel และลำตัวหุ่นยนต์เป็นวัตถุเกร็ง ไม่เกิดการเสียรูป
2. **No-Slip Condition:** ไม่มีการลื่นไถลระหว่างลูกบอลกับพื้น และระหว่างล้อ Omniwheel กับผิวลูกบอล
3. **Horizontal Ground:** ลูกบอลเคลื่อนที่บนพื้นราบตลอดเวลา ไม่กระโดดลอยจากพื้น ($V_K = 0$)
4. **Mechanical Symmetry:** โครงสร้างสมมาตรรอบแกนดิ่ง ทำให้ระนาบ $yz$ และ $xz$ ใช้พารามิเตอร์และสมการชุดเดียวกัน
5. **No Ball Spin in Yaw:** ในระนาบ $xy$ สมมติให้แรงเสียดทานพื้นสูงพอจนลูกบอลไม่หมุนปั่นรอบแกนดิ่ง ($\dot{\varphi}_z = 0$)

---

## 3.3 Physical Parameters (from CAD & URDF)

ค่าพารามิเตอร์ทั้งหมดสกัดจากไฟล์ `FullCAD_and_Ball.STEP` และเก็บไว้ใน `ballbot_description/config/ballbot_params.yaml`:

| หมวดหมู่ | สัญลักษณ์ | คำอธิบาย | ค่าที่ใช้ในระบบ | หน่วย |
| :--- | :---: | :--- | :---: | :---: |
| **เรขาคณิต** | $r_K$ | รัศมีลูกบอล (บาสเกตบอลเบอร์ 3) | `0.08998` | $\text{m}$ |
| | $r_W$ | รัศมีล้อ Omniwheel | `0.035` | $\text{m}$ |
| | $\alpha$ | มุมเอียงจุดสัมผัสล้อจากแนวดิ่ง (Zenith Angle) | `45.08` | $\text{deg}$ |
| | $\beta_1, \beta_2, \beta_3$ | มุมทิศทางการวางล้อรอบแกนตัวหุ่น | `0, 120, 240` | $\text{deg}$ |
| | $R_{\text{ring}}$ | รัศมีวงแหวนจุดศูนย์กลางล้อจากแกนกลางหุ่น | `0.08800` | $\text{m}$ |
| | $h_W$ | ความสูงระนาบศูนย์กลางล้อเหนือศูนย์กลางลูกบอล | `0.08776` | $\text{m}$ |
| | $l$ | ความสูงจุดศูนย์ถ่วงลำตัว (CoM) เหนือศูนย์กลางลูกบอล | `0.1493` | $\text{m}$ |
| **มวลและความเฉื่อย** | $m_K, I_K$ | มวล และโมเมนต์ความเฉื่อยลูกบอล ($\frac{2}{3}m_K r_K^2$) | `0.280`, `1.511e-3` | $\text{kg}, \text{kg}\cdot\text{m}^2$ |
| | $m_A$ | มวลลำตัวหุ่นยนต์ส่วนบน (ไม่รวมบอลและล้อ) | `2.6069` | $\text{kg}$ |
| | $I_A, I_{A,xy}$ | โมเมนต์ความเฉื่อยลำตัวแกน Pitch/Roll และ Yaw (รอบ CoM) | `0.009118`, `0.010060` | $\text{kg}\cdot\text{m}^2$ |
| | $m_W$ | มวลล้อ Omniwheel 1 ล้อ (รวม 3 ล้อ $m_{W,tot} = 0.3123\text{ kg}$) | `0.1041` | $\text{kg}$ |
| | $I_W, I_{W,\perp}$ | โมเมนต์ความเฉื่อยล้อรอบเพลา และรอบเส้นผ่านศูนย์กลาง | `5.708e-5`, `3.918e-5` | $\text{kg}\cdot\text{m}^2$ |
| **พลศาสตร์และขีดจำกัด** | $g$ | ความเร่งเนื่องจากแรงโน้มถ่วงโลก | `9.81` | $\text{m/s}^2$ |
| | $b_w$ | ความหนืดข้อต่อล้อใน Gazebo (`wheel_damping`) | `0.005` | $\text{N}\cdot\text{m}\cdot\text{s/rad}$ |
| | $\tau_{\max}, \omega_{\max}$ | แรงบิดสูงสุด และความเร็วรอบสูงสุดของมอเตอร์ | `2.5`, `30.0` | $\text{N}\cdot\text{m}, \text{rad/s}$ |

**ค่าคงที่ย่อสำหรับจัดรูปสมการ:**
```math
m_{tot} = m_K + m_A + m_{W,tot}, \qquad \gamma = m_A l + m_{W,tot} h_W
```

---

## 3.4 Kinematics & Energy Formulation (Lagrangian)

<!-- 🖼️ พื้นที่ใส่รูปที่ 3 -->
![Planar Free Body Diagram](docs/modeling/planar_kinematics_diagram.png)
> **รูปภาพที่ 3:** ภาพตัดขวาง 2D **XZ/YZ Plane** และ **XY Plane**

### 3.4.1 พิกัดทั่วไปและเงื่อนไขการกลิ้ง (Coordinates & Constraints)
* **ระนาบ $`yz`$ (Pitch):** $`\vec{q}_{yz} = \begin{bmatrix} \varphi_x & \vartheta_x \end{bmatrix}^T`$ (ระนาบ $`xz`$ เปลี่ยน $`x \to y`$)
* **เงื่อนไขกลิ้งไม่ไถล (No-Slip):**
  * ระยะทางเคลื่อนที่ของลูกบอล: $y_K = r_K \varphi_x \implies v_K = r_K \dot{\varphi}_x$
  * ความเร็วเชิงมุมสัมพัทธ์ของล้อเสมือน: $\dot{\psi}_{rel} = \frac{r_K}{r_W}(\dot{\varphi}_x - \dot{\vartheta}_x)$

### 3.4.2 สมการพลังงานในระนาบ $yz$ (Kinetic & Potential Energy)
แบ่งพลังงานจลน์รวมออกเป็น 3 ก้อนหลัก เพื่อหลีกเลี่ยงการนับความเฉื่อยซ้ำ:

1. **พลังงานจลน์ลูกบอล (**$T_{K,yz}$**):**

```math
T_{K,yz} = \frac{1}{2}\left(m_K r_K^2 + I_K\right)\dot{\varphi}_x^2
```

2. **พลังงานจลน์ลำตัวรวมล้อทั้ง 3 แบบวัตถุเกร็ง (**$T_{up,yz}$**):**
   เกิดจากการรวมพลังงานจลน์ของ **ลำตัวหุ่นยนต์ (**$T_{A,yz}$**)** และ **ชุดล้อทั้ง 3 ที่เคลื่อนที่และเอียงไปพร้อมกับลำตัว (**$T_{W,rigid,yz}$**)** เข้าด้วยกัน:

   * **พลังงานจลน์ลำตัวหุ่นยนต์ (**$T_{A,yz}$**):**

```math
T_{A,yz} = \frac{1}{2}m_A\left[(r_K\dot{\varphi}_x)^2 + 2 r_K l \cos(\vartheta_x)\dot{\varphi}_x\dot{\vartheta}_x + l^2\dot{\vartheta}_x^2\right] + \frac{1}{2}I_A\dot{\vartheta}_x^2
```

   * **พลังงานจลน์ชุดล้อทั้ง 3 (ส่วนที่ยึดติดและเอียงตามตัวหุ่น,** $T_{W,rigid,yz}$**):**

```math
T_{W,rigid,yz} = \frac{1}{2}m_{W,tot}\left[(r_K\dot{\varphi}_x)^2 + 2 r_K h_W \cos(\vartheta_x)\dot{\varphi}_x\dot{\vartheta}_x\right] + \frac{1}{2}I_{\text{wheels},xx}\dot{\vartheta}_x^2
```

*(โดย* $I_{\text{wheels},xx}$ *คือโมเมนต์ความเฉื่อยรวมของล้อทั้ง 3 รอบจุดศูนย์กลางลูกบอลจาก Parallel Axis Theorem ซึ่งรวมพจน์* $m_{W,tot}h_W^2$ *ไว้แล้ว)*

   * **รวมเป็นพลังงานจลน์ส่วนบน (**$T_{up,yz} = T_{A,yz} + T_{W,rigid,yz}$**):**
     เมื่อยุบตัวแปร $\gamma = m_A l + m_{W,tot} h_W$ และ $I_{A,eff} = I_A + m_A l^2 + I_{\text{wheels},xx}$ จะได้:

```math
T_{up,yz} = \frac{1}{2}(m_A + m_{W,tot})(r_K \dot{\varphi}_x)^2 + \gamma r_K \cos(\vartheta_x)\dot{\varphi}_x\dot{\vartheta}_x + \frac{1}{2}I_{A,eff}\dot{\vartheta}_x^2
```

3. **พลังงานจลน์การหมุนปั่นสัมพัทธ์รอบเพลาล้อ (**$T_{spin,yz}$**):**

```math
T_{spin,yz} = \frac{1}{2}I_{W,eff}\left[\left(\frac{r_K}{r_W}\right)^2(\dot{\varphi}_x - \dot{\vartheta}_x)^2 - 2\left(\frac{r_K}{r_W}\right)(\dot{\varphi}_x - \dot{\vartheta}_x)\dot{\vartheta}_x\right]
```

4. **พลังงานศักย์รวม (**$V_{yz}$**):**

```math
V_{yz} = \gamma g \cos(\vartheta_x)
```

จากนั้นสร้างฟังก์ชัน **Lagrangian** $L_{yz} = (T_{K,yz} + T_{up,yz} + T_{spin,yz}) - V_{yz}$ และประยุกต์ใช้สมการ **Euler-Lagrange**:

```math
\frac{d}{dt}\left(\frac{\partial L_{yz}}{\partial \dot{q}_i}\right) - \frac{\partial L_{yz}}{\partial q_i} = f_{NP,i}
```
---

## 3.5 Manipulator Equations (Nonlinear Dynamics)

### 3.5.1 ระนาบ Pitch ($yz$) และ Roll ($xz$)
เมื่อจัดรูปสมการ Euler-Lagrange จะได้สมการมาตรฐานของหุ่นยนต์ (**Manipulator Equation**):
```math
M_{yz}(\vec{q})\ddot{\vec{q}} + C_{yz}(\vec{q}, \dot{\vec{q}}) + G_{yz}(\vec{q}) = \vec{f}_{NP,yz}
```

* **Mass / Inertia Matrix ($M_{yz}$):**
```math
M_{yz}(\vartheta_x) = \begin{bmatrix} m_{11} & m_{12}(\vartheta_x) \\ m_{12}(\vartheta_x) & m_{22} \end{bmatrix}
```
  โดยที่:
  * $m_{11} = I_K + m_{tot} r_K^2 + I_{W,eff}\frac{r_K^2}{r_W^2}$
  * $m_{12}(\vartheta_x) = \gamma r_K \cos\vartheta_x - I_{W,eff}\frac{r_K(r_K + r_W)}{r_W^2}$
  * $m_{22} = I_{A,eff} + I_{W,eff}\frac{r_K(r_K + 2r_W)}{r_W^2}$

* **Coriolis & Gravity Vectors ($C_{yz}, G_{yz}$):**
```math
C_{yz}(\vartheta_x, \dot{\vartheta}_x) = \begin{bmatrix} -\gamma r_K \sin(\vartheta_x)\dot{\vartheta}_x^2 \\ 0 \end{bmatrix}, \qquad G_{yz}(\vartheta_x) = \begin{bmatrix} 0 \\ -\gamma g \sin(\vartheta_x) \end{bmatrix}
```

* **Non-Potential Forces ($\vec{f}_{NP,yz}$):** รวมแรงบิดมอเตอร์และแรงหน่วงข้อต่อล้อผ่านหลักการงานเสมือน (Virtual Work):
```math
\vec{f}_{NP,yz} = \begin{bmatrix} \frac{r_K}{r_W}T_x - b_{eff}(\dot{\varphi}_x - \dot{\vartheta}_x) \\ -\frac{r_K}{r_W}T_x + b_{eff}(\dot{\varphi}_x - \dot{\vartheta}_x) \end{bmatrix}
```

### 3.5.2 ระนาบ Yaw ($xy$)
ภายใต้เงื่อนไขลูกบอลไม่หมุนปั่นกับพื้น ($`\dot{\varphi}_z = 0`$) และไม่มีผลของแรงโน้มถ่วง สมการจะลดรูปเป็นระบบเชิงเส้น:
```math
I_{z,eff}\ddot{\vartheta}_z + b_{z,eff}\dot{\vartheta}_z = -\frac{r_K}{r_W}T_z
```

---

## 3.6 Linearization & State-Space Model ($\dot{\vec{x}} = A\vec{x} + Bu$)

เนื่องจากสมการ Manipulator Equation ในหัวข้อ 3.5 เป็น **ระบบไม่เชิงเส้น (Nonlinear System)** (มีพจน์ $`\sin\vartheta, \cos\vartheta, \dot{\vartheta}^2`$) แต่ตัวควบคุม LQR ต้องการแบบจำลองเชิงเส้น ($`\dot{\vec{x}} = A\vec{x} + Bu`$) จึงต้องแปลงสมการตามขั้นตอนต่อไปนี้ (คำนวณด้วย `SymPy` ใน `Manipulator_with_StateSpace.py`):

### 3.6.1 ขั้นตอนที่ 1: จัดรูปสมการหาความเร่ง (Isolate Accelerations)

ย้ายข้างสมการ Manipulator Equation โดยคูณอินเวอร์สของเมทริกซ์มวล $`M_{yz}(\vec{q})^{-1}`$ เพื่อแยกพจน์ความเร่ง $`\ddot{\vec{q}}_{yz} = \begin{bmatrix} \ddot{\varphi}_x & \ddot{\vartheta}_x \end{bmatrix}^T`$:

```math
\ddot{\vec{q}}_{yz} = M_{yz}(\vec{q})^{-1}\Big(\vec{f}_{NP,yz} - C_{yz}(\vec{q}, \dot{\vec{q}}) - G_{yz}(\vec{q})\Big)
```

และสำหรับระนาบ Yaw ($xy$) ย้ายข้างหาความเร่งเชิงมุม $\ddot{\vartheta}_z$:

```math
\ddot{\vartheta}_z = \frac{-\frac{r_K}{r_W}T_z - b_{z,eff}\dot{\vartheta}_z}{I_{z,eff}}
```

### 3.6.2 ขั้นตอนที่ 2: สร้าง Nonlinear State-Space

กำหนด **State Vector** ให้เรียงลำดับตรงกับ Topic `/ballbot/state` ใน ROS 2 (รวม 10 States แยกเป็น 4 + 4 + 2):

* **ระนาบ Pitch ($`yz`$) — 4 States:** $`\vec{x}_{yz} = \begin{bmatrix} \vartheta_x & \dot{\vartheta}_x & \varphi_x & \dot{\varphi}_x \end{bmatrix}^T`$, Input $`u_{yz} = T_x`$

```math
\dot{\vec{x}}_{yz} = f_{yz}(\vec{x}_{yz}, T_x) = \begin{bmatrix} \dot{\vartheta}_x \\ \ddot{\vartheta}_x(\vec{x}_{yz}, T_x) \\ \dot{\varphi}_x \\ \ddot{\varphi}_x(\vec{x}_{yz}, T_x) \end{bmatrix}
```

  *(ระนาบ Roll ($`xz`$) ใช้โครงสร้างเดียวกันโดยเปลี่ยนตัวห้อย $`x \to y`$)*

* **ระนาบ Yaw ($`xy`$) — 2 States:** $`\vec{x}_{xy} = \begin{bmatrix} \vartheta_z & \dot{\vartheta}_z \end{bmatrix}^T`$, Input $`u_{xy} = T_z`$

```math
\dot{\vec{x}}_{xy} = f_{xy}(\vec{x}_{xy}, T_z) = \begin{bmatrix} \dot{\vartheta}_z \\ \ddot{\vartheta}_z(\vec{x}_{xy}, T_z) \end{bmatrix}
```

### 3.6.3 ขั้นตอนที่ 3: การประมาณค่าเชิงเส้นด้วย Jacobian รอบจุดสมดุล

1. **กำหนดจุดสมดุล (Equilibrium Point):** สภาวะที่ตัวหุ่นตั้งตรงในแนวดิ่งและหยุดนิ่ง:

```math
\vec{x}_{eq} = \mathbf{0}, \qquad u_{eq} = 0
```

2. **การประมาณค่ามุมเล็ก (Small-Angle Approximation):** รอบจุดสมดุล $`\vartheta_x \approx 0, \dot{\vartheta}_x \approx 0`$ จะได้ว่า $`\sin\vartheta_x \approx \vartheta_x`$, $`\cos\vartheta_x \approx 1`$, และ $`\dot{\vartheta}_x^2 \approx 0`$ ทำให้พจน์ Coriolis หายไป ($`C_{yz} \approx \mathbf{0}`$) และเมทริกซ์มวลกลายเป็นค่าคงที่ $`M_{0,yz} = M_{yz}(0)`$
3. **คำนวณ Jacobian Matrix:** หาอนุพันธ์ย่อยของฟังก์ชัน $f(\vec{x}, u)$ เทียบกับ State $\vec{x}$ และ Input $u$ แล้วแทนค่าที่จุดสมดุล:

```math
A = \left.\frac{\partial f(\vec{x}, u)}{\partial \vec{x}}\right|_{\vec{x}=\mathbf{0},\; u=0}, \qquad B = \left.\frac{\partial f(\vec{x}, u)}{\partial u}\right|_{\vec{x}=\mathbf{0},\; u=0}
```

### 3.6.4 ขั้นตอนที่ 4: เมทริกซ์ State-Space รูปสัญลักษณ์ (Symbolic Form)

เมื่อหา Jacobian เรียบร้อยแล้ว โดยกำหนดให้ $\Delta = \det(M_{0,yz}) = m_{11}m_{22} - m_{12}^2$ (เมื่อ $m_{12} = m_{12}(0) = \gamma r_K - I_{W,eff}\frac{r_K(r_K + r_W)}{r_W^2}$) จะได้รูปสมการเชิงเส้นดังนี้:

* **ระนาบ Pitch ($`yz`$) และ Roll ($`xz`$):**

```math
A_{yz} = \begin{bmatrix}
0 & 1 & 0 & 0 \\
\dfrac{m_{11} g \gamma}{\Delta} & -\dfrac{(m_{11} + m_{12}) b_{eff}}{\Delta} & 0 & \dfrac{(m_{11} + m_{12}) b_{eff}}{\Delta} \\
0 & 0 & 0 & 1 \\
-\dfrac{m_{12} g \gamma}{\Delta} & \dfrac{(m_{22} + m_{12}) b_{eff}}{\Delta} & 0 & -\dfrac{(m_{22} + m_{12}) b_{eff}}{\Delta}
\end{bmatrix}, \qquad
B_{yz} = \begin{bmatrix}
0 \\
-\dfrac{(m_{11} + m_{12}) r_K}{\Delta r_W} \\
0 \\
\dfrac{(m_{22} + m_{12}) r_K}{\Delta r_W}
\end{bmatrix}
```

* **ระนาบ Yaw ($xy$):**

```math
A_{xy} = \begin{bmatrix} 0 & 1 \\ 0 & -\dfrac{b_{z,eff}}{I_{z,eff}} \end{bmatrix}, \qquad B_{xy} = \begin{bmatrix} 0 \\ -\dfrac{r_K}{I_{z,eff} r_W} \end{bmatrix}
```

### 3.6.5 ขั้นตอนที่ 5: เมทริกซ์ State-Space เชิงตัวเลข (Numerical Matrices)

เมื่อแทนค่าพารามิเตอร์จาก `ballbot_params.yaml` ลงในสมการสัญลักษณ์ จะได้เมทริกซ์ที่ใช้จริงใน ROS 2 ดังนี้:

#### 1) ระนาบ Pitch ($`yz`$) และ Roll ($`xz`$)

```math
A_{yz} = A_{xz} = \begin{bmatrix} 0.0000 & 1.0000 & 0.0000 & 0.0000 \\ 187.5808 & -2.6538 & 0.0000 & 2.6538 \\ 0.0000 & 0.0000 & 0.0000 & 1.0000 \\ -251.2487 & 4.4469 & 0.0000 & -4.4469 \end{bmatrix}, \qquad B_{yz} = B_{xz} = \begin{bmatrix} 0.0000 \\ -276.0369 \\ 0.0000 \\ 462.5553 \end{bmatrix}
```

#### 2) ระนาบ Yaw ($xy$)

```math
A_{xy} = \begin{bmatrix} 0.0000 & 1.0000 \\ 0.0000 & -3.6465 \end{bmatrix}, \qquad B_{xy} = \begin{bmatrix} 0.0000 \\ -188.5920 \end{bmatrix}
```

*(สำหรับสมการเอาต์พุต $`\vec{y} = C\vec{x} + Du`$ เนื่องจากเราวัดได้ครบทุกสถานะจาก IMU และ Wheel Encoders จึงได้ $`C = \mathbf{I}`$ และ $`D = \mathbf{0}`$)*

### 3.6.6 ผลการตรวจสอบ Controllability & Observability
| ระนาบ (Plane) | จำนวน States ($n$) | Rank of Controllability ($\mathcal{C}$) | Rank of Observability ($\mathcal{O}$) | สถานะ |
| :--- | :---: | :---: | :---: | :---: |
| **$`yz`$-Plane (Pitch)** | 4 | **4 / 4** | **4 / 4** | ✅ Full Rank |
| **$`xz`$-Plane (Roll)** | 4 | **4 / 4** | **4 / 4** | ✅ Full Rank |
| **$`xy`$-Plane (Yaw)** | 2 | **2 / 2** | **2 / 2** | ✅ Full Rank |

> **สรุป:** ระบบสามารถควบคุมได้สมบูรณ์ (Completely Controllable) และสังเกตได้สมบูรณ์ (Completely Observable) ทุกแกน

---

## 3.7 How to Run Verification Script

สามารถรันสคริปต์ Python เพื่อตรวจสอบสมการสัญลักษณ์ (Symbolic), คำนวณเมทริกซ์ $A, B$, ตรวจสอบ Controllability/Observability และสร้างค่า Gain $K_d$ ล่าสุดจากไฟล์ `ballbot_params.yaml` ได้ด้วยคำสั่ง:

```bash
python3 "src/New Manipulation and State_space/Manipulator_with_StateSpace.py"
```

---

## 3.8 References
1. **P. Fankhauser and C. Gwerder**, *"Modeling and Control of a Ballbot"*, Bachelor Thesis, Autonomous Systems Lab, ETH Zurich, 2010.
2. **Project Source Code:** `Manipulator_with_StateSpace.py` และ `ballbot_description/config/ballbot_params.yaml`

---

# ส่วนที่ 4 — ระบบควบคุม (`ballbot_control`)

ระบบควบคุมการทรงตัวของ ballbot แบบล้อ omni 3 ล้อ ใช้ **discrete LQR แยก 3 ระนาบ** (pitch, roll, yaw)
ตามแนวทางของ Fankhauser & Gwerder (2010), *Modeling and Control of a Ballbot* (ETH Zürich)
ทำงานคู่กับ `ballbot_description` ใน Gazebo Harmonic

![Control diagram](docs/control/control_diagram.png)

## 4.1 Inertia calculation

โมเดล planar ของ paper มี "ล้อเสมือน" หนึ่งล้อต่อระนาบ จึงต้องรวมความเฉื่อยของล้อจริงทั้งสามให้เป็นล้อเสมือนก่อน
ความเฉื่อยแบ่งเป็น 3 ส่วน (ค่าจาก `ballbot_description/config/ballbot_params.yaml`)

![Inertia calculation](docs/control/inertia.png)

- **บอล:** ประมาณเป็นทรงกลมกลวง Θ_K = 2/3 · m_K · r_K²
- **ตัวหุ่น:** คำนวณจาก CAD รอบแกนผ่านจุดศูนย์กลางมวล (ยังไม่รวมแบตเตอรี่และอิเล็กทรอนิกส์)
- **มอเตอร์ + ล้อ omni:** รวมเป็นล้อเสมือนด้วยการเทียบพลังงานจลน์ (paper eq. 2.34, 2.35) ใช้ i² เพราะ rotor หมุนเร็วกว่าล้อ i เท่า (ขับตรง i = 1)

> โมเดลในโค้ดตอนนี้ใช้ Θ_W,eff = 3/2·cos²α·Θ_OW = 4.27·10⁻⁵ kg·m² (**ยังไม่รวม rotor**) ถ้ารวม rotor จะได้ 4.78·10⁻⁵ ตามรูป

## 4.2 Continuous to Discrete

**ปัญหา:** สมการจาก Lagrange เป็นแบบต่อเนื่อง แต่ controller รันบนคอมพิวเตอร์ ทำงานเป็นรอบทุก Δt = 5 ms (200 Hz)
อ่าน sensor และส่งคำสั่งได้ทีละรอบ ระหว่างรอบคำสั่งค้างค่าเดิม (zero-order hold) จึงแปลงโมเดลเป็นแบบ discrete

```math
\dot{\vec x} = A\vec x + Bu \quad\xrightarrow{\text{ZOH},\ \Delta t = 5\ \text{ms}}\quad \vec x[k+1] = A_d\,\vec x[k] + B_d\,u[k]
```

```math
A_d = e^{A\Delta t}, \qquad B_d = \left(\int_0^{\Delta t} e^{A\tau}\,d\tau\right)B
```

ในโค้ดใช้ `scipy.signal.cont2discrete((A, B, I, 0), dt=0.005, method='zoh')`

![Continuous to discrete](docs/control/continuous_to_discrete.png)

- **Pitch / Roll:** x = [ϑ, dϑ/dt, φ, dφ/dt] (มุมเอียงตัวหุ่น, อัตราการเอียง, มุมหมุนของบอล, ความเร็วบอล), u = Tx
  ระนาบ roll ใช้ A, B ชุดเดียวกับ pitch เพราะหุ่นสมมาตร
- **Yaw:** x = [ϑz, dϑz/dt], u = Tz ค่า −3.6465 มาจาก damping ของ joint ล้อ (b_w = 0.005 N·m·s/rad)
- A, B ได้จาก `New Manipulation and State_space/Manipulator_with_StateSpace.py`
- ระบบ pitch/roll ไม่เสถียรเอง: eigenvalue +11.12 rad/s → z = 1.0572 (อยู่นอกวงกลมหนึ่งหน่วย หุ่นล้ม)

## 4.3 Find K gain (LQR)

### สิ่งที่ต้องมีก่อนหา K

- โมเดล linearized A, B ของแต่ละระนาบ
- เวลา sample Δt = 5 ms → A_d, B_d
- น้ำหนัก Q (state) และ R (แรงบิด)

### ตั้ง Q, R ด้วย Bryson's rule

```math
Q_{ii} = \frac{1}{x_{i,\max}^2}, \qquad R = \frac{1}{u_{\max}^2}
```

ค่าในโค้ด (ระนาบ pitch/roll) เทียบกลับเป็นค่าสูงสุดที่ยอมให้คลาดได้:

| State / Input | ϑ | dϑ/dt | φ | dφ/dt | u = Tx |
|---|---|---|---|---|---|
| ค่าในโค้ด | Q = 150 | Q = 4 | Q = 2.5 | Q = 7 | R = 1200 |
| ค่าสูงสุดที่สื่อถึง | 0.082 rad (4.7°) | 0.50 rad/s | 0.63 rad | 0.38 rad/s | 0.029 N·m |

Bryson เป็นจุดเริ่มต้น แล้วจูนต่อ ถ้าใช้ตรงๆ กับขีดจำกัดมอเตอร์ (u_max ≈ 2.65 N·m → R ≈ 0.14) gain จะแรงกว่าเดิมประมาณ 4 เท่า
ค่า R = 1200 จูนให้ต้านแรงรบกวนได้โดยล้อไม่ลอย และมี delay margin มากกว่า 25 ms

### Cost function

LQR เลือก controller ด้วยการหา u ที่ทำให้ cost ต่ำที่สุด (controller คุม error เทียบกับ reference)

```math
J = \sum_{k=0}^{\infty}\left(\vec e[k]^T Q\,\vec e[k] + u[k]^T R\,u[k]\right)
```

เมื่อ Q, R เป็น diagonal (ลำดับ state ตามโค้ด):

```math
\vec e^{\,T}Q\,\vec e + u^T R\,u = q_1\vartheta_x^2 + q_2\dot\vartheta_x^2 + q_3(\varphi_x-\varphi_{ref})^2 + q_4(\dot\varphi_x-\dot\varphi_{ref})^2 + r\,T_x^2
```

| | ความหมาย | ถ้าค่าใหญ่ |
|---|---|---|
| **Q** (4×4) | น้ำหนักของ state | state นั้นถูกลงโทษหนัก controller ดึงเข้า 0 เร็ว |
| **R** (1×1) | น้ำหนักของแรงบิด | ใช้แรงบิดน้อย gain ต่ำ ตอบสนองนุ่มแต่ช้า |

### แก้สมการหา K (`compute_dlqr`)

แก้ Discrete Algebraic Riccati Equation หา P (`scipy.linalg.solve_discrete_are`):

```math
P = A_d^T P A_d - A_d^T P B_d\left(R + B_d^T P B_d\right)^{-1} B_d^T P A_d + Q
```

P บอกต้นทุนต่ำสุดเมื่อเริ่มจาก error e₀: $`J_{\min} = \vec e_0^{\,T} P\,\vec e_0`$ แล้วได้ gain ที่ดีที่สุดและ control law:

```math
K = \left(R + B_d^T P B_d\right)^{-1} B_d^T P A_d, \qquad u[k] = -K\,\vec e[k]
```

K คำนวณครั้งเดียวตอน node เริ่ม และพิมพ์ใน log (`3-Plane LQR Ready | K_yz=... | K_xy=...`)

### ค่า K ที่ได้

| ระนาบ | State | Q | R | K (discrete, 200 Hz) |
|---|---|---|---|---|
| yz (Pitch), xz (Roll) | ϑ, dϑ/dt, φ, dφ/dt | diag(150, 4, 2.5, 7) | 1200 | [−2.5881, −0.3159, −0.0405, −0.0939] |
| xy (Yaw) | ϑz, dϑz/dt | diag(10, 2) | 400 | [−0.1534, −0.0625] |

Pole ของระบบปิด (ระนาบ pitch) ทุกตัวมี |z| < 1 จึงเสถียร:

| pole | \|z\| | เทียบเป็น s [rad/s] | หายเกือบหมด (≈ 4/\|s\|) | ความหมาย |
|---|---|---|---|---|
| 1 | 0.807 | −43.0 | ~0.1 s | เร็วมาก: ดึงมุมเอียงกลับ |
| 2 | 0.962 | −7.7 | ~0.5 s | |
| 3 | 0.980 | −4.0 | ~1 s | |
| 4 | 0.997 | −0.60 | ~7 s | ช้า: บอลกลับตำแหน่งเดิม |

การทรงตัวเร็ว ส่วนตำแหน่งช้า ตรงกับที่ Q ให้น้ำหนักมุมเอียง (150) มากกว่าตำแหน่ง (2.5)

## 4.4 Control diagram

รูปด้านบนสุดของไฟล์ แต่ละรอบของ `lqr_controller.py` (`control_step`) ทำดังนี้:

1. **Setpoint:** คำสั่งจาก `/cmd_vel` ผ่าน ramp (ความเร่งไม่เกิน 2.5 สำหรับ x/y, 1.5 สำหรับ z) แล้ว low-pass (τ = 0.15 s)
2. **Reference:** integrate ความเร็วเป็น φ_ref, ϑz_ref และจำกัดให้ห่างจากตำแหน่งจริงไม่เกิน ±1.5 rad
3. **Error:** e = [ϑ, dϑ, φ − φ_ref, dφ − dφ_ref] (มุมเอียงอ้างอิงเป็น 0 เสมอ) ระนาบ yaw ใช้ `wrap_angle`
4. **LQR:** u = −K·e ได้แรงบิดเสมือน Tx, Ty, Tz
5. **Saturation:** |Tx|, |Ty| ≤ 0.35, |Tz| ≤ 0.25 แล้วส่งที่ `/virtual_accel_cmd`
6. **Allocation:** `wheel_allocation.py` แปลงเป็น T1–T3 และ clip ±2.5 N·m ต่อมอเตอร์ (หัวข้อ 4.5)

- controller รันทันทีที่ได้ `/ballbot/state` ใหม่ (~200 Hz) ไม่ได้ใช้ timer เพื่อลด latency
- `safety_supervisor` ส่ง `/motor_enable = false` เมื่อเอียงเกิน 40° (เปิดใหม่เมื่อต่ำกว่า 10°) controller จะส่งแรงบิดศูนย์
- เมื่อ Gazebo ถูก reset หรือมอเตอร์ถูกเปิดใหม่ จะรีเซ็ต reference เป็นตำแหน่งปัจจุบัน

**State estimator** (`state_estimator.py`, 200 Hz):
- มุมเอียงจาก quaternion ของ IMU, อัตราการเอียงจาก gyro ผ่าน low-pass 0.85
- ความเร็วบอลจาก forward kinematics ของความเร็วล้อ 3 ล้อ บวกอัตราการเอียง แล้ว integrate เป็นตำแหน่ง
- ตรวจล้อลื่น/ลอยจาก residual ของ kinematics แล้วลดน้ำหนักของ FK อัตโนมัติ
- เอียงเกิน 0.70 rad ถือว่าล้ม รีเซ็ต φ และเริ่มนับใหม่เมื่อกลับมาตั้งตรง

## 4.5 Virtual torque → omniwheel torque

LQR ออกแบบบนล้อเสมือนหนึ่งล้อต่อระนาบ แต่หุ่นจริงมีล้อ omni 3 ล้อ เอียง α = 45.08° วางห่างกัน 120° ทุกล้อจึงมีผลกับทุกระนาบ
:

**1. หาแรงในแนวสัมผัสและแขนโมเมนต์ของแต่ละล้อ**

```math
\vec F_{W,i} = \frac{T_i}{r_W}\begin{bmatrix}-\sin\beta_i\\ \cos\beta_i\\ 0\end{bmatrix}, \qquad
\vec r_{KW,i} = r_K\begin{bmatrix}\cos\beta_i\sin\alpha\\ \sin\beta_i\sin\alpha\\ \cos\alpha\end{bmatrix}, \qquad
\beta_1 = \beta,\ \beta_2 = \beta + \tfrac{2\pi}{3},\ \beta_3 = \beta - \tfrac{2\pi}{3}
```

**2. คำนวณแรงบิดที่กระทำต่อบอล**

```math
\vec T_{KW,i} = \vec r_{KW,i}\times\vec F_{W,i}\ \ (i = 1,2,3), \qquad \vec T_{KW,j} = \vec r_{KW,j}\times\vec F_{W,j}\ \ (j = x,y,z)
```

**3. แรงบิดรวมของล้อจริงต้องเท่ากับของล้อเสมือน **

```math
\vec T_{KW,1} + \vec T_{KW,2} + \vec T_{KW,3} = \vec T_{KW,x} + \vec T_{KW,y} + \vec T_{KW,z}
```

**4. แก้สมการได้แรงบิดของมอเตอร์จริง **

![Motor torques](docs/control/motor_torque.png)

### Allocation matrix ในโค้ด (β = 0)

![Allocation matrix](docs/control/allocation_matrix.png)

- **ชื่อแกน:** Tx (โค้ด) = −Ty (paper), Ty (โค้ด) = Tx (paper)
- **คอลัมน์ Tz:** paper ใช้ 1/3 แต่โค้ดใช้ −1/(3 sin α) เพราะนิยาม Tz ให้แรงบิดรอบแกน z ของตัวหุ่น = −(r_K/r_W)·Tz
  และโมเดล yaw ใน `lqr_controller.py` สร้างจากนิยามเดียวกัน **ถ้าแก้คอลัมน์นี้ต้องแก้ A_xy, B_xy ด้วย**
- **ทิศบวก:** แรงบิดต้องตรงกับทิศบวกของ `wheel_i_joint` ใน URDF (ดู [1.6 รายละเอียด URDF](#16-รายละเอียด-urdf))

---

## 4.6 คำสั่งจากคีย์บอร์ด

วิธี build และรันอยู่ใน [1.1](#11-ติดตั้งและ-build) และ [1.2.2](#122-gazebo--คีย์บอร์ด) ตารางนี้บอกค่าที่ `command_interface.py` ส่งออกไปจริง

| ปุ่ม | คำสั่ง | ค่าใน `/cmd_vel_gui` |
|---|---|---|
| W / S | เดินหน้า / ถอยหลัง (pitch) | `linear.x = ±2.5` |
| A / D | สไลด์ซ้าย / ขวา (roll) | `linear.y = ∓2.5` |
| Q / E | หมุนซ้าย / ขวา (yaw) | `angular.z = ±0.8` |
| Space | หยุดนิ่ง | 0 ทั้งหมด |

> **หน่วย:** `linear.x/y` คือ**ความเร็วเชิงมุมของบอล (rad/s)** ไม่ใช่ m/s ความเร็วบนพื้น = r_K · dφ ≈ 0.09 × 2.5 ≈ 0.22 m/s

## 4.7 Nodes

| Node | ไฟล์ | Rate | Subscribe | Publish |
|---|---|---|---|---|
| `/command_interface` | `command_interface.py` | ตามการกดปุ่ม | – | `/cmd_vel_gui` (Twist) |
| `/cmd_vel_mux` | `cmd_vel_mux.py` | ตาม input | `/cmd_vel_gui` | `/cmd_vel` (Twist) |
| `/state_estimator` | `state_estimator.py` | timer 200 Hz | `/imu/data`, `/joint_states` | `/ballbot/state` (Float64MultiArray), `/odom` |
| `/lqr_controller` | `lqr_controller.py` | ทุก state ใหม่ (~200 Hz) | `/ballbot/state`, `/cmd_vel`, `/motor_enable` | `/virtual_accel_cmd` (Twist) |
| `/wheel_allocation` | `wheel_allocation.py` | ตาม input | `/virtual_accel_cmd` | `/wheel_effort_controller/commands`, `/wheel_cmd` |
| `/safety_supervisor` | `safety_supervisor.py` | timer 50 Hz | `/imu/data` | `/motor_enable` (Bool) |

ใช้แค่ topic ไม่มี service หรือ action
`/wheel_effort_controller/commands` ไปที่ Gazebo ส่วน `/wheel_cmd` มีไว้ให้ firmware ของหุ่นจริง (ค่าเดียวกัน)
`/virtual_accel_cmd` ใช้ `linear.x = Tx`, `linear.y = Ty`, `angular.z = Tz`

## 4.8 State vector

`/ballbot/state` มี 10 ค่า:

| index | ตัวแปร | ความหมาย | หน่วย |
|---|---|---|---|
| 0, 1 | ϑx, dϑx/dt | มุมเอียงตัวหุ่นรอบแกน +Y (pitch) และอัตราการเอียง | rad, rad/s |
| 2, 3 | φx, dφx/dt | มุมหมุนของบอลในระนาบ pitch (ระยะทาง = r_K·φ) และความเร็ว | rad, rad/s |
| 4, 5 | ϑy, dϑy/dt | มุมเอียงรอบแกน +X (roll) | rad, rad/s |
| 6, 7 | φy, dφy/dt | มุมหมุนของบอลในระนาบ roll | rad, rad/s |
| 8, 9 | ϑz, dϑz/dt | มุม yaw ของตัวหุ่น และอัตราการหมุน | rad, rad/s |

`/odom` ใช้แสดงผล: position = r_K·φ (แกน y กลับเครื่องหมาย), orientation = quaternion จาก IMU

## 4.9 การจูน

| อยากได้ | แก้ใน `lqr_controller.py` |
|---|---|
| ทรงตัวแน่นขึ้น ต้านแรงผลักได้มากขึ้น | เพิ่ม Q[0] (มุมเอียง) หรือลด R |
| บอลกลับตำแหน่งเดิมเร็วขึ้น | เพิ่ม Q[2] (ตำแหน่งบอล) |
| ตอบสนองนุ่มลง ล้อไม่ลอย | เพิ่ม R |
| ออกตัวนุ่มขึ้นเมื่อกดปุ่ม | ลด `max_accel_xy` หรือเพิ่ม `smooth_tau` |

```bash
ros2 topic echo /ballbot/state                 # state 10 ค่า
ros2 topic echo /virtual_accel_cmd             # Tx, Ty, Tz
ros2 topic echo /wheel_effort_controller/commands
ros2 topic hz /ballbot/state                   # ควรได้ ~200 Hz
ros2 run rqt_plot rqt_plot /ballbot/state/data[0] /ballbot/state/data[2]
```

## 4.10 ข้อจำกัดที่ทราบ

- **ไม่มี integral action:** ถ้า IMU มี offset หรือพื้นเอียง หุ่นจะค่อยๆ ไหล (drift)
- **โมเดลยังไม่รวม rotor inertia ของ stepper** และมวลแบตเตอรี่/อิเล็กทรอนิกส์ ถ้าเพิ่ม ต้องคำนวณ A, B ใหม่
- **โมเดล linear** ใช้ได้ดีที่มุมเล็ก และถือว่า 3 ระนาบแยกกัน (ไม่คิด coupling เมื่อเอียงมากหรือหมุนเร็ว)
- **ค่าคงที่อยู่ในโค้ด:** r_K, r_W, α, Q, R ฝังอยู่ในไฟล์ Python ยังไม่ได้อ่านจาก `ballbot_params.yaml`

## 4.11 อ้างอิง

P. Fankhauser and C. Gwerder, *Modeling and Control of a Ballbot*, Bachelor thesis, ETH Zürich, 2010.
สมการในหัวข้อ 4.1 และ 4.5 อ้างอิง eq. 2.30–2.35 และ appendix C.1
