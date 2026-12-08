# Ballbot — คู่มือใช้งาน

หุ่น ballbot ล้อ omni 3 ล้อ ทรงตัวบนลูกบอลด้วย LQR จำลองใน Gazebo และสั่งงานผ่าน Web GUI หรือคีย์บอร์ด

- **`ballbot_description`** (package นี้): URDF, mesh, พารามิเตอร์ (`config/ballbot_params.yaml`), RViz
- **`ballbot_control`**: state estimator, LQR, wheel allocation, safety, Web GUI, launch ของ Gazebo

**สารบัญ:**
[เริ่มเร็ว](#เริ่มเร็ว) ·
[1. ติดตั้งและ build](#1-ติดตั้งและ-build) ·
[2. วิธีรัน](#2-วิธีรัน) ·
[3. Data flow](#3-data-flow) ·
[4. แก้พารามิเตอร์](#4-แก้พารามิเตอร์) ·
[5. แก้ปัญหา](#5-แก้ปัญหา) ·
[6. รายละเอียด URDF](#6-รายละเอียด-urdf)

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

## 1. ติดตั้งและ build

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
└─ src/
   ├─ ballbot_description/              URDF/xacro, meshes, params, RViz, display.launch.py
   ├─ ballbot_control/                  node ควบคุม, launch ของ Gazebo, Web GUI, docs/
   ├─ Equation_derive/                  เอกสาร derive สมการ
   └─ New Manipulation and State_space/ สคริปต์ Python ออกแบบ state-space / LQR (ไม่ใช่ ROS package)
```

---

## 2. วิธีรัน

| อยากทำอะไร | คำสั่ง | หัวข้อ |
|---|---|---|
| สั่งหุ่นในซิมด้วยเมาส์ผ่านเบราว์เซอร์ **(แนะนำ)** | `ros2 launch ballbot_control gazebo_gui.launch.py` | [2.1](#21-web-gui) |
| สั่งหุ่นในซิมด้วยคีย์บอร์ด | `ros2 launch ballbot_control gazebo_sim.launch.py` + `command_interface.py` | [2.2](#22-gazebo--คีย์บอร์ด) |
| ดูโมเดลอย่างเดียว ไม่จำลองฟิสิกส์ | `ros2 launch ballbot_description display.launch.py` | [2.3](#23-ดูโมเดลใน-rviz) |

> ซิมจำกัดการสื่อสาร ROS ไว้ในเครื่องเดียว (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)
> terminal อื่นที่จะสั่ง `ros2 topic ...` กับซิม ต้อง `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` ก่อน

### 2.1 Web GUI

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

รายละเอียดทั้งหมดของ GUI: [`ballbot_control/README_GUI.md`](../ballbot_control/README_GUI.md)

### 2.2 Gazebo + คีย์บอร์ด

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
</details>

### 2.3 ดูโมเดลใน RViz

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

## 3. Data flow

ลูกศรคือ topic ที่ส่งระหว่าง node วงลูปควบคุม 200 Hz เป็นสีน้ำเงิน

![ballbot_control data flow](../ballbot_control/docs/dataflow.svg)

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

แก้รูป: แก้ตาราง node / เส้นใน [`ballbot_control/docs/make_diagrams.py`](../ballbot_control/docs/make_diagrams.py) แล้วรัน
`python3 make_diagrams.py` ในโฟลเดอร์ `docs/` (ได้ทั้ง `.svg` และ `.png` สำหรับใส่รายงาน)

---

## 4. แก้พารามิเตอร์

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

## 5. แก้ปัญหา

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

## 6. รายละเอียด URDF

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
