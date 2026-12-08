# Web GUI (Ballbot Console)

เอกสารนี้อธิบายว่า `web/ballbot_console.html` ต่อกับ node ใน `ballbot_control` อย่างไร

---

## 1. ภาพรวม

รูป data flow ของทั้งระบบ: [`docs/dataflow.svg`](docs/dataflow.svg)

```
                     ┌──────────────────────── ระบบเดิม ────────────────────────┐
Gazebo ─/imu/data, /joint_states─▶ state_estimator ─/ballbot/state─▶ lqr_controller ─/virtual_accel_cmd─▶ wheel_allocation ─▶ Gazebo
                                          │ (Float64MultiArray 10 ค่า)  ▲   ▲
                                          │                             │   └─ /motor_enable (Bool)
                                          │                  /cmd_vel ──┘
                                          │                     ▲
                                          │               cmd_vel_mux
                                          │                     ▲ /cmd_vel_gui
                     └────────────────────┼─────────────────────┼────────────────┘
                                          ▼                     │
                                   ┌──────────────────── gui_bridge ──────────────────┐
                                   │ แปลง rad ↔ เมตร, state machine, ควบคุมตำแหน่ง    │
                                   └──────────────────────────────────────────────────┘
                                          ▲  │ /ballbot/pose, /ballbot/mode
       /goal_pose, /ballbot/command,      │  ▼
       /ballbot/estop                  rosbridge (ws://:9090)
                                          ▲  │
                                          │  ▼
                                   เบราว์เซอร์: ballbot_console.html
```

GUI ต่อกับระบบเดิมโดยตรงไม่ได้ ด้วยเหตุผล 3 ข้อ:
1. `/ballbot/state` เป็น **Float64MultiArray** (state vector ของ LQR) แต่ GUI ต้องการข้อความสถานะ จึงอ่านสถานะจาก **`/ballbot/mode`** แทน
2. ระบบเดิมใช้หน่วย **rad ของลูกบอล** ทั้งตำแหน่ง (`phi_x`, `phi_y`) และความเร็ว (`/cmd_vel`) แต่ GUI ใช้ **เมตร**
3. ระบบเดิมไม่มี state machine (Arm, Balance, E-Stop) และไม่มีตัวควบคุมให้วิ่งไปตำแหน่งเป้าหมาย

`gui_bridge.py` แก้ทั้ง 3 ข้อนี้

---

## 2. ไฟล์

| ไฟล์ | ทำอะไร |
|---|---|
| `scripts/gui_bridge.py` | ตัวกลางระหว่าง GUI กับ LQR |
| `config/gui_bridge.yaml` | พารามิเตอร์ของ gui_bridge |
| `launch/gazebo_gui.launch.py` | `gazebo_sim.launch.py` (ปิด safety_supervisor) + rosbridge + gui_bridge |
| `web/ballbot_console.html` | หน้าเว็บ GUI (ไฟล์เดียว ไม่ใช้ library ภายนอก) |
| `launch/gazebo_sim.launch.py` | เพิ่ม argument `safety_supervisor` (default `true`) |
| `CMakeLists.txt`, `package.xml` | ติดตั้ง `gui_bridge.py`, `config/`, `web/` และเพิ่ม dependency `turtlesim`, `rosbridge_server` |

ทำไมต้องปิด `safety_supervisor` ตอนใช้ GUI: ทั้ง `safety_supervisor` และ `gui_bridge` publish `/motor_enable`
ถ้าเปิดพร้อมกัน สองตัวจะเขียนทับกัน เช่นกด E-Stop แล้ว safety_supervisor ส่ง `true` กลับ
ตอนใช้ GUI ให้ `gui_bridge` ตรวจหุ่นล้มแทน (ข้อ 6)

---

## 3. ติดตั้งและรัน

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

## 4. Topic ที่เกี่ยวกับ GUI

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

## 5. การแปลงหน่วย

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

## 6. สถานะและปุ่มใน GUI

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
| Release E-Stop (ในซิม) | วางบอลและหุ่นตั้งตรงที่ (0, 0) ด้วย `gz service … set_pose` แล้ว → `BALANCING` ทันที (ถ้าไม่ตั้งตรงภายใน 3 s → `ESTOP` อีกครั้ง) | `/motor_enable = true` |
| Release E-Stop (หุ่นจริง) | → `IDLE` | ต้องกด Arm → Start balance เอง |
| Arm → Start balance | ใช้กับหุ่นจริง (เอียงต้องไม่เกิน 5°) | `/motor_enable = true` ตอน Start balance |

- ระบบเดิมไม่มีโหมด "ARMED" แยก: `ARMED` ใน GUI จึงยังไม่เปิด LQR
- การตรวจล้มอัตโนมัติเริ่มทำงานหลังหุ่นตั้งตรง (< 5°) ต่อเนื่อง 1 s (`safety_settle`)
  ช่วง spawn หุ่นอาจเอียงก่อนถูก reset ให้ตั้งตรง จึงต้องรอ ไม่อย่างนั้นจะเข้า ESTOP ทันทีตอนเริ่ม
- ขณะอยู่ใน `ESTOP` ระบบรับเฉพาะคำสั่ง release คำสั่งอื่นจะถูกปฏิเสธ (มีข้อความใน Event log)

---

## 7. พารามิเตอร์ (`config/gui_bridge.yaml`)

| พารามิเตอร์ | default | ความหมาย |
|---|---|---|
| `r_K` | 0.08998 | รัศมีลูกบอล [m] (ต้องตรงกับ `ballbot_params.yaml`) |
| `x_sign`, `y_sign` | 1.0, −1.0 | ทิศแกน (ข้อ 5) |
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

## 8. ใช้กับหุ่นจริง

แก้ `config/gui_bridge.yaml`:
```yaml
start_state: "IDLE"            # ต้องกด Arm -> Start balance เอง
sim_reset_on_release: false    # ไม่มี gz บนหุ่นจริง
```
รันโดยไม่ใช้ Gazebo: `state_estimator`, `lqr_controller`, `wheel_allocation`, `cmd_vel_mux`, rosbridge และ gui_bridge
**ห้ามรัน `safety_supervisor` พร้อม gui_bridge** (ข้อ 2)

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

## 9. ข้อจำกัดที่ควรรู้

1. **`lqr_controller.py` เริ่มด้วย `motor_enabled = True`** ไม่รอคำสั่ง ซึ่งเหมาะกับซิม
   บนหุ่นจริง gui_bridge (`start_state: IDLE`) จะส่ง `false` ทันทีที่เริ่ม แต่ระหว่างที่ gui_bridge ยังไม่ขึ้น LQR ยังสั่งมอเตอร์อยู่
2. **`state_estimator.py` รีเซ็ต `phi` เป็น 0 เมื่อเอียงเกิน 0.70 rad (40°)** ตำแหน่งบนแผนที่จึงกระโดดกลับ (0,0) เมื่อหุ่นล้ม
3. **ตำแหน่ง `phi` วัดในแกนของตัวหุ่น** ถ้าหุ่นหมุน yaw ไปมาก ตำแหน่งบนแผนที่จะเพี้ยน
   ปัญหานี้ไม่ค่อยเกิด เพราะ LQR คุม yaw ให้คงที่ และ gui_bridge ไม่สั่งหมุน
4. `state_estimator` ส่ง `/odom` แต่ไม่ส่ง TF `odom → base_link`
5. ตำแหน่งบนแผนที่มาจาก odometry (อินทิเกรตความเร็วล้อ) จึงคลาดจากตำแหน่งจริงใน Gazebo ได้หลายเซนติเมตร และสะสมมากขึ้นเมื่อวิ่งไปมา
6. ปุ่ม Reset ใน Gazebo GUI ทำให้เวลาซิมย้อนกลับ gui_bridge จะรีเซ็ตตัวจับเวลาให้เอง แต่ควรใช้ E-Stop → Release ในเว็บแทน

---

## 10. แก้ปัญหา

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
| หุ่นวิ่งกลับทิศ | แก้ `x_sign` / `y_sign` (ข้อ 5) |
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
