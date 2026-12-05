# Full Ballbot Equations Derivation

ในส่วนนี้จะเป็นการพิสูจน์สมการทั้งหมดของหุ่นยนต์ Ballbot เพื่อนำไปทำสมการ Modeling ของระบบ เช่น Manipulator Equations, State-Space และการทำ Control ของหุ่นยนต์จนถึงการแปลงแรงบิดลงสู่มอเตอร์จริง

## ส่วนที่ 1 : ข้อมูลทั่วไปของ Ballbot
**Ballbot** คือหุ่นยนต์เคลื่อนที่แบบพลวัตที่ทรงตัวอยู่บนลูกบอลทรงกลมเพียงลูกเดียว (Single Spherical Wheel) โดยมีลักษณะทางพลศาสตร์คล้ายกับลูกตุ้มผกผัน 3 มิติ (3D Inverted Pendulum) ซึ่งเป็นระบบที่ไม่มีเสถียรภาพในตัวเองตามธรรมชาติ (Inherently Unstable) และเป็นระบบที่มีจำนวนอินพุตน้อยกว่าจำนวนองศาอิสระ (Underactuated System)

### 1.1 องค์ประกอบหลักทางกลของระบบ
ในการวิเคราะห์ทางคณิตศาสตร์ โครงสร้างของหุ่นยนต์จะถูกแบ่งออกเป็น 3 ส่วนประกอบย่อย (Sub-bodies) ได้แก่:
1. **ลูกบอลทรงกลม (Ball - สัญลักษณ์ห้อย $K$ มาจากคำว่า *Kugel*):** ทำหน้าที่เป็นล้อเดียวในการรับน้ำหนักทั้งหมดและเคลื่อนที่ไปบนพื้นในทุกทิศทาง (Omnidirectional)
2. **ล้อขับเคลื่อนและชุดมอเตอร์ (Actuating Wheels / Omniwheels - สัญลักษณ์ห้อย $W$):** ล้อ Omniwheel จำนวน 3 ล้อ ถูกติดตั้งทำมุมเอียง $\alpha = 45^\circ$ กับแนวดิ่ง และวางทำมุมห่างกันล้อละ $120^\circ$ ($\beta_1 = 0^\circ, \beta_2 = 120^\circ, \beta_3 = 240^\circ$) รอบแกนตัวหุ่นยนต์ เพื่อถ่ายทอดแรงบิดจากมอเตอร์ลงสู่ผิวลูกบอล
3. **โครงสร้างตัวหุ่นยนต์ส่วนบน (Body / Aufbau - สัญลักษณ์ห้อย $A$):** โครงสร้างทรงกระบอกด้านบนที่บรรจุวงจรอิเล็กทรอนิกส์ แบตเตอรี่ และเซนเซอร์วัดมุมเอียง (IMU)

### 1.2 แนวทางการสร้างแบบจำลอง (Modeling Approaches)
ในวิทยานิพนธ์ต้นฉบับแบ่งการวิเคราะห์ออกเป็น 2 ระดับ:
* **แบบจำลองเชิงระนาบ 2 มิติ (Planar System Model - บทที่ 2):** แยกพิจารณาการเคลื่อนที่ออกเป็น 3 ระนาบที่ตั้งฉากและเป็นอิสระต่อกัน (Decoupled Planes) ได้แก่ ระนาบการเอียงหน้า-หลัง ($yz$-plane), ระนาบการเอียงซ้าย-ขวา ($xz$-plane), และระนาบการหมุนรอบตัวเอง ($xy$-plane) โดยแทนที่ล้อ Omniwheel ทั้ง 3 ตัวด้วย **"ล้อขับเคลื่อนเสมือน (Virtual Actuating Wheel)"** 1 ล้อในแต่ละระนาบ
* **แบบจำลอง 3 มิติเต็มรูปแบบ (Full 3D System Model - บทที่ 4):** พิจารณาระบบ 5 องศาอิสระ (5-DoF) ที่รวมผลกระทบความเชื่อมโยงระหว่างแกน (Cross-coupling & Coriolis effects)
---
## ส่วนที่ 2 : การตั้ง Assumptions ในระบบ Ballbot
เพื่อให้สามารถสร้างสมการอนุพันธ์ของการเคลื่อนที่ได้โดยไม่ซับซ้อนเกินความจำเป็น ได้มีการกำหนดสมมติฐานทางฟิสิกส์ (System Assumptions) ดังนี้:

1. **วัตถุเกร็งสมบูรณ์ (Rigid Bodies):** ทั้งลูกบอล ($K$), ล้อขับเคลื่อน ($W$), และตัวหุ่นยนต์ ($A$) เป็นวัตถุเกร็งที่ไม่เกิดการเสียรูปขณะเคลื่อนที่ และลูกบอลเป็นทรงกลมสมบูรณ์
2. **การกลิ้งโดยไม่ไถล (No-Slip Condition):** 
   * ไม่มีการลื่นไถลระหว่างลูกบอลกับพื้นโลก (ความเสียดทานสถิตสูงพอ)
   * ไม่มีการลื่นไถลในแนวสัมผัสระหว่างล้อ Omniwheel กับผิวของลูกบอล
3. **การสัมผัสแบบจุดและการเคลื่อนที่บนพื้นราบ (Point Contact & Horizontal Ground):** ลูกบอลสัมผัสกับพื้นและล้อที่จุดสัมผัส идеал (Point contact) และเคลื่อนที่บนพื้นระนาบระดับเดียวกันเสมอ (ลูกบอลไม่กระโดดลอยจากพื้น ดังนั้นพลังงานศักย์ของลูกบอล $V_K = 0$)
4. **ความสมมาตรของโครงสร้าง (Mechanical Symmetry):** จุดศูนย์ถ่วง (Center of Mass) ของตัวหุ่นยนต์อยู่บนแกนกลางตามยาวห่างจากจุดศูนย์กลางลูกบอลเป็นระยะ $l$ และในแบบจำลองเชิงระนาบ ระนาบ $yz$ และ $xz$ มีสมการการเคลื่อนที่และพารามิเตอร์เหมือนกันทุกประการ
5. **การตัดการหมุนของลูกบอลรอบแกนดิ่งในโมเดล 3D:** ในแบบจำลอง 3 มิติ สมมติให้ลูกบอลไม่หมุนปั่นรอบแกนดิ่ง $z$ ของโลก ($\dot{\varphi}_z = 0$) ทำให้ระบบลดรูปเหลือ 5 องศาอิสระ (5-DoF)
---
## ส่วนที่ 3 : พารามิเตอร์ สมการจลนศาสตร์ พิกัดทั่วไป และอินพุต
### 3.1 ตารางพารามิเตอร์ของระบบ (System Parameters)
ค่าพารามิเตอร์ทางกายภาพที่วัดได้จากหุ่นยนต์จริงและแบบจำลอง CAD ตามเอกสารอ้างอิง (Table 2.1 และ Table 4.1) แสดงได้ดังตารางต่อไปนี้:

| สัญลักษณ์ (Variable) | คำอธิบายพารามิเตอร์ (Description) | ค่าในเล่ม Thesis (ETH Zurich) | หน่วย (Unit) |
| :---: | :--- | :---: | :---: |
| $g$ | ความเร่งเนื่องจากแรงโน้มถ่วงโลก (Gravitational acceleration) | $9.81$ | $\text{m/s}^2$ |
| $m_K$ | มวลของลูกบอล (Mass of the ball) | $2.44$ | $\text{kg}$ |
| $r_K$ | รัศมีของลูกบอล (Radius of the ball) | $0.125$ | $\text{m}$ |
| $\Theta_K$ | โมเมนต์ความเฉื่อยของลูกบอลรอบจุดศูนย์กลาง (Inertia of the ball) | $0.0241$ | $\text{kg}\cdot\text{m}^2$ |
| $m_W$ | มวลของล้อเสมือน / ชุดล้อขับเคลื่อน (Mass of virtual wheel) | $3.24$ | $\text{kg}$ |
| $r_W$ | รัศมีของล้อ Omniwheel (Radius of the omniwheel) | $0.0625$ | $\text{m}$ |
| $\Theta_W$ | โมเมนต์ความเฉื่อยของโรเตอร์มอเตอร์และล้อ (สะท้อนผ่านอัตราทดเกียร์แล้ว) | $0.00315$ | $\text{kg}\cdot\text{m}^2$ |
| $\Theta_{W,xy}$ | โมเมนต์ความเฉื่อยเทียบเท่าของล้อในระนาบ $xy$ | $3 \cdot \Theta_W$ | $\text{kg}\cdot\text{m}^2$ |
| $m_A$ | มวลของตัวหุ่นยนต์ส่วนบน (Mass of the body / Aufbau) | $8.98$ | $\text{kg}$ |
| $l$ | ระยะจากจุดศูนย์กลางลูกบอลถึงจุดศูนย์ถ่วงของตัวหุ่น (CoM distance) | $0.37$ | $\text{m}$ |
| $\Theta_{A,x}, \Theta_{A,y}$ | โมเมนต์ความเฉื่อยของตัวหุ่นรอบแกนเอียง $x, y$ | $2.025$ | $\text{kg}\cdot\text{m}^2$ |
| $\Theta_{A,z}$ | โมเมนต์ความเฉื่อยของตัวหุ่นรอบแกนดิ่ง $z$ (Yaw inertia) | $0.092$ | $\text{kg}\cdot\text{m}^2$ |
| $\alpha$ | มุมเอียงของจุดสัมผัสล้อ Omniwheel เทียบกับแนวดิ่ง | $45^\circ \left(\frac{\pi}{4}\right)$ | $\text{deg (rad)}$ |
| $\beta_1, \beta_2, \beta_3$ | มุมทิศทางการวางล้อ Omniwheel ทั้ง 3 ตัวในระนาบตัวหุ่น | $0^\circ, 120^\circ, 240^\circ$ | $\text{deg}$ |

#### ตัวแปรย่อสำหรับจัดรูปสมการ (Shorthand Constants)
เพื่อให้สมการ Manipulator Equations กระชับและอ่านง่าย ในเล่มวิทยานิพนธ์ได้นิยามค่าคงที่ย่อไว้ 3 ตัวแปร ได้แก่:
1. **มวลรวมของระบบ ($m_{tot}$):**
   $$m_{tot} = m_K + m_A + m_W$$
2. **รัศมีรวมจากจุดศูนย์กลางลูกบอลถึงจุดศูนย์กลางล้อ ($r_{tot}$):**
   $$r_{tot} = r_K + r_W$$
3. **พารามิเตอร์โมเมนต์มวลรวม ($\gamma$):**
   $$\gamma = m_A l + m_W r_{tot}$$

---

### 3.2 ระบบพิกัดอ้างอิง พิกัดทั่วไป และอินพุต (Coordinates & Inputs)

#### 1) ระบบพิกัดอ้างอิง (Reference Frames)
* **กรอบอ้างอิงเฉื่อย $\mathcal{I}$ $(O, e_x^I, e_y^I, e_z^I)$:** ติดอยู่กับพื้นโลก โดยแกน $z$ ชี้ขึ้นในแนวดิ่ง
* **กรอบอ้างอิงหมุนตามมุมหันเห $\mathcal{L}$ (Lisa Frame):** หมุนรอบแกน $z$ ตามมุม Yaw ($\vartheta_z$) ของตัวหุ่นยนต์ด้วยเมทริกซ์การหมุน $R_{IL} = R_z(\vartheta_z)$
* **กรอบอ้างอิงติดกับตัวหุ่นยนต์ $\mathcal{A}$ (Body Frame):** หมุนเอียงไปพร้อมกับตัวหุ่นยนต์ตามลำดับมุม Tait-Bryan ($z$-$y$-$x$):
  $$R_{IA} = R_z(\vartheta_z) R_y(\vartheta_y) R_x(\vartheta_x)$$

#### 2) พิกัดทั่วไป (Generalized / Minimal Coordinates, $\vec{q}$)
* **สำหรับแบบจำลองเชิงระนาบ (Planar Model - แยก 3 ระนาบ ระนาบละ 2 DoF):**
  $$\vec{q}_{yz} = \begin{bmatrix} \varphi_x \\ \vartheta_x \end{bmatrix}, \quad \vec{q}_{xz} = \begin{bmatrix} \varphi_y \\ \vartheta_y \end{bmatrix}, \quad \vec{q}_{xy} = \begin{bmatrix} \varphi_z \\ \vartheta_z \end{bmatrix}$$
  โดยที่:
  * $\varphi_x, \varphi_y, \varphi_z$ คือ มุมหมุนการกลิ้งของลูกบอล (Ball roll angles) รอบแกน $x, y, z$
  * $\vartheta_x, \vartheta_y, \vartheta_z$ คือ มุมเอียงและมุมหมุนของตัวหุ่นยนต์ (Body tilt & yaw angles) รอบแกน $x, y, z$

* **สำหรับแบบจำลอง 3 มิติ (Full 3D Model - 5 DoF):**
  $$\vec{q}_{3D} = \begin{bmatrix} \vartheta_x & \vartheta_y & \vartheta_z & \varphi_x & \varphi_y \end{bmatrix}^T$$

#### 3) ตัวแปรอินพุตควบคุม (Control Inputs, $\vec{u}$)
* **อินพุตแรงบิดเสมือนในแต่ละระนาบ (Virtual Torques):** $\vec{u}_{planar} = \begin{bmatrix} T_x & T_y & T_z \end{bmatrix}^T$
* **อินพุตแรงบิดมอเตอร์จริงทั้ง 3 ตัว (Real Motor Torques):** $\vec{u}_{real} = \begin{bmatrix} T_1 & T_2 & T_3 \end{bmatrix}^T$

---

### 3.3 สมการจลนศาสตร์และสมการข้อจำกัดการกลิ้ง (Kinematics & Binding Equations)

#### 1) สมการข้อจำกัดการกลิ้งในระนาบ $yz$ และ $xz$ (Planar Pitch/Roll Kinematics)
พิจารณาการเคลื่อนที่ในระนาบ $yz$ (เคลื่อนที่ตามแนวแกน $y$ จากการหมุนรอบแกน $x$):

* **ตำแหน่งและความเร็วของจุดศูนย์กลางลูกบอล ($K$):**
  จากเงื่อนไขการกลิ้งโดยไม่ไถลบนพื้นราบ ระยะทางที่จุดศูนย์กลางลูกบอลเคลื่อนที่ได้คือ $y_K = r_K \varphi_x$:
  $$\vec{r}_K = \begin{bmatrix} r_K \varphi_x \\ r_K \end{bmatrix} \implies \dot{\vec{r}}_K = \begin{bmatrix} r_K \dot{\varphi}_x \\ 0 \end{bmatrix} \implies v_K^2 = \dot{\vec{r}}_K^2 = (r_K \dot{\varphi}_x)^2$$

* **ตำแหน่งและความเร็วของจุดศูนย์กลางล้อเสมือน ($W$):**
  ล้อเสมือนอยู่ห่างจากจุดศูนย์กลางลูกบอลเป็นระยะ $r_{tot} = r_K + r_W$ และเอียงทำมุม $\vartheta_x$ กับแนวดิ่ง:
  $$\vec{r}_W = \begin{bmatrix} r_K \varphi_x + r_{tot} \sin\vartheta_x \\ r_K + r_{tot} \cos\vartheta_x \end{bmatrix} \implies \dot{\vec{r}}_W = \begin{bmatrix} r_K \dot{\varphi}_x + r_{tot} \dot{\vartheta}_x \cos\vartheta_x \\ -r_{tot} \dot{\vartheta}_x \sin\vartheta_x \end{bmatrix}$$
  ยกกำลังสองเพื่อหาขนาดความเร็วกำลังสอง ($v_W^2 = \dot{y}_W^2 + \dot{z}_W^2$ โดยใช้เอกลักษณ์ $\cos^2\vartheta_x + \sin^2\vartheta_x = 1$):
  $$v_W^2 = (r_K \dot{\varphi}_x)^2 + 2 r_K r_{tot} \cos(\vartheta_x) \dot{\varphi}_x \dot{\vartheta}_x + (r_{tot} \dot{\vartheta}_x)^2$$

* **ตำแหน่งและความเร็วของจุดศูนย์ถ่วงตัวหุ่นยนต์ ($A$):**
  จุดศูนย์ถ่วงของตัวหุ่นอยู่ห่างจากจุดศูนย์กลางลูกบอลเป็นระยะ $l$:
  $$\vec{r}_A = \begin{bmatrix} r_K \varphi_x + l \sin\vartheta_x \\ r_K + l \cos\vartheta_x \end{bmatrix} \implies \dot{\vec{r}}_A = \begin{bmatrix} r_K \dot{\varphi}_x + l \dot{\vartheta}_x \cos\vartheta_x \\ -l \dot{\vartheta}_x \sin\vartheta_x \end{bmatrix}$$
  ขนาดความเร็วกำลังสองของจุดศูนย์ถ่วงตัวหุ่นยนต์ ($v_A^2$):
  $$v_A^2 = (r_K \dot{\varphi}_x)^2 + 2 r_K l \cos(\vartheta_x) \dot{\varphi}_x \dot{\vartheta}_x + (l \dot{\vartheta}_x)^2$$

* **สมการความเร็วเชิงมุมของล้อเสมือน (Virtual Wheel Binding Equation, $\dot{\psi}_x$):**
  เนื่องจากไม่มีการไถลที่จุดสัมผัสระหว่างลูกบอลกับล้อเสมือน ความเร็วเส้นรอบวงสัมพัทธ์ต้องเท่ากัน จึงสามารถเขียนมุมหมุนสัมบูรณ์ของล้อเสมือน ($\dot{\psi}_x$) ในรูปของพิกัดทั่วไปได้เป็น:
  $$\psi_x = \frac{r_K}{r_W}(\varphi_x - \vartheta_x) - \vartheta_x \implies \dot{\psi}_x = \frac{r_K}{r_W}(\dot{\varphi}_x - \dot{\vartheta}_x) - \dot{\vartheta}_x$$
  *(สำหรับระนาบ $xz$ สามารถเขียนสมการในรูปแบบเดียวกันโดยเปลี่ยนตัวห้อยจาก $x \to y$)*

#### 2) สมการข้อจำกัดในระนาบ $xy$ (Planar Yaw Kinematics)
สำหรับการหมุนรอบแกนดิ่ง $z$ ล้อสัมผัสกับลูกบอลที่รัศมีแนวราบ $r_K \sin\alpha$ ดังนั้นความสัมพันธ์ระหว่างมุมหมุนของล้อเสมือนในระนาบ $xy$ ($\psi_z$) กับมุมหมุนของลูกบอล ($\varphi_z$) และตัวหุ่น ($\vartheta_z$) คือ:
$$\psi_z = \frac{r_K \sin\alpha}{r_W}(\varphi_z - \vartheta_z) \implies \dot{\psi}_z = \frac{r_K \sin\alpha}{r_W}(\dot{\varphi}_z - \dot{\vartheta}_z)$$

#### 3) ความเร็วเชิงมุมของตัวหุ่นยนต์ใน 3 มิติ (3D Body Angular Velocity)
ในแบบจำลอง 3 มิติ ความเร็วเชิงมุมของตัวหุ่นยนต์ในกรอบอ้างอิงตัวหุ่น (${}_A\vec{\Omega}_A$) สัมพันธ์กับอัตราการเปลี่ยนแปลงของมุม Tait-Bryan ($\dot{\vec{\vartheta}}$) ผ่านเมทริกซ์ Jacobian ($J$):
$${}_A\vec{\Omega}_A = J \cdot \dot{\vec{\vartheta}} = \begin{bmatrix} 1 & 0 & -\sin\vartheta_y \\ 0 & \cos\vartheta_x & \sin\vartheta_x \cos\vartheta_y \\ 0 & -\sin\vartheta_x & \cos\vartheta_x \cos\vartheta_y \end{bmatrix} \begin{bmatrix} \dot{\vartheta}_x \\ \dot{\vartheta}_y \\ \dot{\vartheta}_z \end{bmatrix} = \begin{bmatrix} \dot{\vartheta}_x - \sin\vartheta_y \dot{\vartheta}_z \\ \cos\vartheta_x \dot{\vartheta}_y + \cos\vartheta_y \sin\vartheta_x \dot{\vartheta}_z \\ -\sin\vartheta_x \dot{\vartheta}_y + \cos\vartheta_x \cos\vartheta_y \dot{\vartheta}_z \end{bmatrix}$$
---
## ส่วนที่ 4 : การหาสมการพลังงานจลน์และพลังงานศักย์ (Kinetic & Potential Energy)
ในการสร้างแบบจำลองพลศาสตร์ของหุ่นยนต์ Ballbot ขั้นแรกต้องสร้างฟังก์ชันพลังงานของระบบทั้งหมด โดยแยกพิจารณาพลังงานจลน์ ($T$) และพลังงานศักย์ ($V$) ของชิ้นส่วนย่อยทั้ง 3 ส่วน ได้แก่ ลูกบอล ($K$), ล้อเสมือน/ล้อขับเคลื่อน ($W$), และตัวหุ่นยนต์ส่วนบน ($A$) ในแต่ละระนาบ (ขอยกตัวอย่างรายละเอียดการพิสูจน์ในระนาบ $yz$ หรือ Pitch Plane)[cite: 2, 7]:

### 4.1 พลังงานจลน์และพลังงานศักย์ของลูกบอล (Ball Energy, $K$)
* **พลังงานจลน์ ($T_{K,yz}$):** ประกอบด้วยพลังงานจลน์จากการเคลื่อนที่เชิงเส้น (Translation) ของจุดศูนย์กลางลูกบอล และพลังงานจลน์จากการหมุนรอบจุดศูนย์กลางของลูกบอลเอง ($\Theta_K$)[cite: 7]:
  $$T_{K,yz} = \frac{1}{2} m_K (\dot{\vec{r}}_K)^2 + \frac{1}{2} \Theta_K \dot{\varphi}_x^2$$
  จากเงื่อนไขการกลิ้งโดยไม่ไถลบนพื้นราบ ความเร็วเชิงเส้นของจุดศูนย์กลางลูกบอลคือ $\dot{x}_K = r_K \dot{\varphi}_x$ แทนค่าจะได้[cite: 2, 7]:
  $$T_{K,yz} = \frac{1}{2} m_K (r_K \dot{\varphi}_x)^2 + \frac{1}{2} \Theta_K \dot{\varphi}_x^2$$
* **พลังงานศักย์ ($V_{K,yz}$):** เนื่องจากกำหนดจุดอ้างอิงความสูงอยู่ที่จุดศูนย์กลางของลูกบอล และลูกบอลกลิ้งอยู่บนพื้นราบตลอดเวลา ตำแหน่งในแนวดิ่งจึงคงที่ พลังงานศักย์ของลูกบอลจึงเป็นศูนย์[cite: 7]:
  $$V_{K,yz} = 0$$

### 4.2 พลังงานจลน์และพลังงานศักย์ของล้อเสมือน / ชุดขับเคลื่อน (Actuating Wheel Energy, $W$)
* **พลังงานจลน์ ($T_{W,yz}$):** ประกอบด้วยพลังงานจลน์จากการเคลื่อนที่ตามตำแหน่งของล้อ ($m_W$), พจน์การเชื่อมโยงระหว่างการเคลื่อนที่ของลูกบอลกับการเอียงตัวหุ่น (Coupling term), และพลังงานจลน์จากการหมุนของโรเตอร์มอเตอร์และล้อ ($\Theta_W \dot{\psi}_x^2$)[cite: 2, 7]:
  $$T_{W,yz} = \frac{1}{2} m_W v_W^2 + \frac{1}{2} \Theta_W \dot{\psi}_x^2$$
  เมื่อกระจายกำลังสองของความเร็ว $v_W^2 = \dot{y}_W^2 + \dot{z}_W^2$ จากเวกเตอร์ตำแหน่งล้อ จะได้รูปสมการขยาย[cite: 2, 7]:
  $$T_{W,yz} = \frac{1}{2} m_W \Big( (r_K \dot{\varphi}_x)^2 + 2 r_{tot} \cos\vartheta_x \dot{\vartheta}_x (r_K \dot{\varphi}_x) + r_{tot}^2 \dot{\vartheta}_x^2 \Big) + \frac{1}{2} \Theta_W \left( \frac{r_K}{r_W}(\dot{\varphi}_x - \dot{\vartheta}_x) - \dot{\vartheta}_x \right)^2$$
  *(โดยกำหนดให้ $r_{tot} = r_K + r_W$ คือระยะรวมจากจุดศูนย์กลางลูกบอลถึงแกนล้อ)*[cite: 2]
* **พลังงานศักย์ ($V_{W,yz}$):** ขึ้นอยู่กับมุมเอียง $\vartheta_x$ ของตัวหุ่นที่ทำให้จุดศูนย์กลางของล้อขยับขึ้นลงตามแนวแกนดิ่ง[cite: 7]:
  $$V_{W,yz} = m_W g r_{tot} \cos\vartheta_x$$

### 4.3 พลังงานจลน์และพลังงานศักย์ของตัวหุ่นยนต์ส่วนบน (Body Energy, $A$)
* **พลังงานจลน์ ($T_{A,yz}$):** มีโครงสร้างทางคณิตศาสตร์คล้ายกับล้อเสมือน แต่เปลี่ยนจากรัศมีล้อเป็นระยะห่างจากศูนย์กลางลูกบอลถึงจุดศูนย์ถ่วงของตัวหุ่น ($l$) และใช้โมเมนต์ความเฉื่อยของตัวหุ่น ($\Theta_A$)[cite: 2, 7]:
  $$T_{A,yz} = \frac{1}{2} m_A \Big( (r_K \dot{\varphi}_x)^2 + 2 l \cos\vartheta_x \dot{\vartheta}_x (r_K \dot{\varphi}_x) + l^2 \dot{\vartheta}_x^2 \Big) + \frac{1}{2} \Theta_A \dot{\vartheta}_x^2$$
* **พลังงานศักย์ ($V_{A,yz}$):** เกิดจากน้ำหนักของตัวหุ่นยนต์ส่วนบนที่ยกตัวสูงขึ้นหรือต่ำลงตามมุมเอียง $\vartheta_x$ (มีลักษณะเหมือนลูกตุ้มผกผัน)[cite: 7]:
  $$V_{A,yz} = m_A g l \cos\vartheta_x$$

### 4.4 ฟังก์ชันลากรองเจียนรวม (Total Lagrangian, $L$)
รวมพลังงานทั้งหมดในระนาบเพื่อสร้างฟังก์ชันลากรองเจียน ($L = T - V$)[cite: 7]:
$$L_{yz} = (T_{K,yz} + T_{W,yz} + T_{A,yz}) - (V_{K,yz} + V_{W,yz} + V_{A,yz})$$
*ข้อสังเกต:* เมื่อยุบรวมพจน์ค่าคงที่มวลรวม ($m_{tot} = m_K + m_A + m_W$) และพารามิเตอร์โมเมนต์มวลรวม ($\gamma = m_A l + m_W r_{tot}$) จะทำให้สมการมีความกระชับพร้อมสำหรับการทำอนุพันธ์ในขั้นตอนถัดไป[cite: 2, 4]
---
## ส่วนที่ 5 : สมการการเคลื่อนที่ (Euler-Lagrange & Manipulator Equations)
หลังจากได้ฟังก์ชันลากรองเจียน $L$ แล้ว ขั้นตอนต่อไปคือการประยุกต์ใช้สมการ Euler-Lagrange เพื่อแปลงพลังงานออกมาเป็นระบบสมการอนุพันธ์ของการเคลื่อนที่[cite: 7]

### 5.1 สมการ Euler-Lagrange พื้นฐาน
สำหรับพิกัดทั่วไป $q_i$ และความเร็วทั่วไป $\dot{q}_i$ ใดๆ ในระบบ สมการการเคลื่อนที่ถูกกำหนดโดย[cite: 7]:
$$\frac{d}{dt}\left(\frac{\partial L}{\partial \dot{q}_i}\right) - \frac{\partial L}{\partial q_i} = f_{NP,i}$$
โดยที่ $f_{NP,i}$ คือ แรงหรือแรงบิดที่ไม่ใช่ศักย์ (Non-Potential Forces เช่น แรงบิดจากมอเตอร์ $T_x$ และแรงเสียดทาน)[cite: 2, 7]

### 5.2 กระบวนการสกัดเมทริกซ์ Manipulator Form
เมื่อทำการกระจายอนุพันธ์ย่อยตามสมการลากรองจ์สำหรับพิกัดทั่วไป $q = [\varphi_x, \vartheta_x]^T$ ในระนาบ $yz$ จะสามารถจัดรูปให้อยู่ในมาตรฐานของ **Manipulator Equation** ได้ดังนี้[cite: 2, 7]:
$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = f_{NP}$$

โดยมีองค์ประกอบรายละเอียดของแต่ละเมทริกซ์ดังนี้:

1. **เมทริกซ์มวลและความเฉื่อย ($M(q)$ - Mass / Inertia Matrix):**
   ได้จากการดิฟเทียบความเร็วเชิงซ้อน เป็นเมทริกซ์ขนาด $2 \times 2$ ที่สะท้อนความเฉื่อยรวมและการเชื่อมโยงระหว่างการกลิ้งของลูกบอลกับการเอียงตัวหุ่น[cite: 2, 7]:
   $$M_{yz} = \begin{bmatrix} m_{11} & m_{12} \\ m_{21} & m_{22} \end{bmatrix}$$
   เช่น สมาชิกในแนวทแยงล่างขวา ($m_{22}$) คือความเฉื่อยรวมรอบแกนเอียงของตัวหุ่น[cite: 2]:
   $$m_{22} = \Theta_A + \frac{\Theta_W (r_K + r_W)^2}{r_W^2} + m_A l^2 + m_W (r_K + r_W)^2$$

2. **เวกเตอร์แรงโคริโอลิสและแรงหนีศูนย์กลาง ($C(q, \dot{q})$ - Coriolis & Centrifugal Vector):**
   เกิดจากเทอมการหมุนและการเปลี่ยนแปลงมุมเอียงตามเวลา โดยในระนาบ $yz$ จะมีรูปสมการ[cite: 2, 7]:
   $$C_{yz} = \begin{bmatrix} -r_K \gamma \sin\vartheta_x \cdot \dot{\vartheta}_x^2 \\ 0 \end{bmatrix}$$
   *(สะท้อนผลกระทบจากความเร็วเชิงมุมเอียง $\dot{\vartheta}_x$ ที่ส่งผลต่อแรงหน่วงการกลิ้งของลูกบอล)*[cite: 2, 7]

3. **เวกเตอร์แรงโน้มถ่วง ($G(q)$ - Gravity Vector):**
   ได้จากการหาอนุพันธ์ย่อยของพลังงานศักย์รวมเทียบกับพิกัดมุมเอียง $\vartheta_x$[cite: 2, 7]:
   $$G_{yz} = \begin{bmatrix} 0 \\ -g \gamma \sin\vartheta_x \end{bmatrix}$$
   *(แสดงลักษณะพลศาสตร์แบบ Inverted Pendulum ที่มีแรงโน้มถ่วงพยายามดึงให้ตัวหุ่นล้มลงตามสัดส่วนของ $\sin\vartheta_x$)*[cite: 2, 7]

4. **เวกเตอร์แรงภายนอกและแรงบิดจากมอเตอร์ ($f_{NP}$ - Non-Potential Forces):**
   แปลงแรงบิดจากมอเตอร์ $T_x$ ผ่านอัตราทดเกียร์และรัศมีล้อ เข้าสู่พิกัดทั่วไปด้วยหลักการงานเสมือน (Virtual Work)[cite: 2, 7]:
   $$f_{NP,yz} = \begin{bmatrix} \frac{r_K}{r_W} T_x \\ -\frac{r_K}{r_W} T_x + T_x \end{bmatrix}$$
---
## ส่วนที่ 6 : การทำ Linearization และหา Matrix A, B ของระบบ (State-Space Model)
---
## ส่วนที่ 7 : การตรวจสอบ Controllability และ Observability
---
## ส่วนที่ 8 : การออกแบบตัวควบคุม LQR (LQR Controller Design)
---
## ส่วนที่ 9 : การแปลงแรงบิดลงสู่มอเตอร์จริง (Torque Allocation & Inverse Kinematics)
---