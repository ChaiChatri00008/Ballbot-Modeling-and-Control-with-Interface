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
3. **การสัมผัสแบบจุดและการเคลื่อนที่บนพื้นราบ (Point Contact & Horizontal Ground):** ลูกบอลสัมผัสกับพื้นและล้อที่จุดสัมผัสอุดมคติ (Point contact) และเคลื่อนที่บนพื้นระนาบระดับเดียวกันเสมอ (ลูกบอลไม่กระโดดลอยจากพื้น ดังนั้นพลังงานศักย์ของลูกบอล $V_K = 0$)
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
  $$\psi_x = \frac{r_K}{r_W}(\varphi_x - \vartheta_x) - \vartheta_x \implies \dot{\psi}_x = \frac{r_K}{r_W}\dot{\varphi}_x - \frac{r_{tot}}{r_W}\dot{\vartheta}_x$$
  *(สำหรับระนาบ $xz$ สามารถเขียนสมการในรูปแบบเดียวกันโดยเปลี่ยนตัวห้อยจาก $x \to y$)*

#### 2) สมการข้อจำกัดในระนาบ $xy$ (Planar Yaw Kinematics)
สำหรับการหมุนรอบแกนดิ่ง $z$ ล้อสัมผัสกับลูกบอลที่รัศมีแนวราบ $r_K \sin\alpha$ ดังนั้นความสัมพันธ์ระหว่างมุมหมุนของล้อเสมือนในระนาบ $xy$ ($\psi_z$) กับมุมหมุนของลูกบอล ($\varphi_z$) และตัวหุ่น ($\vartheta_z$) คือ:
$$\psi_z = \frac{r_K \sin\alpha}{r_W}(\varphi_z - \vartheta_z) \implies \dot{\psi}_z = \frac{r_K \sin\alpha}{r_W}(\dot{\varphi}_z - \dot{\vartheta}_z)$$

#### 3) ความเร็วเชิงมุมของตัวหุ่นยนต์ใน 3 มิติ (3D Body Angular Velocity)
ในแบบจำลอง 3 มิติ ความเร็วเชิงมุมของตัวหุ่นยนต์ในกรอบอ้างอิงตัวหุ่น (${}_A\vec{\Omega}_A$) สัมพันธ์กับอัตราการเปลี่ยนแปลงของมุม Tait-Bryan ($\dot{\vec{\vartheta}}$) ผ่านเมทริกซ์ Jacobian ($J$):
$${}_A\vec{\Omega}_A = J \cdot \dot{\vec{\vartheta}} = \begin{bmatrix} 1 & 0 & -\sin\vartheta_y \\ 0 & \cos\vartheta_x & \sin\vartheta_x \cos\vartheta_y \\ 0 & -\sin\vartheta_x & \cos\vartheta_x \cos\vartheta_y \end{bmatrix} \begin{bmatrix} \dot{\vartheta}_x \\ \dot{\vartheta}_y \\ \dot{\vartheta}_z \end{bmatrix} = \begin{bmatrix} \dot{\vartheta}_x - \sin\vartheta_y \dot{\vartheta}_z \\ \cos\vartheta_x \dot{\vartheta}_y + \cos\vartheta_y \sin\vartheta_x \dot{\vartheta}_z \\ -\sin\vartheta_x \dot{\vartheta}_y + \cos\vartheta_x \cos\vartheta_y \dot{\vartheta}_z \end{bmatrix}$$

---

## ส่วนที่ 4 : การหาสมการพลังงานจลน์และพลังงานศักย์ (Kinetic & Potential Energy)
ในการสร้างแบบจำลองพลศาสตร์ของหุ่นยนต์ Ballbot ขั้นแรกต้องสร้างฟังก์ชันพลังงานของระบบทั้งหมด โดยแยกพิจารณาพลังงานจลน์ ($T$) และพลังงานศักย์ ($V$) ของชิ้นส่วนย่อยทั้ง 3 ส่วน ได้แก่ ลูกบอล ($K$), ล้อเสมือน/ล้อขับเคลื่อน ($W$), และตัวหุ่นยนต์ส่วนบน ($A$) ในแต่ละระนาบ (ขอยกตัวอย่างรายละเอียดการพิสูจน์ในระนาบ $yz$ หรือ Pitch Plane):

### 4.1 พลังงานจลน์และพลังงานศักย์ของลูกบอล (Ball Energy, $K$)
* **พลังงานจลน์ ($T_{K,yz}$):** ประกอบด้วยพลังงานจลน์จากการเคลื่อนที่เชิงเส้น (Translation) ของจุดศูนย์กลางลูกบอล และพลังงานจลน์จากการหมุนรอบจุดศูนย์กลางของลูกบอลเอง ($\Theta_K$):
  $$T_{K,yz} = \frac{1}{2} m_K (\dot{\vec{r}}_K)^2 + \frac{1}{2} \Theta_K \dot{\varphi}_x^2 = \frac{1}{2} m_K (r_K \dot{\varphi}_x)^2 + \frac{1}{2} \Theta_K \dot{\varphi}_x^2$$
* **พลังงานศักย์ ($V_{K,yz}$):** เนื่องจากกำหนดจุดอ้างอิงความสูงอยู่ที่จุดศูนย์กลางของลูกบอล และลูกบอลกลิ้งอยู่บนพื้นราบตลอดเวลา ตำแหน่งในแนวดิ่งจึงคงที่ พลังงานศักย์ของลูกบอลจึงเป็นศูนย์:
  $$V_{K,yz} = 0$$

### 4.2 พลังงานจลน์และพลังงานศักย์ของล้อเสมือน / ชุดขับเคลื่อน (Actuating Wheel Energy, $W$)
* **พลังงานจลน์ ($T_{W,yz}$):** ประกอบด้วยพลังงานจลน์จากการเคลื่อนที่ตามตำแหน่งของล้อ ($m_W$), พจน์การเชื่อมโยงระหว่างการเคลื่อนที่ของลูกบอลกับการเอียงตัวหุ่น (Coupling term), และพลังงานจลน์จากการหมุนของโรเตอร์มอเตอร์และล้อ ($\Theta_W \dot{\psi}_x^2$):
  $$T_{W,yz} = \frac{1}{2} m_W v_W^2 + \frac{1}{2} \Theta_W \dot{\psi}_x^2$$
  เมื่อแทนค่า $v_W^2$ และ $\dot{\psi}_x$ จะได้รูปสมการขยาย:
  $$T_{W,yz} = \frac{1}{2} m_W \Big( (r_K \dot{\varphi}_x)^2 + 2 r_K r_{tot} \cos\vartheta_x \dot{\varphi}_x \dot{\vartheta}_x + r_{tot}^2 \dot{\vartheta}_x^2 \Big) + \frac{1}{2} \Theta_W \left( \frac{r_K}{r_W}\dot{\varphi}_x - \frac{r_{tot}}{r_W}\dot{\vartheta}_x \right)^2$$
* **พลังงานศักย์ ($V_{W,yz}$):** ขึ้นอยู่กับมุมเอียง $\vartheta_x$ ของตัวหุ่นที่ทำให้จุดศูนย์กลางของล้อขยับขึ้นลงตามแนวแกนดิ่ง:
  $$V_{W,yz} = m_W g r_{tot} \cos\vartheta_x$$

### 4.3 พลังงานจลน์และพลังงานศักย์ของตัวหุ่นยนต์ส่วนบน (Body Energy, $A$)
* **พลังงานจลน์ ($T_{A,yz}$):** มีโครงสร้างทางคณิตศาสตร์คล้ายกับล้อเสมือน แต่เปลี่ยนจากรัศมีล้อเป็นระยะห่างจากศูนย์กลางลูกบอลถึงจุดศูนย์ถ่วงของตัวหุ่น ($l$) และใช้โมเมนต์ความเฉื่อยของตัวหุ่น ($\Theta_{A,x}$):
  $$T_{A,yz} = \frac{1}{2} m_A \Big( (r_K \dot{\varphi}_x)^2 + 2 r_K l \cos\vartheta_x \dot{\varphi}_x \dot{\vartheta}_x + l^2 \dot{\vartheta}_x^2 \Big) + \frac{1}{2} \Theta_{A,x} \dot{\vartheta}_x^2$$
* **พลังงานศักย์ ($V_{A,yz}$):** เกิดจากน้ำหนักของตัวหุ่นยนต์ส่วนบนที่ยกตัวสูงขึ้นหรือต่ำลงตามมุมเอียง $\vartheta_x$ (มีลักษณะเหมือนลูกตุ้มผกผัน):
  $$V_{A,yz} = m_A g l \cos\vartheta_x$$

### 4.4 ฟังก์ชันลากรองเจียนรวม (Total Lagrangian, $L$)
รวมพลังงานทั้งหมดในระนาบเพื่อสร้างฟังก์ชันลากรองเจียน ($L = T - V$):
$$L_{yz} = (T_{K,yz} + T_{W,yz} + T_{A,yz}) - (V_{K,yz} + V_{W,yz} + V_{A,yz})$$
เมื่อยุบรวมพจน์ด้วยค่าคงที่ย่อ $m_{tot} = m_K + m_A + m_W$, $r_{tot} = r_K + r_W$, และ $\gamma = m_A l + m_W r_{tot}$ จะได้:
$$L_{yz} = \frac{1}{2} \left( m_{tot} r_K^2 + \Theta_K + \Theta_W \frac{r_K^2}{r_W^2} \right) \dot{\varphi}_x^2 + \left( r_K \gamma \cos\vartheta_x - \Theta_W \frac{r_K r_{tot}}{r_W^2} \right) \dot{\varphi}_x \dot{\vartheta}_x + \frac{1}{2} \left( \Theta_{A,x} + m_A l^2 + m_W r_{tot}^2 + \Theta_W \frac{r_{tot}^2}{r_W^2} \right) \dot{\vartheta}_x^2 - g \gamma \cos\vartheta_x$$

---

## ส่วนที่ 5 : สมการการเคลื่อนที่ (Euler-Lagrange & Manipulator Equations)
หลังจากได้ฟังก์ชันลากรองเจียน $L$ แล้ว ขั้นตอนต่อไปคือการประยุกต์ใช้สมการ Euler-Lagrange เพื่อแปลงพลังงานออกมาเป็นระบบสมการอนุพันธ์ของการเคลื่อนที่

### 5.1 สมการ Euler-Lagrange พื้นฐาน
สำหรับพิกัดทั่วไป $q_i$ และความเร็วทั่วไป $\dot{q}_i$ ใดๆ ในระบบ สมการการเคลื่อนที่ถูกกำหนดโดย:
$$\frac{d}{dt}\left(\frac{\partial L}{\partial \dot{q}_i}\right) - \frac{\partial L}{\partial q_i} = f_{NP,i}$$
โดยที่ $f_{NP,i}$ คือ แรงหรือแรงบิดที่ไม่ใช่ศักย์ (Non-Potential Forces เช่น แรงบิดจากมอเตอร์ $T_x$ และแรงเสียดทาน)

### 5.2 กระบวนการสกัดเมทริกซ์ Manipulator Form (ระนาบ $yz$)
เมื่อทำการกระจายอนุพันธ์ย่อยตามสมการลากรองจ์สำหรับพิกัดทั่วไป $\vec{q}_{yz} = [\varphi_x, \vartheta_x]^T$ ในระนาบ $yz$ จะสามารถจัดรูปให้อยู่ในมาตรฐานของ **Manipulator Equation** ได้ดังนี้:
$$M_{yz}(\vec{q})\ddot{\vec{q}} + C_{yz}(\vec{q}, \dot{\vec{q}}) + G_{yz}(\vec{q}) = \vec{f}_{NP,yz}$$

โดยมีองค์ประกอบรายละเอียดของแต่ละเมทริกซ์ดังนี้:

1. **เมทริกซ์มวลและความเฉื่อย ($M_{yz}(\vec{q})$ - Mass / Inertia Matrix):**
   เป็นเมทริกซ์สมมาตรขนาด $2 \times 2$ ที่สะท้อนความเฉื่อยรวมและการเชื่อมโยงระหว่างการกลิ้งของลูกบอลกับการเอียงตัวหุ่น:
   $$M_{yz}(\vartheta_x) = \begin{bmatrix} m_{11} & m_{12}(\vartheta_x) \\ m_{21}(\vartheta_x) & m_{22} \end{bmatrix}$$
   โดยสมาชิกแต่ละตัวมีค่าดังนี้:
   * $m_{11} = \Theta_K + m_{tot} r_K^2 + \Theta_W \left(\frac{r_K}{r_W}\right)^2$
   * $m_{12}(\vartheta_x) = m_{21}(\vartheta_x) = r_K \gamma \cos\vartheta_x - \Theta_W \frac{r_K r_{tot}}{r_W^2}$
   * $m_{22} = \Theta_{A,x} + m_A l^2 + m_W r_{tot}^2 + \Theta_W \left(\frac{r_{tot}}{r_W}\right)^2$

2. **เวกเตอร์แรงโคริโอลิสและแรงหนีศูนย์กลาง ($C_{yz}(\vec{q}, \dot{\vec{q}})$ - Coriolis & Centrifugal Vector):**
   เกิดจากอนุพันธ์ตามเวลาของพจน์ $\cos\vartheta_x$ ในเมทริกซ์มวล:
   $$C_{yz}(\vartheta_x, \dot{\vartheta}_x) = \begin{bmatrix} -r_K \gamma \sin\vartheta_x \cdot \dot{\vartheta}_x^2 \\ 0 \end{bmatrix}$$

3. **เวกเตอร์แรงโน้มถ่วง ($G_{yz}(\vec{q})$ - Gravity Vector):**
   ได้จากการหาอนุพันธ์ย่อยของพลังงานศักย์รวมเทียบกับพิกัดมุมเอียง $\vartheta_x$:
   $$G_{yz}(\vartheta_x) = \begin{bmatrix} 0 \\ -g \gamma \sin\vartheta_x \end{bmatrix}$$

4. **เวกเตอร์แรงภายนอกและแรงบิดจากมอเตอร์ ($\vec{f}_{NP,yz}$ - Non-Potential Forces):**
   แปลงแรงบิดจากมอเตอร์เสมือน $T_x$ ผ่านอัตราทดรัศมีล้อเข้าสู่พิกัดทั่วไปด้วยหลักการงานเสมือน (Virtual Work):
   $$\vec{f}_{NP,yz} = \begin{bmatrix} \frac{r_K}{r_W} \\ -\frac{r_K}{r_W} \end{bmatrix} T_x = B_u T_x$$
   *(หมายเหตุ: ในกรณีที่พิจารณาแรงบิดปฏิกิริยาบนตัวหุ่นตามนิยามมุมสัมพัทธ์แบบเฉพาะ อาจมีพจน์ $+T_x$ เพิ่มในแถวล่างเป็น $\left(1 - \frac{r_K}{r_W}\right)T_x$ ขึ้นอยู่กับทิศทางการนิยามมุม $\psi_x$)*

### 5.3 สมการการเคลื่อนที่ในระนาบ $xy$ (Yaw Plane)
สำหรับการหมุนรอบแกนดิ่ง $z$ ($\vec{q}_{xy} = [\varphi_z, \vartheta_z]^T$) ไม่มีผลของแรงโน้มถ่วง ($G_{xy} = 0$) และไม่มีพจน์โคริโอลิส ($C_{xy} = 0$) หากสมมติให้ลูกบอลไม่หมุนปั่นรอบแกน $z$ ($\dot{\varphi}_z = 0$) สมการจะลดรูปเป็นระบบเชิงเส้นอย่างง่าย:
$$\left( \Theta_{A,z} + \Theta_{W,xy} \frac{r_K^2 \sin^2\alpha}{r_W^2} \right) \ddot{\vartheta}_z = \frac{r_K \sin\alpha}{r_W} T_z$$

---

## ส่วนที่ 6 : การทำ Linearization และหา Matrix A, B ของระบบ (State-Space Model)

เนื่องจากสมการ Manipulator Equation ในส่วนที่ 5 เป็น **ระบบไม่เชิงเส้น (Nonlinear System)** (มีพจน์ $\sin\vartheta_x, \cos\vartheta_x, \dot{\vartheta}_x^2$) แต่ตัวควบคุม LQR ต้องการแบบจำลองเชิงเส้น (Linear Time-Invariant: LTI) เราจึงต้องทำการประมาณค่าเชิงเส้น (Linearization) รอบจุดสมดุลตั้งตรง

### 6.1 การกำหนดจุดสมดุล (Equilibrium Point)
จุดสมดุลที่ต้องการให้หุ่นยนต์ Ballbot ทรงตัวอยู่ได้คือสภาวะที่ตัวหุ่นตั้งตรงในแนวดิ่งและหยุดนิ่ง:
$$\vec{x}_{eq} = \begin{bmatrix} \varphi_x \\ \vartheta_x \\ \dot{\varphi}_x \\ \dot{\vartheta}_x \end{bmatrix}_{eq} = \begin{bmatrix} 0 \\ 0 \\ 0 \\ 0 \end{bmatrix}, \quad u_{eq} = T_{x,eq} = 0$$

### 6.2 การประมาณค่ามุมเล็ก (Small-Angle Approximation)
รอบจุดสมดุล $\vartheta_x \approx 0$ และ $\dot{\vartheta}_x \approx 0$ สามารถใช้การกระจายอนุกรมเทย์เลอร์อันดับ 1 (First-order Taylor Series Expansion) ได้ดังนี้:
* $\sin\vartheta_x \approx \vartheta_x$
* $\cos\vartheta_x \approx 1$
* $\dot{\vartheta}_x^2 \approx 0$ (ตัดพจน์กำลังสองของความเร็วเชิงมุมที่มีค่าน้อยมากทิ้ง)

### 6.3 สมการการเคลื่อนที่เชิงเส้น (Linearized Equations of Motion)
แทนค่าการประมาณมุมเล็กลงในเมทริกซ์ $M_{yz}, C_{yz}, G_{yz}$ จากส่วนที่ 5 จะได้:
* **เมทริกซ์มวลคงที่ที่จุดสมดุล ($M_0$):**
  $$M_0 = M_{yz}(0) = \begin{bmatrix} m_{11} & m_{12,0} \\ m_{12,0} & m_{22} \end{bmatrix}$$
  โดยที่ $m_{12,0} = r_K \gamma - \Theta_W \frac{r_K r_{tot}}{r_W^2}$
* **เวกเตอร์โคริโอลิส:** $C_{yz} \approx \begin{bmatrix} 0 \\ 0 \end{bmatrix}$
* **เมทริกซ์ความแข็งเกร็งจากแรงโน้มถ่วง ($G_0$):**
  $$G_{yz}(\vartheta_x) \approx \begin{bmatrix} 0 & 0 \\ 0 & -g\gamma \end{bmatrix} \begin{bmatrix} \varphi_x \\ \vartheta_x \end{bmatrix} = G_0 \vec{q}_{yz}$$

ดังนั้น สมการการเคลื่อนที่เชิงเส้นจะอยู่ในรูป:
$$M_0 \ddot{\vec{q}}_{yz} + G_0 \vec{q}_{yz} = B_u T_x$$
ย้ายข้างเพื่อหาความเร่งทั่วไป $\ddot{\vec{q}}_{yz}$:
$$\ddot{\vec{q}}_{yz} = -M_0^{-1} G_0 \vec{q}_{yz} + M_0^{-1} B_u T_x$$

โดยอินเวอร์สของเมทริกซ์มวล $M_0^{-1}$ (ขนาด $2 \times 2$) หาได้จาก:
$$M_0^{-1} = \frac{1}{\det(M_0)} \begin{bmatrix} m_{22} & -m_{12,0} \\ -m_{12,0} & m_{11} \end{bmatrix}, \quad \text{เมื่อ } \det(M_0) = m_{11} m_{22} - m_{12,0}^2 > 0$$

### 6.4 การจัดรูปเป็น State-Space Model ($\dot{\vec{x}} = A\vec{x} + B u$)
กำหนดเวกเตอร์สถานะ (State Vector) สำหรับระนาบ $yz$ ขนาด $4 \times 1$ และอินพุต $u = T_x$:
$$\vec{x} = \begin{bmatrix} x_1 \\ x_2 \\ x_3 \\ x_4 \end{bmatrix} = \begin{bmatrix} \varphi_x \\ \vartheta_x \\ \dot{\varphi}_x \\ \dot{\vartheta}_x \end{bmatrix} \implies \dot{\vec{x}} = \begin{bmatrix} \dot{\varphi}_x \\ \dot{\vartheta}_x \\ \ddot{\varphi}_x \\ \ddot{\vartheta}_x \end{bmatrix}$$

จะได้สมการ State-Space ในรูปเมทริกซ์บล็อก (Block Matrix Form):
$$\dot{\vec{x}} = \underbrace{\begin{bmatrix} \mathbf{0}_{2\times 2} & \mathbf{I}_{2\times 2} \\ -M_0^{-1} G_0 & \mathbf{0}_{2\times 2} \end{bmatrix}}_{A \ (4\times 4)} \vec{x} + \underbrace{\begin{bmatrix} \mathbf{0}_{2\times 1} \\ M_0^{-1} B_u \end{bmatrix}}_{B \ (4\times 1)} T_x$$

เมื่อคูณกระจายสมาชิกภายในเมทริกซ์ $A$ และ $B$ ออกมาอย่างละเอียด จะได้:
$$A = \begin{bmatrix} 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \\ 0 & a_{32} & 0 & 0 \\ 0 & a_{42} & 0 & 0 \end{bmatrix}, \quad B = \begin{bmatrix} 0 \\ 0 \\ b_3 \\ b_4 \end{bmatrix}$$

โดยสมาชิกแต่ละตัวมีสูตรคำนวณดังนี้:
* $a_{32} = \frac{-m_{12,0} g \gamma}{\det(M_0)}$
* $a_{42} = \frac{m_{11} g \gamma}{\det(M_0)}$
* $b_3 = \frac{1}{\det(M_0)} \left( m_{22} \frac{r_K}{r_W} + m_{12,0} \frac{r_K}{r_W} \right) = \frac{(m_{22} + m_{12,0}) r_K}{\det(M_0) r_W}$
* $b_4 = \frac{1}{\det(M_0)} \left( -m_{12,0} \frac{r_K}{r_W} - m_{11} \frac{r_K}{r_W} \right) = \frac{-(m_{11} + m_{12,0}) r_K}{\det(M_0) r_W}$

*(หมายเหตุ: สำหรับระนาบ $xz$ จะได้เมทริกซ์ $A$ และ $B$ เหมือนกันทุกประการเนื่องจากสมมาตรของโครงสร้าง)*

และสมการเอาต์พุต (Output Equation) กรณีวัดได้ครบทุกสถานะ:
$$\vec{y} = C\vec{x} + D u, \quad \text{โดยที่ } C = \mathbf{I}_{4\times 4}, \quad D = \mathbf{0}_{4\times 1}$$

---

## ส่วนที่ 7 : การตรวจสอบ Controllability และ Observability

ก่อนทำการออกแบบตัวควบคุม (Controller) และตัวประมาณค่าสถานะ (Observer/Estimator) จำเป็นต้องตรวจสอบคุณสมบัติพื้นฐานของระบบ State-Space ได้แก่ เสถียรภาพของระบบเปิด, สภาพควบคุมได้ (Controllability), และสภาพสังเกตได้ (Observability)

### 7.1 การวิเคราะห์เสถียรภาพของระบบเปิด (Open-Loop Stability)
หาค่าลักษณะเฉพาะ (Eigenvalues) หรือ Poles ของเมทริกซ์ $A$ จากสมการ $\det(\lambda I - A) = 0$:
$$\det(\lambda I - A) = \lambda^2 (\lambda^2 - a_{42}) = 0$$
จะได้รากของสมการ (Open-Loop Poles) ทั้ง 4 ตัว คือ:
1. $\lambda_1 = 0, \quad \lambda_2 = 0$ (Poles ที่จุดกำเนิดจากการกลิ้งของลูกบอลแบบอิสระ)
2. $\lambda_3 = +\sqrt{a_{42}} > 0$ (**Unstable Pole** อยู่ฝั่งขวาของระนาบเชิงซ้อน แสดงว่าระบบจะล้มลงทันทีหากไม่มีการควบคุม)
3. $\lambda_4 = -\sqrt{a_{42}} < 0$ (Stable Pole)

### 7.2 การตรวจสอบสภาพควบคุมได้ (Controllability)
ระบบจะสามารถควบคุมสถานะทั้งหมดให้ไปยังค่าที่ต้องการได้ (Completely State Controllable) ก็ต่อเมื่อ **Controllability Matrix ($\mathcal{C}$)** มีค่าอันดับเต็ม (Full Rank):
$$\mathcal{C} = \begin{bmatrix} B & AB & A^2B & A^3B \end{bmatrix}$$
สำหรับระบบขนาด $n = 4$:
$$\mathcal{C} = \begin{bmatrix} 0 & b_3 & 0 & a_{32} b_4 \\ 0 & b_4 & 0 & a_{42} b_4 \\ b_3 & 0 & a_{32} b_4 & 0 \\ b_4 & 0 & a_{42} b_4 & 0 \end{bmatrix}$$

**เงื่อนไขการตรวจสอบ:**
$$\text{rank}(\mathcal{C}) = n = 4 \iff \det(\mathcal{C}) \neq 0$$
เมื่อหาดีเทอร์มิแนนต์จะได้ $\det(\mathcal{C}) = b_4^2 (b_3 a_{42} - b_4 a_{32})^2$ ซึ่งมีค่าไม่เป็นศูนย์เสมอสำหรับพารามิเตอร์ทางกายภาพจริงของ Ballbot ดังนั้น **ระบบสามารถควบคุมได้อย่างสมบูรณ์ (Controllable)** แม้จะเป็นระบบ Underactuated (มี 1 อินพุตต่อ 2 องศาอิสระในแต่ละระนาบ)

### 7.3 การตรวจสอบสภาพสังเกตได้ (Observability)
ระบบจะสามารถประมาณค่าสถานะภายในทั้งหมดได้จากการวัดเอาต์พุต $\vec{y} = C\vec{x}$ (Completely Observable) ก็ต่อเมื่อ **Observability Matrix ($\mathcal{O}$)** มีค่าอันดับเต็ม:
$$\mathcal{O} = \begin{bmatrix} C \\ CA \\ CA^2 \\ CA^3 \end{bmatrix}, \quad \text{เงื่อนไข: } \text{rank}(\mathcal{O}) = n = 4$$

* **กรณีที่ 1 (Full-State Measurement):** ในหุ่นยนต์ Ballbot จริง เราใช้เซนเซอร์ **IMU** วัดมุมเอียงและความเร็วเชิงมุมของตัวหุ่น ($\vartheta_x, \dot{\vartheta}_x$) ร่วมกับ **Wheel Encoders** ที่มอเตอร์เพื่อคำนวณมุมและความเร็วการกลิ้งของลูกบอล ($\varphi_x, \dot{\varphi}_x$) ทำให้ $C = I_{4\times 4}$ ซึ่งจะได้ $\text{rank}(\mathcal{O}) = 4$ ทันที
* **กรณีที่ 2 (Partial Measurement):** หากวัดเฉพาะตำแหน่งมุม $\vec{y} = [\varphi_x, \vartheta_x]^T$ ($C = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \end{bmatrix}$) เมื่อคำนวณ $\mathcal{O}$ จะยังคงได้ $\text{rank}(\mathcal{O}) = 4$ แสดงว่าสามารถสร้าง Observer (เช่น Luenberger Observer หรือ Kalman Filter) เพื่อประมาณค่าความเร็ว $\dot{\varphi}_x, \dot{\vartheta}_x$ ได้อย่างสมบูรณ์

---

## ส่วนที่ 8 : การออกแบบตัวควบคุม LQR (LQR Controller Design)

**Linear Quadratic Regulator (LQR)** เป็นวิธีการออกแบบตัวควบคุมแบบป้อนกลับสถานะที่เหมาะสมที่สุด (Optimal State-Feedback Control) ซึ่งเหมาะอย่างยิ่งสำหรับระบบที่มีหลายตัวแปรสถานะและไม่มีเสถียรภาพในตัวเองอย่าง Ballbot

### 8.1 ฟังก์ชันต้นทุน (Quadratic Cost Function)
เป้าหมายของ LQR คือการหาสัญญาณควบคุม $u(t)$ ที่ทำให้ค่าฟังก์ชันต้นทุน $J$ มีค่าน้อยที่สุดตลอดช่วงเวลาอนันต์:
$$J = \int_{0}^{\infty} \left( \vec{x}(t)^T Q \vec{x}(t) + u(t)^T R u(t) \right) dt$$
โดยที่:
* $Q \in \mathbb{R}^{4\times 4}$ คือ **State Weighting Matrix** (เป็นเมทริกซ์สมมาตรและ Positive Semi-Definite: $Q = Q^T \ge 0$) ใช้กำหนดน้ำหนักการลงโทษความคลาดเคลื่อนของแต่ละสถานะ
* $R \in \mathbb{R}^{1\times 1}$ คือ **Control Input Weighting Matrix** (เป็น Positive Definite: $R = R^T > 0$) ใช้กำหนดน้ำหนักการลงโทษขนาดแรงบิดที่ใช้เพื่อไม่ให้มอเตอร์ทำงานหนักเกินไป (Saturation)

### 8.2 สมการพีชคณิตของริคคาติ (Algebraic Riccati Equation - CARE)
เพื่อหาค่าเหมาะสมที่สุด ต้องแก้สมการ Continuous-time Algebraic Riccati Equation (CARE) เพื่อหาเมทริกซ์สมมาตร $P \in \mathbb{R}^{4\times 4}$ ($P = P^T > 0$):
$$A^T P + P A - P B R^{-1} B^T P + Q = 0$$

### 8.3 กฎการควบคุมแบบป้อนกลับสถานะ (Optimal State Feedback Law)
เมื่อได้เมทริกซ์ $P$ แล้ว จะสามารถคำนวณเมทริกซ์อัตราขยายป้อนกลับ (Optimal Feedback Gain Matrix, $K$) ได้จาก:
$$K = R^{-1} B^T P = \begin{bmatrix} k_{\varphi} & k_{\vartheta} & k_{\dot{\varphi}} & k_{\dot{\vartheta}} \end{bmatrix}$$

และกฎการควบคุมแรงบิดเสมือน $T_x$ สำหรับการรักษาสมดุลและเคลื่อนที่ตามค่าอ้างอิง $\vec{x}_{ref}$ คือ:
$$T_x = -K (\vec{x} - \vec{x}_{ref}) = -k_{\varphi}(\varphi_x - \varphi_{x,ref}) - k_{\vartheta}(\vartheta_x - \vartheta_{x,ref}) - k_{\dot{\varphi}}(\dot{\varphi}_x - \dot{\varphi}_{x,ref}) - k_{\dot{\vartheta}}(\dot{\vartheta}_x - \dot{\vartheta}_{x,ref})$$

ทำให้ระบบวงปิด (Closed-Loop System) มีสมการเป็น:
$$\dot{\vec{x}} = (A - BK)\vec{x} + BK\vec{x}_{ref}$$
ซึ่งรับประกันได้ว่า Eigenvalues ของเมทริกซ์ $(A - BK)$ ทุกตัวจะย้ายมาอยู่ฝั่งซ้ายของระนาบเชิงซ้อน ($\text{Re}(\lambda_i) < 0$) ทำให้ระบบมีเสถียรภาพสมบูรณ์

### 8.4 แนวทางการปรับจูนเมทริกซ์ $Q$ และ $R$ (Bryson's Rule)
สามารถกำหนดค่าเริ่มต้นของเมทริกซ์แนวทแยง $Q = \text{diag}(q_1, q_2, q_3, q_4)$ และ $R = [r_1]$ ด้วยกฎของ Bryson:
$$q_i = \frac{1}{(\text{Max acceptable error of } x_i)^2}, \quad r_1 = \frac{1}{(\text{Max acceptable torque } T_x)^2}$$
* **เพิ่ม $q_{\vartheta}$ (น้ำหนักมุมเอียง):** หุ่นจะตอบสนองต่อการเอียงได้เร็วและแข็งขึ้น (Stiffer balancing)
* **เพิ่ม $q_{\varphi}$ หรือ $q_{\dot{\varphi}}$ (น้ำหนักตำแหน่ง/ความเร็วลูกบอล):** หุ่นจะพยายามกลับมาอยู่จุดเดิมหรือรักษาความเร็วตามคำสั่งได้แม่นยำขึ้น
* **เพิ่ม $R$:** ลดแรงบิดสูงสุดที่ใช้ ทำให้การเคลื่อนที่นุ่มนวลขึ้นแต่ตอบสนองช้าลง

### 8.5 การใช้งานในระบบดิสครีต (Discrete-Time LQR สำหรับ ROS 2 / MCU)
ในการเขียนโค้ดควบคุมจริงบนคอมพิวเตอร์หรือไมโครคอนโทรลเลอร์ที่ทำงานด้วยคาบเวลาสุ่ม $T_s$ (เช่น $100\text{ Hz} \implies T_s = 0.01\text{ s}$) จะแปลงระบบเป็นดิสครีตด้วยวิธี Zero-Order Hold (ZOH):
$$\vec{x}[k+1] = A_d \vec{x}[k] + B_d u[k]$$
โดยที่ $A_d = e^{A T_s}$ และ $B_d = \left(\int_0^{T_s} e^{A \tau} d\tau\right) B$ จากนั้นแก้สมการ Discrete-time Algebraic Riccati Equation (DARE) เพื่อหาค่า $K_d$:
$$K_d = (R + B_d^T P_d B_d)^{-1} B_d^T P_d A_d$$

---

## ส่วนที่ 9 : การแปลงแรงบิดลงสู่มอเตอร์จริง (Torque Allocation & Inverse Kinematics)

ตัวควบคุม LQR ทั้ง 3 ระนาบจะให้เอาต์พุตออกมาเป็น **เวกเตอร์แรงบิดเสมือน (Virtual Torques)** $\vec{u}_{virtual} = \begin{bmatrix} T_x & T_y & T_z \end{bmatrix}^T$ ขั้นตอนสุดท้ายคือการกระจายแรงบิดเหล่านี้ลงไปยัง **มอเตอร์จริงทั้ง 3 ตัว** $\vec{u}_{real} = \begin{bmatrix} T_1 & T_2 & T_3 \end{bmatrix}^T$ ที่ติดตั้งทำมุมกับลูกบอล

### 9.1 เรขาคณิตการจัดวางล้อ Omniwheel ทั้ง 3 ล้อ
ล้อขับเคลื่อนแต่ละล้อ ($i = 1, 2, 3$) ถูกติดตั้งรอบแกนตัวหุ่นยนต์ด้วยพารามิเตอร์เชิงมุมดังนี้:
* **มุมเอียงจากแนวดิ่ง (Zenith Angle):** $\alpha = 45^\circ$ (เท่ากันทั้ง 3 ล้อ)
* **มุมทิศทางในระนาบ $xy$ (Azimuth Angles):**
  $$\beta_1 = 0^\circ, \quad \beta_2 = 120^\circ \left(\frac{2\pi}{3}\right), \quad \beta_3 = 240^\circ \left(\frac{4\pi}{3}\right)$$

เวกเตอร์หนึ่งหน่วยที่แสดงทิศทางแกนหมุนของล้อแต่ละล้อในกรอบอ้างอิงตัวหุ่นยนต์ ($\mathcal{A}$) คือ:
$$\vec{e}_{W,i} = \begin{bmatrix} \cos\alpha \cos\beta_i \\ \cos\alpha \sin\beta_i \\ \sin\alpha \end{bmatrix}$$

### 9.2 ความสัมพันธ์ระหว่างแรงบิดมอเตอร์จริงกับแรงบิดเสมือน (Forward Torque Mapping)
เมื่อมอเตอร์ทั้ง 3 ตัวออกแรงบิด $T_1, T_2, T_3$ แรงบิดลัพธ์ที่ส่งผ่านจุดสัมผัสไปยังลูกบอลในแกน $x, y, z$ ของตัวหุ่นยนต์หาได้จากการรวมเวกเตอร์องค์ประกอบของแต่ละล้อ:
$$\begin{bmatrix} T_x \\ T_y \\ T_z \end{bmatrix} = \begin{bmatrix} \cos\alpha \cos\beta_1 & \cos\alpha \cos\beta_2 & \cos\alpha \cos\beta_3 \\ \cos\alpha \sin\beta_1 & \cos\alpha \sin\beta_2 & \cos\alpha \sin\beta_3 \\ \sin\alpha & \sin\alpha & \sin\alpha \end{bmatrix} \begin{bmatrix} T_1 \\ T_2 \\ T_3 \end{bmatrix}$$

แทนค่า $\beta_1 = 0^\circ, \beta_2 = 120^\circ, \beta_3 = 240^\circ$ ($\cos 120^\circ = -\frac{1}{2}, \sin 120^\circ = \frac{\sqrt{3}}{2}, \cos 240^\circ = -\frac{1}{2}, \sin 240^\circ = -\frac{\sqrt{3}}{2}$):
$$\begin{bmatrix} T_x \\ T_y \\ T_z \end{bmatrix} = \begin{bmatrix} \cos\alpha & -\frac{1}{2}\cos\alpha & -\frac{1}{2}\cos\alpha \\ 0 & \frac{\sqrt{3}}{2}\cos\alpha & -\frac{\sqrt{3}}{2}\cos\alpha \\ \sin\alpha & \sin\alpha & \sin\alpha \end{bmatrix} \begin{bmatrix} T_1 \\ T_2 \\ T_3 \end{bmatrix}$$

### 9.3 เมทริกซ์การกระจายแรงบิด (Inverse Torque Allocation)
ในการควบคุมจริง เราต้องการแปลง $\begin{bmatrix} T_x & T_y & T_z \end{bmatrix}^T$ ให้เป็น $\begin{bmatrix} T_1 & T_2 & T_3 \end{bmatrix}^T$ จึงทำการหาอินเวอร์สของเมทริกซ์ข้างต้น:
$$\begin{bmatrix} T_1 \\ T_2 \\ T_3 \end{bmatrix} = \frac{1}{3} \begin{bmatrix} \frac{2}{\cos\alpha} & 0 & \frac{1}{\sin\alpha} \\ -\frac{1}{\cos\alpha} & \frac{\sqrt{3}}{\cos\alpha} & \frac{1}{\sin\alpha} \\ -\frac{1}{\cos\alpha} & -\frac{\sqrt{3}}{\cos\alpha} & \frac{1}{\sin\alpha} \end{bmatrix} \begin{bmatrix} T_x \\ T_y \\ T_z \end{bmatrix}$$

เมื่อเขียนแยกเป็นสมการสำหรับมอเตอร์แต่ละตัว (และแทนค่า $\alpha = 45^\circ \implies \sin\alpha = \cos\alpha = \frac{\sqrt{2}}{2}$):
1. **แรงบิดมอเตอร์ตัวที่ 1 ($T_1$):**
   $$T_1 = \frac{1}{3} \left( \frac{2}{\cos\alpha} T_x + \frac{1}{\sin\alpha} T_z \right) = \frac{\sqrt{2}}{3} (2 T_x + T_z)$$
2. **แรงบิดมอเตอร์ตัวที่ 2 ($T_2$):**
   $$T_2 = \frac{1}{3} \left( -\frac{1}{\cos\alpha} T_x + \frac{\sqrt{3}}{\cos\alpha} T_y + \frac{1}{\sin\alpha} T_z \right) = \frac{\sqrt{2}}{3} (-T_x + \sqrt{3} T_y + T_z)$$
3. **แรงบิดมอเตอร์ตัวที่ 3 ($T_3$):**
   $$T_3 = \frac{1}{3} \left( -\frac{1}{\cos\alpha} T_x - \frac{\sqrt{3}}{\cos\alpha} T_y + \frac{1}{\sin\alpha} T_z \right) = \frac{\sqrt{2}}{3} (-T_x - \sqrt{3} T_y + T_z)$$

### 9.4 Inverse & Forward Kinematics ของความเร็วเชิงมุมล้อ (Wheel Velocity Allocation)
ในกรณีที่ระบบขับเคลื่อนใช้มอเตอร์แบบควบคุมความเร็ว (เช่น Stepper Motor หรือ Velocity-Controlled BLDC) หรือสำหรับการคำนวณ **Odometry** ย้อนกลับจาก Encoder สามารถใช้ความสัมพันธ์จลนศาสตร์เดียวกันได้ดังนี้:

* **Inverse Kinematics (แปลงความเร็วเชิงมุมเสมือน $\dot{\psi}_x, \dot{\psi}_y, \dot{\psi}_z$ เป็นความเร็วล้อจริง $\dot{\psi}_1, \dot{\psi}_2, \dot{\psi}_3$):**
  $$\begin{bmatrix} \dot{\psi}_1 \\ \dot{\psi}_2 \\ \dot{\psi}_3 \end{bmatrix} = \frac{r_K}{r_W} \begin{bmatrix} \cos\alpha & 0 & \sin\alpha \\ -\frac{1}{2}\cos\alpha & \frac{\sqrt{3}}{2}\cos\alpha & \sin\alpha \\ -\frac{1}{2}\cos\alpha & -\frac{\sqrt{3}}{2}\cos\alpha & \sin\alpha \end{bmatrix} \begin{bmatrix} \dot{\varphi}_x - \dot{\vartheta}_x \\ \dot{\varphi}_y - \dot{\vartheta}_y \\ \dot{\varphi}_z - \dot{\vartheta}_z \end{bmatrix}$$

* **Forward Kinematics (คำนวณความเร็วการกลิ้งของลูกบอลจาก Wheel Encoders เพื่อทำ State Estimation / Odometry):**
  $$\begin{bmatrix} \dot{\varphi}_x \\ \dot{\varphi}_y \\ \dot{\varphi}_z \end{bmatrix} = \begin{bmatrix} \dot{\vartheta}_x \\ \dot{\vartheta}_y \\ \dot{\vartheta}_z \end{bmatrix} + \frac{r_W}{3 r_K} \begin{bmatrix} \frac{2}{\cos\alpha} & -\frac{1}{\cos\alpha} & -\frac{1}{\cos\alpha} \\ 0 & \frac{\sqrt{3}}{\cos\alpha} & -\frac{\sqrt{3}}{\cos\alpha} \\ \frac{1}{\sin\alpha} & \frac{1}{\sin\alpha} & \frac{1}{\sin\alpha} \end{bmatrix} \begin{bmatrix} \dot{\psi}_1 \\ \dot{\psi}_2 \\ \dot{\psi}_3 \end{bmatrix}$$