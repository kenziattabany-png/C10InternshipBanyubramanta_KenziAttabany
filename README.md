# C10 Internship Banyubramanta — Final Project Individu (Mini-ROV WADUH)

Repository **Final Project Individu Internship Crew 10 (C10) Banyubramanta ITS** — Simulasi Mini-ROV **WADUH** berbasis **ROS 2 Jazzy**, **Gazebo Harmonic**, **ArduSub SITL**, dan **MAVROS** dengan kendali joystick Xbox, gripper, 3 kamera (2 window terpisah), serta deteksi QR Code & Wall Label.

---

## 1. Identitas Diri

| Field | Keterangan |
| :--- | :--- |
| **Nama** | Kenzi Attabany |
| **NRP** | 5052261050 |
| **Departemen** | Statistika |
| **Jurusan** | Sains Data |
| **Batch** | Crew 10 (C10) Internship Banyubramanta ITS |
| **GitHub** | [@kenziattabany-png](https://github.com/kenziattabany-png) |

---

## 2. Gambaran Arsitektur

### Diagram Arsitektur Sistem
![Arsitektur Sistem](Arsitektur/Arsitektur.png)

### Alur Komunikasi Final Project Individu (Mini-ROV WADUH)
```mermaid
flowchart LR
    JOY["Xbox Joystick<br/>(joy_node)"] -->|/joy| CTRL["controller_node<br/>(ROS 2)"]
    CTRL -->|/cmd_vel| BRIDGE_MAV["cmd_vel_to_mavros"]
    CTRL -->|/mavros/cmd/arming & set_mode| MAVROS["MAVROS"]
    CTRL -->|/waduh/take_ball_cmd| MECH["mechanism_controller.py"]
    BRIDGE_MAV -->|/mavros/rc/override| MAVROS
    MAVROS <-->|UDP 14550 / 14551| SITL["ArduSub SITL<br/>(sim_vehicle.py)"]
    SITL <-->|JSON FDM 9002/9003| GZ["Gazebo Harmonic<br/>(WADUH ROV + Kolam)"]
    MECH -->|/model/waduh/*_cmd| GZ_BRIDGE["ros_gz_bridge"]
    GZ <--> GZ_BRIDGE
    GZ_BRIDGE -->|/front_camera/image_raw<br/>/bottom_camera/image_raw<br/>/down_camera/image_raw| DET["qr_wall_detector.py<br/>(QR & Wall A/B/C/D)"]
    DET -->|/front_camera/annotated<br/>/bottom_camera/annotated| VIEW1["camera_split_view.py<br/>(Window 1: Front | Bottom)"]
    DET -->|/down_camera/annotated| VIEW2["camera_down_view.py<br/>(Window 2: Downward QR)"]
```

---

## 3. Dependensi

### Sistem & Simulator
- **OS**: Ubuntu 24.04 LTS
- **Middleware**: ROS 2 Jazzy Jalisco
- **Simulator**: Gazebo Harmonic (`ros-jazzy-ros-gz`)
- **Autopilot**: [ArduPilot (ArduSub SITL)](https://ardupilot.org/dev/docs/building-setup-linux.html) & [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo)

### Package ROS 2 & Library Python
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-joy \
  ros-jazzy-mavros \
  ros-jazzy-mavros-extras \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-image-transport \
  ros-jazzy-compressed-image-transport \
  python3-opencv \
  python3-numpy
```

---

## 4. Langkah Instalasi & Build

```bash
# 1. Clone repository
git clone https://github.com/kenziattabany-png/C10InternshipBanyubramanta_KenziAttabany.git

# 2. Masuk ke workspace Final Project Individu & build
cd C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 5. How to Run

Buka **4 terminal** terpisah secara berurutan:

### Terminal 1 — Simulasi Gazebo + 3 Kamera (2 Window) + QR & Wall Detector
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch banyu_description sim.launch.py
```

### Terminal 2 — ArduSub SITL
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
./run_sitl.sh
```
*(Tunggu hingga EKF/SITL siap di konsol MAVProxy).*

### Terminal 3 — MAVROS (Penghubung ArduSub SITL ↔ ROS 2)
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14550@
```
*(Tunggu hingga muncul `CON: Got HEARTBEAT, connected.` — port `14551` juga tersedia bila ingin membuka QGroundControl bersamaan).*

### Terminal 4 — Arming, Set Mode `ALT_HOLD` & Joystick Teleop Controller
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'MANUAL'}"
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'ALT_HOLD'}"

source install/setup.bash
ros2 launch controller vaquita_teleop.launch.py
```

### Kontrol Joystick Xbox
| Input | Fungsi |
| :--- | :--- |
| **Tombol X** | Toggle **ON (`ALT_HOLD` + `ARM`)** / **KILL (`DISARM`)** — tekan **X** dulu sebelum menggerakkan ROV |
| **Tombol A** | Toggle **Gripper** (Tutup / Buka) |
| **Stick Kiri** | Maju/mundur (`linear.x`) & strafe kiri/kanan (`linear.y`) |
| **Stick Kanan (Horizontal)** | Yaw kiri/kanan (`angular.z`) |
| **RT / LT** | Naik / turun (`linear.z` / depth) |

### Monitoring Hasil Scan QR Kamera Bawah
```bash
ros2 topic echo /down_camera/qr
```

---

## 6. Penjelasan Tugas Final Project & Package yang Digunakan

### A. Penjelasan Tugas Final Project
Final Project Individu ini bertujuan membangun sistem simulasi dan teleoperasi **Mini-ROV WADUH** di lingkungan kolam bawah air (Gazebo Harmonic) yang terintegrasi penuh dengan autopilot **ArduSub SITL** melalui **MAVROS**, meliputi:
1. **Simulasi Fisika & Model ROV**: Menjalankan model 6-DOF Mini-ROV WADUH (6× thruster T200 vectored, hydrodynamics, buoyancy, IMU, dan gripper 3-jari) di dalam world kolam KKI beserta objek payload, pipa hook, dan label dinding (`A`, `B`, `C`, `D`).
2. **Kendali Manual Teleop (Joystick → ArduSub)**: Mengendalikan gerak maju/mundur, strafe, depth, yaw, arming/mode `ALT_HOLD`, kill-switch, serta mekanisme buka-tutup gripper menggunakan controller Xbox.
3. **Sistem Multi-Kamera (3 Kamera, 2 Window Terpisah)**:
   - **Window 1 (`WADUH ROV - Front | Bottom Camera`)**: Tampilan split-screen kamera depan (`camera_front`) dan kamera bawah serong (`camera_bottom`).
   - **Window 2 (`WADUH ROV - Downward Camera`)**: Window terpisah khusus kamera ke-3 (`camera_down`) yang menghadap lurus ke bawah ROV.
4. **Computer Vision (QR Scanner & Wall Matching)**: Mendeteksi dan mendekode QR Code dari kamera bawah (serta kamera depan/serong) secara real-time, menampilkan bounding box & teks hasil scan, serta mencocokkan target QR dengan label dinding `A/B/C/D` (`TRUE`/`FALSE`).

---

### B. Package Internal (`final_project_individu/src/`)

#### 1. Package `banyu_description`
Package deskripsi robot, lingkungan simulasi Gazebo, mekanisme aktuator, dan computer vision:
- **`urdf/waduh.xacro`**: Definisi URDF/Xacro Mini-ROV WADUH (hull, 6× T200 thruster + plugin `ArduPilotPlugin`, IMU, 3-finger gripper + `DetachableJoint` payload, dan 3 sensor kamera: `camera_front`, `camera_bottom`, `camera_down`).
- **`worlds/world.sdf` & `urdf/*.sdf`**: World kolam KKI (`kolam_kki.sdf`), 4 pipa hook (`comp_pipe.sdf`), label dinding `A`–`D` (`wall_label_*.sdf`), dan objek payload (`payload.sdf`).
- **`config/ardusub_waduh.parm`**: Parameter konfigurasi ArduSub SITL khusus frame vectored Mini-ROV WADUH.
- **`launch/sim.launch.py`**: Launch file utama yang menjalankan Gazebo Harmonic, `ros_gz_bridge`, `robot_state_publisher`, spawn kolam & objek, `mechanism_controller.py`, `qr_wall_detector.py`, `camera_split_view.py`, dan `camera_down_view.py`.
- **`scripts/mechanism_controller.py`**: Node pengontrol mekanisme gripper (`/waduh/take_ball_cmd`) dan attach/detach payload ke Gazebo.
- **`scripts/qr_wall_detector.py`**: Node OpenCV untuk deteksi & decode QR Code pada `/front_camera/image_raw`, `/bottom_camera/image_raw`, dan `/down_camera/image_raw`, serta deteksi & matching label dinding `A/B/C/D`. Mempublikasikan `/down_camera/qr`, `/qr_detection/target`, `/wall_match/status`, dan gambar beranotasi (`/*/annotated`).
- **`scripts/camera_split_view.py`**: Node viewer OpenCV split-screen untuk kamera depan & kamera bawah serong.
- **`scripts/camera_down_view.py`**: Node viewer OpenCV window terpisah untuk kamera ke-3 (hadap bawah) lengkap dengan overlay deteksi QR.

#### 2. Package `controller`
Package teleoperasi joystick Xbox yang menghubungkan input pilot ke MAVROS dan gripper:
- **`controller/controller_node.py`**: Membaca `/joy`, menerapkan deadzone & mapping sumbu ke `/cmd_vel`, menangani **Tombol X** (service `/mavros/set_mode` ke `ALT_HOLD` + `/mavros/cmd/arming` untuk ARM/DISARM), dan **Tombol A** (`/waduh/take_ball_cmd` untuk toggle gripper).
- **`controller/cmd_vel_to_mavros.py`**: Node bridge yang mengonversi pesan `geometry_msgs/Twist` pada `/cmd_vel` menjadi sinyal PWM `mavros_msgs/OverrideRCIn` pada `/mavros/rc/override` (CH3 Throttle, CH4 Yaw, CH5 Forward, CH6 Lateral) dengan failsafe netral (`1500`) saat timeout.
- **`launch/vaquita_teleop.launch.py`**: Launch file yang menjalankan `joy_node`, `controller_node`, dan `cmd_vel_to_mavros` secara bersamaan.

#### 3. Script Pendukung (`final_project_individu/run_sitl.sh`)
- Menjalankan ArduSub SITL (`sim_vehicle.py -v ArduSub --model JSON`) dengan parameter `ardusub_waduh.parm` serta dual UDP output (`127.0.0.1:14550` dan `127.0.0.1:14551`).

---

### C. Package Eksternal yang Digunakan

| Package | Fungsi dalam Final Project |
| :--- | :--- |
| **`ros_gz_sim`** | Menjalankan Gazebo Harmonic dan melakukan spawn model SDF/URDF ke world simulasi. |
| **`ros_gz_bridge`** | Menjembatani topic antara Gazebo (`gz.msgs`) dan ROS 2 (`sensor_msgs/Image`, `/clock`, TF pose, perintah gripper/detachable joint). |
| **`robot_state_publisher` & `xacro`** | Memproses file `waduh.xacro` menjadi URDF dan mempublikasikan `/robot_description` serta transformasi TF link robot. |
| **`image_transport` & `compressed_image_transport`** | Menyediakan republish stream gambar terkompresi (`/*/image_raw/compressed`) untuk ketiga kamera. |
| **`mavros` & `mavros_msgs`** | Jembatan komunikasi MAVLink antara ArduSub SITL dan ROS 2 (`/mavros/state`, `/mavros/rc/override`, `/mavros/cmd/arming`, `/mavros/set_mode`). |
| **`joy`** | Membaca input hardware joystick Xbox dari Linux dan mempublikasikannya ke topic `/joy`. |
| **`ArduSub SITL` & `ardupilot_gazebo`** | Firmware autopilot bawah air virtual dan plugin FDM JSON (`9002`/`9003`) yang menggerakkan thruster di Gazebo. |
| **`OpenCV (cv2)` & `NumPy`** | Deteksi/decode QR Code, deteksi label dinding `A/B/C/D`, anotasi bounding box, dan tampilan window kamera. |
