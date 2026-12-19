# C10 Internship Banyubramanta — Kenzi Attabany

Repository dokumentasi dan implementasi seluruh tugas **Internship Crew 10 (C10) Banyubramanta ITS** — mulai dari perancangan arsitektur sistem, teleop ROS 2, Behavior Tree, hingga **Final Project Individu (Simulasi Mini-ROV WADUH dengan ArduSub SITL, MAVROS, Joystick Teleop, 3 Kamera, & Deteksi QR/Wall)**.

---

## 1. Identitas Diri

| Field | Keterangan |
| :--- | :--- |
| **Nama** | Kenzi Attabany |
| **NRP** | *(isi NRP Anda)* |
| **Departemen** | *(isi Departemen Anda)* |
| **Divisi / Batch** | Programming — Crew 10 (C10) Internship Banyubramanta ITS |
| **GitHub** | [@kenziattabany-png](https://github.com/kenziattabany-png) |

---

## 2. Gambaran Arsitektur

### Diagram Arsitektur Sistem (Tugas Arsitektur)
![Arsitektur Sistem](Arsitektur/Arsitektur.png)

### Arsitektur Final Project Individu (Mini-ROV WADUH)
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

### Sistem & Middleware
- **OS**: Ubuntu 24.04 LTS
- **ROS 2**: ROS 2 Jazzy Jalisco
- **Simulator**: Gazebo Harmonic (`ros-jazzy-ros-gz`, `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`)
- **Autopilot**: [ArduPilot (ArduSub SITL)](https://ardupilot.org/dev/docs/building-setup-linux.html) & [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo)

### Package ROS 2 & Python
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
  ros-jazzy-turtlesim \
  ros-jazzy-behaviortree-cpp \
  python3-opencv \
  python3-numpy
```

---

## 4. Langkah Instalasi & Build

### Clone Repository
```bash
git clone https://github.com/kenziattabany-png/C10InternshipBanyubramanta_KenziAttabany.git
cd C10InternshipBanyubramanta_KenziAttabany
```

### Build Final Project Individu (`banyu_description` + `controller`)
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Build Tugas ROS 2 (`controller`)
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/ROS2
source /opt/ros/jazzy/setup.bash
colcon build --packages-select controller
source install/setup.bash
```

### Build Tugas Behavior Tree (`auv_mission_bt`)
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/BehaviourTree
source /opt/ros/jazzy/setup.bash
colcon build --packages-select auv_mission_bt
source install/setup.bash
```

---

## 5. How to Run

### A. Final Project Individu (Mini-ROV WADUH + Joystick + 3 Kamera + QR Scanner)

Buka **4 terminal** terpisah secara berurutan:

**Terminal 1 — Simulasi Gazebo + 3 Kamera (2 Window) + QR & Wall Detector**
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch banyu_description sim.launch.py
```

**Terminal 2 — ArduSub SITL**
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
./run_sitl.sh
```
*(Tunggu hingga EKF/SITL siap di konsol MAVProxy).*

**Terminal 3 — MAVROS**
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14551@
```
*(Tunggu hingga muncul `CON: Got HEARTBEAT, connected.` — port `14550` juga tersedia untuk QGroundControl).*

**Terminal 4 — Joystick Teleop Controller**
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch controller vaquita_teleop.launch.py
```

**Kontrol Joystick Xbox:**
- **Tombol X**: Toggle **ON (`ALT_HOLD` + `ARM`)** / **KILL (`DISARM`)** — tekan **X** terlebih dahulu sebelum menggerakkan ROV.
- **Tombol A**: Toggle **Gripper** (Tutup / Buka).
- **Stick Kiri**: Maju/mundur (`linear.x`) & strafe kiri/kanan (`linear.y`).
- **Stick Kanan (Horizontal)**: Yaw kiri/kanan (`angular.z`).
- **RT / LT**: Naik / turun (`linear.z` / depth).

**Monitoring QR Code dari Kamera Bawah:**
```bash
ros2 topic echo /down_camera/qr
```

---

### B. Tugas Lainnya
- **Tugas ROS 2 (`ROS2/`)**: Lihat panduan lengkap di [ROS2/README.md](ROS2/README.md).
- **Tugas Behavior Tree (`BehaviourTree/`)**: Lihat panduan lengkap di [BehaviourTree/README.md](BehaviourTree/README.md).

---

## 6. Penjelasan Tiap Tugas / Package

| Folder / Package | Deskripsi |
| :--- | :--- |
| **`Arsitektur/`** | Diagram arsitektur sistem ROV/AUV ([Arsitektur.png](Arsitektur/Arsitektur.png)) yang menggambarkan alur komunikasi sensor, kontrol, dan aktuator. |
| **`ROS2/src/controller`** | Tugas dasar ROS 2: membaca input joystick Xbox (`/joy`) dan mempublikasikan pesan kecepatan (`geometry_msgs/Twist`) ke `/cmd_vel`. |
| **`BehaviourTree/auv_mission_bt`** | Tugas Behavior Tree (`BehaviorTree.CPP` + `turtlesim`): simulasi misi AUV *Safe Patrol & Return-to-Home* dengan prioritas *Emergency Stop* → *Low Battery RTH* → *Geofence Recovery & Patrol*. |
| **`final_project_individu/src/banyu_description`** | Model URDF/Xacro Mini-ROV **WADUH** (6× T200 thruster, IMU, 3-finger gripper, **3 kamera**: depan, bawah serong, dan bawah lurus) di Gazebo Harmonic, lengkap dengan `mechanism_controller.py`, `qr_wall_detector.py` (deteksi QR pada semua kamera termasuk kamera bawah + matching dinding A/B/C/D), `camera_split_view.py` (window Front \| Bottom), dan `camera_down_view.py` (window terpisah kamera bawah). |
| **`final_project_individu/src/controller`** | Versi lengkap package `controller` untuk Final Project: `controller_node` (joystick Xbox → `/cmd_vel`, tombol X untuk `ALT_HOLD` + `ARM`/Kill-switch, tombol A untuk gripper) dan `cmd_vel_to_mavros` (konversi `/cmd_vel` → `/mavros/rc/override` PWM ArduSub), dijalankan lewat `vaquita_teleop.launch.py`. |
| **`final_project_individu/run_sitl.sh`** | Script peluncur ArduSub SITL (`sim_vehicle.py`) dengan parameter `ardusub_waduh.parm` dan dual UDP output (`14550` untuk QGC, `14551` untuk MAVROS). |
