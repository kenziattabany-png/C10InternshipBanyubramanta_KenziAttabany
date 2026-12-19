# Final Project Individu — Mini-ROV WADUH (ROS 2 + Gazebo Harmonic + ArduSub SITL)

Workspace **Final Project Individu Internship Crew 10 (C10) Banyubramanta ITS** yang mengintegrasikan simulasi **Mini-ROV WADUH** di Gazebo Harmonic, autopilot **ArduSub SITL + MAVROS**, kontrol **Xbox Joystick**, gripper, **3 kamera (2 window terpisah)**, serta **QR Code & Wall Label Detector**.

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

- **Ubuntu 24.04 LTS** + **ROS 2 Jazzy Jalisco**
- **Gazebo Harmonic** (`ros-jazzy-ros-gz`)
- **ArduPilot (ArduSub SITL)** & **`ardupilot_gazebo`**
- Package ROS 2 & Python:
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
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 5. How to Run

Buka **4 terminal** secara berurutan:

1. **Terminal 1 — Gazebo + 3 Kamera (2 Window) + QR & Wall Detector**
   ```bash
   cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch banyu_description sim.launch.py
   ```
2. **Terminal 2 — ArduSub SITL**
   ```bash
   cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
   ./run_sitl.sh
   ```
3. **Terminal 3 — MAVROS**
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14550@
   ```
4. **Terminal 4 — Arming, Set Mode `ALT_HOLD` & Controller Joystick**
   ```bash
   cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
   source /opt/ros/jazzy/setup.bash
   ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'MANUAL'}"
   ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
   ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'ALT_HOLD'}"

   source install/setup.bash
   ros2 launch controller vaquita_teleop.launch.py
   ```

**Kontrol Joystick Xbox:**
- **Tombol X**: Toggle `ALT_HOLD` + `ARM` / Kill-Switch (`DISARM`)
- **Tombol A**: Toggle Gripper (Tutup / Buka)
- **Stick Kiri**: Maju/mundur & strafe kiri/kanan
- **Stick Kanan (Horizontal)**: Yaw kiri/kanan
- **RT / LT**: Naik / turun (depth)

**Monitor QR Kamera Bawah:**
```bash
ros2 topic echo /down_camera/qr
```

---

## 6. Penjelasan Tugas Final Project & Package yang Digunakan

### Tugas Final Project
1. **Simulasi Fisika Mini-ROV WADUH**: Model 6× T200 vectored thruster, buoyancy, hydrodynamics, IMU, dan 3-finger gripper di kolam KKI Gazebo Harmonic.
2. **Teleoperasi Joystick → ArduSub**: Kendali manual 4-DOF (surge, sway, heave, yaw), arming/mode `ALT_HOLD`, kill-switch, dan gripper melalui joystick Xbox + MAVROS.
3. **Sistem 3 Kamera (2 Window Terpisah)**: Split-screen Front | Bottom Camera (`camera_split_view.py`) dan window terpisah khusus Downward Camera (`camera_down_view.py`) yang menghadap lurus ke bawah ROV.
4. **QR Code Scanner & Wall Matching**: Scan & decode QR Code secara real-time pada kamera bawah (serta kamera depan/serong) dan pencocokan terhadap label dinding `A/B/C/D`.

### Package Internal
- **`src/banyu_description`**:
  - `urdf/waduh.xacro`: Model ROV WADUH, 6 thruster + `ArduPilotPlugin`, IMU, gripper, dan 3 kamera (`camera_front`, `camera_bottom`, `camera_down`).
  - `worlds/world.sdf` & `urdf/*.sdf`: World kolam KKI, pipa hook, label dinding `A`–`D`, dan payload.
  - `config/ardusub_waduh.parm`: Parameter ArduSub SITL.
  - `launch/sim.launch.py`: Launch seluruh simulasi, bridge, detektor, dan 2 window viewer kamera.
  - `scripts/mechanism_controller.py`: Pengontrol gripper & attach/detach payload.
  - `scripts/qr_wall_detector.py`: Deteksi/decode QR Code (`/down_camera/qr`, `/qr_detection/target`) & matching label dinding `A/B/C/D`.
  - `scripts/camera_split_view.py` & `scripts/camera_down_view.py`: Viewer OpenCV untuk kamera depan/serong dan window terpisah kamera bawah.
- **`src/controller`**:
  - `controller/controller_node.py`: Pembaca `/joy` → `/cmd_vel`, tombol X (`ALT_HOLD` + `ARM`/Disarm), tombol A (gripper).
  - `controller/cmd_vel_to_mavros.py`: Konversi `/cmd_vel` → `/mavros/rc/override` PWM ArduSub.
  - `launch/vaquita_teleop.launch.py`: Launcher `joy_node`, `controller_node`, dan `cmd_vel_to_mavros`.
- **`run_sitl.sh`**: Launcher ArduSub SITL dengan dual UDP output (`14550` & `14551`).

### Package Eksternal
- **`ros_gz_sim` & `ros_gz_bridge`**: Simulasi Gazebo Harmonic dan bridge topic Gazebo ↔ ROS 2.
- **`robot_state_publisher` & `xacro`**: Parsing URDF/Xacro dan publikasi TF robot.
- **`image_transport` & `compressed_image_transport`**: Streaming kamera terkompresi.
- **`mavros` & `mavros_msgs`**: Komunikasi MAVLink antara ArduSub SITL dan ROS 2.
- **`joy`**: Driver joystick Xbox di ROS 2 (`/joy`).
- **`ArduSub SITL` & `ardupilot_gazebo`**: Firmware autopilot bawah air dan plugin FDM JSON.
- **`OpenCV` & `NumPy`**: Pemrosesan citra, QR detection, wall matching, dan visualisasi window.
