# Behavior Tree — Simulasi Misi AUV (Safe Patrol & Return-to-Home)

Package `auv_mission_bt` mensimulasikan misi AUV sederhana di Turtlesim menggunakan `BehaviorTree.CPP` (`behaviortree_cpp` & `behaviortree_ros2`) dengan urutan prioritas:

1. **Emergency Stop (Kill-Switch)** (`/emergency_stop`) — Menghentikan gerakan secara instan dan mengubah warna pena menjadi kuning.
2. **Low Battery & Return-to-Home (RTH)** (`/battery_level <= 20.0`) — Mengubah warna pena menjadi biru dan kembali ke titik home `(5.5, 5.5)`.
3. **Geofence Recovery & Patrol** — Berpatroli dengan pena hijau di dalam geofence (`margin="2.0"`), serta berbalik arah dengan pena merah jika mendekati/keluar batas.

## 1. Prasyarat

- Ubuntu 24.04 dengan **ROS 2 Jazzy** terpasang
- Package ROS 2 yang dibutuhkan:
  - `ros-jazzy-turtlesim`
  - `ros-jazzy-behaviortree-cpp`
  - `ros-jazzy-behaviortree-ros2` (atau tersedia di workspace)

```bash
sudo apt update
sudo apt install ros-jazzy-turtlesim ros-jazzy-behaviortree-cpp
```

## 2. Clone Repository

```bash
git clone https://github.com/kenziattabany-png/C10InternshipBanyubramanta_KenziAttabany.git
cd C10InternshipBanyubramanta_KenziAttabany/BehaviourTree
```

## 3. Build Package

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select auv_mission_bt
source install/setup.bash
```

## 4. Cara Menjalankan

Buka 3 terminal terpisah, dan pastikan di setiap terminal sudah menjalankan:

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/C10InternshipBanyubramanta_KenziAttabany/BehaviourTree
source install/setup.bash
```

### Terminal 1 — Jalankan `turtlesim_node`
```bash
ros2 run turtlesim turtlesim_node
```

### Terminal 2 — Jalankan `auv_mission_bt`
```bash
ros2 run auv_mission_bt auv_mission_bt
```

### Terminal 3 — Skenario Pengujian
Jalankan perintah berikut satu per satu untuk menguji setiap skenario:

```bash
# 1. Uji Geofence Recovery (teleport ke dekat dinding)
ros2 service call /turtle1/teleport_absolute turtlesim/srv/TeleportAbsolute "{x: 10.2, y: 5.5, theta: 0.0}"

# 2. Uji Low Battery -> Return-to-Home (pena biru, menuju 5.5, 5.5)
ros2 topic pub --once /battery_level std_msgs/msg/Float32 "{data: 15.0}"

# 3. Uji Emergency Stop saat sedang bergerak/berputar (berhenti instan, pena kuning)
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"

# 4. Uji Resume setelah Emergency Stop dilepas & baterai terisi kembali
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /battery_level std_msgs/msg/Float32 "{data: 80.0}"
```
