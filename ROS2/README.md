# ROS 2 Controller Package (Xbox Joystick to `/cmd_vel`)

Package `controller` membaca input joystick Xbox melalui topic `/joy` (menggunakan `joy_node` dari `ros-jazzy-joy`) dan mengirimkan perintah pergerakan (`x`, `y`, `depth`, dan `yaw`) sebagai pesan `geometry_msgs/msg/Twist` ke topic `/cmd_vel`.

## 1. Prasyarat

- Ubuntu 24.04 dengan **ROS 2 Jazzy** terpasang
- Joystick / controller Xbox terhubung ke komputer
- Package `joy` untuk ROS 2 Jazzy:

```bash
sudo apt update
sudo apt install ros-jazzy-joy
```

## 2. Clone Repository

```bash
git clone https://github.com/kenziattabany-png/C10InternshipBanyubramanta_KenziAttabany.git
cd C10InternshipBanyubramanta_KenziAttabany/ROS2
```

## 3. Build Package

Pastikan environment ROS 2 Jazzy sudah di-source, lalu build workspace dengan `colcon`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select controller
source install/setup.bash
```

## 4. Cara Menjalankan

Buka 3 terminal terpisah (atau gunakan tmux), dan pastikan di setiap terminal sudah menjalankan:

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/C10InternshipBanyubramanta_KenziAttabany/ROS2
source install/setup.bash
```

### Terminal 1 — Jalankan `joy_node`
```bash
ros2 run joy joy_node
```

### Terminal 2 — Jalankan `controller_node`
```bash
ros2 run controller controller_node
```

*(Opsional)* Parameter `deadzone` (default `0.10`) dan `max_speed` (default `1.0`) dapat diubah saat menjalankan node:
```bash
ros2 run controller controller_node --ros-args -p deadzone:=0.15 -p max_speed:=1.5
```

### Terminal 3 — Verifikasi Output `/cmd_vel`
```bash
ros2 topic echo /cmd_vel
```

Gerakkan analog stick dan trigger pada joystick Xbox untuk melihat nilai `linear` (`x`, `y`, `z`/depth) dan `angular.z` (yaw) berubah pada `/cmd_vel`.
