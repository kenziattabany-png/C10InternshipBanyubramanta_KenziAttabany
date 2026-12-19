# Final Project Individu — Mini-ROV WADUH (ROS 2 + Gazebo Harmonic + ArduSub SITL)

Workspace Final Project Individu yang mengintegrasikan simulasi **Mini-ROV WADUH** di Gazebo Harmonic, autopilot **ArduSub SITL + MAVROS**, kontrol **Xbox Joystick**, gripper, **3 kamera (2 window terpisah)**, serta **QR Code & Wall Label Detector**.

## Struktur Package
- `src/banyu_description`: Model ROV WADUH (`waduh.xacro`), world kolam KKI (`world.sdf`), `sim.launch.py`, `mechanism_controller.py`, `qr_wall_detector.py`, `camera_split_view.py` (Front | Bottom), dan `camera_down_view.py` (kamera ke-3 hadap bawah di window terpisah + scan QR).
- `src/controller`: `controller_node` (joystick Xbox + arming/kill-switch + gripper), `cmd_vel_to_mavros` (`/cmd_vel` → `/mavros/rc/override`), dan `vaquita_teleop.launch.py`.
- `run_sitl.sh`: Launcher ArduSub SITL dengan parameter `ardusub_waduh.parm` (UDP `14550` & `14551`).

## Build
```bash
cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Cara Menjalankan
Buka 4 terminal:

1. **Gazebo + 3 Kamera + QR Detector**
   ```bash
   cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
   source install/setup.bash
   ros2 launch banyu_description sim.launch.py
   ```
2. **ArduSub SITL**
   ```bash
   cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
   ./run_sitl.sh
   ```
3. **MAVROS**
   ```bash
   ros2 launch mavros apm.launch fcu_url:=udp://127.0.0.1:14550@
   ```
4. **Controller Joystick**
   ```bash
   cd ~/C10InternshipBanyubramanta_KenziAttabany/final_project_individu
   source /opt/ros/jazzy/setup.bash
   ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'MANUAL'}"
   ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
   ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{base_mode: 0, custom_mode: 'ALT_HOLD'}"
   
   source install/setup.bash
   ros2 launch controller vaquita_teleop.launch.py
   ```

Tekan **Tombol X** untuk ARM + `ALT_HOLD`, **Tombol A** untuk Gripper, dan pantau hasil scan QR kamera bawah melalui `ros2 topic echo /down_camera/qr`.
