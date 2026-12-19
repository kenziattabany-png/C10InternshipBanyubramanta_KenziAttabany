
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Empty
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode


class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')

        # Parameter agar sensitivitas & tombol mudah diubah
        self.declare_parameter('deadzone', 0.10)
        self.declare_parameter('max_speed', 1.0)
        # Xbox controller Linux joy_node: 0=A, 1=B, 2=X, 3=Y
        self.declare_parameter('gripper_button_index', 0)
        self.declare_parameter('kill_button_index', 2)
        self.declare_parameter('active_mode', 'ALT_HOLD')

        self.deadzone = self.get_parameter('deadzone').value
        self.max_speed = self.get_parameter('max_speed').value
        self.gripper_button_index = int(self.get_parameter('gripper_button_index').value)
        self.kill_button_index = int(self.get_parameter('kill_button_index').value)
        self.active_mode = str(self.get_parameter('active_mode').value)

        self.is_armed = False
        self.current_mode = ''
        self.prev_kill_btn = 0
        self.prev_gripper_btn = 0
        self.gripper_closed = False
        self.killed = False

        # Membaca input joystick Xbox
        self.subscription = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

        # Membaca status armed & mode dari MAVROS
        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # Service client untuk arming/disarming & ganti mode (ALT_HOLD)
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')

        # Mengirim perintah gerak ke AUV/ROV
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Publisher untuk gripper (Tombol A)
        self.gripper_cmd_pub = self.create_publisher(Bool, '/waduh/take_ball_cmd', 10)
        self.payload_attach_pub = self.create_publisher(Empty, '/model/waduh/payload_attach', 10)
        self.payload_detach_pub = self.create_publisher(Empty, '/model/waduh/payload_detach', 10)

        self.get_logger().info(
            f'Controller aktif. Tombol A (btn {self.gripper_button_index}) = Gripper toggle, '
            f'Tombol X (btn {self.kill_button_index}) = Kill/On switch '
            f'(mode aktif: {self.active_mode}).'
        )

    def state_callback(self, msg: State):
        self.is_armed = msg.armed
        self.current_mode = msg.mode

    def toggle_kill_switch(self):
        if self.is_armed or not self.killed:
            # KILL: Disarm agar thruster mati & ROV mengapung ke permukaan
            self.killed = True
            self.publisher.publish(Twist())
            if self.arm_client.service_is_ready():
                req = CommandBool.Request()
                req.value = False
                self.arm_client.call_async(req)
                self.get_logger().warn('KILL SWITCH AKTIF (Tombol X): DISARM -> ROV mengapung!')
            else:
                self.get_logger().error('Service /mavros/cmd/arming belum siap!')
        else:
            # ON: Set mode ALT_HOLD (tahan kedalaman) lalu ARM kembali
            self.killed = False
            if self.mode_client.service_is_ready():
                mreq = SetMode.Request()
                mreq.base_mode = 0
                mreq.custom_mode = self.active_mode
                self.mode_client.call_async(mreq)
            if self.arm_client.service_is_ready():
                areq = CommandBool.Request()
                areq.value = True
                self.arm_client.call_async(areq)
                self.get_logger().info(
                    f'ON SWITCH AKTIF (Tombol X): Mode {self.active_mode} + ARM!'
                )
            else:
                self.get_logger().error('Service /mavros/cmd/arming belum siap!')

    def toggle_gripper(self):
        self.gripper_closed = not self.gripper_closed
        self.gripper_cmd_pub.publish(Bool(data=self.gripper_closed))
        if self.gripper_closed:
            self.get_logger().info('GRIPPER (Tombol A): TUTUP / GRAB!')
        else:
            self.get_logger().info('GRIPPER (Tombol A): BUKA / RELEASE!')

    def deadzone_value(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def joy_callback(self, msg):
        # Deteksi rising-edge tombol A (gripper toggle)
        if len(msg.buttons) > self.gripper_button_index:
            gbtn = msg.buttons[self.gripper_button_index]
            if gbtn == 1 and self.prev_gripper_btn == 0:
                self.toggle_gripper()
            self.prev_gripper_btn = gbtn

        # Deteksi rising-edge tombol X (kill / on toggle)
        if len(msg.buttons) > self.kill_button_index:
            btn = msg.buttons[self.kill_button_index]
            if btn == 1 and self.prev_kill_btn == 0:
                self.toggle_kill_switch()
            self.prev_kill_btn = btn

        # Jika sedang kill, kirim Twist nol saja
        if self.killed:
            self.publisher.publish(Twist())
            return

        # Pastikan data sumbu tersedia
        if len(msg.axes) < 6:
            self.get_logger().warning(
                'Data joystick tidak memiliki cukup sumbu.'
            )
            return

        # Mapping joystick Xbox (disesuaikan arah ArduSub: +fwd=CH5+, +right=CH6+, +yaw_CW=CH4+):
        # axes[0] = gerak kiri (+1) / kanan (-1)  -> dibalik agar kiri=-1 (CH6-), kanan=+1 (CH6+)
        # axes[1] = gerak maju (+1) / mundur (-1) -> langsung +1=maju (CH5+), -1=mundur (CH5-)
        # axes[2] = trigger kiri (LT)
        # axes[3] = rotasi yaw kiri (+1) / kanan (-1) -> dibalik agar kiri=-1 (CCW), kanan=+1 (CW)
        # axes[5] = trigger kanan (RT)

        y = self.deadzone_value(-msg.axes[0])
        x = self.deadzone_value(msg.axes[1])
        yaw = self.deadzone_value(-msg.axes[3])

        # Trigger umumnya bernilai -1 saat tidak ditekan
        trigger_kiri = (msg.axes[2] + 1.0) / 2.0
        trigger_kanan = (msg.axes[5] + 1.0) / 2.0

        depth = trigger_kanan - trigger_kiri
        depth = self.deadzone_value(depth)

        # Batasi rentang perintah
        x = max(-1.0, min(1.0, x))
        y = max(-1.0, min(1.0, y))
        yaw = max(-1.0, min(1.0, yaw))
        depth = max(-1.0, min(1.0, depth))

        # Buat pesan Twist
        cmd = Twist()

        cmd.linear.x = x * self.max_speed
        cmd.linear.y = y * self.max_speed
        cmd.linear.z = depth * self.max_speed
        cmd.angular.z = yaw * self.max_speed

        # Kirim perintah ke topic /cmd_vel
        self.publisher.publish(cmd)

def main(args=None):
    rclpy.init(args=args)

    node = ControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Kirim perintah berhenti saat node ditutup
        stop = Twist()
        node.publisher.publish(stop)

        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()