
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')

        # Parameter agar sensitivitas mudah diubah
        self.declare_parameter('deadzone', 0.10)
        self.declare_parameter('max_speed', 1.0)

        self.deadzone = self.get_parameter(
            'deadzone'
        ).value

        self.max_speed = self.get_parameter(
            'max_speed'
        ).value

        # Membaca input joystick Xbox
        self.subscription = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

        # Mengirim perintah gerak ke AUV/ROV
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.get_logger().info(
            'Controller aktif. Menunggu input joystick...'
        )

    def deadzone_value(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def joy_callback(self, msg):
        # Pastikan data sumbu tersedia
        if len(msg.axes) < 6:
            self.get_logger().warning(
                'Data joystick tidak memiliki cukup sumbu.'
            )
            return

        # Mapping joystick Xbox:
        # axes[0] = gerak kiri/kanan
        # axes[1] = gerak maju/mundur
        # axes[2] = trigger kiri
        # axes[3] = rotasi yaw
        # axes[5] = trigger kanan

        y = self.deadzone_value(msg.axes[0])
        x = self.deadzone_value(-msg.axes[1])
        yaw = self.deadzone_value(msg.axes[3])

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
