#!/usr/bin/env python3
"""Bridge node: geometry_msgs/Twist (/cmd_vel) -> mavros_msgs/OverrideRCIn."""

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import OverrideRCIn
from rclpy.node import Node

CHAN_RELEASE = 65535
NEUTRAL = 1500


class CmdVelToMavrosNode(Node):
    """Converts /cmd_vel Twist commands into ArduSub OverrideRCIn PWM channels."""

    def __init__(self):
        super().__init__('cmd_vel_to_mavros')
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('pwm_min', 1300)
        self.declare_parameter('pwm_max', 1700)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('ch_throttle', 3)
        self.declare_parameter('ch_yaw', 4)
        self.declare_parameter('ch_forward', 5)
        self.declare_parameter('ch_lateral', 6)
        self.declare_parameter('invert_forward', False)
        self.declare_parameter('invert_lateral', False)
        self.declare_parameter('invert_throttle', False)
        self.declare_parameter('invert_yaw', False)

        self.last_cmd = None
        self.last_cmd_time = self.get_clock().now()

        self.pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)

        rate_hz = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info('Bridge siap: /cmd_vel -> /mavros/rc/override')

    def on_cmd_vel(self, msg: Twist):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def speed_to_pwm(self, val: float, invert: bool = False) -> int:
        max_speed = float(self.get_parameter('max_speed').value)
        lo = int(self.get_parameter('pwm_min').value)
        hi = int(self.get_parameter('pwm_max').value)

        norm = 0.0 if max_speed <= 0.0 else val / max_speed
        if invert:
            norm = -norm
        norm = max(-1.0, min(1.0, norm))

        pwm = NEUTRAL + norm * (hi - NEUTRAL if norm >= 0.0 else NEUTRAL - lo)
        return int(round(max(lo, min(hi, pwm))))

    def build_neutral_msg(self) -> OverrideRCIn:
        out = OverrideRCIn()
        out.channels = [CHAN_RELEASE] * 18
        for param_name in ('ch_throttle', 'ch_yaw', 'ch_forward', 'ch_lateral'):
            ch = int(self.get_parameter(param_name).value)
            out.channels[ch - 1] = NEUTRAL
        return out

    def on_timer(self):
        timeout = float(self.get_parameter('cmd_timeout').value)
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if self.last_cmd is None or age > timeout:
            self.pub.publish(self.build_neutral_msg())
            return

        out = OverrideRCIn()
        out.channels = [CHAN_RELEASE] * 18

        mappings = [
            (self.last_cmd.linear.x, 'ch_forward', 'invert_forward'),
            (self.last_cmd.linear.y, 'ch_lateral', 'invert_lateral'),
            (self.last_cmd.linear.z, 'ch_throttle', 'invert_throttle'),
            (self.last_cmd.angular.z, 'ch_yaw', 'invert_yaw'),
        ]
        for val, ch_param, inv_param in mappings:
            ch = int(self.get_parameter(ch_param).value)
            inv = bool(self.get_parameter(inv_param).value)
            out.channels[ch - 1] = self.speed_to_pwm(val, inv)

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToMavrosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(node.build_neutral_msg())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
