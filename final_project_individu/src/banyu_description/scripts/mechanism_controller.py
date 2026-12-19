#!/usr/bin/env python3
"""ROS 2 controller node for WADUH ROV Drop Ball & Take Ball mechanisms."""

import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float64
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


def quat_rotate_vec(qx, qy, qz, qw, vx, vy, vz):
    """Rotate 3D vector (vx, vy, vz) by quaternion (qx, qy, qz, qw)."""
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return rx, ry, rz


class MechanismController(Node):
    def __init__(self):
        super().__init__('waduh_mechanism_controller')

        self.declare_parameter('max_grab_distance', 0.35)
        self.max_grab_distance = float(self.get_parameter('max_grab_distance').value)

        # Latest world poses (from Gazebo PosePublisher via ros_gz_bridge)
        self.rov_pose = None
        self.payload_pose = None
        self.target_ball_pose = None
        self.drop_ball_pose = None
        self.ball_grabbed = False
        self.payload_grabbed = False
        self.ball_dropped = False

        # Publishers to Gazebo via ros_gz_bridge
        self.pub_drop_gate = self.create_publisher(Float64, '/model/waduh/drop_ball_gate_cmd', 10)
        self.pub_drop_attach = self.create_publisher(Empty, '/model/waduh/drop_ball_attach', 10)
        self.pub_drop_detach = self.create_publisher(Empty, '/model/waduh/drop_ball_detach', 10)

        self.pub_take_left = self.create_publisher(Float64, '/model/waduh/take_ball_left_cmd', 10)
        self.pub_take_right = self.create_publisher(Float64, '/model/waduh/take_ball_right_cmd', 10)
        self.pub_gripper = self.create_publisher(Float64, '/model/waduh/gripper_cmd', 10)
        self.pub_take_attach = self.create_publisher(Empty, '/model/waduh/take_ball_attach', 10)
        self.pub_take_detach = self.create_publisher(Empty, '/model/waduh/take_ball_detach', 10)
        self.pub_payload_attach = self.create_publisher(Empty, '/model/waduh/payload_attach', 10)
        self.pub_payload_detach = self.create_publisher(Empty, '/model/waduh/payload_detach', 10)

        # Pose subscribers
        self.create_subscription(TFMessage, '/model/waduh/pose', self._rov_pose_cb, 10)
        self.create_subscription(TFMessage, '/model/payload/pose', self._payload_cb, 10)
        self.create_subscription(TFMessage, '/model/target_ball/pose', self._target_ball_cb, 10)
        self.create_subscription(TFMessage, '/model/drop_ball/pose', self._drop_ball_cb, 10)

        # Topic-based command interfaces
        self.create_subscription(Bool, '/waduh/drop_ball_cmd', self._drop_topic_cb, 10)
        self.create_subscription(Bool, '/waduh/take_ball_cmd', self._take_topic_cb, 10)

        # Service-based command interfaces
        self.create_service(SetBool, '/waduh/drop_ball', self._drop_srv_cb)
        self.create_service(SetBool, '/waduh/take_ball', self._take_srv_cb)

        self.get_logger().info(
            'WADUH MechanismController ready. Services: /waduh/drop_ball, /waduh/take_ball'
        )

    def _rov_pose_cb(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == 'waduh' or not self.rov_pose:
                self.rov_pose = tf.transform
                break

    def _payload_cb(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == 'payload' or not self.payload_pose:
                self.payload_pose = tf.transform
                break

    def _target_ball_cb(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == 'target_ball' or not self.target_ball_pose:
                self.target_ball_pose = tf.transform
                break

    def _drop_ball_cb(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == 'drop_ball' or not self.drop_ball_pose:
                self.drop_ball_pose = tf.transform
                break

    def _gripper_tip_distance(self, target_pose=None):
        """Return 3D distance from gripper jaws center to target_pose, or None if unavailable."""
        if target_pose is None:
            target_pose = self.target_ball_pose
        if self.rov_pose is None or target_pose is None:
            return None
        t = self.rov_pose.translation
        q = self.rov_pose.rotation
        # Actual long-arm CAD gripper tip in base_link frame: x=+0.48, y=-0.008, z=-0.150
        dx, dy, dz = quat_rotate_vec(q.x, q.y, q.z, q.w, 0.48, -0.008, -0.150)
        gx, gy, gz = t.x + dx, t.y + dy, t.z + dz
        bt = target_pose.translation
        return math.sqrt((gx - bt.x) ** 2 + (gy - bt.y) ** 2 + (gz - bt.z) ** 2)

    def execute_drop_ball(self, open_and_drop: bool):
        if open_and_drop:
            # Open release gate (1.57 rad) and detach drop_ball
            self.pub_drop_gate.publish(Float64(data=1.57))
            self.pub_drop_detach.publish(Empty())
            self.ball_dropped = True
            self.get_logger().info('DROP BALL: Gate opened and ball detached.')
            return True, 'Drop ball gate opened and ball released.'
        else:
            # Close release gate (0.0 rad)
            self.pub_drop_gate.publish(Float64(data=0.0))
            self.get_logger().info('DROP BALL: Gate closed.')
            return True, 'Drop ball gate closed.'

    def execute_take_ball(self, grab: bool):
        if grab:
            # Close actual 3-finger CAD gripper deeply (+0.42 rad inward)
            self.pub_gripper.publish(Float64(data=0.42))
            self.pub_take_left.publish(Float64(data=0.0))
            self.pub_take_right.publish(Float64(data=0.0))

            # Check payload proximity at long-arm gripper tip
            pdist = self._gripper_tip_distance(self.payload_pose)
            if pdist is not None and pdist <= self.max_grab_distance:
                self.pub_payload_attach.publish(Empty())
                self.payload_grabbed = True
                self.get_logger().info(f'GRIPPER: Mencapit & mengambil payload (dist={pdist:.3f}m).')
                return True, f'Grabbed payload at distance {pdist:.3f}m.'

            msg = (
                f'GRIPPER: Mencapit (payload dist={pdist:.3f}m > {self.max_grab_distance:.2f}m).'
                if pdist is not None else 'GRIPPER: Mencapit.'
            )
            self.get_logger().info(msg)
            return True, msg
        else:
            # Open actual 3-finger CAD gripper (-0.20 rad outward) and release payload
            self.pub_gripper.publish(Float64(data=-0.20))
            self.pub_take_left.publish(Float64(data=0.55))
            self.pub_take_right.publish(Float64(data=-0.55))
            self.pub_payload_detach.publish(Empty())
            self.pub_take_detach.publish(Empty())
            self.payload_grabbed = False
            self.ball_grabbed = False
            self.get_logger().info('GRIPPER: Membuka & melepas payload.')
            return True, 'Gripper opened and payload released.'

    def _drop_topic_cb(self, msg: Bool):
        self.execute_drop_ball(msg.data)

    def _take_topic_cb(self, msg: Bool):
        self.execute_take_ball(msg.data)

    def _drop_srv_cb(self, request, response):
        ok, message = self.execute_drop_ball(request.data)
        response.success = ok
        response.message = message
        return response

    def _take_srv_cb(self, request, response):
        ok, message = self.execute_take_ball(request.data)
        response.success = ok
        response.message = message
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MechanismController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
