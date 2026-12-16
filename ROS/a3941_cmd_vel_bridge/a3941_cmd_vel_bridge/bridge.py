import math

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry as OdometryMsg
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from a3941_cmd_vel_bridge.frame import encode
from a3941_cmd_vel_bridge.odom import Odometry, parse_status

NO_REPLY = "応答なし"


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__("a3941_cmd_vel_bridge")
        port = self.declare_parameter("port", "/dev/ttyUSB0").value
        baudrate = self.declare_parameter("baudrate", 115200).value
        rate_hz = self.declare_parameter("rate_hz", 20.0).value
        self.cmd_timeout_s = self.declare_parameter("cmd_timeout_s", 0.5).value
        self.board_timeout_s = self.declare_parameter("board_timeout_s", 1.0).value
        # AMT102-V は 2048 PPR（DIP スイッチ全 Off の出荷設定）で，カウントは PPR × 4（AMT10 データシート 2024-09-12 版 p.1 注1）．車輪軸に直結とする
        counts_per_rev = self.declare_parameter("counts_per_rev", 8192.0).value
        wheel_diameter_m = self.declare_parameter("wheel_diameter_m", 0.1).value
        wheel_circle_diameter_m = self.declare_parameter("wheel_circle_diameter_m", 0.645).value
        encoder_signs = self.declare_parameter("encoder_signs", [-1, -1, -1]).value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        publish_tf = self.declare_parameter("publish_tf", True).value

        self.serial = serial.Serial(port, baudrate, timeout=0)
        self.cmd = (0.0, 0.0, 0.0)
        self.stamp = None
        self.rx = b""
        self.board = ""
        self.board_stamp = self.get_clock().now()
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(f"{port} {baudrate} bit/s")

        self.odom = None
        if counts_per_rev > 0:
            self.odom = Odometry(counts_per_rev, wheel_diameter_m, wheel_circle_diameter_m, encoder_signs)
            self.odom_pub = self.create_publisher(OdometryMsg, "odom", 10)
            self.tf = TransformBroadcaster(self) if publish_tf else None
        else:
            self.get_logger().warn("counts_per_rev が未設定なので odom を出さない")

    def on_cmd_vel(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.stamp = self.get_clock().now()

    def on_timer(self):
        if self.stamp is None or (self.get_clock().now() - self.stamp).nanoseconds * 1e-9 > self.cmd_timeout_s:
            self.cmd = (0.0, 0.0, 0.0)
        self.serial.write(encode(*self.cmd))
        self.read_board()

    # ボードは 20 ms ごとに "OK|WAIT <tick_ms> <e1> <e2> <e3>" を返す
    def read_board(self):
        now = self.get_clock().now()
        self.rx += self.serial.read(self.serial.in_waiting)
        *lines, self.rx = self.rx.split(b"\n")
        for line in lines:
            status = parse_status(line)
            if status is None:
                continue
            state, tick_ms, counts = status
            self.board_stamp = now
            if state != self.board:
                self.get_logger().info(f"ボード: {state}")
                self.board = state
            if self.odom is not None:
                velocity = self.odom.update(tick_ms, counts)
                if velocity is not None:
                    self.publish_odom(now, velocity)
        if self.board != NO_REPLY and (now - self.board_stamp).nanoseconds * 1e-9 > self.board_timeout_s:
            self.get_logger().warn(f"ボードから {self.board_timeout_s} s 応答がない")
            self.board = NO_REPLY

    def publish_odom(self, now, velocity):
        stamp = now.to_msg()
        qz, qw = math.sin(self.odom.theta / 2.0), math.cos(self.odom.theta / 2.0)
        msg = OdometryMsg()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.odom.x
        msg.pose.pose.position.y = self.odom.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = velocity
        self.odom_pub.publish(msg)
        if self.tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.odom.x
            t.transform.translation.y = self.odom.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    finally:
        node.serial.write(encode(0.0, 0.0, 0.0))
        node.serial.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
