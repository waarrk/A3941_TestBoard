import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node

from a3941_cmd_vel_bridge.frame import encode


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__("a3941_cmd_vel_bridge")
        port = self.declare_parameter("port", "/dev/ttyUSB0").value
        baudrate = self.declare_parameter("baudrate", 115200).value
        rate_hz = self.declare_parameter("rate_hz", 20.0).value
        self.cmd_timeout_s = self.declare_parameter("cmd_timeout_s", 0.5).value

        self.serial = serial.Serial(port, baudrate, timeout=0)
        self.cmd = (0.0, 0.0, 0.0)
        self.stamp = None
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(f"{port} {baudrate} bit/s")

    def on_cmd_vel(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.stamp = self.get_clock().now()

    def on_timer(self):
        if self.stamp is None or (self.get_clock().now() - self.stamp).nanoseconds * 1e-9 > self.cmd_timeout_s:
            self.cmd = (0.0, 0.0, 0.0)
        self.serial.write(encode(*self.cmd))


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
