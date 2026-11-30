"""Adapter from TwistStamped (/cmd_vel) to Gazebo Twist (/sim/cmd_vel) with watchdog."""
import math

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node


class CmdVelAdapter(Node):
    """Clamp TwistStamped velocity commands and publish zero on timeout or invalid input."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_adapter')
        self.declare_parameter('max_linear_speed', 0.40)
        self.declare_parameter('max_angular_speed', 1.25)
        self.declare_parameter('timeout_s', 0.35)

        self._max_v = float(self.get_parameter('max_linear_speed').value)
        self._max_w = float(self.get_parameter('max_angular_speed').value)
        self._timeout_s = float(self.get_parameter('timeout_s').value)

        self._pub = self.create_publisher(Twist, '/sim/cmd_vel', 10)
        self._sub = self.create_subscription(TwistStamped, '/cmd_vel', self._on_cmd, 10)
        self._last_cmd_time = self.get_clock().now()
        self._timed_out = True
        self._timer = self.create_timer(0.05, self._on_timer)

    def _publish_zero(self) -> None:
        self._pub.publish(Twist())

    def _on_cmd(self, msg: TwistStamped) -> None:
        v = msg.twist.linear.x
        w = msg.twist.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            self.get_logger().warning('Non-finite TwistStamped received; publishing zero')
            self._timed_out = True
            self._publish_zero()
            return

        out = Twist()
        out.linear.x = max(-self._max_v, min(self._max_v, float(v)))
        out.angular.z = max(-self._max_w, min(self._max_w, float(w)))
        self._pub.publish(out)
        self._last_cmd_time = self.get_clock().now()
        self._timed_out = False

    def _on_timer(self) -> None:
        age_s = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if age_s > self._timeout_s and not self._timed_out:
            self._timed_out = True
            self._publish_zero()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
