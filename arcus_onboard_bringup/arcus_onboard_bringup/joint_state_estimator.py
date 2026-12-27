"""/joint_states for the real car, so robot_state_publisher moves the wheels and steering.

In the sim the bridge publishes the true joint angles. The car has no joint encoders, so
this node estimates them the way the sim drives them:
  - steering_command: the commanded steering angle (/drive), clamped to the servo range;
  - wheel_fl/fr_steering: the sim's Ackermann polynomials (vehicle.xml <equality>);
  - wheel_*_throttle: wheel spin, integrated from the wheel-odometry speed (/odom);
  - wheel_*_suspension: 0 (no suspension sensor).
Joint names and limits are arcus_description's (urdf/car.urdf).
"""

import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

# vehicle.xml: <equality> ackermann_left / ackermann_right, polycoef a0..a4 of
# wheel_steering = sum(a_i * steering_command ** i)
ACKERMANN_LEFT = (0.0, 1.0, 0.3476923077, 0.1208899408, -0.07386464422)
ACKERMANN_RIGHT = (0.0, 1.0, -0.3476923077, 0.1208899408, 0.07386464422)
WHEELS = ("fl", "fr", "bl", "br")


def _poly(coefs, x: float) -> float:
    return sum(c * x**i for i, c in enumerate(coefs))


class JointStateEstimator(Node):
    def __init__(self):
        super().__init__("joint_state_estimator")
        self.declare_parameter("drive_topic", "/drive")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("wheel_radius", 0.048)  # vehicle.xml wheel capsules
        self.declare_parameter("max_steering", 0.4189)  # vehicle.xml steering_command range

        self._radius = float(self.get_parameter("wheel_radius").value)
        self._max_steer = float(self.get_parameter("max_steering").value)
        self._steer = 0.0
        self._speed = 0.0
        self._spin = 0.0
        self._last = self.get_clock().now()

        self.create_subscription(
            AckermannDriveStamped, str(self.get_parameter("drive_topic").value), self._on_drive, 10
        )
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10
        )
        self._pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._publish)

    def _on_drive(self, msg: AckermannDriveStamped) -> None:
        self._steer = max(-self._max_steer, min(self._max_steer, msg.drive.steering_angle))

    def _on_odom(self, msg: Odometry) -> None:
        self._speed = msg.twist.twist.linear.x

    def _publish(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last).nanoseconds * 1e-9
        self._last = now
        if 0.0 < dt < 1.0:
            self._spin = math.remainder(self._spin + self._speed / self._radius * dt, 2.0 * math.pi)
        wheel_rate = self._speed / self._radius

        names = ["steering_command", "wheel_fl_steering", "wheel_fr_steering"]
        positions = [self._steer, _poly(ACKERMANN_LEFT, self._steer), _poly(ACKERMANN_RIGHT, self._steer)]
        velocities = [0.0, 0.0, 0.0]
        for w in WHEELS:
            names += [f"wheel_{w}_throttle", f"wheel_{w}_suspension"]
            positions += [self._spin, 0.0]
            velocities += [wheel_rate, 0.0]
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name, js.position, js.velocity = names, positions, velocities
        self._pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
