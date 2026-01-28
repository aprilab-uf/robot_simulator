import numpy as np
import math
import rclpy
import rclpy.duration
import sys
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import rclpy.time
from geometry_msgs.msg import PoseStamped, Twist


def quaternion_to_euler(z, w):
    t0 = +2.0 * (w * z + 0.0 * 0.0)
    t1 = +1.0 - 2.0 * (0.0 * 0.0 + z * z)
    euler_z = math.atan2(t0, t1)

    return euler_z


def euler_to_quaternion(z):
    w = math.cos(z / 2)
    z = math.sin(z / 2)

    return z, w


def deg_to_rad(deg):
    return deg * np.pi / 180


class TurtleBotSim(Node):
    """Node Description"""

    def __init__(self):
        super().__init__("turtlebot_sim")
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        robot_namespace = self.declare_parameter("robot_namespace", "robot").value
        self.true_pose = np.reshape(
            self.declare_parameter("start_pose", [0.0, 0.0, 0.0]).value, (3, 1)
        )

        # Pub/Subs

        self.subscription = self.create_subscription(
            msg_type=Twist,
            topic="/" + robot_namespace + "/cmd_vel",
            callback=self.tb_cmd_callback,
            qos_profile=1,
        )
        self.publisher = self.create_publisher(
            msg_type=PoseStamped,
            topic="/" + robot_namespace + "/enu/pose",
            qos_profile=1,
        )
        self.timer = self.create_timer(
            timer_period_sec=1 / 100, callback=self.pose_callback
        )
        self.u = np.array([[0.0, 0.0]]).T
        self.i = 0

    def tb_cmd_callback(self, msg):
        """Description of Callback"""
        self.u = np.array([[msg.linear.x], [msg.angular.z]]).reshape(
            2, 1
        ) + np.random.normal(0, 0.001, (2, 1))
        self.i = 0

    def pose_callback(self):
        """Description of Callback"""
        self.true_pose = self.motion_model(
            self.true_pose, self.u, 0.01, np.diag([0.01, 0.01, 0.001])
        )
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = self.true_pose[0]
        msg.pose.position.y = self.true_pose[1]
        z, w = euler_to_quaternion(self.true_pose[2])
        msg.pose.orientation.z = z
        msg.pose.orientation.w = w
        self.publisher.publish(msg)
        self.i += 1
        if self.i > 100:
            self.u = np.array([[0.0, 0.0]]).T

    @staticmethod
    def motion_model(
        x, u, dt, Q, add_noise=True, state_model=np.diag([1, 1, 1])
    ) -> np.ndarray:
        """Motion model for the particle filter

        Parameters:
            x -> state vector
            u -> control input vector
            dt -> time step
            Q -> process noise covariance matrix
            add_noise -> boolean to add noise or not
            state_model -> state model matrix
        Returns:
            x -> state vector after motion
        """
        control_model = np.array(
            [[dt * math.cos(x[2]), 0], [dt * math.sin(x[2]), 0], [0, dt]]
        )
        x = x.reshape(x.shape[0], 1)
        x = state_model @ x + ((control_model @ u))
        # Wrapping Angle between 0 and 2pi
        x[2] = (x[2]) % (2 * np.pi)
        # Reshaping for multivariate normal to N vector
        x = x.reshape(x.shape[0])
        # Adding multivariate gaussian noise to the motion model using process covariance

        return x


def main(args=None):
    rclpy.init(args=args)
    try:
        node = TurtleBotSim()
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting Down")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
