import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped


class TwistConverter(Node):
    def __init__(self):
        super().__init__('twist_converter')

        self.subscription = self.create_subscription(
            TwistStamped,
            '/cmd_vel_stamped',
            self.twistCallback,
            10
        )

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.get_logger().info('TwistStamped -> Twist converter started')

    def twistCallback(self, msg):
        twist = Twist()

        twist.linear.x = msg.twist.linear.x
        twist.linear.y = msg.twist.linear.y
        twist.linear.z = msg.twist.linear.z

        twist.angular.x = msg.twist.angular.x
        twist.angular.y = msg.twist.angular.y
        twist.angular.z = msg.twist.angular.z

        self.publisher.publish(twist)


def main(args=None):
    rclpy.init(args=args)

    node = TwistConverter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
