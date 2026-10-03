import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

import csv


class VelocityRecorder(Node):
    """
    Records commanded (/turtlebot/cmd_vel) and actual (/turtlebot/odom) velocities
    to a CSV file for post-analysis of tracking error and sudden jumps.
    """

    def __init__(self):
        super().__init__('velocity_recorder')

        self.declare_parameter('output_file', '/tmp/velocity_log.csv')
        output_file = self.get_parameter('output_file').get_parameter_value().string_value

        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.actual_linear = 0.0
        self.actual_angular = 0.0

        self.cmd_sub = self.create_subscription(Twist, '/turtlebot/cmd_vel', self._cmd_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/turtlebot/odom', self._odom_cb, 10)

        self._file = open(output_file, 'w', newline='')
        self._writer = csv.writer(self._file)
        self._writer.writerow([
            'time_s',
            'cmd_linear_x', 'cmd_angular_z',
            'actual_linear_x', 'actual_angular_z',
            'error_linear_x', 'error_angular_z',
        ])

        self._start_time = self.get_clock().now()
        # Log at 20 Hz — enough resolution to see sudden velocity jumps
        self.create_timer(0.05, self._log)

        self.get_logger().info(f'Recording velocities to {output_file}')

    def _cmd_cb(self, msg: Twist):
        self.cmd_linear = msg.linear.x
        self.cmd_angular = msg.angular.z

    def _odom_cb(self, msg: Odometry):
        self.actual_linear = msg.twist.twist.linear.x
        self.actual_angular = msg.twist.twist.angular.z

    def _log(self):
        t = (self.get_clock().now() - self._start_time).nanoseconds / 1e9
        self._writer.writerow([
            f'{t:.4f}',
            f'{self.cmd_linear:.4f}',  f'{self.cmd_angular:.4f}',
            f'{self.actual_linear:.4f}', f'{self.actual_angular:.4f}',
            f'{self.cmd_linear - self.actual_linear:.4f}',
            f'{self.cmd_angular - self.actual_angular:.4f}',
        ])

    def destroy_node(self):
        self._file.flush()
        self._file.close()
        self.get_logger().info('Velocity log saved.')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VelocityRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
