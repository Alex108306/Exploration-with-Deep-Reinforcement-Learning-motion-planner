import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
import matplotlib.pyplot as plt

class LidarReader(Node):
    """
    A class to read lidar data and convert it to a numpy array.
    """
    def __init__(self):
        super().__init__('lidar_reader')
        self.lidar_subscriber = self.create_subscription(LaserScan, '/turtlebot/scan', self.lidar_callback, 10)
        self.lidar_data = None        
        
    # def lidar_callback(self, msg):
    #     """
    #     Callback function to process incoming lidar data.
    #     """
    #     # Extract lidar data
    #     ranges = np.array(msg.ranges)
    #     angles = np.linspace(msg.angle_min, msg.angle_max, len(ranges))

    #     # Number of infinite values in the ranges
    #     num_infinite = np.sum(np.isinf(ranges))
    #     self.get_logger().info(f"Number of infinite values in ranges: {num_infinite}")

    def lidar_callback(self, msg):
        """
        Callback function to process incoming lidar data.
        """
        # Extract lidar data
        ranges = np.array(msg.ranges)
        angles = np.linspace(msg.angle_min, msg.angle_max, len(ranges))

        # Check if any ranges has value smaller than 0.2
        if np.any(ranges < 0.2):
            self.get_logger().warning("Warning: Detected range value smaller than 0.2 meters!")
        
        # Find infinite values
        infinite_mask = np.isinf(ranges)
        infinite_angles = angles[infinite_mask]
        infinite_indices = np.where(infinite_mask)[0]
        
        # Convert angles to degrees for easier reading
        angles_deg = np.degrees(angles)
        infinite_angles_deg = np.degrees(infinite_angles)
        
        # Number of infinite values
        num_infinite = np.sum(infinite_mask)
        self.get_logger().info(f"Number of infinite values: {num_infinite}")
        if num_infinite > 0:
            self.get_logger().info(f"Infinite at angles (deg): {infinite_angles_deg}")
            self.get_logger().info(f"Infinite at indices: {infinite_indices}")
        
        # Plot to visualize infinite positions
        plt.figure(figsize=(12, 6))
        
        # Plot all ranges (finite ones)
        finite_mask = ~infinite_mask
        plt.scatter(angles_deg[finite_mask], ranges[finite_mask], c='blue', s=1, label='Finite ranges')
        
        # Highlight infinite positions
        if num_infinite > 0:
            plt.scatter(infinite_angles_deg, np.full_like(infinite_angles_deg, np.max(ranges[finite_mask]) * 1.1), 
                       c='red', s=50, marker='x', label='Infinite ranges')
        
        plt.xlabel('Angle (degrees)')
        plt.ylabel('Range (m)')
        plt.title('Lidar Ranges with Infinite Values Highlighted')
        plt.legend()
        plt.grid(True)
        plt.show()
    
            
    
def main(args=None):
    rclpy.init(args=args)
    lidar_reader = LidarReader()
    rclpy.spin(lidar_reader)
    lidar_reader.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()