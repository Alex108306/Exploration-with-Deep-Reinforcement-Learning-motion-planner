import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import JointState, Imu, LaserScan
from geometry_msgs.msg import PoseStamped, Twist, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, Float64MultiArray
from std_srvs.srv import SetBool

import numpy as np
from tf2_ros import TransformBroadcaster
from online_motion_planning.RRT_star_algorithm import RRT_Star, fill_path, convert_to_path_index
from online_motion_planning.Point import Point

from stable_baselines3.common.torch_layers import BaseFeaturesExtractor
from stable_baselines3 import SAC

import gymnasium as gym

import torch

from PIL import Image

from math import atan2
import math
import os

MODEL_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "..", "Models", "sac_turtlebot2_real_robot_ver_9.zip",
)

# C-like mode "defines" (toggle here, not via ROS args):
# - Set exactly one mode to True.
ML_NAV = True
SIMPLE_NAV = False

if ML_NAV == SIMPLE_NAV:
    raise RuntimeError("Exactly one of ML_NAV or SIMPLE_NAV must be True.")

def quaternion_to_yaw(q):
    """Extract yaw (theta) from geometry_msgs quaternion (x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return atan2(siny_cosp, cosy_cosp)

def wrap_to_pi(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi

def fit_line(point1: np.ndarray, point2: np.ndarray) -> tuple:
        """
        Fit a line between two points

        Args:
            point1, point2: Two points to fit a line between in 2D Catersian coordinate (x,y)
        
        Return:
            Line parameters (a, b, c) for the line equation ax + by + c = 0
        """
            
        a = (point2[1] - point1[1])
        b = (point1[0] - point2[0])
        c = (point1[1] * point2[0] - point1[0] * point2[1])
        
        return a, b, c
    
def distance_from_line(point: np.ndarray, line_params: tuple) -> float:
    """
    Calculate the distance from a point to a line
    
    Args:
        point: A point in 2D Catersian coordinate (x, y)
        line_params: Line parameters (a, b, c) for the line equation ax + by + c = 0
    
    Return:
        Distance from the point to the line
    """
    a, b, c = line_params
    distance = abs(a * point[0] + b * point[1] + c) / math.sqrt(a**2 + b**2)
    return distance
def angle_between_line_and_robot(start_path: np.ndarray, end_path: np.ndarray, robot_yaw: float) -> float:
    """
    Calculate the angle between the line and the robot's heading direction
    Args:
        pos_robot: Robot's position in 2D Catersian coordinate (x, y)
        start_path, end_path: Two points defining the line in 2D Catersian coordinate (x, y)
        robot_yaw: Robot's heading direction in radians
    
    Return:
        Angle between the line and the robot's heading direction in radians, normalized to [-pi, pi]
    """
    
    # Calculate line vector from start to end
    line_vector = np.array([end_path[0] - start_path[0], end_path[1] - start_path[1]])
    angle_diff = math.atan2(line_vector[1], line_vector[0]) - robot_yaw
    angle_diff = wrap_to_pi(angle_diff) # Normalize to [-pi, pi]
    
    return angle_diff

def distance_and_angle_to_path_line(robot_pose, robot_yaw, start_path, end_path):
    # Get current position of the robot
    pos = robot_pose
    yaw = wrap_to_pi(robot_yaw)
    # Fit a line between the start and end of the path
    line_params = fit_line(start_path, end_path)
    # Calculate distance from the robot to the line
    distance = distance_from_line(pos, line_params)
    # Calculate the angle from the robot to the line
    angle = angle_between_line_and_robot(start_path, end_path, yaw)
    return distance, angle

class LidarFeatureExtractor(BaseFeaturesExtractor):
    def __init__(self, observation_space: gym.spaces.Dict):
        state_dim = observation_space.spaces["state"].shape[0]
        lidar_dim = observation_space.spaces["lidar"].shape[0]
        feat_lidar = 64
        super().__init__(observation_space, features_dim=feat_lidar + state_dim)
        self.lidar_net = torch.nn.Sequential(
            # 2 channels Lidar value and validity mask
            torch.nn.Conv1d(2, 32, kernel_size=7, stride=3),
            torch.nn.ReLU(),
            torch.nn.Conv1d(32, 64, kernel_size=5, stride=3),
            torch.nn.ReLU(),
            torch.nn.Conv1d(64, 128, kernel_size=5, stride=3),
            torch.nn.ReLU(),
            torch.nn.AdaptiveMaxPool1d(1),
            torch.nn.Flatten(),
            torch.nn.Linear(128, feat_lidar),
            torch.nn.ReLU(),
        )
    
    def forward(self, observations):
        state = observations['state']
        lidar = observations['lidar']
        valid = (lidar >= 0).float()                            # 1 where valid, 0 where unknown
        lidar_clean = torch.clamp(lidar, min=0.0)               # replace -1 with 0, keep valid values
        x = torch.stack([lidar_clean, valid], dim=1)            # (B, 2, 1080)
        lidar_feat = self.lidar_net(x)
        return torch.cat([state, lidar_feat], dim=1)

class MotionPlanningNode(Node):
    def __init__(self):
        super().__init__('motion_planning')

        self.declare_parameter('mode', 'sim')
        self.mode = self.get_parameter('mode').get_parameter_value().string_value

        # Defining node publisher and subcriber
        self.odom_sub = self.create_subscription(Odometry, "/turtlebot/odom", self.odom_callback, 10)
        self.imu_sub = self.create_subscription(Imu, "/turtlebot/imu", self.imu_callback, 10)
        self.lidar_sub = self.create_subscription(LaserScan, "/turtlebot/scan", self.lidar_receive, 10)
        self.path_pub = self.create_subscription(Path, "/planned_path", self.path_receive, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.vel_pub = self.create_publisher(Twist, "/turtlebot/cmd_vel", 10)
        self.start_spin_pub = self.create_publisher(String, "/start_spin_up", 10)
        self.goal_feedback_pub = self.create_publisher(String, "/goal_feedback", 10)
        self.pause_server = self.create_service(SetBool, "/controller/set_paused", self.pause_callback)
        self.create_timer(0.05, self.controller_func)

        # Fall arm in simulation
        if self.mode == 'sim':
            self.arm_controller_pub = self.create_publisher(
                Float64MultiArray,
                '/turtlebot/swiftpro/joint_velocity_controller/command',
                10,
            )

        # Initialize robot radius
        self.robot_radius = 0.15
        self.max_linear_velocity = 0.25
        self.max_angular_velocity = 0.7
        self.max_lidar_range = 10.0
        self.kv = 0.5
        self.kw = 0.5
        self.goal_reached_distance_m = 0.25

        # Initialize robot pose and goal pose
        self.robot_pose = None
        self.robot_yaw = None 
        self.goal_pose = None
        self.active_path_token = None

        # Path variable
        self.path = None
        self.path_index = 0

        # Initizalize control motion variable
        self.robot_vel = Twist()
        self.look_forward = 0.2

        # Load SAC model only when ML navigation mode is enabled.
        self.model = None
        if ML_NAV:
            self.model = SAC.load(
                MODEL_PATH,
                custom_objects={"features_extractor_class": LidarFeatureExtractor},
            )
        self.lidar_ranges = None
        self.last_action = np.array([0.0, 0.0])
        self.robot_vel_obs = np.array([0.0, 0.0])
        self.robot_ang_velocity_obs = 0.0

        # Initialize waypoint
        self.current_waypoint = None
        self.next_waypoint = None

        # Time
        self.prev_time = self.get_clock().now()

        # Pause flag
        self.is_paused = False

        # Moving average filter for velocity
        self.vel_buffer_size = 7
        self.linear_vel_buffer = np.zeros(self.vel_buffer_size)
        self.angular_vel_buffer = np.zeros(self.vel_buffer_size)
        self.vel_buffer_index = 0

        # One-time startup spin before frontier exploration starts (both sim and real).
        self.startup_spin_enabled = True
        self.startup_spin_done = not self.startup_spin_enabled
        self.startup_spin_target_rad = 2.0 * math.pi
        self.startup_spin_angular_speed = 0.6
        self.startup_spin_accum_rad = 0.0
        self.startup_spin_last_yaw = None
        self.startup_spin_announced = False
        self.startup_spin_completed_announced = False
        self.startup_spin_feedback_sent = False
        self.debug_control_log_counter = 0
        self.control_state = "INIT"
        self.state_log_counter = 0
        self.state_heartbeat_period = 40  # 40 * 0.05s = 2s

        if ML_NAV:
            self.get_logger().info(
                f"\033[92m[NAV_MODE] ML_NAV enabled. Model loaded from: {MODEL_PATH}\033[0m"
            )
        else:
            self.get_logger().info("\033[92m[NAV_MODE] SIMPLE_NAV enabled.\033[0m")
    
    def publish_goal_feedback(self, feedback: str):
        msg = String()
        msg.data = feedback
        self.goal_feedback_pub.publish(msg)

    def publish_start_spin_flag(self, flag: str):
        msg = String()
        msg.data = flag
        self.start_spin_pub.publish(msg)
    
    def odom_callback(self, msg):
        if self.mode == "sim":
            arm_control = Float64MultiArray()
            arm_control.data = [0.0, 0.0, -1.0, 0.0]
            self.arm_controller_pub.publish(arm_control)

        self.robot_pose = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y])
        self.robot_yaw = wrap_to_pi(quaternion_to_yaw(msg.pose.pose.orientation))
        self.robot_vel_obs = np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z])

        if not self.startup_spin_done:
            yaw = quaternion_to_yaw(msg.pose.pose.orientation)
            if self.startup_spin_last_yaw is None:
                self.startup_spin_last_yaw = yaw
                return
            dyaw = wrap_to_pi(yaw - self.startup_spin_last_yaw)
            self.startup_spin_accum_rad += abs(dyaw)
            self.startup_spin_last_yaw = yaw
            if self.startup_spin_accum_rad >= self.startup_spin_target_rad:
                self.startup_spin_done = True
    
    def imu_callback(self, msg):
        self.robot_ang_velocity_obs = msg.angular_velocity.z
    
    def lidar_receive(self, msg):
        self.lidar_ranges = np.array(msg.ranges)
        lidar_scan = np.array(msg.ranges)
        lidar_scan[lidar_scan == np.inf] = -self.max_lidar_range
        lidar_scan[lidar_scan > self.max_lidar_range] = self.max_lidar_range
        lidar_scan[lidar_scan < 0.2] = -self.max_lidar_range
        lidar_scan = lidar_scan / self.max_lidar_range
        self.lidar_ranges = lidar_scan
    
    def path_receive(self, msg):
        path = msg
        self.path = np.array([[pose.pose.position.x, pose.pose.position.y] for pose in path.poses])
        self.active_path_token = (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))
        self.path_index = 0
        if self.robot_pose is not None:
            self.current_waypoint = np.array([self.robot_pose[0], self.robot_pose[1]])
        elif len(self.path) > 0:
            self.current_waypoint = np.array([self.path[0][0], self.path[0][1]])

    def publish_goal_reached_feedback(self):
        msg = String()
        if self.active_path_token is not None:
            msg.data = "goal_reached|%d|%d" % (
                self.active_path_token[0],
                self.active_path_token[1],
            )
        else:
            msg.data = "goal_reached"
        self.goal_feedback_pub.publish(msg)

    def update_control_state(self, new_state):
        if self.control_state != new_state:
            self.control_state = new_state
            self.state_log_counter = 0
            self.get_logger().info(f"Controller state: {new_state}")
            return

        self.state_log_counter += 1
        if self.state_log_counter % self.state_heartbeat_period == 0:
            self.get_logger().info(f"Controller state: {new_state}")
    
    def pause_callback(self, request, response):
        self.is_paused = request.data
        response.success = True
        response.message = "Controller paused" if self.is_paused else "Controller resumed"
        return response
    
    def controller_func(self):

        if not self.startup_spin_done:
            if not self.startup_spin_announced:
                self.startup_spin_announced = True
                self.get_logger().info("Performing one-time 360 startup spin before exploration.")
            self.robot_vel.linear.x = 0.0
            self.robot_vel.angular.z = self.startup_spin_angular_speed
            self.vel_pub.publish(self.robot_vel)

        if self.startup_spin_done and not self.startup_spin_completed_announced:
            self.startup_spin_completed_announced = True
            self.robot_vel.linear.x = 0.0
            self.robot_vel.angular.z = 0.0
            self.vel_pub.publish(self.robot_vel)
            self.get_logger().info("Startup spin completed. Starting exploration control.")
            if not self.startup_spin_feedback_sent:
                self.publish_goal_feedback("startup_spin_done")
                self.publish_start_spin_flag("done")
                self.startup_spin_feedback_sent = True
        
        if self.is_paused:
            self.update_control_state("PAUSED")
            self.path_index = 0
            self.path = None
            self.current_waypoint = None
            self.next_waypoint = None
            self.robot_vel.linear.x = 0.0
            self.robot_vel.angular.z = 0.0
            self.vel_pub.publish(self.robot_vel)
            return
        elif self.path is None or self.robot_pose is None:
            self.update_control_state("IDLE")
            return
        else:
            self.update_control_state("RUNNING")
            x, y = self.robot_pose[0], self.robot_pose[1]
            x_g, y_g = self.path[-1][0], self.path[-1][1]
            if self.path_index == len(self.path) - 1:
                self.next_waypoint = np.array([x_g, y_g])
            else:
                if np.linalg.norm([self.path[self.path_index][0] - x,
                                   self.path[self.path_index][1] - y]) < self.look_forward:
                    self.current_waypoint = np.array([self.path[self.path_index][0], self.path[self.path_index][1]])
                    self.path_index += 1
                self.next_waypoint = np.array([self.path[self.path_index][0], self.path[self.path_index][1]])

            if self.current_waypoint is None:
                self.current_waypoint = np.array([x, y])

            theta = self.robot_yaw
            x_g_r = x_g - x
            y_g_r = y_g - y

            if np.linalg.norm([x_g_r, y_g_r]) < self.goal_reached_distance_m:
                self.goal_pose = None
                self.path_index = 0
                self.path = None
                self.robot_vel.linear.x = 0.0
                self.robot_vel.angular.z = 0.0
                self.vel_pub.publish(self.robot_vel)
                self.publish_goal_reached_feedback()
                self.active_path_token = None
                self.get_logger().info('Goal reached!')
                return
            
            inc_x = self.next_waypoint[0] - x
            inc_y = self.next_waypoint[1] - y
            dist = np.sqrt(inc_x**2 + inc_y**2)
            desired_yaw = math.atan2(inc_y, inc_x)
            dist_to_path, angle_to_path = distance_and_angle_to_path_line(np.array([x, y]), theta, self.current_waypoint, self.next_waypoint)
            state = np.concatenate([
                np.array([inc_x/8.0, inc_y/8.0]),
                np.array([wrap_to_pi(desired_yaw - theta)/math.pi]),
                np.array([dist_to_path / 3.0]),
                np.array([wrap_to_pi(angle_to_path)/math.pi]),
                np.array([self.robot_vel_obs[0] / self.max_linear_velocity, self.robot_ang_velocity_obs / self.max_angular_velocity]),
                np.array([self.last_action[0] / self.max_linear_velocity, self.last_action[1] / self.max_angular_velocity])
            ])
            obs = {
                'state': state,
                'lidar': self.lidar_ranges
            }
            if ML_NAV:
                velocity = self.model.predict(obs, deterministic=True)[0]

                if self.mode == "real":
                    # Real-robot tuning from the original commented working section:
                    # add small action bias, then smooth commands with moving average.
                    linear_velocity = (
                        float(np.clip(velocity[0], -1.0, 1.0)) * self.max_linear_velocity
                        + np.sign(velocity[0]) * 0.005
                    )
                    angular_velocity = (
                        float(np.clip(velocity[1], -1.0, 1.0)) * self.max_angular_velocity
                        + np.sign(velocity[1]) * 0.45
                    )

                    self.linear_vel_buffer[self.vel_buffer_index] = linear_velocity
                    self.angular_vel_buffer[self.vel_buffer_index] = angular_velocity
                    self.vel_buffer_index = (self.vel_buffer_index + 1) % self.vel_buffer_size

                    linear_velocity_avg = np.mean(self.linear_vel_buffer)
                    angular_velocity_avg = np.mean(self.angular_vel_buffer)

                    self.robot_vel.linear.x = float(linear_velocity_avg)
                    self.robot_vel.angular.z = float(angular_velocity_avg)
                    # Keep state consistent with original intent: remove bias in stored last action.
                    self.last_action[0] = linear_velocity_avg - np.sign(linear_velocity_avg) * 0.005
                    self.last_action[1] = angular_velocity_avg - np.sign(angular_velocity_avg) * 0.4
                else:
                    linear_velocity = float(np.clip(velocity[0], -1.0, 1.0)) * self.max_linear_velocity
                    angular_velocity = float(np.clip(velocity[1], -1.0, 1.0)) * self.max_angular_velocity
                    self.robot_vel.linear.x = linear_velocity
                    self.robot_vel.angular.z = angular_velocity
                    self.last_action[0] = linear_velocity
                    self.last_action[1] = angular_velocity

                self.debug_control_log_counter += 1
                if self.debug_control_log_counter % 20 == 0:
                    self.get_logger().info(
                        "\033[92m[ML_NAV] action=[%.3f, %.3f], cmd_vel=[%.3f, %.3f]\033[0m"
                        % (
                            float(velocity[0]),
                            float(velocity[1]),
                            self.robot_vel.linear.x,
                            self.robot_vel.angular.z,
                        )
                    )
            else:
                angle_diff = desired_yaw - theta
                angle_diff = wrap_to_pi(angle_diff) # Normalize to [-pi, pi]
                angle_diff = math.atan2(math.sin(angle_diff), math.cos(angle_diff))
                w = min(self.kw * angle_diff, self.max_angular_velocity)

                # Only move forward if we are roughly facing the right way
                if abs(angle_diff) <= 0.3:
                    v = min(self.kv * dist, self.max_linear_velocity)
                else:
                    v = 0.0 # Pivot in place

                self.robot_vel.linear.x = float(v)
                self.robot_vel.angular.z = float(w)

            self.vel_pub.publish(self.robot_vel)

    
def main(args=None):
    rclpy.init(args=args)

    motion_planning_node = MotionPlanningNode()

    rclpy.spin(motion_planning_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    motion_planning_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()