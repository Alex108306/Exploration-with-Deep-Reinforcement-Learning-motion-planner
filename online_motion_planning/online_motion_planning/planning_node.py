import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import JointState, Imu, LaserScan
from geometry_msgs.msg import PoseStamped, Twist, TransformStamped, Point as GeometryPoint
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Float64MultiArray, String

import numpy as np
from tf2_ros import TransformBroadcaster
from online_motion_planning.RRT_star_algorithm import RRT_Star, fill_path, convert_to_path_index
from online_motion_planning.Point import Point

from math import atan2
import math

from PIL import Image, ImageDraw

import csv
from pathlib import Path as FsPath
from std_srvs.srv import SetBool

def quaternion_to_yaw(q):
    """Extract yaw (theta) from geometry_msgs quaternion (x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return atan2(siny_cosp, cosy_cosp)

def wrap_to_pi(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi

class PlanningNode(Node):

    def __init__(self):
        super().__init__('planning_node')

        self.declare_parameter('mode', 'sim')
        self.mode = self.get_parameter('mode').get_parameter_value().string_value

        # Defining node publisher and subcriber
        self.odom_sub = self.create_subscription(Odometry, "/turtlebot/odom", self.odom_callback, 10)
        self.grid_map_sub = self.create_subscription(OccupancyGrid, "/projected_map", self.grid_map_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)
        self.start_spin_sub = self.create_subscription(String, "/start_spin_up", self.spin_up_callback, 10)
        self.goal_feedback_pub = self.create_publisher(String, "/goal_feedback", 10)
        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        self.pause_client = self.create_client(SetBool, "/controller/set_paused")

        # Publishers
        self.marker_pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.inflated_map_pub = self.create_publisher(OccupancyGrid, "/inflated_map", 10)
        self.create_timer(1.0, self.replanning_func)

        # Initialize map variable
        self.grid_map = None
        self.inflated_grid_map = None
        self.resolution_map = None
        self.width_map, self.height_map = None, None
        self.origin_map = None
        self.robot_radius = 0.2 # 20 cm radius for turtlebot3 burger

        # Initialize robot pose and goal pose
        self.robot_pose = None
        self.goal_pose = None
        self.active_goal_stamp = None

        # Initialize RRT* parameters
        self.K = 20000
        self.delta_q = 5
        self.p = 0.2
        self.max_range = 20
        self.rrt_start_seed_search_radius_cells = 16 if self.mode == "real" else 4
        # Near-start collision relaxation radius:
        # avoid immediate replanning loops caused by tiny inflated occupancy artifacts
        # around the robot's current cell.
        self.start_collision_relax_radius_cells = 3

        # Path variable
        self.path = None
        self.path_index = 0

        # Start spin up flag
        self.spin_up_flag = None
    
    def _grid_to_world_point(self, grid_x, grid_y):
        p = GeometryPoint()
        p.x = float(grid_x) * self.resolution_map + self.origin_map.position.x
        p.y = float(grid_y) * self.resolution_map + self.origin_map.position.y
        p.z = 0.05
        return p

    def publish_rrt_visualization(self, G_vertex, G_edge):
        if (
            self.path is None
            or self.resolution_map is None
            or self.origin_map is None
        ):
            return

        frame_id = "odom" if self.mode == "real" else "world_enu"
        stamp = self.get_clock().now().to_msg()
        marker_array = MarkerArray()

        # Clear previous markers so old trees/paths don't linger in RViz.
        clear_marker = Marker()
        clear_marker.header.frame_id = frame_id
        clear_marker.header.stamp = stamp
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)

        # RRT tree edges as a single LINE_LIST (each pair of points = one edge).
        tree_marker = Marker()
        tree_marker.header.frame_id = frame_id
        tree_marker.header.stamp = stamp
        tree_marker.ns = "rrt_tree"
        tree_marker.id = 0
        tree_marker.type = Marker.LINE_LIST
        tree_marker.action = Marker.ADD
        tree_marker.scale.x = 0.02
        tree_marker.color.r = 0.3
        tree_marker.color.g = 0.6
        tree_marker.color.b = 1.0
        tree_marker.color.a = 0.6
        tree_marker.pose.orientation.w = 1.0
        for parent_id, child_id in G_edge:
            if parent_id is None or parent_id >= len(G_vertex) or child_id >= len(G_vertex):
                continue
            parent = G_vertex[parent_id]
            child = G_vertex[child_id]
            tree_marker.points.append(self._grid_to_world_point(parent.x, parent.y))
            tree_marker.points.append(self._grid_to_world_point(child.x, child.y))
        marker_array.markers.append(tree_marker)

        # Smoothed path as a series of CYLINDER tubes (one per segment).
        tube_diameter = 0.06
        world_path = [
            self._grid_to_world_point(gx, gy)
            for gx, gy in zip(self.path[0], self.path[1])
        ]
        for i in range(len(world_path) - 1):
            p1, p2 = world_path[i], world_path[i + 1]
            dx, dy = p2.x - p1.x, p2.y - p1.y
            length = math.sqrt(dx * dx + dy * dy)
            if length < 1e-6:
                continue
            seg = Marker()
            seg.header.frame_id = frame_id
            seg.header.stamp = stamp
            seg.ns = "rrt_path"
            seg.id = i
            seg.type = Marker.CYLINDER
            seg.action = Marker.ADD
            seg.scale.x = tube_diameter
            seg.scale.y = tube_diameter
            seg.scale.z = length
            seg.color.r = 1.0
            seg.color.g = 0.0
            seg.color.b = 0.0
            seg.color.a = 1.0
            seg.pose.position.x = (p1.x + p2.x) / 2.0
            seg.pose.position.y = (p1.y + p2.y) / 2.0
            seg.pose.position.z = 0.0
            # Rotate cylinder's local +Z to align with the segment direction.
            # Axis = Z x dir_unit = (-dy/L, dx/L, 0); angle = 90 deg.
            half_angle = math.pi / 4.0
            sin_h = math.sin(half_angle)
            seg.pose.orientation.x = sin_h * (-dy / length)
            seg.pose.orientation.y = sin_h * (dx / length)
            seg.pose.orientation.z = 0.0
            seg.pose.orientation.w = math.cos(half_angle)
            marker_array.markers.append(seg)

        # Waypoints as a SPHERE_LIST sitting on top of the path line.
        waypoint_marker = Marker()
        waypoint_marker.header.frame_id = frame_id
        waypoint_marker.header.stamp = stamp
        waypoint_marker.ns = "rrt_waypoints"
        waypoint_marker.id = 2
        waypoint_marker.type = Marker.SPHERE_LIST
        waypoint_marker.action = Marker.ADD
        waypoint_marker.scale.x = 0.12
        waypoint_marker.scale.y = 0.12
        waypoint_marker.scale.z = 0.12
        waypoint_marker.color.r = 0.0
        waypoint_marker.color.g = 1.0
        waypoint_marker.color.b = 0.0
        waypoint_marker.color.a = 1.0
        waypoint_marker.pose.orientation.w = 1.0
        for grid_x, grid_y in zip(self.path[0], self.path[1]):
            waypoint_marker.points.append(self._grid_to_world_point(grid_x, grid_y))
        marker_array.markers.append(waypoint_marker)

        self.marker_pub.publish(marker_array)

    def save_debug_outputs(self):
        if (
            self.inflated_grid_map is None
            or self.path is None
            or self.robot_pose is None
            or self.goal_pose is None
        ):
            return

        try:
            inflated_grid_map = self.inflated_grid_map.copy().T

            output_dir = FsPath.home() / ".ros" / "online_motion_planning_debug_outputs"
            output_dir.mkdir(parents=True, exist_ok=True)

            # 1. Save the exact inflated grid for numeric inspection
            np.save(output_dir / "inflated_grid.npy", inflated_grid_map)
            np.savetxt(
                output_dir / "inflated_grid.csv",
                inflated_grid_map.astype(int),
                fmt="%d",
                delimiter=",",
            )

            # 2. Save the waypoints in both grid and world coordinates
            with open(output_dir / "path_waypoints.csv", "w", newline="") as csv_file:
                writer = csv.writer(csv_file)
                writer.writerow(["id", "grid_x", "grid_y", "world_x", "world_y"])

                for idx, (grid_x, grid_y) in enumerate(zip(self.path[0], self.path[1])):
                    world_x = grid_x * self.resolution_map + self.origin_map.position.x
                    world_y = grid_y * self.resolution_map + self.origin_map.position.y
                    writer.writerow([idx, grid_x, grid_y, world_x, world_y])

            # 3. Save an image overlay of map + start + goal + path
            # Transpose only for visualization so image axes are (x, y)
            grid_vis = inflated_grid_map
            img = np.where(grid_vis > 0.5, 0, 255).astype(np.uint8)
            image = Image.fromarray(img, mode="L").convert("RGB")
            draw = ImageDraw.Draw(image)

            start_x, start_y = self.to_index(
                self.robot_pose.pose.pose.position.x,
                self.robot_pose.pose.pose.position.y,
            )
            goal_x, goal_y = self.to_index(
                self.goal_pose.position.x,
                self.goal_pose.position.y,
            )

            radius = 3
            draw.ellipse(
                (start_x - radius, start_y - radius, start_x + radius, start_y + radius),
                fill=(0, 255, 0),
            )
            draw.ellipse(
                (goal_x - radius, goal_y - radius, goal_x + radius, goal_y + radius),
                fill=(255, 0, 0),
            )

            path_pixels = [(int(x), int(y)) for x, y in zip(self.path[0], self.path[1])]
            if len(path_pixels) > 1:
                draw.line(path_pixels, fill=(0, 0, 255), width=1)

            image.save(output_dir / "inflated_grid_with_path.png")

            self.get_logger().info(f"Saved debug outputs in: {output_dir}")
        except Exception as exc:
            self.get_logger().warn(f"Skipping debug output save due to error: {exc}")

    def to_index(self, x, y):
        x = int((x - self.origin_map.position.x) / self.resolution_map)
        y = int((y - self.origin_map.position.y) / self.resolution_map)
        return x, y

    def is_valid(self, x, y):
        cell_x, cell_y = self.to_index(x, y)
        if self.inflated_grid_map is None:
            return False

        # Keep goal validity check in the same grid convention used by planner/RRT.
        planner_grid = self.inflated_grid_map.T if self.mode == "real" else self.inflated_grid_map

        if (
            cell_x < 0
            or cell_y < 0
            or cell_x >= planner_grid.shape[0]
            or cell_y >= planner_grid.shape[1]
        ):
            return False

        return planner_grid[cell_x, cell_y] <= 0.5
    
    def publish_goal_feedback(self, feedback: str):
        msg = String()
        if self.active_goal_stamp is not None:
            msg.data = f"{feedback}|{self.active_goal_stamp.sec}|{self.active_goal_stamp.nanosec}"
        else:
            msg.data = feedback
        self.goal_feedback_pub.publish(msg)
    
    def find_nearest_rrt_start_seed(self, start_cell, planner_grid):
        sx, sy = int(start_cell[0]), int(start_cell[1])
        width = planner_grid.shape[0]
        height = planner_grid.shape[1]

        def in_bounds(x, y):
            return 0 <= x < width and 0 <= y < height

        def is_free(x, y):
            # planner_grid is binary-like inflated grid (0 free, 1 occupied).
            return planner_grid[x, y] <= 0

        if not in_bounds(sx, sy):
            return None
        if is_free(sx, sy):
            return (sx, sy)

        max_radius = self.rrt_start_seed_search_radius_cells
        for radius in range(1, max_radius + 1):
            best_cell = None
            best_dist_sq = float("inf")
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if max(abs(dx), abs(dy)) != radius:
                        continue
                    nx, ny = sx + dx, sy + dy
                    if not in_bounds(nx, ny):
                        continue
                    if not is_free(nx, ny):
                        continue
                    dist_sq = dx * dx + dy * dy
                    if dist_sq < best_dist_sq:
                        best_dist_sq = dist_sq
                        best_cell = (nx, ny)
            if best_cell is not None:
                return best_cell

        return None
    
    def spin_up_callback(self, msg):
        new_flag = msg.data.strip().lower()
        just_became_done = (self.spin_up_flag != "done") and (new_flag == "done")
        self.spin_up_flag = new_flag

        if (
            just_became_done
            and self.goal_pose is not None
            and self.grid_map is not None
            and self.robot_pose is not None
            and self.path is None
        ):
            self.get_logger().info("Spin-up just finished; running planning for pending goal.")
            self.planning()

    def odom_callback(self, msg):
        self.robot_pose = msg
    
    def grid_map_callback(self, msg):
        self.grid_map = msg.data
        self.resolution_map = msg.info.resolution
        self.width_map = msg.info.width
        self.height_map = msg.info.height
        self.origin_map = msg.info.origin

        self.grid_map = np.array(self.grid_map).reshape(self.width_map, self.height_map)/100.0
        self.grid_map = np.where(self.grid_map > 0.5, 1.0, np.where(self.grid_map <= 0.5, 0.0, self.grid_map))

        # Inflate the obstacles in the grid map
        inflation_radius = int(self.robot_radius / self.resolution_map)
        inflated_grid_map = np.copy(self.grid_map)
        for i in range(self.width_map):
            for j in range(self.height_map):
                if self.grid_map[i, j] == 1.0:
                    x_min = max(0, i - inflation_radius)
                    x_max = min(self.width_map, i + inflation_radius + 1)
                    y_min = max(0, j - inflation_radius)
                    y_max = min(self.height_map, j + inflation_radius + 1)
                    inflated_grid_map[x_min:x_max, y_min:y_max] = 1.0

        self.inflated_grid_map = inflated_grid_map.copy()
        
        inflated_map_msg = OccupancyGrid()
        if self.mode == "real":
            inflated_map_msg.header.frame_id = "odom"
        else:
            inflated_map_msg.header.frame_id = "world_ned"
        inflated_map_msg.info.resolution = self.resolution_map
        inflated_map_msg.info.width = self.width_map
        inflated_map_msg.info.height = self.height_map
        inflated_map_msg.info.origin = self.origin_map
        inflated_map_msg.data = (self.inflated_grid_map.flatten() * 100).astype(int).tolist()
        self.inflated_map_pub.publish(inflated_map_msg)
    
    def goal_callback(self, msg):
        self.goal_pose = msg.pose
        self.active_goal_stamp = msg.header.stamp
        if self.grid_map is None or self.robot_pose is None:
            self.get_logger().info('Waiting for grid map and robot pose to be available...')
            return
        self.planning()
        
    def planning(self):
        # Spinning up first time before start planning
        if self.spin_up_flag != "done":
            self.get_logger().info("Wait for spin up flag")
            return

        if self.is_valid(self.goal_pose.position.x, self.goal_pose.position.y):   
            self.get_logger().info("Planning path ...")
            inflated_grid_map = self.inflated_grid_map.copy() # For real robot, the grid map is transposed, so we need to transpose it back for RRT* algorithm
            if self.mode == "real":
                inflated_grid_map = inflated_grid_map.T
            path_msg = Path()
            robot_pose = self.to_index(self.robot_pose.pose.pose.position.x, self.robot_pose.pose.pose.position.y)
            goal_pose = self.to_index(self.goal_pose.position.x, self.goal_pose.position.y)

            start_seed = self.find_nearest_rrt_start_seed(robot_pose, inflated_grid_map)
            if start_seed is None:
                self.publish_goal_feedback("start_invalid")
                self.get_logger().warn(
                    "RRT start cell is blocked and no nearby free seed was found."
                )
                return False
            if start_seed != (int(robot_pose[0]), int(robot_pose[1])):
                self.get_logger().warn(
                    "RRT start cell is non-traversable; using nearby free seed %s."
                    % (str(start_seed),)
                )
            
            start = Point(start_seed[0], start_seed[1])
            goal = Point(goal_pose[0], goal_pose[1])

            rrt_star = RRT_Star(
                grid_map=inflated_grid_map,
                K=self.K,
                delta_q=self.delta_q,
                p=self.p,
                max_distance=self.max_range,
                q_start=start,
                q_goal=goal,
                relaxed_start_cell=start_seed,
                start_collision_relax_radius_cells=self.start_collision_relax_radius_cells,
            )
            _, path_converge, edge_goal = rrt_star.run_RRT_Star()
            self.get_logger().info("Complete Planning")
            if len(edge_goal) == 0:
                self.get_logger().info("No path found")
                self.publish_goal_feedback("no_path")
                return
            _, _, path = fill_path(path_converge[0], path_converge[1], edge_goal)
            path_smoothed = rrt_star.smoothing_function(path, path_converge[0])
            self.path = convert_to_path_index(path_converge[0], path_converge[1], path_smoothed)
            for i in range(len(self.path[0])):
                pose_stamped = PoseStamped()
                pose_stamped.pose.position.x = self.path[0][i] * self.resolution_map + self.origin_map.position.x
                pose_stamped.pose.position.y = self.path[1][i] * self.resolution_map + self.origin_map.position.y
                pose_stamped.pose.position.z = 0.0
                pose_stamped.pose.orientation.x = 0.0
                pose_stamped.pose.orientation.y = 0.0
                pose_stamped.pose.orientation.z = 0.0
                pose_stamped.pose.orientation.w = 1.0
                path_msg.poses.append(pose_stamped)
            if self.mode == "real":
                path_msg.header.frame_id = "odom"
            else:
                path_msg.header.frame_id = "world_enu"
            if self.active_goal_stamp is not None:
                path_msg.header.stamp = self.active_goal_stamp
            else:
                path_msg.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(path_msg)
            self.publish_rrt_visualization(path_converge[0], path_converge[1])
            self.publish_goal_feedback("path_ready")
            # Receive the path, unpause the controller and save debug outputs
            req = SetBool.Request()
            req.data = False
            self.pause_client.call_async(req)
            self.save_debug_outputs()
        else:
            self.publish_goal_feedback("goal_invalid")
            self.get_logger().info("Goal is not valid")
    
    def is_free_path(self):
        if self.path is None:
            return True
        for i in range(len(self.path[0]) - 1):
            point_1 = np.array([self.path[0][i], self.path[1][i]])
            point_2 = np.array([self.path[0][i+1], self.path[1][i+1]])
            if self.is_free_segment(point_1, point_2, depth=0, max_depth=10) is False:
                return False
        point_1 = np.array([self.path[0][-2], self.path[1][-2]])
        point_2 = np.array([self.path[0][-1], self.path[1][-1]])
        if self.is_free_segment(point_1, point_2, depth=0, max_depth=10) is False:
            return False
        return True
    
    def is_free_segment(self, point_1, point_2, depth, max_depth):
        if depth >= max_depth:
            return True

        if self.point_collided(point_1):
            return False
        
        if self.point_collided(point_2):
            return False
        
        q_mid = (point_1 + point_2) / 2

        if self.point_collided(q_mid):
            return False

        left_segment_free = self.is_free_segment(point_1, q_mid, depth + 1, max_depth)
        if left_segment_free == False:
            return False
        right_segment_free = self.is_free_segment(q_mid, point_2, depth + 1, max_depth)
        return right_segment_free
    
    def point_collided(self, point):
        x = round(point[0])
        y = round(point[1])
        grid_map = self.inflated_grid_map.copy()
        if self.mode == "real":
            grid_map = grid_map.T
        width = grid_map.shape[0]
        height = grid_map.shape[1]

        def in_bounds(ix, iy):
            return 0 <= ix < width and 0 <= iy < height

        if not in_bounds(x, y):
            return True

        # Relax collision check close to the robot start region:
        # only the center cell is considered, instead of strict 2x2 compensation.
        if self.robot_pose is not None:
            robot_x, robot_y = self.to_index(
                self.robot_pose.pose.pose.position.x,
                self.robot_pose.pose.pose.position.y,
            )
            if (
                abs(x - robot_x) <= self.start_collision_relax_radius_cells
                and abs(y - robot_y) <= self.start_collision_relax_radius_cells
            ):
                return grid_map[x][y] == 1

        # Default strict check with round-up compensation.
        neighbors = [(x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1)]
        for nx, ny in neighbors:
            if not in_bounds(nx, ny):
                return True
            if grid_map[nx][ny] == 1:
                return True
        return False

    def replanning_func(self):
        if self.spin_up_flag != "done":
            return

        if (
            self.path is None
            and self.goal_pose is not None
            and self.grid_map is not None
            and self.robot_pose is not None
        ):
            self.get_logger().info("No path for pending goal; running planning.")
            self.planning()
            return

        if self.is_free_path() is True:
            return
        else:
            self.get_logger().info('Path is blocked, replanning...')
            self.path = None
            self.path_index = 0
            req = SetBool.Request()
            req.data = True
            self.pause_client.call_async(req)
            self.planning()

def main(args=None):
    rclpy.init(args=args)

    planning_node = PlanningNode()

    rclpy.spin(planning_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    planning_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()