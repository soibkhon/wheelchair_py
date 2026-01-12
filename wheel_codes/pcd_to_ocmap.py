#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose
import numpy as np
import open3d as o3d
from sensor_msgs_py import point_cloud2
import yaml
import os
import cv2

class PCDToOccupancyGrid(Node):
    def __init__(self):
        super().__init__('pcd_to_occupancy_grid')
        
        # Parameters
        self.declare_parameter('~/home/wheelchair_pc/wheelchair_ws/src/FAST_LIO/PCD/scan.pcd', '')
        self.declare_parameter('output_map_name', 'fast_lio_map')
        self.declare_parameter('resolution', 0.05)  # 5cm per pixel
        self.declare_parameter('height_threshold_min', 0.1)  # meters
        self.declare_parameter('height_threshold_max', 2.0)  # meters
        self.declare_parameter('free_threshold', 0.3)
        self.declare_parameter('occupied_threshold', 0.7)

        self.pcd_file = self.get_parameter('~/home/wheelchair_pc/wheelchair_ws/src/FAST_LIO/PCD').value
        self.output_name = self.get_parameter('output_map_name').value
        self.resolution = self.get_parameter('resolution').value
        self.height_min = self.get_parameter('height_threshold_min').value
        self.height_max = self.get_parameter('height_threshold_max').value
        self.free_thresh = self.get_parameter('free_threshold').value
        self.occupied_thresh = self.get_parameter('occupied_threshold').value
        
        # Publishers
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', 10)
        
        # Convert PCD to occupancy grid
        self.convert_pcd_to_occupancy_grid()
        
        # Timer to publish map
        self.timer = self.create_timer(1.0, self.publish_map)
        
    def convert_pcd_to_occupancy_grid(self):
        """Convert PCD file to occupancy grid"""
        if not os.path.exists(self.pcd_file):
            self.get_logger().error(f"PCD file not found: {self.pcd_file}")
            return
            
        self.get_logger().info(f"Loading PCD file: {self.pcd_file}")
        
        # Load point cloud
        pcd = o3d.io.read_point_cloud(self.pcd_file)
        points = np.asarray(pcd.points)
        
        if len(points) == 0:
            self.get_logger().error("Empty point cloud!")
            return
            
        self.get_logger().info(f"Loaded {len(points)} points")
        
        # Filter points by height (Z-axis)
        height_mask = (points[:, 2] >= self.height_min) & (points[:, 2] <= self.height_max)
        filtered_points = points[height_mask]
        
        self.get_logger().info(f"Filtered to {len(filtered_points)} points within height range")
        
        # Project to 2D (X-Y plane)
        points_2d = filtered_points[:, :2]
        
        # Calculate map bounds
        min_x, min_y = np.min(points_2d, axis=0)
        max_x, max_y = np.max(points_2d, axis=0)
        
        # Add some padding
        padding = 2.0  # meters
        min_x -= padding
        min_y -= padding
        max_x += padding
        max_y += padding
        
        # Calculate map dimensions
        width = int((max_x - min_x) / self.resolution)
        height = int((max_y - min_y) / self.resolution)
        
        self.get_logger().info(f"Map dimensions: {width}x{height}, bounds: ({min_x:.2f}, {min_y:.2f}) to ({max_x:.2f}, {max_y:.2f})")
        
        # Create occupancy grid
        occupancy_grid = np.full((height, width), -1, dtype=np.int8)  # Unknown = -1
        
        # Convert points to grid coordinates
        grid_x = ((points_2d[:, 0] - min_x) / self.resolution).astype(int)
        grid_y = ((points_2d[:, 1] - min_y) / self.resolution).astype(int)
        
        # Mark occupied cells
        valid_mask = (grid_x >= 0) & (grid_x < width) & (grid_y >= 0) & (grid_y < height)
        valid_grid_x = grid_x[valid_mask]
        valid_grid_y = grid_y[valid_mask]
        
        # Create a density map
        density_map = np.zeros((height, width), dtype=np.float32)
        
        # Count points in each cell
        for x, y in zip(valid_grid_x, valid_grid_y):
            density_map[y, x] += 1
        
        # Apply Gaussian blur to smooth the map
        density_map = cv2.GaussianBlur(density_map, (5, 5), 1.0)
        
        # Normalize density map
        if np.max(density_map) > 0:
            density_map = density_map / np.max(density_map)
        
        # Convert to occupancy values
        # High density = occupied (100), low density = free (0), medium = unknown (-1)
        occupancy_grid[density_map > self.occupied_thresh] = 100  # Occupied
        occupancy_grid[density_map < self.free_thresh] = 0        # Free
        
        # Apply morphological operations to clean up the map
        kernel = np.ones((3, 3), np.uint8)
        
        # Create binary masks
        occupied_mask = (occupancy_grid == 100).astype(np.uint8)
        free_mask = (occupancy_grid == 0).astype(np.uint8)
        
        # Clean up occupied areas
        occupied_mask = cv2.morphologyEx(occupied_mask, cv2.MORPH_CLOSE, kernel)
        occupied_mask = cv2.morphologyEx(occupied_mask, cv2.MORPH_OPEN, kernel)
        
        # Clean up free areas
        free_mask = cv2.morphologyEx(free_mask, cv2.MORPH_OPEN, kernel)
        
        # Update occupancy grid
        occupancy_grid[occupied_mask == 1] = 100
        occupancy_grid[free_mask == 1] = 0
        
        # Flip Y axis for ROS convention (origin at bottom-left)
        occupancy_grid = np.flipud(occupancy_grid)
        
        # Create OccupancyGrid message
        self.occupancy_grid_msg = OccupancyGrid()
        self.occupancy_grid_msg.header.frame_id = "map"
        self.occupancy_grid_msg.info.resolution = self.resolution
        self.occupancy_grid_msg.info.width = width
        self.occupancy_grid_msg.info.height = height
        
        # Set origin (bottom-left corner)
        self.occupancy_grid_msg.info.origin.position.x = min_x
        self.occupancy_grid_msg.info.origin.position.y = min_y
        self.occupancy_grid_msg.info.origin.position.z = 0.0
        self.occupancy_grid_msg.info.origin.orientation.w = 1.0
        
        # Convert to list for ROS message
        self.occupancy_grid_msg.data = occupancy_grid.flatten().tolist()
        
        # Save map files
        self.save_map_files(occupancy_grid, width, height, min_x, min_y)
        
        self.get_logger().info("PCD conversion completed successfully!")
        
    def save_map_files(self, occupancy_grid, width, height, origin_x, origin_y):
        """Save map as .pgm and .yaml files"""
        # Convert occupancy grid to image format
        image_data = np.zeros_like(occupancy_grid, dtype=np.uint8)
        image_data[occupancy_grid == 0] = 254      # Free space (white)
        image_data[occupancy_grid == 100] = 0      # Occupied (black)
        image_data[occupancy_grid == -1] = 205     # Unknown (gray)
        
        # Save PGM file
        pgm_filename = f"{self.output_name}.pgm"
        cv2.imwrite(pgm_filename, image_data)
        
        # Create YAML file
        yaml_content = {
            'image': pgm_filename,
            'resolution': float(self.resolution),
            'origin': [float(origin_x), float(origin_y), 0.0],
            'negate': 0,
            'occupied_thresh': float(self.occupied_thresh),
            'free_thresh': float(self.free_thresh)
        }
        
        yaml_filename = f"{self.output_name}.yaml"
        with open(yaml_filename, 'w') as yaml_file:
            yaml.dump(yaml_content, yaml_file, default_flow_style=False)
        
        self.get_logger().info(f"Map saved as {pgm_filename} and {yaml_filename}")
        
    def publish_map(self):
        """Publish the occupancy grid map"""
        if hasattr(self, 'occupancy_grid_msg'):
            self.occupancy_grid_msg.header.stamp = self.get_clock().now().to_msg()
            self.map_pub.publish(self.occupancy_grid_msg)

def main():
    rclpy.init()
    node = PCDToOccupancyGrid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()