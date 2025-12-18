import rclpy
from rclpy.node import Node
import sys
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header
from ament_index_python.packages import get_package_share_directory
import os
import numpy as np


shared_path = os.path.dirname(os.path.realpath(__file__))
sys.path.append(shared_path)

import utils

class OccupancyGridPublisher(Node):
    def __init__(self):
        super().__init__('occupancy_grid_node')
        home_path = os.path.expanduser("~")
        
        # Declare parameters with default values (optional, but good practice)
        self.declare_parameter('point_cloud_path', 'xyz.pcd')
        self.declare_parameter('elevation_thres_max', 3.0)
        self.declare_parameter('elevation_thres_min', -0.5)
        self.declare_parameter('nearest_neighbors', 30)
        self.declare_parameter('cost_thres', 0.5)
        self.declare_parameter('occupancy_topic', 'occupancy_grid')
        self.declare_parameter('image_size', 600)
        
        # Get parameter values
        self.point_cloud_path = self.get_parameter('point_cloud_path').get_parameter_value().string_value
        self.elevation_thres_max = self.get_parameter('elevation_thres_max').get_parameter_value().double_value
        self.elevation_thres_min = self.get_parameter('elevation_thres_min').get_parameter_value().double_value
        self.nearest_neighbors = self.get_parameter('nearest_neighbors').get_parameter_value().integer_value
        self.cost_thres = self.get_parameter('cost_thres').get_parameter_value().double_value
        self.occupancy_topic = self.get_parameter('occupancy_topic').get_parameter_value().string_value
        self.image_size = self.get_parameter('image_size').get_parameter_value().integer_value
        
        
        self.point_cloud_path = os.path.join(home_path, self.point_cloud_path)
        
        
        self.publisher_ = self.create_publisher(OccupancyGrid, self.occupancy_topic, 10)
        self.voxel_size = 0.1
        
        self.get_logger().info("We are processing the LiDAR point cloud, please wait for couple of minutes for the process to complete.....")
        
        cost_map, min_x, min_y = utils.cost_map(self.point_cloud_path, self.elevation_thres_min,
                                  self.elevation_thres_max, self.nearest_neighbors,
                                  self.image_size, self.voxel_size)
        
        self.occupancy_grid = np.zeros_like(cost_map, dtype=np.int8)
        occupied_indices = cost_map >= self.cost_thres
        self.occupancy_grid[occupied_indices] = 100
        
        self.msg = OccupancyGrid()
        self.msg.header = Header()
        self.msg.header.frame_id = 'map'
        self.msg.info.width = self.image_size
        self.msg.info.height = self.image_size
        self.msg.info.resolution = 0.1
        
        self.msg.info.origin.position.x = min_x
        self.msg.info.origin.position.y = min_y
        self.msg.info.origin.position.z = 0.0
        
        self.msg.data = self.occupancy_grid.flatten().tolist()
        
        timer_period = 0.1
        self.timer = self.create_timer(timer_period, self.publish_callback)
        
    
    def publish_callback(self):
        """
        Callback function that is triggered by the timer to publish a message.
        """
        
        self.msg.header.stamp = self.get_clock().now().to_msg()
        
        self.publisher_.publish(self.msg)
        self.get_logger().info('Published OccupancyGrid')


def main(args=None):
    ###############################

    rclpy.init(args=args)
    occupancy_grid_publisher_node = OccupancyGridPublisher()
    rclpy.spin(occupancy_grid_publisher_node)
    occupancy_grid_publisher_node.destroy_node()
    rclpy.shutdown()

    ###############################


if __name__ == '__main__':
    main()