import os
from launch_ros.actions import Node
from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    rviz_config_file_path = os.path.join(get_package_share_directory('cost_mapping'),'config','config.rviz')
    parameter_file_path = os.path.join(get_package_share_directory('cost_mapping'),'config','params.yaml')
    nodes = [
        # Add your code below this line
        Node(
            package='cost_mapping',
            executable='occupancy_pub',
            name='occupancy_grid_node',
            parameters=[parameter_file_path],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d',rviz_config_file_path],
        )
    ]
    
    return LaunchDescription([
        *nodes,
    ])