from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('MRDVS_fusion')

    # Path to config file
    config_file = os.path.join(pkg_dir, 'config', 'ekf_params.yaml')

    return LaunchDescription([
        # Test data publisher
        Node(
            package='MRDVS_fusion',
            executable='test_publisher',
            name='test_publisher',
            output='screen'
        ),

        # InEKF fusion node
        Node(
            package='MRDVS_fusion',
            executable='inekf_fusion_node',
            name='inekf_fusion_node',
            output='screen',
            parameters=[config_file]
        )
    ])
