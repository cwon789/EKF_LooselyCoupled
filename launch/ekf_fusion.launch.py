import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('MRDVS_fusion')

    # Path to the parameter file
    params_file = os.path.join(pkg_dir, 'config', 'ekf_params.yaml')

    # EKF Fusion Node
    ekf_fusion_node = Node(
        package='MRDVS_fusion',
        executable='ekf_fusion_node',
        name='ekf_fusion_node',
        output='screen',
        parameters=[params_file],
        remappings=[
            # Uncomment and modify if you need to remap topics
            # ('/odom', '/your_odom_topic'),
            # ('/pose', '/your_pose_topic'),
        ]
    )

    return LaunchDescription([
        ekf_fusion_node
    ])
