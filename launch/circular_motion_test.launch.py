from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('MRDVS_fusion')

    # Config file path
    ekf_config_file = os.path.join(pkg_dir, 'config', 'ekf_params.yaml')

    # Declare launch arguments
    sim_duration_arg = DeclareLaunchArgument(
        'sim_duration',
        default_value='30.0',
        description='Simulation duration in seconds'
    )

    output_file_arg = DeclareLaunchArgument(
        'output_file',
        default_value='ekf_performance.csv',
        description='Output CSV file name'
    )

    # Circular motion simulator node
    simulator_node = Node(
        package='MRDVS_fusion',
        executable='circular_motion_simulator',
        name='circular_motion_simulator',
        output='screen',
        parameters=[{
            'linear_velocity': 0.5,
            'angular_velocity': 0.3,
            'odom_noise_linear': 0.025,    # 절반으로 감소
            'odom_noise_angular': 0.01,    # 절반으로 감소
            'pose_noise_xy': 0.05,         # 절반으로 감소
            'pose_noise_theta': 0.025,     # 절반으로 감소
            'simulation_duration': LaunchConfiguration('sim_duration'),
            'output_file': LaunchConfiguration('output_file'),
        }]
    )

    # EKF fusion node
    ekf_node = Node(
        package='MRDVS_fusion',
        executable='ekf_fusion_node',
        name='ekf_fusion_node',
        output='screen',
        parameters=[ekf_config_file]
    )

    return LaunchDescription([
        sim_duration_arg,
        output_file_arg,
        simulator_node,
        ekf_node,
    ])
