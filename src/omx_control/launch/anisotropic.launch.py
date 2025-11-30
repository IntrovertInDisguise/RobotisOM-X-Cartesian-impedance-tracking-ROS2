import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Point to the new config file
    config = os.path.join(
        get_package_share_directory('omx_control'),
        'config',
        'anisotropic_params.yaml'
    )
    
    return LaunchDescription([
        Node(
            package='omx_control',
            executable='anisotropic',  # Matches entry point in setup.py
            name='anisotropic_impedance_tracker',
            output='screen',
            parameters=[config]
        )
    ])
