import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'omx_control'
    
    # Locate the YAML files
    gravity_config = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'gravity_params.yaml'
    )
    
    return LaunchDescription([
        # Node: Gravity Compensation
        Node(
            package=pkg_name,
            executable='gravity',
            name='gravity_compensator',
            output='screen',
            parameters=[gravity_config]
        )
    ])