import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get the path to the EKF configuration file
    ekf_local_config_path = os.path.join(
        get_package_share_directory('localization'),
        'config',
        'ekf_local.yaml'
    )

    return LaunchDescription([
        # robot_localization Local EKF node
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_local',
            output='screen',
            parameters=[ekf_local_config_path],
            remappings=[('/odometry/filtered', '/odometry/filtered')] # Explicitly remap for clarity
        )
    ])
