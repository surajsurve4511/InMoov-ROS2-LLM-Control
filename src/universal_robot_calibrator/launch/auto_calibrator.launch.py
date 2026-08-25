import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():
    # Paths to URDF and SRDF
    urdf_path = os.path.join(
        get_package_share_directory('inmoov_description'), 
        'robots', 'inmoov.urdf.xacro'
    )
    srdf_path = os.path.join(
        get_package_share_directory('inmoov_moveit_config'), 
        'config', 'inmoov.srdf'
    )

    # Process Xacro and read SRDF
    urdf_content = xacro.process_file(urdf_path).toxml()
    with open(srdf_path, 'r') as f:
        srdf_content = f.read()

    return LaunchDescription([
        Node(
            package='universal_robot_calibrator',
            executable='auto_calibrator',
            name='auto_calibrator',
            output='screen',
            parameters=[{
                'robot_description': urdf_content,
                'robot_description_semantic': srdf_content
            }]
        )
    ])
