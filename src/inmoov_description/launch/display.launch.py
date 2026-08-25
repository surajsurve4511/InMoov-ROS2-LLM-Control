import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    # Paths
    pkg_inmoov_description = get_package_share_directory('inmoov_description')
    xacro_file = os.path.join(pkg_inmoov_description, 'robots', 'inmoov.urdf.xacro')
    rviz_config_file = os.path.join(pkg_inmoov_description, 'urdf.rviz')

    # Arguments
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='True',
        description='Flag to enable joint_state_publisher_gui'
    )

    # Robot State Publisher Node (Runs Xacro)
    robot_description_content = Command(['xacro ', xacro_file])
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )

    # Joint State Publisher GUI
    node_joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    # RViz2 Node
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    return LaunchDescription([
        gui_arg,
        node_robot_state_publisher,
        node_joint_state_publisher_gui,
        node_rviz
    ])
