import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, AppendEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Paths
    pkg_inmoov_description = get_package_share_directory('inmoov_description')
    pkg_inmoov_meshes = get_package_share_directory('inmoov_meshes')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    xacro_file = os.path.join(pkg_inmoov_description, 'robots', 'inmoov.urdf.xacro')

    # Add workspace share directory to Gazebo resource path so it can find model://inmoov_meshes
    workspace_share_dir = os.path.dirname(pkg_inmoov_meshes)
    env_ign = AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', workspace_share_dir)
    env_gz = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', workspace_share_dir)

    # Start Gazebo (Ignition Fortress)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    # Robot State Publisher Node (Runs Xacro)
    robot_description_content = Command(['xacro ', xacro_file])
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': True}]
    )

    # Spawn Robot in Gazebo
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', 'inmoov',
                   '-allow_renaming', 'true',
                   '-z', '0.1'],
    )

    # Bridge clock to use sim time in ROS 2
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen'
    )

    # Load Controllers
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_state_broadcaster'],
        output='screen'
    )

    load_inmoov_controller = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'inmoov_controller'],
        output='screen'
    )

    # Wait for spawn before loading controllers
    delayed_joint_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_state_broadcaster],
        )
    )

    delayed_inmoov_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[load_inmoov_controller],
        )
    )

    return LaunchDescription([
        env_ign,
        env_gz,
        gz_sim,
        bridge,
        node_robot_state_publisher,
        spawn_entity,
        delayed_joint_broadcaster,
        delayed_inmoov_controller,
    ])
