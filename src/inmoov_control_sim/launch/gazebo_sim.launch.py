import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, AppendEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node

def generate_launch_description():
    pkg_inmoov_description = get_package_share_directory('inmoov_description')
    pkg_inmoov_meshes = get_package_share_directory('inmoov_meshes')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    workspace_share_dir = os.path.dirname(pkg_inmoov_meshes)

    set_gz_env = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', workspace_share_dir)
    set_ign_env = AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', workspace_share_dir)

    urdf_file = os.path.join(pkg_inmoov_description, 'robots', 'inmoov.urdf.xacro')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': Command(['xacro ', urdf_file]),
            'use_sim_time': True
        }]
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'inmoov', '-topic', 'robot_description', '-x', '0.0', '-y', '0.0', '-z', '0.0'],
        output='screen'
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    joint_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['inmoov_joint_trajectory_controller', '--controller-manager', '/controller_manager'],
    )

    return LaunchDescription([
        set_gz_env,
        set_ign_env,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_robot,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_robot,
                on_exit=[joint_trajectory_controller_spawner],
            )
        ),
    ])
