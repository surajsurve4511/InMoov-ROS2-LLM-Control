import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('inmoov_moveit_config')
    pkg_inmoov_description = get_package_share_directory('inmoov_description')

    # Load URDF via xacro with mock hardware for simulation
    urdf_file = os.path.join(pkg_inmoov_description, 'robots', 'inmoov.urdf.xacro')
    srdf_file = os.path.join(pkg_dir, 'config', 'inmoov.srdf')

    with open(srdf_file, 'r') as f:
        semantic_content = f.read()

    import subprocess
    urdf_content = subprocess.run(
        ['xacro', urdf_file, 'use_mock_hardware:=true'],
        capture_output=True, text=True
    ).stdout

    robot_description = {'robot_description': urdf_content}
    robot_description_semantic = {'robot_description_semantic': semantic_content}

    # Kinematics
    kinematics_yaml_path = os.path.join(pkg_dir, 'config', 'kinematics.yaml')
    with open(kinematics_yaml_path, 'r') as f:
        kinematics_yaml = yaml.safe_load(f)

    # Joint limits
    joint_limits_yaml = os.path.join(pkg_dir, 'config', 'joint_limits.yaml')
    with open(joint_limits_yaml, 'r') as f:
        joint_limits = yaml.safe_load(f)
    robot_description_planning = {'robot_description_planning': joint_limits}

    # OMPL Planning Pipeline
    ompl_planning_yaml = os.path.join(pkg_dir, 'config', 'ompl_planning.yaml')
    with open(ompl_planning_yaml, 'r') as f:
        ompl_planning = yaml.safe_load(f)

    planning_pipeline_config = {
        'default_planning_pipeline': 'ompl',
        'planning_pipelines': ['ompl'],
        'ompl': ompl_planning,
    }

    # MoveIt Controllers
    controllers_yaml = os.path.join(pkg_dir, 'config', 'moveit_controllers.yaml')
    with open(controllers_yaml, 'r') as f:
        moveit_controllers_dict = yaml.safe_load(f)

    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_controllers_dict['moveit_simple_controller_manager']['ros__parameters'],
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    }

    # MoveGroup Node
    run_move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            robot_description_planning,
            planning_pipeline_config,
            moveit_controllers,
            {'publish_robot_description_semantic': True},
        ],
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # Controller Manager (ros2_control with mock hardware)
    pkg_inmoov_control_sim = get_package_share_directory('inmoov_control_sim')
    ros2_controllers_path = os.path.join(pkg_inmoov_control_sim, 'config', 'ros2_controllers.yaml')

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, ros2_controllers_path],
        output='screen',
    )

    # Controller Spawners
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    right_arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['right_arm_controller', '--controller-manager', '/controller_manager'],
    )

    left_arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['left_arm_controller', '--controller-manager', '/controller_manager'],
    )

    head_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['head_controller', '--controller-manager', '/controller_manager'],
    )

    # RViz
    rviz_config_file = os.path.join(pkg_dir, 'config', 'moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
        ],
    )

    return LaunchDescription([
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        right_arm_controller_spawner,
        left_arm_controller_spawner,
        head_controller_spawner,
        run_move_group_node,
        rviz_node,
    ])

