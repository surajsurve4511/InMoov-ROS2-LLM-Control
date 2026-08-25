import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_inmoov_moveit = get_package_share_directory('inmoov_moveit_config')
    pkg_inmoov_control_sim = get_package_share_directory('inmoov_control_sim')
    pkg_inmoov_description = get_package_share_directory('inmoov_description')
    
    # Include the Gazebo Simulation Launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_inmoov_control_sim, 'launch', 'gazebo_sim.launch.py')
        )
    )
    
    # Load URDF and SRDF
    urdf_file = os.path.join(pkg_inmoov_description, 'robots', 'inmoov.urdf.xacro')
    srdf_file = os.path.join(pkg_inmoov_moveit, 'config', 'inmoov.srdf')
    
    with open(srdf_file, 'r') as f:
        semantic_content = f.read()
        
    import subprocess
    urdf_content = subprocess.run(['xacro', urdf_file], capture_output=True, text=True).stdout
    
    robot_description = {'robot_description': urdf_content}
    robot_description_semantic = {'robot_description_semantic': semantic_content}
    kinematics_yaml = os.path.join(pkg_inmoov_moveit, 'config', 'kinematics.yaml')
    
    joint_limits_yaml = os.path.join(pkg_inmoov_moveit, 'config', 'joint_limits.yaml')
    with open(joint_limits_yaml, 'r') as f:
        joint_limits = yaml.safe_load(f)
    robot_description_planning = {'robot_description_planning': joint_limits}

    # Load Controllers configuration
    controllers_yaml = os.path.join(pkg_inmoov_moveit, 'config', 'moveit_controllers.yaml')
    with open(controllers_yaml, 'r') as f:
        moveit_controllers_dict = yaml.safe_load(f)
        
    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_controllers_dict['moveit_simple_controller_manager']['ros__parameters'],
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    }
    
    # Run MoveGroup Node
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            robot_description_planning,
            moveit_controllers,
            {
                "publish_robot_description_semantic": True,
                "use_sim_time": True
            }
        ],
    )

    # RViz
    rviz_config_file = os.path.join(pkg_inmoov_moveit, 'config', 'moveit.rviz')
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {"use_sim_time": True}
        ],
    )

    return LaunchDescription([
        gazebo_launch,
        run_move_group_node,
        rviz_node
    ])
