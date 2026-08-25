#!/usr/bin/env python3
import os
import subprocess
import xml.etree.ElementTree as ET

def generate():
    ws_dir = '/inmoov_ws'
    src_dir = os.path.join(ws_dir, 'src')
    moveit_pkg_dir = os.path.join(src_dir, 'inmoov_moveit_config')
    config_dir = os.path.join(moveit_pkg_dir, 'config')
    launch_dir = os.path.join(moveit_pkg_dir, 'launch')
    
    os.makedirs(config_dir, exist_ok=True)
    os.makedirs(launch_dir, exist_ok=True)

    # 1. Parse URDF to get links and joints
    urdf_path = os.path.join(src_dir, 'inmoov_description', 'robots', 'inmoov.urdf.xacro')
    # Run xacro to get raw urdf
    result = subprocess.run(['xacro', urdf_path], capture_output=True, text=True)
    urdf_string = result.stdout
    root = ET.fromstring(urdf_string)
    
    links = [link.attrib['name'] for link in root.findall('link')]
    joints = []
    adjacency = []
    
    for joint in root.findall('joint'):
        name = joint.attrib['name']
        if joint.attrib.get('type') != 'fixed':
            joints.append(name)
        parent = joint.find('parent').attrib['link']
        child = joint.find('child').attrib['link']
        adjacency.append((parent, child))
        
    # Build SRDF
    srdf = f"""<?xml version="1.0" encoding="UTF-8"?>
<robot name="inmoov">
    <!-- GROUPS -->
    <group name="left_arm">
        <chain base_link="torso_link" tip_link="l_hand_link"/>
    </group>
    <group name="right_arm">
        <chain base_link="torso_link" tip_link="r_hand_link"/>
    </group>
    <group name="head">
        <chain base_link="torso_link" tip_link="head_link"/>
    </group>
    
    <!-- GROUP STATES -->
    <group_state name="home" group="left_arm">
        <joint name="l_shoulder_out_joint" value="0" />
        <joint name="l_shoulder_lift_joint" value="0" />
        <joint name="l_upper_arm_roll_joint" value="0" />
        <joint name="l_elbow_flex_joint" value="0" />
        <joint name="l_wrist_roll_joint" value="0" />
    </group_state>
    
    <!-- DISABLE COLLISIONS (Adjacent links) -->
"""
    for parent, child in adjacency:
        srdf += f'    <disable_collisions link1="{parent}" link2="{child}" reason="Adjacent"/>\n'
    
    srdf += "</robot>\n"
    
    with open(os.path.join(config_dir, 'inmoov.srdf'), 'w') as f:
        f.write(srdf)
        
    # 2. Package XML
    package_xml = """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>inmoov_moveit_config</name>
  <version>0.0.1</version>
  <description>Auto generated MoveIt configuration for InMoov</description>
  <maintainer email="user@todo.todo">User</maintainer>
  <license>TODO</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>moveit_ros_move_group</exec_depend>
  <exec_depend>moveit_kinematics</exec_depend>
  <exec_depend>moveit_planners_ompl</exec_depend>
  <exec_depend>moveit_ros_visualization</exec_depend>
  <exec_depend>joint_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>xacro</exec_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""
    with open(os.path.join(moveit_pkg_dir, 'package.xml'), 'w') as f:
        f.write(package_xml)
        
    # 3. CMakeLists
    cmakelists = """cmake_minimum_required(VERSION 3.2)
project(inmoov_moveit_config)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
"""
    with open(os.path.join(moveit_pkg_dir, 'CMakeLists.txt'), 'w') as f:
        f.write(cmakelists)
        
    # 4. Kinematics yaml
    kinematics = """left_arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
right_arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
head:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
"""
    with open(os.path.join(config_dir, 'kinematics.yaml'), 'w') as f:
        f.write(kinematics)
        
    # 5. Controllers yaml
    controllers = """controller_manager:
  ros__parameters:
    update_rate: 100

moveit_simple_controller_manager:
  ros__parameters:
    controller_names:
      - inmoov_controller
    inmoov_controller:
      type: FollowJointTrajectory
      action_ns: follow_joint_trajectory
      default: true
      joints:
"""
    # Add arm and head joints to the controller list
    target_joints = [
        "l_shoulder_out_joint", "l_shoulder_lift_joint", "l_upper_arm_roll_joint", "l_elbow_flex_joint", "l_wrist_roll_joint",
        "r_shoulder_out_joint", "r_shoulder_lift_joint", "r_upper_arm_roll_joint", "r_elbow_flex_joint", "r_wrist_roll_joint",
        "head_pan_joint", "head_tilt_joint", "head_roll_joint"
    ]
    for j in target_joints:
        controllers += f"        - {j}\n"
        
    with open(os.path.join(config_dir, 'moveit_controllers.yaml'), 'w') as f:
        f.write(controllers)
        
    print("Successfully generated inmoov_moveit_config!")

if __name__ == '__main__':
    generate()
