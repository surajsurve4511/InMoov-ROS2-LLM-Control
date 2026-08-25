#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from inmoov_msgs.srv import MoveToNamedPose, MoveJoints

class InMoovRobot:
    def __init__(self, node_name="inmoov_robot_api"):
        """
        Python Client API to control the InMoov robot's planning groups via MoveIt.
        """
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(node_name)
        
        # Create service clients
        self.named_pose_client = self.node.create_client(MoveToNamedPose, "move_to_named_pose")
        self.joints_client = self.node.create_client(MoveJoints, "move_joints")
        
        self.node.get_logger().info("Connecting to MoveIt bridge services...")
        # Wait for services to be ready
        self.named_pose_client.wait_for_service()
        self.joints_client.wait_for_service()
        self.node.get_logger().info("Connected to MoveIt bridge services successfully!")

    def move_to_pose(self, group_name: str, pose_name: str) -> bool:
        """
        Move a planning group to a predefined named semantic pose.
        
        :param group_name: 'right_arm', 'left_arm', or 'head'
        :param pose_name: e.g., 'home', 'wave', 'handshake'
        :return: True if motion execution succeeded, False otherwise
        """
        req = MoveToNamedPose.Request()
        req.group_name = group_name
        req.pose_name = pose_name
        
        future = self.named_pose_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        res = future.result()
        if res:
            self.node.get_logger().info(f"MoveToPose Result: {res.message}")
            return res.success
        return False

    def move_joints(self, group_name: str, joints_dict: dict) -> bool:
        """
        Move specific joints in a planning group to target positions.
        
        :param group_name: 'right_arm', 'left_arm', or 'head'
        :param joints_dict: A dictionary mapping joint names to positions (in radians).
                            e.g. {"r_shoulder_out_joint": 0.5, "r_elbow_flex_joint": -1.0}
        :return: True if motion execution succeeded, False otherwise
        """
        req = MoveJoints.Request()
        req.group_name = group_name
        req.joint_names = list(joints_dict.keys())
        req.joint_positions = [float(val) for val in joints_dict.values()]
        
        future = self.joints_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        res = future.result()
        if res:
            self.node.get_logger().info(f"MoveJoints Result: {res.message}")
            return res.success
        return False

    def wave(self) -> bool:
        """Perform a waving gesture with the right arm and return to home."""
        self.node.get_logger().info("Executing high-level action: wave")
        self.move_to_pose("right_arm", "wave")
        return self.move_to_pose("right_arm", "home")

    def handshake(self) -> bool:
        """Perform a handshake gesture with the right arm and return to home."""
        self.node.get_logger().info("Executing high-level action: handshake")
        self.move_to_pose("right_arm", "handshake")
        return self.move_to_pose("right_arm", "home")

    def close(self):
        self.node.destroy_node()
