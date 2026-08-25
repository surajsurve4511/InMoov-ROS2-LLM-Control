#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import time
# Note: moveit_commander for ROS 2 is still experimental/complex depending on the distribution.
# For high-level orchestration, BehaviorTree.CPP or ROS 2 Action Clients connecting to MoveGroup are typically used.
# This script serves as a cognitive orchestrator template that will trigger those pre-defined SRDF states.

class ActionSequenceNode(Node):
    def __init__(self):
        super().__init__('action_sequence_node')
        self.get_logger().info("InMoov Cognitive Action Sequencer Initialized.")
        
        # In a full MoveIt 2 Python implementation, we would instantiate MoveGroupInterfaces here.
        # e.g., self.right_arm_group = MoveGroupInterface("right_arm", self)
        
        self.get_logger().info("Ready to execute high-level semantics: 'wave', 'handshake', 'home'")

    def execute_semantic_pose(self, group_name, pose_name):
        self.get_logger().info(f"Commanding {group_name} to semantic pose: {pose_name}")
        # self.right_arm_group.set_named_target(pose_name)
        # self.right_arm_group.plan_and_execute()
        time.sleep(1.0)
        self.get_logger().info(f"Pose '{pose_name}' executed successfully.")

    def run_sequence(self):
        self.get_logger().info("--- Executing Handshake Sequence ---")
        self.execute_semantic_pose("right_arm", "handshake")
        time.sleep(2.0)
        self.execute_semantic_pose("right_arm", "home")
        
        self.get_logger().info("--- Executing Wave Sequence ---")
        self.execute_semantic_pose("right_arm", "wave")
        time.sleep(2.0)
        self.execute_semantic_pose("right_arm", "home")

def main(args=None):
    rclpy.init(args=args)
    node = ActionSequenceNode()
    
    # Run the demo sequence
    node.run_sequence()
    
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
