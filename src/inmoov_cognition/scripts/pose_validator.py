#!/usr/bin/env python3
"""Round 2: Test only wave and explain poses (the ones that timed out before)."""
import rclpy
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint, PlanningOptions
from rclpy.action import ActionClient
import time

RIGHT_ARM_JOINTS = [
    'r_shoulder_out_joint', 'r_shoulder_lift_joint', 
    'r_upper_arm_roll_joint', 'r_elbow_flex_joint', 'r_wrist_roll_joint'
]

CANDIDATE_POSES = {
    # WAVE: need enough abduction to clear torso
    "wave_a": [0.0, -1.2, 0.0, -1.57, 0.0],
    "wave_b": [0.2, -1.0, 0.0, -1.57, 0.0],
    "wave_c": [0.0, -1.0, 0.0, -1.4, 0.0],
    "wave_d": [0.0, -0.8, 0.0, -1.57, 0.0],
    "wave_e": [-0.3, -1.0, 0.0, -1.57, 0.0],
    "wave_f": [0.0, -1.3, 0.0, -1.57, 0.0],
    "wave_g": [0.0, -1.1, -0.3, -1.57, 0.0],

    # EXPLAIN
    "explain_a": [0.3, -0.8, 0.0, -0.6, -0.5],
    "explain_b": [0.4, -0.9, 0.0, -0.5, -0.5],
    "explain_c": [0.3, -0.7, 0.0, -0.8, -0.3],
    "explain_d": [0.2, -0.8, 0.0, -0.7, -0.4],
    "explain_e": [0.3, -0.9, 0.0, -0.6, 0.0],
    "explain_f": [0.2, -1.0, 0.0, -0.5, -0.3],
}

class PoseTester(Node):
    def __init__(self):
        super().__init__('pose_tester2')
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        self.get_logger().info("Waiting for move_action server...")
        self._action_client.wait_for_server(timeout_sec=10.0)
        self.get_logger().info("Connected!")
        # Give it a moment to stabilize
        time.sleep(2.0)

    def plan_to_pose(self, joint_values, timeout=5.0):
        goal = MoveGroup.Goal()
        goal.request = MotionPlanRequest()
        goal.request.group_name = "right_arm"
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = timeout
        goal.request.max_velocity_scaling_factor = 1.0
        goal.request.max_acceleration_scaling_factor = 1.0
        
        constraints = Constraints()
        for i, jname in enumerate(RIGHT_ARM_JOINTS):
            jc = JointConstraint()
            jc.joint_name = jname
            jc.position = joint_values[i]
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)
        
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        
        future = self._action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if not future.done():
            return False, "Timeout sending goal"
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            return False, "Goal rejected"
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout + 10.0)
        
        if not result_future.done():
            return False, "Timeout waiting for plan"
        
        result = result_future.result()
        error_code = result.result.error_code.val
        
        if error_code == 1:
            return True, "Plan found!"
        else:
            return False, f"Planning failed (code {error_code})"

def main():
    rclpy.init()
    node = PoseTester()
    
    print("\n" + "="*70)
    print("  Round 2: Testing wave & explain poses")
    print("="*70)
    
    valid_poses = {}
    for pose_name, values in CANDIDATE_POSES.items():
        ok, msg = node.plan_to_pose(values)
        status = "✅" if ok else "❌"
        print(f"  {status} {pose_name}: {msg}")
        if ok:
            gesture = pose_name.rsplit('_', 1)[0]
            if gesture not in valid_poses:
                valid_poses[gesture] = (pose_name, values)
    
    print("\n" + "="*70)
    print("VALID POSES FOUND:")
    print("="*70)
    for gesture, (name, values) in valid_poses.items():
        print(f'\n    <group_state name="{gesture}" group="right_arm">')
        for i, jname in enumerate(RIGHT_ARM_JOINTS):
            print(f'        <joint name="{jname}" value="{values[i]}" />')
        print(f'    </group_state>')
    
    if not valid_poses:
        print("\n  ⚠️ No valid poses found! The target poses may be in self-collision.")
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
