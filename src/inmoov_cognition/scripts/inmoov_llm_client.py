#!/usr/bin/env python3

import sys
import os
import json
import time
import urllib.request
import urllib.error

# Allow importing the api from the same directory or system install path
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
try:
    from inmoov_api import InMoovRobot
except ImportError:
    sys.path.append('/inmoov_ws/install/inmoov_cognition/lib/inmoov_cognition')
    from inmoov_api import InMoovRobot

SYSTEM_PROMPT = """InMoov robot brain. Respond ONLY with a raw JSON array of actions. No markdown formatting, no backticks.

Actions:
1. {"action": "move_to_pose", "group_name": "right_arm"|"left_arm"|"head", "pose_name": "home"|"wave"|"handshake"}
2. {"action": "move_joints", "group_name": "head"|"right_arm"|"left_arm", "joints_dict": {joint_name: radians}}
   Joints:
   - head: 'head_pan_joint' (-1.57 to 1.57, positive is right, negative is left), 'head_tilt_joint' (-0.52 to 0.52), 'head_roll_joint' (-0.52 to 0.52)
   - right_arm / left_arm: 'shoulder_out_joint', 'shoulder_lift_joint', 'upper_arm_roll_joint', 'elbow_flex_joint' (-2.6 to 0.1), 'wrist_roll_joint' (prefix 'r_' or 'l_') (limits: -1.57 to 1.57 unless noted)
3. {"action": "sleep", "seconds": float}

Example input: "Look left and wave"
Example output: [{"action": "move_joints", "group_name": "head", "joints_dict": {"head_pan_joint": -0.8}}, {"action": "move_to_pose", "group_name": "right_arm", "pose_name": "wave"}]"""

def query_llama_cpp(prompt, server_url="http://127.0.0.1:8080/v1/chat/completions"):
    """
    Send prompt to local llama-server OpenAI-compatible endpoint.
    """
    payload = {
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": prompt}
        ],
        "temperature": 0.1,
        "max_tokens": 256,
        "reasoning_effort": "none",
        "thinking": {"type": "disabled", "budget_tokens": 0}
    }
    
    headers = {"Content-Type": "application/json"}
    req = urllib.request.Request(server_url, data=json.dumps(payload).encode('utf-8'), headers=headers)
    
    try:
        with urllib.request.urlopen(req, timeout=120) as response:
            res_body = json.loads(response.read().decode('utf-8'))
            return res_body['choices'][0]['message']['content']
    except urllib.error.URLError as e:
        print(f"\n[Error] Failed to connect to llama-server: {e.reason}")
        print("Please ensure you have started llama-server on port 8080.")
        return None
    except Exception as e:
        print(f"\n[Error] Exception during model query: {str(e)}")
        return None

def parse_llm_response(text):
    if not text:
        return None
    text = text.strip()
    
    # Strip markdown code blocks if present
    if text.startswith("```"):
        lines = text.split("\n")
        if lines[0].startswith("```"):
            lines = lines[1:]
        if lines and lines[-1].strip() == "```":
            lines = lines[:-1]
        text = "\n".join(lines).strip()
        
    # Extract only the JSON array structure [...]
    start = text.find('[')
    end = text.rfind(']')
    if start != -1 and end != -1:
        text = text[start:end+1]
        
    try:
        return json.loads(text)
    except json.JSONDecodeError as e:
        print(f"[Error] Failed to parse JSON from response: {e}")
        print(f"Original Text:\n{text}")
        return None

def execute_plan(robot, plan):
    if not plan:
        print("[LLM Orchestrator] No valid commands found in plan.")
        return
        
    print(f"\n[LLM Orchestrator] Excuting generated plan with {len(plan)} actions:")
    for idx, step in enumerate(plan):
        action = step.get("action")
        print(f"  Step {idx+1}: {step}")
        
        if action == "move_to_pose":
            group = step.get("group_name")
            pose = step.get("pose_name")
            if pose == "zero":
                pose = "home"
            if group and pose:
                robot.move_to_pose(group, pose)
                
        elif action == "move_joints":
            group = step.get("group_name")
            joints = step.get("joints_dict")
            if group and joints:
                robot.move_joints(group, joints)
                
        elif action == "sleep":
            duration = step.get("seconds", 1.0)
            time.sleep(duration)
            
        else:
            print(f"  [Warning] Unknown action type: {action}")

def main():
    print("==========================================================")
    print("      InMoov LLM Interactive Control Console (llama.cpp)  ")
    print("==========================================================")
    
    # Connect to the MoveIt C++ Service Bridge Node
    try:
        robot = InMoovRobot()
    except Exception as e:
        print(f"[Fatal] Could not connect to MoveIt C++ bridge node: {e}")
        print("Please ensure the bridge is running: 'ros2 run inmoov_cognition action_sequence_node'")
        return

    print("\nRobot is ready! Type your natural language command (or '/exit' to quit).")
    
    while True:
        try:
            prompt = input("\nCommand for InMoov> ").strip()
            if not prompt:
                continue
            if prompt.lower() in ['/exit', 'exit', 'quit']:
                break
                
            print("[LLM Orchestrator] Thinking...")
            response_text = query_llama_cpp(prompt)
            
            if response_text:
                plan = parse_llm_response(response_text)
                if plan:
                    execute_plan(robot, plan)
                else:
                    print("[LLM Orchestrator] Failed to parse generated plan.")
            else:
                print("[LLM Orchestrator] No response from LLM.")
                
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"[Error] Exception in console loop: {e}")

    print("\nShutting down interactive control console. Goodbye!")

if __name__ == '__main__':
    main()
