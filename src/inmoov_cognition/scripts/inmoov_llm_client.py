#!/usr/bin/env python3

import sys
import os
import json
import time
import urllib.request
import urllib.error
import threading

# Allow importing the api from the same directory or system install path
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
try:
    from inmoov_api import InMoovRobot
except ImportError:
    sys.path.append('/inmoov_ws/install/inmoov_cognition/lib/inmoov_cognition')
    from inmoov_api import InMoovRobot

SYSTEM_PROMPT = """InMoov robot conversational brain. Respond ONLY with a raw JSON object containing 'speech' and 'gestures'. No markdown, no backticks, no explanation.

Format:
{
  "speech": "Your spoken response to the user.",
  "gestures": [
    {"action": "move_to_pose", "group_name": "right_arm", "pose_name": "explain", "delay_seconds": 0.0}
  ]
}

IMPORTANT RULES:
- ONLY use group_name "right_arm" or "head". NEVER use "left_arm".
- Keep gestures list short (1-3 gestures max).
- Use delay_seconds to time gestures with your speech.

Available Poses:
- right_arm: "home", "wave", "handshake", "explain", "emphasize", "think", "shrug"
- head: "home", "nod", "tilt"

Gesture meanings:
- explain: open palm out to side, use when explaining something
- emphasize: arm forward chopping, use when making a strong point
- think: hand near chin, use when pondering a question
- shrug: arms slightly raised, use when uncertain or saying "I don't know"
- wave: greeting wave
- nod: head tilts down, use when agreeing
- tilt: head tilts to side, use when curious

Example: {"speech": "That is a great question! Let me think about it.", "gestures": [{"action": "move_to_pose", "group_name": "head", "pose_name": "tilt", "delay_seconds": 0.0}, {"action": "move_to_pose", "group_name": "right_arm", "pose_name": "think", "delay_seconds": 0.5}]}
"""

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
        
    # Extract only the JSON object structure {...}
    start = text.find('{')
    end = text.rfind('}')
    if start != -1 and end != -1:
        text = text[start:end+1]
        
    try:
        return json.loads(text)
    except json.JSONDecodeError as e:
        print(f"[Error] Failed to parse JSON from response: {e}")
        print(f"Original Text:\n{text}")
        return None

def execute_gestures(robot, gestures):
    if not gestures:
        return
        
    for idx, step in enumerate(gestures):
        delay = step.get("delay_seconds", 0.0)
        if delay > 0:
            time.sleep(delay)
            
        action = step.get("action")
        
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

def execute_plan(robot, plan):
    if not plan:
        print("[LLM Orchestrator] No valid commands found in plan.")
        return
        
    speech = plan.get("speech", "")
    gestures = plan.get("gestures", [])
    
    # Run gestures in a separate thread so speech happens simultaneously
    gesture_thread = threading.Thread(target=execute_gestures, args=(robot, gestures))
    gesture_thread.start()
    
    # Output the speech
    if speech:
        print(f"\n[InMoov Says]: \"{speech}\"")
        
    # Wait for gestures to finish before returning prompt
    gesture_thread.join()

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
