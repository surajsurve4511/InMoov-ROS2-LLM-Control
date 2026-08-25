#!/usr/bin/env python3

import sys
import time

# Allow importing the api from the same directory
import os
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

try:
    from inmoov_api import InMoovRobot
except ImportError:
    # Fallback to absolute path in installed workspace
    sys.path.append('/inmoov_ws/install/inmoov_cognition/lib/inmoov_cognition')
    from inmoov_api import InMoovRobot

def main():
    print("[LLM Orchestrator] Initializing InMoov Robot API...")
    robot = InMoovRobot()
    
    print("[LLM Orchestrator] Step 1: Pan head left (0.5 rad)...")
    robot.move_joints("head", {"head_pan_joint": 0.5})
    time.sleep(1.0)
    
    print("[LLM Orchestrator] Step 2: Perform handshake gesture...")
    robot.handshake()
    time.sleep(1.0)
    
    print("[LLM Orchestrator] Step 3: Perform wave gesture...")
    robot.wave()
    time.sleep(1.0)
    
    print("[LLM Orchestrator] Step 4: Center head (0.0 rad) and tilt up slightly (0.2 rad)...")
    robot.move_joints("head", {"head_pan_joint": 0.0, "head_tilt_joint": 0.2})
    time.sleep(1.0)
    
    print("[LLM Orchestrator] Execution complete. Shutting down API client.")
    robot.close()

if __name__ == '__main__':
    main()
