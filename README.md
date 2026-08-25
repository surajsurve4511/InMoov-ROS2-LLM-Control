# InMoov ROS2 LLM Control

A modern, offline, AI-driven control stack for the [InMoov humanoid robot](http://inmoov.fr/), integrating **ROS 2 (Humble)**, **MoveIt 2**, and **Local LLMs (`llama.cpp`)**. 

This project allows you to command the InMoov robot using natural language (e.g., *"Look left and wave"*). The local LLM translates these commands into precise joint states and named poses, which are executed smoothly and safely by MoveIt 2.

## 🚀 Key Features

* **Fully Offline AI Brain**: Uses `llama.cpp` running a local model (e.g., Qwen-1.7B) directly on the CPU. It parses unstructured natural language into strict JSON movement instructions.
* **MoveIt 2 Motion Planning**: Avoids rigid, jerky servo movements. MoveIt 2 provides collision-aware, time-parameterized trajectory planning with smooth S-curve acceleration.
* **Custom URDF & SRDF Configuration**: Accurate physical mappings, joint limits, and semantic named poses (`home`, `wave`, `handshake`, etc.).
* **ROS 2 Action Server**: A robust C++ bridge (`action_sequence_node`) translates the JSON targets from the LLM into safe MoveIt execution sequences.

## ⚙️ Architecture Pipeline
`Natural Language Input` -> `llama.cpp (Local LLM)` -> `JSON Output` -> `Python Client` -> `C++ Action Server` -> `MoveIt 2 Trajectory` -> `Robot Execution`

## 🛠️ Quick Start

### 1. Start the LLM Server (Host Machine)
Run `llama.cpp` as an OpenAI-compatible server. *(Make sure thinking/reasoning modes are disabled to prevent massive CPU overhead).*
```bash
./llama-server -m path/to/model.gguf -c 2048 -t 4 --parallel 1 --reasoning off --reasoning-budget 0 --port 8080
```

### 2. Launch the ROS 2 Environment
Source your ROS 2 environment and launch the MoveIt bridge node.
```bash
source install/setup.bash
ros2 run inmoov_cognition action_sequence_node
```

### 3. Run the Interactive Console
Start the interactive client to chat with your robot!
```bash
ros2 run inmoov_cognition inmoov_llm_client.py
```

```text
==========================================================
      InMoov LLM Interactive Control Console (llama.cpp)  
==========================================================
Robot is ready! Type your natural language command (or '/exit' to quit).

Command for InMoov> Look left and wave
[LLM Orchestrator] Thinking...
[LLM Orchestrator] Excuting generated plan with 2 actions:
  Step 1: {'action': 'move_joints', 'group_name': 'head', 'joints_dict': {'head_pan_joint': -0.8}}
  Step 2: {'action': 'move_to_pose', 'group_name': 'right_arm', 'pose_name': 'wave'}
```

## 🤝 Contributing
Contributions are welcome! Whether you are migrating physical InMoov hardware to micro-ROS or adding more dynamic BioIK solvers, feel free to open an issue or pull request.

## License
Open-source under the MIT License.
