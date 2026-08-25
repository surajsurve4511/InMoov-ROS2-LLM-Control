import xml.etree.ElementTree as ET
import yaml
import os
import subprocess

def main():
    # Paths assuming we run inside the docker container at /inmoov_ws
    ws_src = '/inmoov_ws/src'
    xacro_path = os.path.join(ws_src, 'inmoov_description', 'robots', 'inmoov.urdf.xacro')
    out_path = os.path.join(ws_src, 'inmoov_moveit_config', 'config', 'joint_limits.yaml')

    print(f"Generating joint limits from {xacro_path}")
    result = subprocess.run(["xacro", xacro_path], capture_output=True, text=True)
    if result.returncode != 0:
        print("xacro failed:", result.stderr)
        exit(1)

    tree = ET.ElementTree(ET.fromstring(result.stdout))
    root = tree.getroot()

    limits = {"joint_limits": {}}

    for joint in root.findall("joint"):
        if joint.attrib.get("type") in ["revolute", "prismatic"]:
            name = joint.attrib["name"]
            limit = joint.find("limit")
            if limit is not None:
                has_pos = True
                min_pos = float(limit.attrib.get("lower", 0.0))
                max_pos = float(limit.attrib.get("upper", 0.0))
                has_vel = "velocity" in limit.attrib
                max_vel = float(limit.attrib.get("velocity", 1.0))
                
                limits["joint_limits"][name] = {
                    "has_position_limits": has_pos,
                    "min_position": min_pos,
                    "max_position": max_pos,
                    "has_velocity_limits": has_vel,
                    "max_velocity": max_vel,
                    "has_acceleration_limits": True,
                    "max_acceleration": 1.0,
                }
                
                # To prevent CHOMP from failing when start state is exactly on limits,
                # let's add a small padding (0.01) so that exactly 0.0 is safe.
                # Actually, standard MoveIt usage doesn't pad here, but it's helpful.
                # For this setup, we'll just extract the exact limits.

    with open(out_path, "w") as f:
        yaml.dump(limits, f, default_flow_style=False)
    
    print(f"Successfully generated {out_path} with {len(limits['joint_limits'])} joints.")

if __name__ == '__main__':
    main()
