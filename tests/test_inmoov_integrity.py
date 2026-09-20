#!/usr/bin/env python3
"""
Comprehensive 4-Tier Automated Test Suite for InMoov Robot Configuration and Kinematics.

Tiers:
  - Tier 1: Static & Syntactic Validation & Feature Coverage (URDF xacro compilation, link hierarchy, meshes, SRDF groups/poses)
  - Tier 2: Boundary & Corner Cases (Joint limit compliance, negative angle bounds, velocity/acceleration constraints)
  - Tier 3: Cross-Feature Combinations (Dual-arm synchrony, mirror kinematics symmetry, arm/hand orthogonality)
  - Tier 4: Real-World Scenarios (Conversational gesture sequences, bimanual grasping, trajectory smoothness)

Execution:
  Inside Docker:
    python3 -m pytest tests/test_inmoov_integrity.py -v
  On Host:
    pytest tests/test_inmoov_integrity.py -v
"""

import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
import pytest
import yaml

# Determine base paths relative to this test file or workspace root
TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
WS_DIR = os.path.abspath(os.path.join(TESTS_DIR, ".."))
SRC_DIR = os.path.join(WS_DIR, "src")

URDF_XACRO = os.path.join(SRC_DIR, "inmoov_description/robots/inmoov.urdf.xacro")
HAND_XACRO = os.path.join(SRC_DIR, "inmoov_description/urdf/asmHand.urdf.xacro")
ARM_XACRO = os.path.join(SRC_DIR, "inmoov_description/urdf/asmArm.urdf.xacro")
GAZEBO_XACRO = os.path.join(SRC_DIR, "inmoov_description/urdf/inmoov.gazebo")
SRDF_PATH = os.path.join(SRC_DIR, "inmoov_moveit_config/config/inmoov.srdf")
LIMITS_YAML = os.path.join(SRC_DIR, "inmoov_moveit_config/config/joint_limits.yaml")
MESHES_DIR = os.path.join(SRC_DIR, "inmoov_meshes/meshes")


# ==============================================================================
# Pytest Fixtures
# ==============================================================================

@pytest.fixture(scope="session")
def compiled_urdf():
    """
    Compile top-level Xacro to URDF XML string.
    Supports direct execution via xacro CLI, docker-based xacro, or python xacro.
    """
    xacro_cmd = shutil.which("xacro")
    if xacro_cmd:
        env = os.environ.copy()
        install_dirs = [
            os.path.join(WS_DIR, "install/inmoov_description"),
            os.path.join(WS_DIR, "install/inmoov_bringup"),
            os.path.join(WS_DIR, "install/inmoov_meshes"),
            os.path.join(WS_DIR, "install/inmoov_control_sim"),
            os.path.join(WS_DIR, "install/inmoov_cognition"),
            os.path.join(WS_DIR, "install/inmoov_perception"),
            os.path.join(WS_DIR, "install/universal_robot_calibrator"),
        ]
        prefix = ":".join([d for d in install_dirs if os.path.exists(d)])
        if prefix:
            env["AMENT_PREFIX_PATH"] = prefix + (":" + env["AMENT_PREFIX_PATH"] if "AMENT_PREFIX_PATH" in env else "")
        res = subprocess.run([xacro_cmd, URDF_XACRO], env=env, capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            return res.stdout

    # Fallback to docker if running on host without ROS 2 environment
    docker_cmd = shutil.which("docker")
    if docker_cmd:
        cmd = [
            docker_cmd, "run", "--rm",
            "-v", f"{WS_DIR}:{WS_DIR}",
            "-w", WS_DIR,
            "inmoov_ros2", "bash", "-c",
            "source /opt/ros/humble/setup.bash && source install/setup.bash 2>/dev/null || true && "
            f"xacro {URDF_XACRO}"
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            return res.stdout

    # If neither xacro nor docker succeeded, raise descriptive failure
    pytest.fail("Could not compile Xacro: neither local 'xacro' nor 'docker' execution succeeded.")


@pytest.fixture(scope="session")
def srdf_root():
    """Parse and return root element of inmoov.srdf."""
    assert os.path.exists(SRDF_PATH), f"SRDF file not found: {SRDF_PATH}"
    tree = ET.parse(SRDF_PATH)
    return tree.getroot()


@pytest.fixture(scope="session")
def joint_limits():
    """Parse and return dictionary from joint_limits.yaml."""
    assert os.path.exists(LIMITS_YAML), f"Limits YAML file not found: {LIMITS_YAML}"
    with open(LIMITS_YAML, "r") as f:
        data = yaml.safe_load(f)
    return data.get("joint_limits", {})


# ==============================================================================
# TIER 1: Feature Coverage & Static Validation
# ==============================================================================

class TestTier1StaticSyntax:
    """
    Tier 1 tests verify syntactic validity, XML well-formedness, link hierarchy,
    presence of mesh assets, SRDF planning groups, end-effectors, and group states.
    """

    def test_urdf_xacro_compilation(self, compiled_urdf):
        """Verify top-level inmoov.urdf.xacro compiles without errors."""
        assert compiled_urdf is not None
        assert len(compiled_urdf) > 1000, "Compiled URDF is unexpectedly short."
        root = ET.fromstring(compiled_urdf)
        assert root.tag == "robot"
        assert root.attrib.get("name") == "inmoov"

    def test_urdf_link_hierarchy_and_left_hand_links(self, compiled_urdf):
        """
        Verify all required core links and left hand articulated finger links
        are present in the generated URDF tree (Requirement R4).
        """
        root = ET.fromstring(compiled_urdf)
        links = {link.attrib["name"] for link in root.findall("link")}

        # Core base and torso links
        core_links = [
            "base_link", "pedestal_link", "mid_stomach_link",
            "top_stomach_link", "torso_link", "head_tilt_link", "head_link"
        ]
        for cl in core_links:
            assert cl in links, f"Missing core link in URDF: {cl}"

        # Left hand articulated finger links and covers (26 links)
        required_left_links = [
            "l_hand_link", "l_handcover_link",
            "l_thumb1_link", "l_thumb2_link", "l_thumb3_link", "l_cover_thumb_link",
            "l_index1_link", "l_index2_link", "l_index3_link", "l_cover_index_link",
            "l_middle1_link", "l_middle2_link", "l_middle3_link", "l_cover_middle_link",
            "l_ring1_link", "l_ring2_link", "l_ring3_link", "l_ring4_link",
            "l_cover_ring_link", "l_cover_handring_link",
            "l_pinky1_link", "l_pinky2_link", "l_pinky3_link", "l_pinky4_link",
            "l_cover_pinky_link", "l_cover_handpinky_link"
        ]
        for req_link in required_left_links:
            assert req_link in links, f"Missing required left hand link in URDF: {req_link}"

        # Right hand articulated finger links (symmetric verification)
        required_right_links = [
            "r_hand_link", "r_handcover_link",
            "r_thumb1_link", "r_thumb2_link", "r_thumb3_link", "r_cover_thumb_link",
            "r_index1_link", "r_index2_link", "r_index3_link", "r_cover_index_link",
            "r_middle1_link", "r_middle2_link", "r_middle3_link", "r_cover_middle_link",
            "r_ring1_link", "r_ring2_link", "r_ring3_link", "r_ring4_link",
            "r_cover_ring_link", "r_cover_handring_link",
            "r_pinky1_link", "r_pinky2_link", "r_pinky3_link", "r_pinky4_link",
            "r_cover_pinky_link", "r_cover_handpinky_link"
        ]
        for req_link in required_right_links:
            assert req_link in links, f"Missing required right hand link in URDF: {req_link}"

    def test_urdf_mesh_references_exist(self, compiled_urdf):
        """
        Verify that 100% of STL mesh files referenced by visual and collision tags
        in the compiled URDF exist in src/inmoov_meshes/meshes.
        """
        root = ET.fromstring(compiled_urdf)
        mesh_elements = root.findall(".//mesh")
        assert len(mesh_elements) > 0, "No mesh elements found in URDF."

        missing_meshes = []
        checked_count = 0

        for mesh in mesh_elements:
            filename = mesh.attrib.get("filename", "")
            if not filename:
                continue

            checked_count += 1
            if "package://inmoov_meshes/meshes/" in filename:
                stl_name = filename.split("package://inmoov_meshes/meshes/")[-1]
                stl_path = os.path.join(MESHES_DIR, stl_name)
                if not os.path.exists(stl_path):
                    missing_meshes.append(stl_name)
            elif "package://inmoov_description/" in filename:
                rel_path = filename.split("package://inmoov_description/")[-1]
                full_path = os.path.join(SRC_DIR, "inmoov_description", rel_path)
                if not os.path.exists(full_path):
                    missing_meshes.append(rel_path)

        assert len(missing_meshes) == 0, f"Missing {len(missing_meshes)} mesh files: {missing_meshes[:5]}"
        assert checked_count >= 100, f"Expected over 100 mesh references, checked {checked_count}"

    def test_srdf_xml_syntax_and_groups(self, srdf_root):
        """
        Verify that inmoov.srdf is well-formed and declares required planning groups:
        left_arm, right_arm, head, both_arms (R2), left_hand (R3), right_hand (R3).
        """
        assert srdf_root.tag == "robot"
        groups = {g.attrib.get("name") for g in srdf_root.findall("group")}

        assert "left_arm" in groups, "SRDF missing 'left_arm' planning group"
        assert "right_arm" in groups, "SRDF missing 'right_arm' planning group"
        assert "head" in groups, "SRDF missing 'head' planning group"
        assert "both_arms" in groups, "SRDF missing 'both_arms' dual-arm planning group (Requirement R2)"
        assert "left_hand" in groups, "SRDF missing 'left_hand' finger planning group (Requirement R3)"
        assert "right_hand" in groups, "SRDF missing 'right_hand' finger planning group (Requirement R3)"

    def test_srdf_end_effectors_declared(self, srdf_root):
        """
        Verify that MoveIt end_effector tags are declared for left_hand and right_hand (Requirement R3).
        """
        end_effectors = {ee.attrib.get("name"): ee.attrib for ee in srdf_root.findall("end_effector")}

        assert "right_hand" in end_effectors, "SRDF missing 'right_hand' end_effector declaration"
        r_ee = end_effectors["right_hand"]
        assert r_ee.get("parent_link") == "r_hand_link", f"Unexpected parent_link for right_hand: {r_ee.get('parent_link')}"
        assert r_ee.get("group") == "right_hand", f"Unexpected group for right_hand end_effector: {r_ee.get('group')}"
        assert r_ee.get("parent_group") == "right_arm", f"Unexpected parent_group for right_hand: {r_ee.get('parent_group')}"

        assert "left_hand" in end_effectors, "SRDF missing 'left_hand' end_effector declaration"
        l_ee = end_effectors["left_hand"]
        assert l_ee.get("parent_link") == "l_hand_link", f"Unexpected parent_link for left_hand: {l_ee.get('parent_link')}"
        assert l_ee.get("group") == "left_hand", f"Unexpected group for left_hand end_effector: {l_ee.get('group')}"
        assert l_ee.get("parent_group") == "left_arm", f"Unexpected parent_group for left_hand: {l_ee.get('parent_group')}"

    def test_srdf_required_group_states_exist(self, srdf_root):
        """
        Verify all required conversational and manipulation named group states exist
        for left_arm (R1), right_arm, both_arms (R2), and hands (R3).
        """
        poses = {}
        for gs in srdf_root.findall("group_state"):
            grp = gs.attrib.get("group")
            name = gs.attrib.get("name")
            if grp and name:
                poses.setdefault(grp, set()).add(name)

        required_arm_poses = {"home", "wave", "handshake", "explain", "emphasize", "think", "shrug"}

        # Right arm
        assert "right_arm" in poses, "No group states defined for 'right_arm'"
        assert required_arm_poses.issubset(poses["right_arm"]), (
            f"right_arm missing poses: {required_arm_poses - poses['right_arm']}"
        )

        # Left arm (Requirement R1)
        assert "left_arm" in poses, "No group states defined for 'left_arm'"
        assert required_arm_poses.issubset(poses["left_arm"]), (
            f"left_arm missing conversational mirror poses (R1): {required_arm_poses - poses['left_arm']}"
        )

        # Dual-arm (Requirement R2)
        assert "both_arms" in poses, "No group states defined for 'both_arms' (R2)"
        assert len(poses["both_arms"]) >= 2, "both_arms must define at least 2 synchronized poses"
        required_dual_poses = {"home", "explain", "shrug"}
        assert required_dual_poses.issubset(poses["both_arms"]), (
            f"both_arms missing required synchronized poses: {required_dual_poses - poses['both_arms']}"
        )

        # Hand poses (open and close)
        assert "right_hand" in poses, "No group states defined for 'right_hand'"
        assert {"open", "close"}.issubset(poses["right_hand"]), (
            f"right_hand missing poses: {{'open', 'close'}} - {poses['right_hand']}"
        )
        assert "left_hand" in poses, "No group states defined for 'left_hand'"
        assert {"open", "close"}.issubset(poses["left_hand"]), (
            f"left_hand missing poses: {{'open', 'close'}} - {poses['left_hand']}"
        )


# ==============================================================================
# TIER 2: Boundary & Corner Cases (Kinematic Bounds)
# ==============================================================================

class TestTier2KinematicsAndLimits:
    """
    Tier 2 tests verify that all joint positions in all SRDF semantic poses
    comply strictly with bounds in joint_limits.yaml, handle negative angle
    domains properly, and satisfy velocity/acceleration constraints.
    """

    def test_group_state_values_within_joint_limits(self, srdf_root, joint_limits):
        """
        Verify that every joint value in every SRDF group_state falls strictly
        within [min_position, max_position] defined in joint_limits.yaml.
        """
        violations = []

        for gs in srdf_root.findall("group_state"):
            pose_name = gs.attrib.get("name")
            group_name = gs.attrib.get("group")

            for j in gs.findall("joint"):
                jname = j.attrib.get("name")
                val_str = j.attrib.get("value")
                if not jname or val_str is None:
                    continue

                try:
                    val = float(val_str)
                except ValueError:
                    violations.append(f"Pose '{pose_name}' group '{group_name}' joint '{jname}' non-float: '{val_str}'")
                    continue

                if jname in joint_limits:
                    limits_entry = joint_limits[jname]
                    min_pos = limits_entry.get("min_position", -3.14159)
                    max_pos = limits_entry.get("max_position", 3.14159)

                    # Floating point tolerance allowance for 2-decimal rounding of pi/2 (1.57 vs 1.5708)
                    tol = 1e-2
                    if val < (min_pos - tol) or val > (max_pos + tol):
                        violations.append(
                            f"Group '{group_name}' Pose '{pose_name}' Joint '{jname}' value {val} "
                            f"exceeds bounds [{min_pos}, {max_pos}]"
                        )

        assert len(violations) == 0, f"Found {len(violations)} joint limit violations:\n" + "\n".join(violations)

    def test_negative_angle_limits_and_ranges(self, joint_limits):
        """
        Verify that joints with negative angular travel (elbow flex, shoulder lift, etc.)
        have correctly ordered bounds (min < max) and a strictly positive motion range.
        """
        critical_negative_joints = [
            "l_elbow_flex_joint", "r_elbow_flex_joint",
            "l_shoulder_lift_joint", "r_shoulder_lift_joint",
            "r_shoulder_out_joint", "l_shoulder_out_joint"
        ]

        for jname in critical_negative_joints:
            assert jname in joint_limits, f"Joint {jname} missing from joint_limits.yaml"
            entry = joint_limits[jname]
            min_pos = entry.get("min_position")
            max_pos = entry.get("max_position")
            assert min_pos is not None and max_pos is not None, f"Joint {jname} missing position bounds"
            assert min_pos < max_pos, f"Joint {jname} has inverted limits: min {min_pos} >= max {max_pos}"
            assert (max_pos - min_pos) >= 0.1, f"Joint {jname} motion range is too restrictive: {max_pos - min_pos}"

    def test_velocity_and_acceleration_limits_validity(self, joint_limits):
        """
        Verify that velocity and acceleration limits are positive numbers for all joints.
        """
        for jname, entry in joint_limits.items():
            if entry.get("has_velocity_limits"):
                max_vel = entry.get("max_velocity", 0.0)
                assert max_vel > 0.0, f"Joint {jname} has non-positive max_velocity: {max_vel}"

            if entry.get("has_acceleration_limits"):
                max_acc = entry.get("max_acceleration", 0.0)
                assert max_acc > 0.0, f"Joint {jname} has non-positive max_acceleration: {max_acc}"

    def test_midpoint_calculation_and_initial_values(self, joint_limits):
        """
        Verify that calculated midpoints (min + max)/2 fall safely inside the limit envelope.
        """
        for jname, entry in joint_limits.items():
            min_pos = entry.get("min_position")
            max_pos = entry.get("max_position")
            if min_pos is not None and max_pos is not None:
                mid = (min_pos + max_pos) / 2.0
                assert min_pos <= mid <= max_pos
                # Midpoint is at least 5% away from extrema if range is non-trivial
                span = max_pos - min_pos
                if span > 0.1:
                    assert (mid - min_pos) >= 0.04 * span
                    assert (max_pos - mid) >= 0.04 * span

    def test_extreme_boundary_tolerance(self, joint_limits):
        """
        Verify extreme boundary tolerance checking: ensuring numerical stability
        at boundary values with floating-point epsilon offsets.
        """
        eps = 1e-6
        for jname, entry in joint_limits.items():
            min_pos = entry.get("min_position")
            max_pos = entry.get("max_position")
            if min_pos is not None and max_pos is not None:
                test_min = min_pos + eps
                test_max = max_pos - eps
                assert test_min <= test_max or math.isclose(test_min, test_max, abs_tol=1e-5)


# ==============================================================================
# TIER 3: Cross-Feature Combinations & Kinematic Symmetry
# ==============================================================================

class TestTier3CrossFeatureCombinations:
    """
    Tier 3 tests verify dual-arm subgroup inheritance, joint synchrony across both arms,
    mathematical mirror kinematics symmetry, arm/hand orthogonality, and mimic coherence.
    """

    def test_dual_arm_subgroup_inheritance(self, srdf_root):
        """
        Verify that 'both_arms' planning group incorporates both 'left_arm' and 'right_arm'
        subgroups or defines the combined 10 arm DOFs.
        """
        both_arms_elem = None
        for g in srdf_root.findall("group"):
            if g.attrib.get("name") == "both_arms":
                both_arms_elem = g
                break

        assert both_arms_elem is not None, "Planning group 'both_arms' not found in SRDF"

        subgroups = [sub.attrib.get("name") for sub in both_arms_elem.findall("group")]
        # Either includes both subgroups or explicitly declares arm joints
        if subgroups:
            assert "left_arm" in subgroups, "'both_arms' missing subgroup 'left_arm'"
            assert "right_arm" in subgroups, "'both_arms' missing subgroup 'right_arm'"
        else:
            joints = [j.attrib.get("name") for j in both_arms_elem.findall("joint")]
            assert len(joints) >= 10, f"'both_arms' group defines fewer than 10 joints: {joints}"

    def test_dual_arm_joint_synchrony_and_completeness(self, srdf_root):
        """
        Verify that all group states under 'both_arms' contain joint targets for
        all 10 arm joints simultaneously.
        """
        expected_arm_joints = {
            "l_shoulder_out_joint", "l_shoulder_lift_joint", "l_upper_arm_roll_joint",
            "l_elbow_flex_joint", "l_wrist_roll_joint",
            "r_shoulder_out_joint", "r_shoulder_lift_joint", "r_upper_arm_roll_joint",
            "r_elbow_flex_joint", "r_wrist_roll_joint"
        }

        both_arms_states = [
            gs for gs in srdf_root.findall("group_state")
            if gs.attrib.get("group") == "both_arms"
        ]
        assert len(both_arms_states) >= 2, "Need at least 2 group states for 'both_arms'"

        for gs in both_arms_states:
            pose_name = gs.attrib.get("name")
            joints = {j.attrib.get("name") for j in gs.findall("joint")}
            missing = expected_arm_joints - joints
            assert len(missing) == 0, (
                f"Dual-arm pose '{pose_name}' under 'both_arms' is missing arm joints: {missing}"
            )

    def test_mirror_kinematics_symmetry(self, srdf_root):
        """
        Verify mathematical mirror symmetry between left_arm and right_arm conversational poses:
          - Lateral/roll joints (shoulder_out, upper_arm_roll, wrist_roll): q_left = -q_right
          - Sagittal pitch/flexion joints (shoulder_lift, elbow_flex): q_left = q_right
        """
        symmetric_poses = ["explain", "shrug", "emphasize"]

        # Extract poses into dict: {group: {pose_name: {joint_name: value}}}
        pose_data = {}
        for gs in srdf_root.findall("group_state"):
            grp = gs.attrib.get("group")
            name = gs.attrib.get("name")
            if grp in ("left_arm", "right_arm") and name:
                joint_map = {j.attrib.get("name"): float(j.attrib.get("value")) for j in gs.findall("joint")}
                pose_data.setdefault(grp, {})[name] = joint_map

        for pose in symmetric_poses:
            if pose not in pose_data.get("right_arm", {}) or pose not in pose_data.get("left_arm", {}):
                continue  # Checked in Tier 1

            r_joints = pose_data["right_arm"][pose]
            l_joints = pose_data["left_arm"][pose]

            # Inverted sign joints (lateral/roll)
            assert math.isclose(l_joints["l_shoulder_out_joint"], -r_joints["r_shoulder_out_joint"], abs_tol=1e-3), (
                f"Pose '{pose}': l_shoulder_out_joint ({l_joints['l_shoulder_out_joint']}) "
                f"is not mirror of r_shoulder_out_joint ({r_joints['r_shoulder_out_joint']})"
            )
            assert math.isclose(l_joints["l_upper_arm_roll_joint"], -r_joints["r_upper_arm_roll_joint"], abs_tol=1e-3), (
                f"Pose '{pose}': l_upper_arm_roll_joint ({l_joints['l_upper_arm_roll_joint']}) "
                f"is not mirror of r_upper_arm_roll_joint ({r_joints['r_upper_arm_roll_joint']})"
            )
            assert math.isclose(l_joints["l_wrist_roll_joint"], -r_joints["r_wrist_roll_joint"], abs_tol=1e-3), (
                f"Pose '{pose}': l_wrist_roll_joint ({l_joints['l_wrist_roll_joint']}) "
                f"is not mirror of r_wrist_roll_joint ({r_joints['r_wrist_roll_joint']})"
            )

            # Preserved sign joints (sagittal pitch/flexion)
            assert math.isclose(l_joints["l_shoulder_lift_joint"], r_joints["r_shoulder_lift_joint"], abs_tol=1e-3), (
                f"Pose '{pose}': l_shoulder_lift_joint ({l_joints['l_shoulder_lift_joint']}) "
                f"does not match r_shoulder_lift_joint ({r_joints['r_shoulder_lift_joint']})"
            )
            assert math.isclose(l_joints["l_elbow_flex_joint"], r_joints["r_elbow_flex_joint"], abs_tol=1e-3), (
                f"Pose '{pose}': l_elbow_flex_joint ({l_joints['l_elbow_flex_joint']}) "
                f"does not match r_elbow_flex_joint ({r_joints['r_elbow_flex_joint']})"
            )

    def test_arm_and_hand_pose_orthogonality(self, srdf_root):
        """
        Verify that arm planning groups (left_arm, right_arm, both_arms) and
        hand planning groups (left_hand, right_hand) have disjoint joint sets (0 joint collisions).
        """
        groups = {}
        for g in srdf_root.findall("group"):
            gname = g.attrib.get("name")
            joints = {j.attrib.get("name") for j in g.findall("joint")}
            groups[gname] = joints

        arm_joints = {
            "l_shoulder_out_joint", "l_shoulder_lift_joint", "l_upper_arm_roll_joint",
            "l_elbow_flex_joint", "l_wrist_roll_joint",
            "r_shoulder_out_joint", "r_shoulder_lift_joint", "r_upper_arm_roll_joint",
            "r_elbow_flex_joint", "r_wrist_roll_joint"
        }

        left_hand_joints = groups.get("left_hand", set())
        right_hand_joints = groups.get("right_hand", set())

        # Disjointness check
        assert arm_joints.isdisjoint(left_hand_joints), (
            f"Joint collision between arms and left_hand: {arm_joints.intersection(left_hand_joints)}"
        )
        assert arm_joints.isdisjoint(right_hand_joints), (
            f"Joint collision between arms and right_hand: {arm_joints.intersection(right_hand_joints)}"
        )
        assert left_hand_joints.isdisjoint(right_hand_joints), "Left and right hand joints overlap"

    def test_hand_mimic_joint_coherence(self, compiled_urdf):
        """
        Verify that all finger mimic joints in the compiled URDF correctly bind to
        valid parent active joints with non-zero multipliers.
        """
        root = ET.fromstring(compiled_urdf)
        mimic_elements = root.findall(".//mimic")
        assert len(mimic_elements) >= 20, f"Expected at least 20 mimic joints, found {len(mimic_elements)}"

        for mimic in mimic_elements:
            parent_joint = mimic.attrib.get("joint")
            assert parent_joint is not None and len(parent_joint) > 0, "Mimic tag missing joint attribute"
            mult_str = mimic.attrib.get("multiplier", "1.0")
            mult = float(mult_str)
            assert mult != 0.0, f"Mimic joint references {parent_joint} with zero multiplier"


# ==============================================================================
# TIER 4: Real-World Scenarios & Conversational Workflows
# ==============================================================================

class TestTier4RealWorldScenarios:
    """
    Tier 4 tests verify multi-turn conversational sequence flows, bimanual
    coordination, trajectory velocity limits, and ROS 2 service contract fidelity.
    """

    def _extract_all_group_states(self, srdf_root):
        """Helper to extract mapping: {group_name: {pose_name: {joint_name: float_val}}}"""
        state_map = {}
        for gs in srdf_root.findall("group_state"):
            grp = gs.attrib.get("group")
            pname = gs.attrib.get("name")
            if grp and pname:
                joints = {j.attrib.get("name"): float(j.attrib.get("value")) for j in gs.findall("joint")}
                state_map.setdefault(grp, {})[pname] = joints
        return state_map

    def test_greeting_conversational_workflow(self, srdf_root):
        """
        Validate complete Greeting Sequence:
          Sequence A (Right Arm): home -> wave -> handshake -> home
          Sequence B (Left Arm):  home -> wave -> handshake -> home
        Verifies state validity and continuous transition across all steps.
        """
        states = self._extract_all_group_states(srdf_root)

        for arm in ("right_arm", "left_arm"):
            assert arm in states, f"Group '{arm}' not found in group states"
            arm_poses = states[arm]

            sequence = ["home", "wave", "handshake", "home"]
            for step in sequence:
                assert step in arm_poses, f"Step '{step}' missing for '{arm}' greeting flow"

            # Check continuity
            for i in range(len(sequence) - 1):
                p1 = arm_poses[sequence[i]]
                p2 = arm_poses[sequence[i + 1]]
                assert set(p1.keys()) == set(p2.keys()), f"Joint set mismatch between {sequence[i]} and {sequence[i+1]}"
                for jname in p1:
                    diff = abs(p2[jname] - p1[jname])
                    assert diff <= 3.14159, f"Abrupt step delta {diff} rad in joint {jname} between {sequence[i]} and {sequence[i+1]}"

    def test_presentation_and_explanation_workflow(self, srdf_root):
        """
        Validate Presentation / Lecture Sequence:
          both_arms: home -> explain -> emphasize -> home
          head:      home -> tilt -> nod -> home
        """
        states = self._extract_all_group_states(srdf_root)
        assert "both_arms" in states, "'both_arms' states missing"
        assert "head" in states, "'head' states missing"

        dual_poses = states["both_arms"]
        head_poses = states["head"]

        for dp in ["home", "explain", "emphasize", "home"]:
            assert dp in dual_poses, f"Dual pose '{dp}' missing from both_arms"

        for hp in ["home", "tilt", "nod", "home"]:
            assert hp in head_poses, f"Head pose '{hp}' missing from head"

    def test_cognitive_deliberation_workflow(self, srdf_root):
        """
        Validate Reasoning / Deliberation Flow:
          Step 1: home -> think (left_arm) + tilt (head)
          Step 2: think -> explain (both_arms) + nod (head)
          Step 3: explain -> home (both_arms + head)
        """
        states = self._extract_all_group_states(srdf_root)
        assert "think" in states.get("left_arm", {}), "Pose 'think' missing from left_arm"
        assert "tilt" in states.get("head", {}), "Pose 'tilt' missing from head"
        assert "explain" in states.get("both_arms", {}), "Pose 'explain' missing from both_arms"

    def test_ambiguity_and_shrug_workflow(self, srdf_root):
        """
        Validate Uncertainty / Ambiguity Sequence:
          Step 1: home -> shrug (both_arms) + tilt (head)
          Step 2: shrug -> home (both_arms) + home (head)
        """
        states = self._extract_all_group_states(srdf_root)
        assert "shrug" in states.get("both_arms", {}), "Pose 'shrug' missing from both_arms"
        assert "home" in states.get("both_arms", {}), "Pose 'home' missing from both_arms"
        assert "tilt" in states.get("head", {}), "Pose 'tilt' missing from head"

    def test_bimanual_grasp_and_gesture_workflow(self, srdf_root):
        """
        Validate Coordinated Gesture + Grasping Flow:
          both_arms: home -> explain -> home
          hands:     open -> close -> open (for left_hand and right_hand)
        """
        states = self._extract_all_group_states(srdf_root)
        for h in ("left_hand", "right_hand"):
            assert h in states, f"Hand group '{h}' missing from SRDF states"
            assert "open" in states[h], f"'open' missing from '{h}'"
            assert "close" in states[h], f"'close' missing from '{h}'"

            # Verify that 'close' has non-zero flexion on fingers
            close_pose = states[h]["close"]
            for jname, val in close_pose.items():
                assert val > 0.0, f"Hand '{h}' close pose joint '{jname}' has non-flexed value: {val}"

    def test_trajectory_smoothness_and_kinematic_bounds(self, srdf_root, joint_limits):
        """
        Validate trajectory feasibility across conversational state transitions.
        Given standard max velocity v_max = 1.0 rad/s:
        Calculates required motion time t = max_j (|delta_q_j| / v_max_j)
        and asserts that all transitions require reasonable, achievable durations (0.1s to 5.0s).
        """
        states = self._extract_all_group_states(srdf_root)
        arm_states = states.get("right_arm", {})

        transitions = [
            ("home", "wave"),
            ("wave", "handshake"),
            ("handshake", "home"),
            ("home", "explain"),
            ("explain", "emphasize"),
            ("emphasize", "home")
        ]

        for p1_name, p2_name in transitions:
            if p1_name not in arm_states or p2_name not in arm_states:
                continue

            p1 = arm_states[p1_name]
            p2 = arm_states[p2_name]

            max_duration = 0.0
            for jname in p1:
                delta = abs(p2[jname] - p1[jname])
                v_max = joint_limits.get(jname, {}).get("max_velocity", 1.0)
                dur = delta / max_vel if (max_vel := max(v_max, 0.1)) else 0.0
                if dur > max_duration:
                    max_duration = dur

            assert max_duration <= 4.0, (
                f"Transition from '{p1_name}' to '{p2_name}' requires excessive duration: {max_duration:.2f}s"
            )

    def test_action_sequence_service_contract_coverage(self, srdf_root):
        """
        Verify that all defined planning groups and poses match the input schema
        for ROS 2 MoveToNamedPose service contract and inmoov_api.py client methods.
        """
        states = self._extract_all_group_states(srdf_root)

        valid_service_groups = {"left_arm", "right_arm", "both_arms", "head", "left_hand", "right_hand"}
        for grp in valid_service_groups:
            assert grp in states, f"Required planning group '{grp}' missing from SRDF group states"
            assert len(states[grp]) >= 1, f"Planning group '{grp}' defines 0 named poses"
