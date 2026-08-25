#include "universal_robot_calibrator/calibrator_backend.hpp"

#include <fstream>
#include <iomanip>
#include <sstream>

namespace universal_robot_calibrator
{

CalibratorBackend::CalibratorBackend(const rclcpp::NodeOptions & options)
: Node("calibrator_backend", options)
{
    RCLCPP_INFO(this->get_logger(), "Universal Robot Calibrator Backend Initialized.");
    
    this->declare_parameter<std::string>("urdf_path", "");
    std::string urdf_path;
    this->get_parameter("urdf_path", urdf_path);

    if (!urdf_path.empty()) {
        parse_urdf(urdf_path);
    } else {
        RCLCPP_WARN(this->get_logger(), "No URDF path provided! Please provide ~urdf_path");
    }
}

bool CalibratorBackend::parse_urdf(const std::string& urdf_path)
{
    RCLCPP_INFO(this->get_logger(), "Parsing URDF: %s", urdf_path.c_str());
    
    if (!urdf_model_.initFile(urdf_path)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF file.");
        return false;
    }

    RCLCPP_INFO(this->get_logger(), "Successfully parsed URDF for robot: %s", urdf_model_.getName().c_str());

    for (const auto& joint_pair : urdf_model_.joints_) {
        const auto& joint = joint_pair.second;
        if (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::PRISMATIC) {
            active_joints_.push_back(joint->name);
            if (joint->limits) {
                calibrated_limits_[joint->name] = {joint->limits->lower, joint->limits->upper};
                RCLCPP_INFO(this->get_logger(), "Found active joint: %s (Limits: [%.3f, %.3f])", 
                    joint->name.c_str(), joint->limits->lower, joint->limits->upper);
            }
        }
    }
    return true;
}

void CalibratorBackend::update_limit(const std::string& joint_name, double min_pos, double max_pos)
{
    if (calibrated_limits_.find(joint_name) != calibrated_limits_.end()) {
        calibrated_limits_[joint_name].min_position = min_pos;
        calibrated_limits_[joint_name].max_position = max_pos;
        RCLCPP_INFO(this->get_logger(), "Updated limits for %s to [%.3f, %.3f]", joint_name.c_str(), min_pos, max_pos);
    }
}

void CalibratorBackend::generate_yaml(const std::string& output_path)
{
    std::ofstream out_file(output_path);
    if (!out_file.is_open()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open output file: %s", output_path.c_str());
        return;
    }

    out_file << "joint_limits:\n";
    for (const auto& joint_name : active_joints_) {
        const auto& limits = calibrated_limits_[joint_name];
        out_file << "  " << joint_name << ":\n";
        out_file << "    has_acceleration_limits: true\n";
        out_file << "    has_position_limits: true\n";
        out_file << "    has_velocity_limits: true\n";
        out_file << "    max_acceleration: 1.0\n";
        out_file << "    max_position: " << std::fixed << std::setprecision(5) << limits.max_position << "\n";
        out_file << "    max_velocity: 0.0\n";
        out_file << "    min_position: " << std::fixed << std::setprecision(5) << limits.min_position << "\n";
    }

    out_file.close();
    RCLCPP_INFO(this->get_logger(), "Successfully generated MoveIt joint_limits.yaml at: %s", output_path.c_str());
}

} // namespace universal_robot_calibrator

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<universal_robot_calibrator::CalibratorBackend>();
    
    // Test logic for the digital twin (In production, this would be a service or interactive loop)
    // node->update_limit("head_pan_joint", -1.0, 1.0);
    // node->generate_yaml("/tmp/calibrated_joint_limits.yaml");
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
