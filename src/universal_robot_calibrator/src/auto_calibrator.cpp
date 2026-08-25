#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <fstream>
#include <iomanip>

namespace universal_robot_calibrator {

class AutoCalibrator : public rclcpp::Node {
public:
    AutoCalibrator(const rclcpp::NodeOptions& options) 
    : Node("auto_calibrator", options) {
        RCLCPP_INFO(this->get_logger(), "Autonomous FCL Calibrator Initialized.");
    }

    void run_calibration() {
        robot_model_loader::RobotModelLoader robot_model_loader(shared_from_this(), "robot_description");
        const moveit::core::RobotModelPtr& kinematic_model = robot_model_loader.getModel();
        
        if (!kinematic_model) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load Robot Model. Ensure robot_description is published.");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Model Frame: %s", kinematic_model->getModelFrame().c_str());

        planning_scene::PlanningScene planning_scene(kinematic_model);
        moveit::core::RobotState& current_state = planning_scene.getCurrentStateNonConst();
        current_state.setToDefaultValues();

        collision_detection::CollisionRequest collision_request;
        collision_detection::CollisionResult collision_result;
        
        std::map<std::string, std::pair<double, double>> calibrated_limits;
        const double step_size = 0.05; // rad
        const double max_search = 3.14;

        for (const auto& joint : kinematic_model->getActiveJointModels()) {
            if (joint->getType() == moveit::core::JointModel::REVOLUTE) {
                RCLCPP_INFO(this->get_logger(), "Calibrating joint: %s", joint->getName().c_str());
                double max_safe = 0.0;
                double min_safe = 0.0;

                // Positive Sweep
                for (double angle = 0.0; angle <= max_search; angle += step_size) {
                    current_state.setJointPositions(joint, &angle);
                    current_state.update();
                    collision_result.clear();
                    planning_scene.checkSelfCollision(collision_request, collision_result, current_state);
                    
                    if (collision_result.collision) {
                        RCLCPP_INFO(this->get_logger(), "Collision detected at +%.2f for %s", angle, joint->getName().c_str());
                        break;
                    }
                    max_safe = angle;
                }

                current_state.setToDefaultValues();

                // Negative Sweep
                for (double angle = 0.0; angle >= -max_search; angle -= step_size) {
                    current_state.setJointPositions(joint, &angle);
                    current_state.update();
                    collision_result.clear();
                    planning_scene.checkSelfCollision(collision_request, collision_result, current_state);
                    
                    if (collision_result.collision) {
                        RCLCPP_INFO(this->get_logger(), "Collision detected at %.2f for %s", angle, joint->getName().c_str());
                        break;
                    }
                    min_safe = angle;
                }
                
                calibrated_limits[joint->getName()] = {min_safe, max_safe};
                current_state.setToDefaultValues();
            }
        }

        // Generate output
        std::ofstream out_file("auto_joint_limits.yaml");
        out_file << "joint_limits:\n";
        for (const auto& kv : calibrated_limits) {
            out_file << "  " << kv.first << ":\n";
            out_file << "    has_position_limits: true\n";
            out_file << "    min_position: " << std::fixed << std::setprecision(4) << kv.second.first << "\n";
            out_file << "    max_position: " << std::fixed << std::setprecision(4) << kv.second.second << "\n";
        }
        out_file.close();
        
        RCLCPP_INFO(this->get_logger(), "Calibration complete! Saved to auto_joint_limits.yaml");
    }
};

} // namespace universal_robot_calibrator

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<universal_robot_calibrator::AutoCalibrator>(rclcpp::NodeOptions());
    
    // We must wait for robot_description to be available, so we run the calibration in a separate thread or timer
    // For this prototype, we'll just run it directly
    node->run_calibration();
    
    rclcpp::shutdown();
    return 0;
}
