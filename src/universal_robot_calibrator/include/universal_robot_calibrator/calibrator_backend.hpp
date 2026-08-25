#ifndef UNIVERSAL_ROBOT_CALIBRATOR_CALIBRATOR_BACKEND_HPP_
#define UNIVERSAL_ROBOT_CALIBRATOR_CALIBRATOR_BACKEND_HPP_

#include <rclcpp/rclcpp.hpp>
#include <urdf/model.h>
#include <string>
#include <vector>
#include <map>

namespace universal_robot_calibrator
{

struct CalibratedLimit {
    double min_position;
    double max_position;
};

class CalibratorBackend : public rclcpp::Node
{
public:
    explicit CalibratorBackend(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~CalibratorBackend() override = default;

    bool parse_urdf(const std::string& urdf_path);
    void generate_yaml(const std::string& output_path);
    void update_limit(const std::string& joint_name, double min_pos, double max_pos);

private:
    urdf::Model urdf_model_;
    std::map<std::string, CalibratedLimit> calibrated_limits_;
    std::vector<std::string> active_joints_;
};

} // namespace universal_robot_calibrator

#endif // UNIVERSAL_ROBOT_CALIBRATOR_CALIBRATOR_BACKEND_HPP_
