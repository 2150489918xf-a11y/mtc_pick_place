// Canonical MTC request entry point used by both M2 input adapters.
#include "mtc_pick_place/pick_place.hpp"

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <iostream>

using Json = nlohmann::json;

int main(int argc, char** argv)
{
  Json output = { { "executable", false }, { "status", "error" } };
  int code = 1;
  try {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    options.automatically_declare_parameters_from_overrides(true);
    std::cin >> std::ws;
    Json input;
    std::cin >> input;
    options.append_parameter_override("robot_description", input.at("urdf").get<std::string>());
    options.append_parameter_override("robot_description_semantic", input.at("srdf").get<std::string>());
    options.append_parameter_override("robot_description_kinematics.arm.kinematics_solver",
                                      "kdl_kinematics_plugin/KDLKinematicsPlugin");
    options.append_parameter_override("ompl.planning_plugin", "ompl_interface/OMPLPlanner");
    auto node = std::make_shared<rclcpp::Node>("mtc_m2_offline", options);
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto robot = loader.getModel();
    const auto request = mtc_pick_place::parse_request(input.at("request"));
    const auto started = std::chrono::steady_clock::now();
    output = mtc_pick_place::plan_pick_place(node, robot, request);
    output["planning_seconds"] =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    code = output["status"] == "planned" ? 0 : 2;
  } catch (const std::exception& error) {
    output["reason"] = error.what();
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  std::cout << "M2_RESULT " << output.dump() << std::endl;
  return code;
}
