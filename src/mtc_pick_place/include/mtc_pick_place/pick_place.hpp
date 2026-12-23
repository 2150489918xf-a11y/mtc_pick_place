// Reusable MTC pick-place planning core. It plans one private scene and never
// sends trajectories to a controller.
#pragma once

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <string>
#include <vector>

namespace mtc_pick_place {

using Json = nlohmann::json;
using Pose = Eigen::Isometry3d;

struct BoxSpec
{
  std::string id;
  Eigen::Vector3d size = Eigen::Vector3d::Zero();
  Pose pose = Pose::Identity();
};

struct PickPlaceRequest
{
  static constexpr const char* schema = "cobot_magic_mtc/1";
  static constexpr const char* template_name = "pick_place";

  Json raw;
  std::string request_id;
  Json ticket;

  std::array<std::string, 7> joint_names{ "joint1", "joint2", "joint3", "joint4",
                                          "joint5", "joint6", "gripper" };
  std::array<double, 7> start{};
  double preopen = 0.080;
  double grasp_width = 0.055;

  Pose pregrasp = Pose::Identity();
  Pose grasp = Pose::Identity();
  Pose lift = Pose::Identity();
  Pose placement_object = Pose::Identity();
  Pose placement_hand = Pose::Identity();

  std::string target_id = "target";
  std::string target_shape = "cylinder";
  double target_diameter = 0.055;
  double target_height = 0.210;
  Pose target_pose = Pose::Identity();
  Eigen::Vector3d target_box_size = Eigen::Vector3d::Zero();

  BoxSpec support;
  std::vector<BoxSpec> obstacles;
  std::vector<BoxSpec> wrist;

  Pose tcp = Pose::Identity();

  double support_clearance = 0.003;
  double cartesian_step = 0.003;
  double max_joint_jump = 0.15;
  double pregrasp_timeout = 3.0;
  int max_solutions = 1;
};

// Validate and parse the canonical request. Throws std::runtime_error with a
// stable reason string for invalid input.
PickPlaceRequest parse_request(const Json& input);

// Plan and independently inspect the solution. Returns JSON with status
// "planned" or "no_solution"; throws on invalid request/model errors.
Json plan_pick_place(const rclcpp::Node::SharedPtr& node,
                     const moveit::core::RobotModelPtr& robot,
                     const PickPlaceRequest& request);

}  // namespace mtc_pick_place
