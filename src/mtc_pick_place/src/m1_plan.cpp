// M1 regression input. It builds the canonical request and uses the same
// planning core as the direct-pose and legacy-snapshot adapters.
#include "mtc_pick_place/pick_place.hpp"

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <iostream>
#include <string>

namespace mtc = mtc_pick_place;
using Json = nlohmann::json;
using Pose = Eigen::Isometry3d;

namespace {

Json matrix(const Pose& pose)
{
  Json rows = Json::array();
  for (int row = 0; row < 4; ++row) {
    Json line = Json::array();
    for (int col = 0; col < 4; ++col) line.push_back(pose.matrix()(row, col));
    rows.push_back(std::move(line));
  }
  return rows;
}

struct Fixture
{
  Pose object = Pose::Identity();
  Pose pre = Pose::Identity();
  Pose grasp = Pose::Identity();
  Pose lift = Pose::Identity();
  Pose place = Pose::Identity();
  Pose destination = Pose::Identity();
  Pose barrier = Pose::Identity();
  Eigen::Vector3d shift = Eigen::Vector3d(0., -0.100, 0.);
  std::string shape = "cylinder";

  Fixture(const std::string& kind, bool blocked)
  {
    if (kind != "cylinder" && kind != "box") throw std::runtime_error("unsupported_shape");
    shape = kind;
    object.translation() = Eigen::Vector3d(0.400, -0.120, 0.105);
    if (kind == "box") object.linear() = Eigen::AngleAxisd(-M_PI / 24, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Quaterniond orientation(0.49892946161930185, 0.056640771400300466, 0.8641711769176167,
                                         -0.03270156461507154);
    grasp = object;
    grasp.linear() = orientation.normalized().toRotationMatrix();
    grasp.translate(Eigen::Vector3d(0., 0., -0.1425));
    pre = grasp;
    pre.translate(Eigen::Vector3d(0., 0., -0.080));
    lift = grasp;
    lift.translation().z() += 0.060;
    place = grasp;
    place.translation() += shift;
    destination = object;
    destination.translation() += shift;
    if (blocked) {
      barrier.translation() = object.translation() + 0.65 * shift;
      barrier.translation().z() = 0.036;
    }
  }

  Json request(const std::string& kind) const
  {
    Json goals = { { "pregrasp", matrix(pre) }, { "grasp", matrix(grasp) }, { "lift", matrix(lift) } };
    Json target = { { "id", "target" }, { "shape", shape }, { "pose", matrix(object) } };
    if (shape == "cylinder") {
      target["diameter"] = 0.055;
      target["height"] = 0.210;
    } else {
      target["size"] = { 0.065, 0.055, 0.210 };
    }
    Json support = { { "id", "table" }, { "size", { 0.54, 0.80, 0.04 } }, { "pose", matrix(Pose::Identity()) } };
    support["pose"][0][3] = 0.450;
    support["pose"][2][3] = -0.020;
    Json scene = { { "support", support }, { "obstacles", Json::array() }, { "wrist", Json::array() } };
    if (kind == "blocked") {
      scene["obstacles"].push_back(
          { { "id", "barrier" }, { "size", { 0.012, 0.006, 0.072 } }, { "pose", matrix(barrier) } });
    }
    Pose tcp = Pose::Identity();
    tcp.translation() = Eigen::Vector3d(0., 0., 0.1425);
    return { { "schema", mtc::PickPlaceRequest::schema },
             { "template", mtc::PickPlaceRequest::template_name },
             { "request_id", "m1_" + kind },
             { "start", { 0., 0., 0., 0., 0., 0., 0.040 } },
             { "preopen", 0.080 },
             { "grasp_width", 0.055 },
             { "target", target },
             { "goals", goals },
             { "placement", { { "object", matrix(destination) }, { "hand", matrix(place) } } },
             { "scene", scene },
             { "tcp", matrix(tcp) },
             { "motion",
               { { "support_clearance_m", 0.003 },
                 { "cartesian_step_m", 0.003 },
                 { "max_joint_jump_rad", 0.15 },
                 { "pregrasp_timeout_s", 3.0 },
                 { "max_solutions", 1 } } } };
  }
};

}  // namespace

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
    auto node = std::make_shared<rclcpp::Node>("mtc_m1_offline", options);
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto robot = loader.getModel();
    const std::string shape = input.at("shape").get<std::string>();
    const bool blocked = input.at("blocked").get<bool>();
    const Fixture fixture(shape, blocked);
    const auto request = mtc::parse_request(fixture.request(blocked ? "blocked" : shape));
    output = mtc::plan_pick_place(node, robot, request);
    output["shape"] = shape;
    output["blocked"] = blocked;
    code = output["status"] == "planned" ? 0 : 2;
  } catch (const std::exception& error) {
    output["reason"] = error.what();
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  std::cout << "M1_RESULT " << output.dump() << std::endl;
  return code;
}
