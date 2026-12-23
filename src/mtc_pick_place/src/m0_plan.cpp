// M0: private planning scene, no controllers, no MTC execution or introspection.
#include <geometric_shapes/shapes.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_msgs/msg/workspace_parameters.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <sstream>

namespace mtc = moveit::task_constructor;
using Json = nlohmann::json;
using Pose = Eigen::Isometry3d;
using State = moveit::core::RobotState;
using Scene = planning_scene::PlanningScene;
using Joints = std::array<double, 7>;
const std::array<std::string, 7> names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"};
const std::array<std::string, 3> phases = {"preopen", "pregrasp", "approach"};

void require(bool condition, const std::string& error)
{
  if (!condition) throw std::runtime_error(error);
}

// Synthetic fixture. TCP is specified relative to link6, not baked into tcp_link.
struct Fixture
{
  Pose grasp = Pose::Identity();
  Pose pre = Pose::Identity();
  static constexpr double opening = .080, travel = .080, tcp = .1425;

  Fixture(Scene& scene, bool unreachable)
  {
    auto& start = scene.getCurrentStateNonConst();
    start.setToDefaultValues();
    const double initial_width = .040;
    start.setJointPositions("gripper", &initial_width);
    start.update();
    Pose table = Pose::Identity();
    table.translation() = Eigen::Vector3d(.45, 0., -.02);
    auto world = scene.getWorldNonConst();
    world->addToObject("table", std::make_shared<shapes::Box>(.54, .80, .04), table);
    Pose object = Pose::Identity();
    object.translation() = Eigen::Vector3d(unreachable ? 2. : .43, -.056, .105);
    world->addToObject("target", std::make_shared<shapes::Cylinder>(.0275, .21), object);
    grasp = object;
    grasp.linear() = Eigen::Quaterniond(.49892946161930185, .056640771400300466,
                                       .8641711769176167, -.03270156461507154).normalized().toRotationMatrix();
    grasp.translate(Eigen::Vector3d(0., 0., -tcp));
    pre = grasp;
    pre.translate(Eigen::Vector3d(0., 0., -travel));
  }
};

void build(mtc::Task& task, const rclcpp::Node::SharedPtr& node, const planning_scene::PlanningScenePtr& scene, const Fixture& f)
{
  task.setRobotModel(scene->getRobotModel());
  task.add(std::make_unique<mtc::stages::FixedState>("start", scene));
  auto jaw = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  jaw->setProperty("max_step", .001);
  jaw->setTimeParameterization(nullptr);
  auto open = std::make_unique<mtc::stages::MoveTo>(phases[0], jaw);
  open->setGroup("gripper");
  open->setGoal(std::map<std::string, double>{{"gripper", f.opening}});
  task.add(std::move(open));

  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node);
  moveit_msgs::msg::WorkspaceParameters workspace;
  workspace.header.frame_id = "base_link";
  workspace.min_corner.set__x(-2.5).set__y(-2.5).set__z(-2.5);
  workspace.max_corner.set__x(2.5).set__y(2.5).set__z(2.5);
  pipeline->setProperty("workspace_parameters", workspace);
  pipeline->setProperty("goal_position_tolerance", .0001);
  pipeline->setProperty("goal_orientation_tolerance", .0002);
  auto move = std::make_unique<mtc::stages::MoveTo>(phases[1], pipeline);
  move->setGroup("arm");
  move->setTimeout(2.0);
  move->setIKFrame("link6");
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "base_link";
  const auto p = f.pre.translation();
  const Eigen::Quaterniond q(f.pre.linear());
  goal.pose.position.set__x(p.x()).set__y(p.y()).set__z(p.z());
  goal.pose.orientation.set__x(q.x()).set__y(q.y()).set__z(q.z()).set__w(q.w());
  move->setGoal(goal);
  task.add(std::move(move));

  auto line = std::make_shared<mtc::solvers::CartesianPath>();
  line->setStepSize(.003);
  line->setMinFraction(1.0);
  line->setTimeParameterization(nullptr);  // export geometry, without time resampling
  auto approach = std::make_unique<mtc::stages::MoveRelative>(phases[2], line);
  approach->setGroup("arm");
  approach->setIKFrame("link6");
  geometry_msgs::msg::Vector3Stamped direction;
  direction.header.frame_id = "base_link";
  const Eigen::Vector3d d = f.grasp.translation() - f.pre.translation();
  direction.vector.set__x(d.x()).set__y(d.y()).set__z(d.z());
  approach->setDirection(direction);
  task.add(std::move(approach));
}

Joints values(const State& state)
{
  Joints q;
  for (size_t j = 0; j < q.size(); ++j) {
    q[j] = state.getVariablePosition(names[j]);
    require(std::isfinite(q[j]), "non_finite_joint");
  }
  return q;
}

// Walk the selected solution only. Check interpolated samples against the entire robot.
void inspect(const mtc::Task& task, const Scene& scene, const Fixture& f, Json& out)
{
  auto* seq = dynamic_cast<const mtc::SolutionSequence*>(task.solutions().front().get());
  require(seq != nullptr, "unexpected_solution_type");
  State prev(scene.getCurrentState());
  size_t stage = 0;
  Json segments = Json::array();
  for (const auto* part : seq->solutions()) {
    const auto* sub = dynamic_cast<const mtc::SubTrajectory*>(part);
    require(sub && sub->creator(), "missing_subtrajectory");
    if (sub->creator() == task.findChild("start")) continue;
    require(stage < phases.size() && sub->creator() == task.findChild(phases[stage]), "stage_order");
    const auto traj = sub->trajectory();
    require(traj && traj->getWayPointCount() >= 2, "empty_trajectory");
    Json path = Json::array({values(prev)});
    double line_error = 0.;
    for (size_t i = 0; i < traj->getWayPointCount(); ++i) {
      const auto& next = traj->getWayPoint(i);
      const auto a = values(prev), b = values(next);
      int steps = 1;
      for (size_t j = 0; j < a.size(); ++j) {
        const double delta = std::abs(a[j] - b[j]);
        const bool active = stage == 0 ? j == 6 : j < 6;
        if (i == 0 || !active) require(delta < 1e-9, "discontinuous_or_wrong_group");
        if (stage == 2) require(delta < .15, "cartesian_joint_jump");
        steps = std::max(steps, int(std::ceil(delta / (j == 6 ? .001 : .008))));
      }
      State sample(prev);
      for (int k = 1; k <= steps; ++k) {
        prev.interpolate(next, double(k) / steps, sample);
        sample.update();
        require(sample.satisfiesBounds() && !scene.isStateColliding(sample), "invalid_path_state");
        if (stage == 2) {
          const Pose local = f.pre.inverse() * sample.getGlobalLinkTransform("link6");
          line_error = std::max(line_error, local.translation().head<2>().norm());
          require(line_error <= .0005 && local.translation().z() >= -.0005 &&
                  local.translation().z() <= f.travel + .0005 && Eigen::AngleAxisd(local.linear()).angle() <= .002,
                  "off_approach_line");
        }
        if (i) path.push_back(values(sample));
      }
      prev = next;
    }
    require(std::abs(values(prev)[6] - f.opening) < 1e-9, "opening_mismatch");
    Json row = {{"name", phases[stage]}, {"raw_points", traj->getWayPointCount()}, {"path", std::move(path)}};
    if (stage > 0) {
      const auto& target = stage == 1 ? f.pre : f.grasp;
      const Pose error = target.inverse() * prev.getGlobalLinkTransform("link6");
      const double angle = Eigen::AngleAxisd(error.linear()).angle();
      require(error.translation().norm() <= .0005 && angle <= .002, "endpoint_error");
      row["error_m"] = error.translation().norm();
      row["error_rad"] = angle;
    }
    if (stage == 2) row["line_error_m"] = line_error;
    segments.push_back(std::move(row));
    ++stage;
  }
  require(stage == phases.size(), "incomplete_solution");
  out["segments"] = std::move(segments);
  out["joint_names"] = names;
}

int main(int argc, char** argv)
{
  Json out = {{"executable", false}, {"status", "error"}};
  int code = 1;
  try {
    Json input;
    std::cin >> input;
    const bool far = input.at("unreachable").get<bool>();
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
    options.automatically_declare_parameters_from_overrides(true);
    options.append_parameter_override("robot_description", input.at("urdf").get<std::string>());
    options.append_parameter_override("robot_description_semantic", input.at("srdf").get<std::string>());
    options.append_parameter_override("robot_description_kinematics.arm.kinematics_solver",
                                      std::string("kdl_kinematics_plugin/KDLKinematicsPlugin"));
    options.append_parameter_override("ompl.planning_plugin", std::string("ompl_interface/OMPLPlanner"));
    auto node = std::make_shared<rclcpp::Node>("mtc_m0_offline", options);
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto model = loader.getModel();
    require(model && model->hasJointModelGroup("arm") && model->hasJointModelGroup("gripper") &&
            model->getJointModelGroup("arm")->getSolverInstance(), "model_or_ik_unavailable");
    auto scene = std::make_shared<Scene>(model);
    Fixture fixture(*scene, far);
    mtc::Task task("m0", false);
    build(task, node, scene, fixture);
    if (task.plan(1)) {
      inspect(task, *scene, fixture, out);
      out["status"] = "planned";
      code = 0;
    } else {
      std::ostringstream reason;
      task.explainFailure(reason);
      out["reason"] = reason.str();
      out["status"] = "no_solution";
      for (auto name : {"start", "preopen", "pregrasp", "approach"}) {
        auto* stage = task.findChild(name);
        if (stage && stage->numFailures() && stage->solutions().empty()) {
          out["failed_stage"] = name;
          break;
        }
      }
      code = 2;
    }
  } catch (const std::exception& e) {
    out["reason"] = e.what();
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  std::cout << "M0_RESULT " << out.dump() << std::endl;
  return code;
}
