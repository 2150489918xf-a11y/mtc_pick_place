#include <geometric_shapes/shapes.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/robot_state/attached_body.h>
#include <array>
#include <map>
#include <moveit_msgs/msg/workspace_parameters.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace mtc = moveit::task_constructor;
using Json = nlohmann::json;
using Pose = Eigen::Isometry3d;
using Scene = planning_scene::PlanningScene;

using State = moveit::core::RobotState;
using Joints = std::array<double, 7>;
const std::array<std::string, 7> names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"};

void require(bool ok, const std::string& reason)
{
  if (!ok) throw std::runtime_error(reason);
}

geometry_msgs::msg::PoseStamped pose_msg(const Pose& pose)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "base_link";
  const auto p = pose.translation();
  const Eigen::Quaterniond q(pose.linear());
  msg.pose.position.set__x(p.x()).set__y(p.y()).set__z(p.z());
  msg.pose.orientation.set__x(q.x()).set__y(q.y()).set__z(q.z()).set__w(q.w());
  return msg;
}

geometry_msgs::msg::Vector3Stamped vector_msg(const Eigen::Vector3d& value)
{
  geometry_msgs::msg::Vector3Stamped msg;
  msg.header.frame_id = "base_link";
  msg.vector.set__x(value.x()).set__y(value.y()).set__z(value.z());
  return msg;
}

std::unique_ptr<mtc::stages::MoveRelative> relative(const std::string& name,
                                                     const mtc::solvers::CartesianPathPtr& solver,
                                                     const Eigen::Vector3d& delta)
{
  require(delta.norm() > 1e-6, "zero_relative_motion:" + name);
  auto stage = std::make_unique<mtc::stages::MoveRelative>(name, solver);
  stage->setGroup("arm");
  stage->setIKFrame("link6");
  stage->setDirection(vector_msg(delta));
  stage->setMinMaxDistance(delta.norm(), delta.norm());
  return stage;
}

struct Fixture
{
  Pose grasp, pre, lift, place, retreat, object = Pose::Identity();
  Eigen::Vector3d shift;
  std::string shape_name;
  static constexpr double opening = .080;
  static constexpr double tcp = .1425;

  Fixture(Scene& scene, const std::string& kind, bool blocked)
  {
    require(kind == "cylinder" || kind == "box", "unsupported_shape");
    shape_name = kind;
    auto& state = scene.getCurrentStateNonConst();
    state.setToDefaultValues();
    const double initial_width = .040;
    state.setJointPositions("gripper", &initial_width);
    state.update();
    Pose table = Pose::Identity();
    table.translation() = Eigen::Vector3d(.45, 0., -.02);
    auto world = scene.getWorldNonConst();
    world->addToObject("table", std::make_shared<shapes::Box>(.54, .80, .04), table);
    object.translation() = Eigen::Vector3d(.40, -.120, .105);
    if (kind == "box") object.linear() = Eigen::AngleAxisd(-M_PI / 24, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    if (kind == "cylinder")
      world->addToObject("target", std::make_shared<shapes::Cylinder>(.0275, .21), object);
    else
      world->addToObject("target", std::make_shared<shapes::Box>(.065, .055, .21), object);
    const Eigen::Quaterniond orientation(.49892946161930185, .056640771400300466,
                                         .8641711769176167, -.03270156461507154);
    grasp = object;
    grasp.linear() = orientation.normalized().toRotationMatrix();
    grasp.translate(Eigen::Vector3d(0., 0., -tcp));
    pre = grasp;
    pre.translate(Eigen::Vector3d(0., 0., -.080));
    lift = grasp;
    lift.translation().z() += .060;
    shift = Eigen::Vector3d(0., -.100, 0.);
    if (blocked) {
      Pose barrier = Pose::Identity();
      // Keep clear of the open fingers at A, intersect the carried object at 60 mm lift.
      barrier.translation() = object.translation() + .65 * shift;
      barrier.translation().z() = .036;
      world->addToObject("barrier", std::make_shared<shapes::Box>(.012, .006, .072), barrier);
    }
    place = grasp;
    place.translation() += shift;
    retreat = place;
    retreat.translate(Eigen::Vector3d(0., 0., -.080));
  }
};

mtc::Task make_task(const rclcpp::Node::SharedPtr& node, const planning_scene::PlanningScenePtr& scene, const Fixture& f)
{
  mtc::Task task("m1_" + f.shape_name, false);
  task.setRobotModel(scene->getRobotModel());
  task.add(std::make_unique<mtc::stages::FixedState>("start", scene));

  auto pick = std::make_unique<mtc::SerialContainer>("pick");
  auto jaw = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  jaw->setProperty("max_step", .001);
  jaw->setTimeParameterization(nullptr);

  auto open = std::make_unique<mtc::stages::MoveTo>("preopen", jaw);
  open->setGroup("gripper");
  open->setGoal(std::map<std::string, double>{{"gripper", Fixture::opening}});
  pick->add(std::move(open));

  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node);
  moveit_msgs::msg::WorkspaceParameters workspace;
  workspace.header.frame_id = "base_link";
  workspace.min_corner.set__x(-2.5).set__y(-2.5).set__z(-2.5);
  workspace.max_corner.set__x(2.5).set__y(2.5).set__z(2.5);
  pipeline->setProperty("workspace_parameters", workspace);
  pipeline->setProperty("goal_position_tolerance", .0001);
  pipeline->setProperty("goal_orientation_tolerance", .0002);
  auto pregrasp = std::make_unique<mtc::stages::MoveTo>("pregrasp", pipeline);
  pregrasp->setGroup("arm");
  pregrasp->setTimeout(3.0);
  pregrasp->setGoal(pose_msg(f.pre));
  pregrasp->setIKFrame("link6");
  pick->add(std::move(pregrasp));

  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian->setStepSize(.003);
  // MTC jump_threshold is a ratio to mean joint motion, not an absolute radian bound.
  // inspect() checks the absolute bound on each original step.
  cartesian->setJumpThreshold(1.5);
  cartesian->setMinFraction(1.0);
  cartesian->setTimeParameterization(nullptr);
  pick->add(relative("approach", cartesian, f.grasp.translation() - f.pre.translation()));
  auto allow_grasp = std::make_unique<mtc::stages::ModifyPlanningScene>("allow_target_fingers");
  allow_grasp->allowCollisions("target", std::vector<std::string>{"gripper_link1", "gripper_link2"}, true);
  pick->add(std::move(allow_grasp));

  auto close = std::make_unique<mtc::stages::MoveTo>("close", jaw);
  close->setGroup("gripper");
  close->setGoal(std::map<std::string, double>{{"gripper", .055}});
  pick->add(std::move(close));

  auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach");
  attach->attachObject("target", "link6");
  const std::string table = "table";
  attach->allowCollisions(std::string("target"), table, true);
  pick->add(std::move(attach));
  task.add(std::move(pick));

  // Limit the support pair exemption in MTC to the two 3 mm edge motions.
  // The independent check below forbids table contact at every interior sample.
  auto carry = std::make_unique<mtc::SerialContainer>("carry");
  const Eigen::Vector3d edge(0., 0., .003);
  carry->add(relative("liftoff", cartesian, edge));
  auto clear = std::make_unique<mtc::stages::ModifyPlanningScene>("clear_support");
  clear->allowCollisions(std::string("target"), table, false);
  carry->add(std::move(clear));
  carry->add(relative("lift", cartesian, f.lift.translation() - f.grasp.translation() - edge));
  carry->add(relative("transfer", cartesian, f.shift));

  task.add(std::move(carry));

  auto place = std::make_unique<mtc::SerialContainer>("place");
  place->add(relative("lower", cartesian, f.grasp.translation() - f.lift.translation() + edge));
  auto allow_support = std::make_unique<mtc::stages::ModifyPlanningScene>("allow_support_contact");
  allow_support->allowCollisions(std::string("target"), table, true);
  place->add(std::move(allow_support));
  place->add(relative("touchdown", cartesian, -edge));

  auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>("detach");
  detach->detachObject("target", "link6");
  detach->allowCollisions(std::string("target"), table, false);
  place->add(std::move(detach));

  auto release = std::make_unique<mtc::stages::MoveTo>("release", jaw);
  release->setGroup("gripper");
  release->setGoal(std::map<std::string, double>{{"gripper", Fixture::opening}});
  place->add(std::move(release));

  auto forbid = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid_target_fingers");
  forbid->allowCollisions("target", std::vector<std::string>{"gripper_link1", "gripper_link2"}, false);
  place->add(std::move(forbid));
  place->add(relative("retreat", cartesian, f.retreat.translation() - f.place.translation()));
  task.add(std::move(place));
  return task;
}

void collect(const mtc::SolutionBase& solution, std::vector<const mtc::SubTrajectory*>& parts)
{
  if (const auto* seq = dynamic_cast<const mtc::SolutionSequence*>(&solution)) {
    for (const auto* child : seq->solutions()) collect(*child, parts);
  } else if (const auto* wrap = dynamic_cast<const mtc::WrappedSolution*>(&solution)) {
    collect(*wrap->wrapped(), parts);
  } else {
    const auto* sub = dynamic_cast<const mtc::SubTrajectory*>(&solution);
    require(sub && sub->creator() && sub->end(), "unknown_solution");
    parts.push_back(sub);
  }
}

Joints joints(const State& state)
{
  Joints q;
  for (size_t j = 0; j < q.size(); ++j) {
    q[j] = state.getVariablePosition(names[j]);
    require(std::isfinite(q[j]), "non_finite_joint");
  }
  return q;
}

// Read back the geometry, including its local offset from the collision object frame.
Pose payload(const Scene& scene, const State& state, bool held)
{
  require(state.hasAttachedBody("target") == held && scene.getWorld()->hasObject("target") != held,
          "payload_ownership");
  if (!held) return scene.getWorld()->getObject("target")->global_shape_poses_.at(0);
  const auto* body = state.getAttachedBody("target");
  require(body->getAttachedLinkName() == "link6", "wrong_attachment_link");
  return body->getGlobalCollisionBodyTransforms().at(0);
}

Json pose_data(const Pose& p)
{
  Eigen::Quaterniond q(p.linear());
  const auto t = p.translation();
  return {t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()};
}

void near_pose(const Pose& actual, const Pose& expected, const std::string& stage)
{
  Pose error = expected.inverse() * actual;
  require(error.translation().norm() <= .0005 && Eigen::AngleAxisd(error.linear()).angle() <= .002,
          "pose_residual:" + stage);
}

// Do not trust the planner's temporary contact allowances during interpolation.
void validate(const Scene& scene, State& sample, bool support, bool fingers, const std::string& name)
{
  sample.update();
  require(sample.satisfiesBounds(), "limits:" + name);
  auto acm = scene.getAllowedCollisionMatrix();
  acm.setEntry("target", "table", support);
  for (auto finger : {"gripper_link1", "gripper_link2"}) acm.setEntry("target", finger, fingers);
  collision_detection::CollisionRequest request;
  collision_detection::CollisionResult result;
  request.contacts = true;
  scene.checkCollision(request, result, sample, acm);
  if (result.collision) {
    std::string reason = "collision:" + name;
    for (const auto& contact : result.contacts) reason += ":" + contact.first.first + "/" + contact.first.second;
    throw std::runtime_error(reason);
  }
}

void inspect(const mtc::SolutionBase& solution, const Fixture& f, Json& out)
{
  const std::vector<std::string> expected = {
      "start", "preopen", "pregrasp", "approach", "allow_target_fingers", "close", "attach",
      "liftoff", "clear_support", "lift", "transfer", "lower", "allow_support_contact", "touchdown",
      "detach", "release", "forbid_target_fingers", "retreat"};
  std::vector<const mtc::SubTrajectory*> parts;
  collect(solution, parts);
  require(parts.size() == expected.size(), "stage_count");
  Pose above = f.lift;
  above.translation() += f.shift;
  Pose destination = f.object;
  destination.translation() += f.shift;
  const std::map<std::string, Pose> goals = {{"pregrasp", f.pre}, {"approach", f.grasp}, {"lift", f.lift},
      {"transfer", above}, {"lower", f.place}, {"retreat", f.retreat}};
  Json segments = Json::array(), events = Json::array();
  bool held = false, placed = false, fingers = false;
  Joints last = joints(parts.front()->end()->scene()->getCurrentState());
  Pose previous_object = f.object;
  size_t checked = 0;
  for (size_t index = 0; index < parts.size(); ++index) {
    const auto* sub = parts[index];
    const auto& key = sub->creator()->name();
    require(key == expected[index], "stage_order:" + key);
    const Scene& end = *sub->end()->scene();
    const auto traj = sub->trajectory();
    if (!traj || !traj->getWayPointCount()) {
      require(key == "start" || key == "attach" || key == "detach" || key == "allow_target_fingers" ||
              key == "forbid_target_fingers" || key == "clear_support" || key == "allow_support_contact",
              "empty_motion:" + key);
      State state(end.getCurrentState());
      require(joints(state) == last, "scene_event_moved:" + key);
      if (key == "allow_target_fingers") fingers = true;
      if (key == "forbid_target_fingers") fingers = false;
      if (key == "attach") held = true;
      if (key == "detach") { held = false; placed = true; }
      validate(end, state, key == "attach", fingers, key);
      ++checked;
      const Pose object = payload(end, state, held);
      near_pose(object, previous_object, key);
      if (key == "attach" || key == "detach") {
        near_pose(object, placed ? destination : f.object, key);
        events.push_back({{"name", key}, {"attached", held}, {"object", pose_data(object)}, {"q", last}});
      }
      continue;
    }
    const std::string name = key == "liftoff" ? "lift" : key == "touchdown" ? "lower" : key;
    const bool jaw = name == "preopen" || name == "close" || name == "release";
    const bool line = !jaw && name != "pregrasp";
    const Scene& start = *sub->start()->scene();
    State prev(start.getCurrentState());
    require(joints(prev) == last && traj->getWayPointCount() >= 2, "stage_start:" + key);
    if (segments.empty() || segments.back()["name"] != name) {
      segments.push_back({{"name", name}, {"attached", held}, {"path", Json::array({last})},
                          {"objects", Json::array({pose_data(payload(start, prev, held))})}});
    }
    auto& segment = segments.back();
    const Pose origin = prev.getGlobalLinkTransform("link6");
    const Pose goal = jaw ? origin : goals.at(name);
    const Eigen::Vector3d delta = goal.translation() - origin.translation();
    if (line) require(delta.norm() > 1e-6, "empty_line:" + key);
    for (size_t i = 0; i < traj->getWayPointCount(); ++i) {
      const auto& next = traj->getWayPoint(i);
      const auto a = joints(prev), b = joints(next);
      int count = 1;
      for (size_t j = 0; j < a.size(); ++j) {
        const double change = std::abs(b[j] - a[j]);
        if (!i || jaw != (j == 6)) require(change < 1e-9, "wrong_group_or_gap:" + key);
        if (line) require(change < .15, "cartesian_joint_jump:" + key);
        count = std::max(count, int(std::ceil(change / (j == 6 ? .001 : .008))));
      }
      if (!i) continue;
      State sample(prev);
      for (int k = 1; k <= count; ++k) {
        prev.interpolate(next, double(k) / count, sample);
        const bool landed = key == "touchdown" && i + 1 == traj->getWayPointCount() && k == count;
        validate(start, sample, landed, fingers, key);
        ++checked;
        const Pose hand = sample.getGlobalLinkTransform("link6");
        if (line) {
          const double progress = delta.dot(hand.translation() - origin.translation()) / delta.squaredNorm();
          Pose projected = origin;
          projected.translation() += std::clamp(progress, 0., 1.) * delta;
          near_pose(hand, projected, name + "_line");
        }
        previous_object = payload(start, sample, held);
        Pose wanted = placed ? destination : f.object;
        if (held) wanted.translation() += hand.translation() - f.grasp.translation();
        near_pose(previous_object, wanted, name + "_object");
        segment["path"].push_back(joints(sample));
        segment["objects"].push_back(pose_data(previous_object));
      }
      prev = next;
    }
    last = joints(prev);
    require(joints(end.getCurrentState()) == last, "stage_end:" + key);
    const double width = (held || name == "close") ? .055 : Fixture::opening;
    require(std::abs(last[6] - width) < 1e-9, "opening:" + key);
    if (key != "liftoff" && key != "lower") near_pose(prev.getGlobalLinkTransform("link6"), goal, key);
    if (key == "touchdown") {
      near_pose(previous_object, destination, "landing");
      out["landing_error_m"] = (previous_object.translation() - destination.translation()).norm();
    }
  }
  require(segments.size() == 9 && events.size() == 2 && placed && !held && !fingers, "final_state");
  out["segments"] = std::move(segments);
  out["scene_events"] = std::move(events);
  out["joint_names"] = names;
  out["checked_states"] = checked;
  out["destination"] = pose_data(destination);
  out["placed"] = pose_data(previous_object);
}

Json run_one(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModelPtr& robot,
             const std::string& kind, bool blocked)
{
  auto scene = std::make_shared<Scene>(robot);
  Fixture fixture(*scene, kind, blocked);
  auto task = make_task(node, scene, fixture);
  Json out = {{"shape", kind}, {"blocked", blocked}, {"executable", false}, {"status", "no_solution"}};
  if (!task.plan(1)) {
    std::ostringstream reason;
    task.explainFailure(reason);
    out["reason"] = reason.str();
    task.stages()->traverseRecursively([&](const mtc::Stage& stage, unsigned int) {
      if (stage.numFailures() && stage.solutions().empty() && !dynamic_cast<const mtc::ContainerBase*>(&stage))
        out["failed_stage"] = stage.name();
      return true;
    });
    return out;
  }
  inspect(*task.solutions().front(), fixture, out);
  out["status"] = "planned";
  return out;
}

int main(int argc, char** argv)
{
  Json output = {{"executable", false}, {"status", "error"}};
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
    options.append_parameter_override("robot_description_kinematics.arm.kinematics_solver", "kdl_kinematics_plugin/KDLKinematicsPlugin");
    options.append_parameter_override("ompl.planning_plugin", "ompl_interface/OMPLPlanner");
    auto node = std::make_shared<rclcpp::Node>("mtc_m1_offline", options);
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto robot = loader.getModel();
    require(robot && robot->hasJointModelGroup("arm") && robot->hasJointModelGroup("gripper") &&
            robot->getJointModelGroup("arm")->getSolverInstance(), "model_or_ik_unavailable");
    output = run_one(node, robot, input.at("shape").get<std::string>(), input.at("blocked").get<bool>());
    code = output["status"] == "planned" ? 0 : 2;
  } catch (const std::exception& error) {
    output["reason"] = error.what();
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  std::cout << "M1_RESULT " << output.dump() << std::endl;
  return code;
}
