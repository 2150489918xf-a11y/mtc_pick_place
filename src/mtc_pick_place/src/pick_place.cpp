// One private PlanningScene per request. Planning only: no controller, action
// client or execute() call exists in this translation unit.
#include "mtc_pick_place/pick_place.hpp"

#include <geometric_shapes/shapes.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/robot_state/attached_body.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/workspace_parameters.hpp>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <sstream>

namespace mtc_pick_place {

namespace mtc = moveit::task_constructor;
using Scene = planning_scene::PlanningScene;
using ScenePtr = std::shared_ptr<Scene>;
using State = moveit::core::RobotState;
using Joints = std::array<double, 7>;

namespace {

const std::array<std::string, 2> kFingers = { "gripper_link1", "gripper_link2" };

void require(bool ok, const std::string& reason)
{
  if (!ok) throw std::runtime_error(reason);
}

double number(const Json& value, const std::string& name)
{
  require(value.is_number() && std::isfinite(value.get<double>()), "invalid_" + name);
  return value.get<double>();
}

Eigen::Vector3d vector3(const Json& value, const std::string& name)
{
  require(value.is_array() && value.size() == 3, "invalid_" + name);
  Eigen::Vector3d result;
  for (int i = 0; i < 3; ++i) result[i] = number(value.at(i), name);
  return result;
}

Pose pose_from_json(const Json& value, const std::string& name)
{
  Pose pose = Pose::Identity();
  if (value.is_array() && value.size() == 4 && value.front().is_array()) {
    for (int row = 0; row < 4; ++row) {
      require(value.at(row).is_array() && value.at(row).size() == 4, "invalid_" + name);
      for (int col = 0; col < 4; ++col) pose.matrix()(row, col) = number(value.at(row).at(col), name);
    }
  } else if (value.is_array() && value.size() == 16) {
    for (int i = 0; i < 16; ++i) pose.matrix()(i / 4, i % 4) = number(value.at(i), name);
  } else {
    throw std::runtime_error("invalid_" + name);
  }
  require(pose.matrix().allFinite() && pose.linear().isUnitary(1e-6) && pose.linear().determinant() > 0. &&
              pose.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-9),
          "invalid_" + name);
  return pose;
}

Pose pose_from_7(const Json& value)
{
  require(value.is_array() && value.size() == 7, "invalid_pose_record");
  Pose pose = Pose::Identity();
  for (int i = 0; i < 3; ++i) pose.translation()[i] = number(value.at(i), "pose_record");
  const Eigen::Quaterniond q(number(value.at(6), "pose_record"), number(value.at(3), "pose_record"),
                             number(value.at(4), "pose_record"), number(value.at(5), "pose_record"));
  require(q.norm() > 1e-9, "invalid_pose_record");
  pose.linear() = q.normalized().toRotationMatrix();
  return pose;
}

Json pose_data(const Pose& pose)
{
  const Eigen::Quaterniond q(pose.linear());
  const auto& t = pose.translation();
  return { t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w() };
}

bool near_rotation(const Pose& a, const Pose& b, double tolerance)
{
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle() <= tolerance;
}

bool near_pose(const Pose& a, const Pose& b, double translation_tolerance, double angle_tolerance)
{
  return (a.translation() - b.translation()).norm() <= translation_tolerance &&
         near_rotation(a, b, angle_tolerance);
}

geometry_msgs::msg::PoseStamped pose_msg(const Pose& pose)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "base_link";
  const auto& p = pose.translation();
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

BoxSpec parse_box(const Json& item, const std::string& name)
{
  require(item.is_object() && item.contains("id") && item.contains("size") && item.contains("pose"),
          "invalid_" + name);
  BoxSpec box;
  box.id = item.at("id").get<std::string>();
  require(!box.id.empty(), "invalid_" + name + "_id");
  box.size = vector3(item.at("size"), name + "_size");
  require(box.size.minCoeff() > 0. && box.size.maxCoeff() <= 5., "invalid_" + name + "_size");
  box.pose = pose_from_json(item.at("pose"), name + "_pose");
  return box;
}

void check_goal_orientation(const Pose& reference, const Pose& other, const std::string& name)
{
  require(near_rotation(reference, other, 1e-6), "orientation_changed:" + name);
}

}  // namespace

PickPlaceRequest parse_request(const Json& input)
{
  require(input.is_object(), "request_not_object");
  if (input.contains("schema")) {
    require(input.at("schema").get<std::string>() == PickPlaceRequest::schema, "unsupported_schema");
  }
  if (input.contains("template")) {
    require(input.at("template").get<std::string>() == PickPlaceRequest::template_name, "unsupported_template");
  }
  if (input.contains("task")) {
    require(input.at("task").get<std::string>() == "pick_place", "unsupported_task");
  }

  PickPlaceRequest request;
  request.raw = input;
  request.request_id = input.value("request_id", "");
  if (input.contains("ticket")) {
    require(input.at("ticket").is_object(), "invalid_ticket");
    request.ticket = input.at("ticket");
  }

  require(input.contains("start") && input.at("start").is_array() && input.at("start").size() == 7,
          "invalid_start");
  for (int i = 0; i < 7; ++i) request.start[i] = number(input.at("start").at(i), "start");
  if (input.contains("joint_names")) {
    require(input.at("joint_names").is_array() && input.at("joint_names").size() == 7, "invalid_joint_names");
    for (int i = 0; i < 7; ++i) request.joint_names[i] = input.at("joint_names").at(i).get<std::string>();
  }

  const auto& target = input.at("target");
  require(target.is_object(), "invalid_target");
  request.target_id = target.value("id", "target");
  require(!request.target_id.empty() && request.target_id != "table", "invalid_target_id");
  request.target_shape = target.value("shape", "cylinder");
  request.target_pose = pose_from_json(target.at("pose"), "target_pose");
  if (request.target_shape == "cylinder") {
    request.target_diameter = number(target.at("diameter"), "target_diameter");
    request.target_height = number(target.at("height"), "target_height");
    require(request.target_diameter > 0. && request.target_height > 0., "invalid_target_dimensions");
    request.grasp_width = input.value("grasp_width", request.target_diameter);
    request.preopen = input.value("preopen", std::max(0.080, request.grasp_width));
  } else if (request.target_shape == "box") {
    request.target_box_size = vector3(target.at("size"), "target_size");
    require(request.target_box_size.minCoeff() > 0., "invalid_target_dimensions");
    request.target_height = request.target_box_size.z();
    request.grasp_width = input.value("grasp_width", request.target_box_size.y());
    request.preopen = input.value("preopen", std::max(0.080, request.grasp_width));
  } else {
    throw std::runtime_error("unsupported_target_shape");
  }
  if (input.contains("preopen")) request.preopen = number(input.at("preopen"), "preopen");
  if (input.contains("grasp_width")) request.grasp_width = number(input.at("grasp_width"), "grasp_width");
  require(request.preopen > request.grasp_width && request.grasp_width > 0. && request.preopen <= 0.1,
          "invalid_openings");
  if (request.target_shape == "cylinder") {
    require(std::abs(request.grasp_width - request.target_diameter) < 1e-9, "grasp_width_mismatch");
  } else {
    require(std::abs(request.grasp_width - request.target_box_size.y()) < 1e-9, "grasp_width_mismatch");
  }

  require(input.contains("goals") && input.at("goals").is_object(), "invalid_goals");
  const auto& goals = input.at("goals");
  request.pregrasp = pose_from_json(goals.at("pregrasp"), "pregrasp_pose");
  request.grasp = pose_from_json(goals.at("grasp"), "grasp_pose");
  request.lift = pose_from_json(goals.at("lift"), "lift_pose");
  check_goal_orientation(request.grasp, request.pregrasp, "pregrasp");
  check_goal_orientation(request.grasp, request.lift, "lift");

  const auto& placement = input.at("placement");
  require(placement.is_object() && placement.contains("object"), "invalid_placement");
  request.placement_object = pose_from_json(placement.at("object"), "placement_object");
  const Pose hand_object = request.grasp.inverse() * request.target_pose;
  request.placement_hand = request.placement_object * hand_object.inverse();
  if (placement.contains("hand")) {
    const Pose given = pose_from_json(placement.at("hand"), "placement_hand");
    require(near_pose(request.placement_hand, given, 1e-6, 1e-6), "placement_hand_mismatch");
  }
  check_goal_orientation(request.grasp, request.placement_hand, "placement_hand");

  require(input.contains("scene") && input.at("scene").is_object(), "invalid_scene");
  const auto& scene = input.at("scene");
  request.support = parse_box(scene.at("support"), "support");
  if (scene.contains("obstacles")) {
    require(scene.at("obstacles").is_array(), "invalid_obstacles");
    for (const auto& item : scene.at("obstacles")) request.obstacles.push_back(parse_box(item, "obstacle"));
  }
  if (scene.contains("wrist")) {
    require(scene.at("wrist").is_array(), "invalid_wrist");
    for (const auto& item : scene.at("wrist")) request.wrist.push_back(parse_box(item, "wrist"));
  }
  require(request.support.id != request.target_id, "invalid_object_ids");
  std::set<std::string> ids = { request.support.id, request.target_id };
  for (const auto& box : request.obstacles) require(ids.insert(box.id).second, "duplicate_object_id");
  for (const auto& box : request.wrist) require(ids.insert(box.id).second, "duplicate_object_id");

  if (input.contains("tcp")) {
    request.tcp = pose_from_json(input.at("tcp"), "tcp");
  }

  if (input.contains("motion")) {
    const auto& motion = input.at("motion");
    require(motion.is_object(), "invalid_motion");
    request.support_clearance = motion.value("support_clearance_m", request.support_clearance);
    request.cartesian_step = motion.value("cartesian_step_m", request.cartesian_step);
    request.max_joint_jump = motion.value("max_joint_jump_rad", request.max_joint_jump);
    request.pregrasp_timeout = motion.value("pregrasp_timeout_s", request.pregrasp_timeout);
    request.max_solutions = motion.value("max_solutions", request.max_solutions);
    require(request.support_clearance > 0. && request.support_clearance < 0.05, "invalid_support_clearance");
    require(request.cartesian_step > 0. && request.cartesian_step <= 0.01, "invalid_cartesian_step");
    require(request.max_joint_jump > 0. && request.max_joint_jump <= 0.5, "invalid_max_joint_jump");
    require(request.pregrasp_timeout > 0. && request.max_solutions > 0, "invalid_motion_limits");
  }

  const Eigen::Vector3d approach = request.grasp.translation() - request.pregrasp.translation();
  require(approach.norm() > 1e-6, "empty_approach");
  const Eigen::Vector3d lift = request.lift.translation() - request.grasp.translation();
  require(lift.norm() > request.support_clearance + 1e-6, "invalid_lift");
  const Eigen::Vector3d shift = request.placement_object.translation() - request.target_pose.translation();
  require(shift.norm() > 1e-6, "empty_placement_shift");
  require(near_rotation(request.target_pose, request.placement_object, 1e-6), "placement_orientation_changed");

  const Pose support_top = [&] {
    Pose top = request.support.pose;
    top.translation() += request.support.pose.linear() * Eigen::Vector3d(0., 0., request.support.size.z() / 2.);
    return top;
  }();
  const Eigen::Vector3d normal = request.support.pose.linear().col(2);
  const Eigen::Vector3d up = request.target_pose.linear().col(2);
  require((normal - up).norm() < 1e-5, "target_not_aligned_with_support");
  require(std::abs(normal.dot(shift)) < 1e-5, "placement_not_in_support_plane");
  require(normal.dot(lift) > 1e-6, "lift_not_away_from_support");
  const Eigen::Vector3d bottom_a = request.target_pose.translation() - up * (request.target_height / 2.);
  const Eigen::Vector3d bottom_b = request.placement_object.translation() - up * (request.target_height / 2.);
  require(std::abs(normal.dot(bottom_a - support_top.translation())) < 1e-5, "target_not_on_support");
  require(std::abs(normal.dot(bottom_b - support_top.translation())) < 1e-5, "placement_not_on_support");
  const auto inside_support = [&](const Pose& object_pose) {
    const Eigen::Vector3d bottom = object_pose.translation() - up * (request.target_height / 2.);
    const Eigen::Vector3d local = support_top.linear().transpose() * (bottom - support_top.translation());
    double half_x = 0., half_y = 0.;
    if (request.target_shape == "cylinder") {
      half_x = half_y = request.target_diameter / 2.;
    } else {
      const Eigen::Matrix3d r = support_top.linear().transpose() * object_pose.linear();
      half_x = std::abs(r(0, 0)) * request.target_box_size.x() / 2. +
               std::abs(r(0, 1)) * request.target_box_size.y() / 2.;
      half_y = std::abs(r(1, 0)) * request.target_box_size.x() / 2. +
               std::abs(r(1, 1)) * request.target_box_size.y() / 2.;
    }
    return std::abs(local.x()) + half_x <= request.support.size.x() / 2. + 1e-6 &&
           std::abs(local.y()) + half_y <= request.support.size.y() / 2. + 1e-6;
  };
  require(inside_support(request.target_pose), "target_outside_support");
  require(inside_support(request.placement_object), "placement_outside_support");

  return request;
}

namespace {

ScenePtr build_scene(const moveit::core::RobotModelPtr& robot, const PickPlaceRequest& request)
{
  require(robot->hasLinkModel("link6"), "missing_hand_link");
  require(robot->hasLinkModel("base_link") || robot->getRootLinkName() == "base_link", "missing_base_link");
  auto scene = std::make_shared<Scene>(robot);
  State& state = scene->getCurrentStateNonConst();
  state.setToDefaultValues();
  for (size_t i = 0; i < request.joint_names.size(); ++i) {
    require(robot->hasJointModel(request.joint_names[i]), "missing_joint:" + request.joint_names[i]);
    const auto* joint = robot->getJointModel(request.joint_names[i]);
    require(joint->getVariableCount() == 1, "invalid_joint:" + request.joint_names[i]);
    state.setVariablePosition(request.joint_names[i], request.start[i]);
  }
  state.update();

  const std::set<std::string> touch_links = [] {
    std::set<std::string> links;
    for (const auto& name : { "link6", "flange_link", "gripper_base" }) links.insert(name);
    return links;
  }();
  for (const auto& box : request.wrist) {
    std::vector<shapes::ShapeConstPtr> shapes = { std::make_shared<shapes::Box>(box.size.x(), box.size.y(), box.size.z()) };
    state.attachBody(box.id, box.pose, shapes, { Pose::Identity() }, touch_links, "link6");
  }
  state.update();

  auto world = scene->getWorldNonConst();
  world->addToObject(request.support.id,
                     std::make_shared<shapes::Box>(request.support.size.x(), request.support.size.y(),
                                                   request.support.size.z()),
                     request.support.pose);
  for (const auto& box : request.obstacles)
    world->addToObject(box.id, std::make_shared<shapes::Box>(box.size.x(), box.size.y(), box.size.z()), box.pose);
  shapes::ShapeConstPtr target_shape;
  if (request.target_shape == "cylinder")
    target_shape = std::make_shared<shapes::Cylinder>(request.target_diameter / 2., request.target_height);
  else
    target_shape = std::make_shared<shapes::Box>(request.target_box_size.x(), request.target_box_size.y(),
                                                 request.target_box_size.z());
  world->addToObject(request.target_id, target_shape, request.target_pose);
  scene->setCurrentState(state);
  return scene;
}

// MoveIt's CartesianInterpolator seeds IK sequentially, but its validity
// callback makes the KDL solver continue searching when the nearest branch is
// rejected. Legacy snapshots only accepted the continuous seeded branch and
// checked absolute joint jumps afterwards. This solver keeps that contract
// while still being an MTC MoveRelative solver.
class ContinuousCartesianPath : public mtc::solvers::CartesianPath
{
  PickPlaceRequest request_;
  std::shared_ptr<std::string> error_;

public:
  ContinuousCartesianPath(const PickPlaceRequest& request, std::shared_ptr<std::string> error)
    : request_(request), error_(std::move(error))
  {
  }

  Result plan(const planning_scene::PlanningSceneConstPtr& from, const moveit::core::LinkModel& link,
              const Eigen::Isometry3d& offset, const Eigen::Isometry3d& target,
              const moveit::core::JointModelGroup* jmg, double /*timeout*/,
              robot_trajectory::RobotTrajectoryPtr& result,
              const moveit_msgs::msg::Constraints& /*path_constraints*/) override
  {
    const auto fail = [&](const std::string& message) {
      if (error_) *error_ = message;
      return Result{ false, message };
    };
    if (error_) error_->clear();
    const Pose start_link = from->getCurrentState().getGlobalLinkTransform(&link);
    const Pose goal_link = target * offset.inverse();
    if (!start_link.linear().isApprox(goal_link.linear(), 1e-6)) return fail("orientation_not_fixed");
    const Eigen::Vector3d delta = goal_link.translation() - start_link.translation();
    const int base_steps = int(std::ceil(delta.norm() / request_.cartesian_step));
    if (base_steps <= 0 || base_steps > 5000) return fail("invalid_cartesian_distance");
    std::string last_failure;
    for (int attempt = 0; attempt < 4; ++attempt) {
      const int steps = base_steps << attempt;
      if (steps > 20000) break;
      auto output = std::make_shared<robot_trajectory::RobotTrajectory>(from->getRobotModel(), jmg);
      State state(from->getCurrentState());
      output->addSuffixWayPoint(state, 0.0);
      Result outcome = { true, "" };
      bool retry = false;
      for (int i = 1; i <= steps; ++i) {
        State candidate(state);
        Pose next = start_link;
        next.translation() = start_link.translation() + delta * (double(i) / steps);
        if (!candidate.setFromIK(jmg, next, link.getName(), 0.04)) {
          outcome = { false, "no_ik" };
          retry = true;
          break;
        }
        candidate.update();
        const Pose error = next.inverse() * candidate.getGlobalLinkTransform(&link);
        if (error.translation().norm() > 0.0005 || Eigen::AngleAxisd(error.linear()).angle() > 0.002) {
          outcome = { false, "ik_residual" };
          retry = true;
          break;
        }
        for (const auto& name : jmg->getVariableNames()) {
          const double change = std::abs(candidate.getVariablePosition(name) - state.getVariablePosition(name));
          if (change >= request_.max_joint_jump) {
            outcome = { false, "cartesian_joint_jump" };
            retry = true;
            break;
          }
        }
        if (retry) break;
        if (!candidate.satisfiesBounds()) {
          outcome = { false, "limits" };
          break;
        }
        collision_detection::CollisionRequest collision_request;
        collision_detection::CollisionResult collision_result;
        collision_request.contacts = true;
        from->checkCollision(collision_request, collision_result, candidate);
        if (collision_result.collision) {
          outcome = { false, "collision" };
          break;
        }
        output->addSuffixWayPoint(candidate, 0.0);
        state = candidate;
      }
      if (outcome.success) {
        if (error_) error_->clear();
        result = output;
        return outcome;
      }
      if (!retry) return fail(outcome.message);
      last_failure = outcome.message;
    }
    return fail(last_failure.empty() ? "cartesian_retry_exhausted" : last_failure);
  }
};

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

mtc::Task make_task(const rclcpp::Node::SharedPtr& node, const ScenePtr& scene, const PickPlaceRequest& request,
                    Json* info, const std::shared_ptr<std::string>& solver_error)
{
  mtc::Task task("mtc_pick_place", false);
  task.setRobotModel(scene->getRobotModel());
  task.add(std::make_unique<mtc::stages::FixedState>("start", scene));

  const std::string& target = request.target_id;
  const std::string& support = request.support.id;
  const Eigen::Vector3d approach = request.grasp.translation() - request.pregrasp.translation();
  const Eigen::Vector3d lift = request.lift.translation() - request.grasp.translation();
  const Eigen::Vector3d shift = request.placement_object.translation() - request.target_pose.translation();
  const Eigen::Vector3d edge = lift.normalized() * request.support_clearance;

  auto jaw = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  jaw->setProperty("max_step", 0.001);
  jaw->setTimeParameterization(nullptr);

  auto pick = std::make_unique<mtc::SerialContainer>("pick");
  auto open = std::make_unique<mtc::stages::MoveTo>("preopen", jaw);
  open->setGroup("gripper");
  open->setGoal(std::map<std::string, double>{ { "gripper", request.preopen } });
  pick->add(std::move(open));

  auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(node);
  moveit_msgs::msg::WorkspaceParameters workspace;
  workspace.header.frame_id = "base_link";
  workspace.min_corner.set__x(-2.5).set__y(-2.5).set__z(-2.5);
  workspace.max_corner.set__x(2.5).set__y(2.5).set__z(2.5);
  pipeline->setProperty("workspace_parameters", workspace);
  pipeline->setProperty("goal_position_tolerance", 0.0001);
  pipeline->setProperty("goal_orientation_tolerance", 0.0002);
  auto pregrasp = std::make_unique<mtc::stages::MoveTo>("pregrasp", pipeline);
  pregrasp->setGroup("arm");
  pregrasp->setTimeout(request.pregrasp_timeout);
  // Seed the IK branch from the current arm state, as the legacy planner did.
  // This selects the continuous branch before OMPL plans a collision-free path
  // to that joint configuration; the pose-only goal stays as a fallback.
  std::map<std::string, double> seeded_goal;
  const auto* arm = scene->getRobotModel()->getJointModelGroup("arm");
  if (arm) {
    State seed(scene->getCurrentState());
    auto feasible = [&](State* candidate, const moveit::core::JointModelGroup* group, const double* q) {
      candidate->setJointGroupPositions(group, q);
      candidate->update();
      if (!candidate->satisfiesBounds()) return false;
      collision_detection::CollisionRequest collision_request;
      collision_detection::CollisionResult collision_result;
      scene->checkCollision(collision_request, collision_result, *candidate, scene->getAllowedCollisionMatrix());
      return !collision_result.collision;
    };
    if (seed.setFromIK(arm, request.pregrasp, "link6", 0.15, feasible)) {
      seed.update();
      const Pose error = request.pregrasp.inverse() * seed.getGlobalLinkTransform("link6");
      if (error.translation().norm() <= 0.0005 && Eigen::AngleAxisd(error.linear()).angle() <= 0.002) {
        for (const auto& name : arm->getVariableNames())
          seeded_goal[name] = seed.getVariablePosition(name);
      }
    }
  }
  if (!seeded_goal.empty())
    pregrasp->setGoal(seeded_goal);
  else
    pregrasp->setGoal(pose_msg(request.pregrasp));
  if (info) {
    (*info)["pregrasp_ik_seeded"] = !seeded_goal.empty();
    Json joints = Json::object();
    for (const auto& item : seeded_goal) joints[item.first] = item.second;
    (*info)["pregrasp_joints"] = joints;
  }
  pregrasp->setIKFrame("link6");
  pick->add(std::move(pregrasp));

  auto cartesian = std::make_shared<ContinuousCartesianPath>(request, solver_error);
  cartesian->setProperty("step_size", request.cartesian_step);
  cartesian->setProperty("jump_threshold", 0.0);
  cartesian->setProperty("min_fraction", 1.0);
  cartesian->setTimeParameterization(nullptr);
  pick->add(relative("approach", cartesian, approach));
  auto allow_grasp = std::make_unique<mtc::stages::ModifyPlanningScene>("allow_target_fingers");
  allow_grasp->allowCollisions(target, std::vector<std::string>(kFingers.begin(), kFingers.end()), true);
  pick->add(std::move(allow_grasp));

  auto close = std::make_unique<mtc::stages::MoveTo>("close", jaw);
  close->setGroup("gripper");
  close->setGoal(std::map<std::string, double>{ { "gripper", request.grasp_width } });
  pick->add(std::move(close));

  auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach");
  attach->attachObject(target, "link6");
  attach->allowCollisions(target, support, true);
  pick->add(std::move(attach));
  task.add(std::move(pick));

  // Only the two clearance edges are solved with the support exemption.
  auto carry = std::make_unique<mtc::SerialContainer>("carry");
  carry->add(relative("liftoff", cartesian, edge));
  auto clear = std::make_unique<mtc::stages::ModifyPlanningScene>("clear_support");
  clear->allowCollisions(target, support, false);
  carry->add(std::move(clear));
  carry->add(relative("lift", cartesian, lift - edge));
  carry->add(relative("transfer", cartesian, shift));
  task.add(std::move(carry));

  auto place = std::make_unique<mtc::SerialContainer>("place");
  place->add(relative("lower", cartesian, -lift + edge));
  auto allow_support = std::make_unique<mtc::stages::ModifyPlanningScene>("allow_support_contact");
  allow_support->allowCollisions(target, support, true);
  place->add(std::move(allow_support));
  place->add(relative("touchdown", cartesian, -edge));
  auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>("detach");
  detach->detachObject(target, "link6");
  detach->allowCollisions(target, support, false);
  place->add(std::move(detach));

  auto release = std::make_unique<mtc::stages::MoveTo>("release", jaw);
  release->setGroup("gripper");
  release->setGoal(std::map<std::string, double>{ { "gripper", request.preopen } });
  place->add(std::move(release));

  auto forbid = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid_target_fingers");
  forbid->allowCollisions(target, std::vector<std::string>(kFingers.begin(), kFingers.end()), false);
  place->add(std::move(forbid));
  place->add(relative("retreat", cartesian, -approach));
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

Joints joints(const State& state, const PickPlaceRequest& request)
{
  Joints q;
  for (size_t j = 0; j < q.size(); ++j) {
    q[j] = state.getVariablePosition(request.joint_names[j]);
    require(std::isfinite(q[j]), "non_finite_joint");
  }
  return q;
}

Pose payload(const Scene& scene, const State& state, const std::string& target, bool held)
{
  require(state.hasAttachedBody(target) == held && scene.getWorld()->hasObject(target) != held,
          "payload_ownership");
  if (!held) return scene.getWorld()->getObject(target)->global_shape_poses_.at(0);
  const auto* body = state.getAttachedBody(target);
  require(body->getAttachedLinkName() == "link6", "wrong_attachment_link");
  return body->getGlobalCollisionBodyTransforms().at(0);
}

void check_near(const Pose& actual, const Pose& expected, const std::string& stage)
{
  require((expected.inverse() * actual).translation().norm() <= 0.0005 &&
              Eigen::AngleAxisd((expected.inverse() * actual).linear()).angle() <= 0.002,
          "pose_residual:" + stage);
}

void validate(const Scene& scene, State& sample, const std::string& target, const std::string& support,
              bool support_contact, bool fingers, const std::string& name)
{
  sample.update();
  require(sample.satisfiesBounds(), "limits:" + name);
  auto acm = scene.getAllowedCollisionMatrix();
  acm.setEntry(target, support, support_contact);
  for (const auto& finger : kFingers) acm.setEntry(target, finger, fingers);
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

Json stage_diagnostics(const mtc::Task& task)
{
  Json diagnostics = Json::object();
  task.stages()->traverseRecursively([&](const mtc::Stage& stage, unsigned int) {
    if (!dynamic_cast<const mtc::ContainerBase*>(&stage)) {
      Json comments = Json::array();
      for (const auto& failure : stage.failures()) {
        if (failure && !failure->comment().empty() && comments.size() < 3) comments.push_back(failure->comment());
      }
      diagnostics[stage.name()] = { { "solutions", stage.solutions().size() },
                                    { "failures", stage.numFailures() },
                                    { "failure_comments", comments } };
    }
    return true;
  });
  return diagnostics;
}

std::string business_stage(const std::string& name)
{
  if (name == "liftoff") return "lift";
  if (name == "touchdown") return "lower";
  return name;
}

void inspect(const mtc::SolutionBase& solution, const PickPlaceRequest& request, Json& out)
{
  const std::vector<std::string> expected = {
    "start", "preopen", "pregrasp", "approach", "allow_target_fingers", "close", "attach", "liftoff",
    "clear_support", "lift", "transfer", "lower", "allow_support_contact", "touchdown", "detach",
    "release", "forbid_target_fingers", "retreat"
  };
  std::vector<const mtc::SubTrajectory*> parts;
  collect(solution, parts);
  require(parts.size() == expected.size(), "stage_count");
  const std::string& target = request.target_id;
  const std::string& support = request.support.id;
  const Eigen::Vector3d approach = request.grasp.translation() - request.pregrasp.translation();
  const Eigen::Vector3d shift = request.placement_object.translation() - request.target_pose.translation();
  Pose above = request.lift;
  above.translation() += shift;
  Pose retreat = request.placement_hand;
  retreat.translation() -= approach;
  const std::map<std::string, Pose> goals = { { "pregrasp", request.pregrasp }, { "approach", request.grasp },
                                              { "lift", request.lift },       { "transfer", above },
                                              { "lower", request.placement_hand },
                                              { "retreat", retreat } };
  Json segments = Json::array();
  Json events = Json::array();
  bool held = false, placed = false, fingers = false;
  Joints last = joints(parts.front()->end()->scene()->getCurrentState(), request);
  Pose previous_object = request.target_pose;
  size_t checked = 0;
  for (size_t index = 0; index < parts.size(); ++index) {
    const auto* sub = parts[index];
    const auto& key = sub->creator()->name();
    require(key == expected[index], "stage_order:" + key);
    const Scene& end = *sub->end()->scene();
    const auto trajectory = sub->trajectory();
    if (!trajectory || !trajectory->getWayPointCount()) {
      require(key == "start" || key == "attach" || key == "detach" || key == "allow_target_fingers" ||
                  key == "forbid_target_fingers" || key == "clear_support" || key == "allow_support_contact",
              "empty_motion:" + key);
      State state(end.getCurrentState());
      require(joints(state, request) == last, "scene_event_moved:" + key);
      if (key == "allow_target_fingers") fingers = true;
      if (key == "forbid_target_fingers") fingers = false;
      if (key == "attach") held = true;
      if (key == "detach") {
        held = false;
        placed = true;
      }
      validate(end, state, target, support, key == "attach", fingers, key);
      ++checked;
      const Pose object = payload(end, state, target, held);
      check_near(object, previous_object, key);
      if (key == "attach" || key == "detach") {
        check_near(object, placed ? request.placement_object : request.target_pose, key);
        events.push_back({ { "name", key }, { "attached", held }, { "object", pose_data(object) }, { "q", last } });
      }
      continue;
    }
    const std::string name = key == "liftoff" ? "lift" : key == "touchdown" ? "lower" : key;
    const bool jaw = name == "preopen" || name == "close" || name == "release";
    const bool line = !jaw && name != "pregrasp";
    const Scene& start = *sub->start()->scene();
    State prev(start.getCurrentState());
    require(joints(prev, request) == last && trajectory->getWayPointCount() >= 2, "stage_start:" + key);
    if (segments.empty() || segments.back()["name"] != name) {
      segments.push_back({ { "name", name },
                           { "attached", held },
                           { "path", Json::array({ last }) },
                           { "objects", Json::array({ pose_data(payload(start, prev, target, held)) }) },
                           { "hands", Json::array({ pose_data(prev.getGlobalLinkTransform("link6")) }) } });
    }
    auto& segment = segments.back();
    const Pose origin = prev.getGlobalLinkTransform("link6");
    const Pose goal = jaw ? origin : goals.at(name);
    const Eigen::Vector3d delta = goal.translation() - origin.translation();
    if (line) require(delta.norm() > 1e-6, "empty_line:" + key);
    for (size_t i = 0; i < trajectory->getWayPointCount(); ++i) {
      const auto& next = trajectory->getWayPoint(i);
      const auto a = joints(prev, request);
      const auto b = joints(next, request);
      int count = 1;
      for (size_t j = 0; j < a.size(); ++j) {
        const double change = std::abs(b[j] - a[j]);
        if (!i || jaw != (j == 6)) require(change < 1e-9, "wrong_group_or_gap:" + key);
        if (line) require(change < request.max_joint_jump, "cartesian_joint_jump:" + key);
        count = std::max(count, int(std::ceil(change / (j == 6 ? 0.001 : 0.008))));
      }
      if (!i) continue;
      State sample(prev);
      for (int k = 1; k <= count; ++k) {
        prev.interpolate(next, double(k) / count, sample);
        const bool landed = key == "touchdown" && i + 1 == trajectory->getWayPointCount() && k == count;
        validate(start, sample, target, support, landed, fingers, key);
        ++checked;
        const Pose hand = sample.getGlobalLinkTransform("link6");
        if (line) {
          const double progress = delta.dot(hand.translation() - origin.translation()) / delta.squaredNorm();
          Pose projected = origin;
          projected.translation() += std::clamp(progress, 0., 1.) * delta;
          check_near(hand, projected, name + "_line");
        }
        previous_object = payload(start, sample, target, held);
        Pose wanted = placed ? request.placement_object : request.target_pose;
        if (held) wanted.translation() += hand.translation() - request.grasp.translation();
        check_near(previous_object, wanted, name + "_object");
        segment["path"].push_back(joints(sample, request));
        segment["objects"].push_back(pose_data(previous_object));
        segment["hands"].push_back(pose_data(hand));
      }
      prev = next;
    }
    last = joints(prev, request);
    require(joints(end.getCurrentState(), request) == last, "stage_end:" + key);
    const double width = (held || name == "close") ? request.grasp_width : request.preopen;
    require(std::abs(last[6] - width) < 1e-9, "opening:" + key);
    if (key != "liftoff" && key != "lower")
      check_near(prev.getGlobalLinkTransform("link6"), goal, key);
    if (key == "touchdown") {
      check_near(previous_object, request.placement_object, "landing");
      out["landing_error_m"] = (previous_object.translation() - request.placement_object.translation()).norm();
    }
  }
  require(segments.size() == 9 && events.size() == 2 && placed && !held && !fingers, "final_state");

  // Legacy P5 preview view: the old exporter expects attach/detach duplicate
  // frames and an offsets map. Build it from the checked samples, never from
  // the old project's historical trajectories.
  Json path = Json::array();
  Json frames = Json::array();
  Json tcp_path = Json::array();
  Json offsets = Json::object();
  const auto append = [&](const Json& q, const Json& object, const Json& hand, bool attached) {
    path.push_back(q);
    frames.push_back({ { "object", object }, { "attached", attached } });
    const Eigen::Vector3d tcp = (pose_from_7(hand) * request.tcp).translation();
    tcp_path.push_back({ tcp.x(), tcp.y(), tcp.z() });
  };
  const auto& first = segments.front();
  append(first.at("path").at(0), first.at("objects").at(0), first.at("hands").at(0), false);
  offsets["start"] = 0;
  bool attached = false;
  for (size_t index = 0; index < segments.size(); ++index) {
    const auto& segment = segments.at(index);
    const std::string& name = segment.at("name").get_ref<const std::string&>();
    if (name == "lift") {
      const auto& previous = segments.at(index - 1);
      offsets["attach"] = path.size();
      append(previous.at("path").back(), previous.at("objects").back(), previous.at("hands").back(), true);
    }
    if (name == "release") {
      const auto& previous = segments.at(index - 1);
      offsets["detach"] = path.size();
      append(previous.at("path").back(), previous.at("objects").back(), previous.at("hands").back(), false);
      attached = false;
    }
    offsets[name] = path.size();
    attached = segment.at("attached").get<bool>();
    for (size_t i = 1; i < segment.at("path").size(); ++i)
      append(segment.at("path").at(i), segment.at("objects").at(i), segment.at("hands").at(i), attached);
  }

  Json world_ids = Json::array({ request.support.id });
  for (const auto& box : request.obstacles) world_ids.push_back(box.id);
  world_ids.push_back(target);
  Json attached_ids = Json::array();
  for (const auto& box : request.wrist) attached_ids.push_back(box.id);
  out["segments"] = std::move(segments);
  out["scene_events"] = std::move(events);
  out["joint_names"] = Json::array();
  for (const auto& name : request.joint_names) out["joint_names"].push_back(name);
  out["checked_states"] = checked;
  out["destination"] = pose_data(request.placement_object);
  out["placed"] = pose_data(previous_object);
  out["legacy"] = { { "ok", true },
                    { "phase", "complete" },
                    { "executable", false },
                    { "path", std::move(path) },
                    { "offsets", std::move(offsets) },
                    { "frames", std::move(frames) },
                    { "tcp_path", std::move(tcp_path) },
                    { "scene_readback", { { "world", world_ids },
                                          { "attached", attached_ids },
                                          { "lift_target_attached", true },
                                          { "returned_to_world", true },
                                          { "placed_object", pose_data(request.placement_object) } } },
                    { "checked_states", checked },
                    { "landing_error_m", out.at("landing_error_m") } };
}

}  // namespace

Json plan_pick_place(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModelPtr& robot,
                     const PickPlaceRequest& request)
{
  require(robot && robot->hasJointModelGroup("arm") && robot->hasJointModelGroup("gripper") &&
              robot->getJointModelGroup("arm")->getSolverInstance(),
          "model_or_ik_unavailable");
  auto scene = build_scene(robot, request);
  Json pregrasp_info;
  const auto solver_error = std::make_shared<std::string>();
  auto task = make_task(node, scene, request, &pregrasp_info, solver_error);
  Json out = { { "schema", PickPlaceRequest::schema },
               { "template", PickPlaceRequest::template_name },
               { "status", "no_solution" },
               { "executable", false } };
  if (!request.request_id.empty()) out["request_id"] = request.request_id;
  if (!request.ticket.is_null()) out["ticket"] = request.ticket;
  out["pregrasp_ik"] = pregrasp_info;
  if (!task.plan(static_cast<size_t>(request.max_solutions))) {
    std::ostringstream reason;
    task.explainFailure(reason);
    out["reason"] = reason.str();
    std::string failed;
    task.stages()->traverseRecursively([&](const mtc::Stage& stage, unsigned int) {
      if (stage.numFailures() && stage.solutions().empty() && !dynamic_cast<const mtc::ContainerBase*>(&stage))
        failed = stage.name();
      return true;
    });
    out["failed_stage"] = failed;
    out["failed_stage_business"] = business_stage(failed);
    if (!solver_error->empty()) out["solver_error"] = *solver_error;
    out["stage_diagnostics"] = stage_diagnostics(task);
    return out;
  }
  inspect(*task.solutions().front(), request, out);
  out["stage_diagnostics"] = stage_diagnostics(task);
  out["status"] = "planned";
  return out;
}

}  // namespace mtc_pick_place
