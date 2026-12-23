// This project only defines the task. Scene, solvers and checks come from the installed platform.
#include <cobot_magic_mtc/stages.hpp>

using namespace cobot_magic_mtc;

Sequence observe_pick_show(const PickPlaceRequest& request)
{
  Pose observation = request.pregrasp;
  observation.translation() += 0.01 * (request.pregrasp.translation() - request.grasp.translation()).normalized();
  Sequence steps = { Step::preopen(), Step::move_to("observe", observation),
                     Step::linear("pregrasp", request.pregrasp), Step::linear("approach", request.grasp),
                     Step::grasp_and_lift() };
  // The experiment chooses how many inspection stations to visit after lifting.
  const auto& stations = request.raw.at("stations");
  if (!stations.is_array() || stations.empty()) throw std::runtime_error("missing_stations");
  for (const auto& station : stations) {
    Pose goal = request.lift;
    goal.translation().y() += station.at("offset_y_m").get<double>();
    steps.push_back(Step::linear(station.at("name").get<std::string>(), goal));
  }
  return steps;
}

int main(int argc, char** argv)
{
  return run_planner_cli(argc, argv, [](const auto& node, const auto& robot, const Json& input) {
    return plan_task(node, robot, input, "pick_show", Finish::Held, observe_pick_show);
  });
}
