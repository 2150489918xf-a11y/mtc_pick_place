// A locked bottle needs no placement pose or inspection station.
#include <cobot_magic_mtc/stages.hpp>

using namespace cobot_magic_mtc;

int main(int argc, char** argv)
{
  return run_planner_cli(argc, argv, [](const auto& node, const auto& robot, const Json& input) {
    return plan_task(node, robot, input, "pick_bottle", Finish::Held, [](const PickPlaceRequest& request) {
      return Sequence{ Step::preopen(), Step::move_to("pregrasp", request.pregrasp),
                       Step::linear("approach", request.grasp), Step::grasp_and_lift() };
    });
  });
}
