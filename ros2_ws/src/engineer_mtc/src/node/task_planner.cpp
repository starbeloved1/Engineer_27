#include "engineer_mtc/node/task_planner.hpp"
#include "engineer_mtc/node/mtc_feedback.hpp"
#include "engineer_mtc/node/target_processor.hpp"
#include "engineer_mtc/shared/mtc_solver.hpp"
#include "engineer_mtc/pick/planner.hpp"
#include "engineer_mtc/place/planner.hpp"
#include "engineer_mtc/exchange/planner.hpp"

namespace engineer_mtc
{
ExecutionPlan TaskPlanner::plan(PlanRequest request, const geometry_msgs::msg::PoseStamped *fixed)
{
  feedback_.publishTrajectory(moveit_msgs::msg::DisplayTrajectory{});
  feedback_.clearPreview();
  MtcSolver solver(runtime_.session);
  if (request == PlanRequest::Exchange)
    return exchange::ExchangePlanner(node_, runtime_, feedback_, target_, solver).plan();
  if (request == PlanRequest::Place)
    return place::PlacePlanner(node_, runtime_, feedback_, target_, solver).plan();
  return pick::PickPlanner(node_, runtime_, feedback_, target_, solver)
      .plan(request == PlanRequest::Manual, fixed);
}
} // namespace engineer_mtc
