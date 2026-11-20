#pragma once


// Why a plan has no path. The start and goal reasons follow PathPlanner::isValidStart / isValidGoal, the same rule as
// the planners' endpoint check, so the app can frame the cell at fault. (its panel text is the app's: PlannerLabels.h)
namespace path_planner
{


enum class FailureReason
{
    none,            // the plan found a path
    start_outside,
    start_unknown,   // an unknown start is always refused
    start_lethal,
    goal_outside,
    goal_unknown,
    goal_lethal,
    no_path          // start and goal are valid, but OPEN ran out
};


} // namespace path_planner
