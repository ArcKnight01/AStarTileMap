#pragma once


namespace path_planner
{


// Why a plan has no path. The endpoint reasons follow the same rules as the planners' endpoint checks, including the
// start-cell policy, so the app can frame the cell at fault. (its panel text is the app's: PlannerLabels.h)
enum class FailureReason
{
    none,                    // the plan found a path
    start_outside,
    start_unknown,           // only with the strict check: the start-cell policy accepts an unknown start
    start_lethal,
    target_outside,
    target_unknown,
    target_lethal,
    no_path                  // both endpoints are fine, but OPEN ran out
};


} // namespace path_planner
