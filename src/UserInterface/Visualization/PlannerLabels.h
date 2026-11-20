#pragma once
#include <string>
#include <vector>
#include "PathPlanner.hpp"

// The words the app shows for the core's enums. (moved from src/Core/PathPlanner: display text is the app's; the core
// keeps the enums and the YAML keys)

/**
 * Get the display names of the algorithms, in path_planner::PathAlgorithm order.
 *
 * @return  { "A*", "Traversability A*" }.
 */
std::vector<std::string> getPathAlgorithmNames();

/**
 * Get the panel text of a failure reason.
 *
 * @param reason  The reason.
 * @return        For example "start is unknown".
 */
std::string getFailureReasonText(path_planner::FailureReason reason);
