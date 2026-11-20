#include "PlannerLabels.h"

std::vector<std::string> getPathAlgorithmNames() {
	return { "A*", "Traversability A*" };
}

std::string getFailureReasonText(path_planner::FailureReason reason) {
	using path_planner::FailureReason;
	switch (reason) {
	case FailureReason::none:                   return "path found";
	case FailureReason::start_outside:          return "start is outside the map";
	case FailureReason::start_unknown:          return "start is unknown";
	case FailureReason::start_lethal:  return "start is lethal";
	case FailureReason::goal_outside:         return "goal is outside the map";
	case FailureReason::goal_unknown:         return "goal is unknown";
	case FailureReason::goal_lethal: return "goal is lethal";
	case FailureReason::no_path:                return "no path";
	}
	return "no path";
}
