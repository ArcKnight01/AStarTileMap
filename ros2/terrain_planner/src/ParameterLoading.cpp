#include "terrain_planner/ParameterLoading.h"

namespace terrain_planner {

bool parsePathAlgorithm(const std::string& name, PathAlgorithm& algorithm) {
	if (name == "astar") algorithm = PathAlgorithm::AStar;
	else if (name == "dijkstra") algorithm = PathAlgorithm::Dijkstra;
	else if (name == "bfs") algorithm = PathAlgorithm::BFS;
	else if (name == "dfs") algorithm = PathAlgorithm::DFS;
	else return false;
	return true;
}

bool parseUnknownPolicy(const std::string& name, UnknownPolicy& policy) {
	if (name == "lethal") policy = UnknownPolicy::Lethal;
	else if (name == "fixed_cost") policy = UnknownPolicy::FixedCost;
	else if (name == "free") policy = UnknownPolicy::Free;
	else return false;
	return true;
}

static std::string getUnknownPolicyName(UnknownPolicy policy) {
	switch (policy) {
	case UnknownPolicy::FixedCost: return "fixed_cost";
	case UnknownPolicy::Free: return "free";
	default: return "lethal";
	}
}

TraversabilityParameters declareTraversabilityParameters(rclcpp::Node& node) {
	const TraversabilityParameters defaults;
	TraversabilityParameters p;
	p.slopeRadius = node.declare_parameter("slope_radius", defaults.slopeRadius);
	p.roughnessRadius = node.declare_parameter("roughness_radius", defaults.roughnessRadius);
	p.stepRadius = node.declare_parameter("step_radius", defaults.stepRadius);
	p.criticalSlope = node.declare_parameter("critical_slope", defaults.criticalSlope);
	p.criticalRoughness = node.declare_parameter("critical_roughness", defaults.criticalRoughness);
	p.criticalStep = node.declare_parameter("critical_step", defaults.criticalStep);
	p.slopeWeight = node.declare_parameter("weight_slope", defaults.slopeWeight);
	p.roughnessWeight = node.declare_parameter("weight_roughness", defaults.roughnessWeight);
	p.stepWeight = node.declare_parameter("weight_step", defaults.stepWeight);
	p.zeroIfAnyCritical = node.declare_parameter("zero_if_any_critical", defaults.zeroIfAnyCritical);
	return p;
}

CostMapParameters declareCostMapParameters(rclcpp::Node& node) {
	const CostMapParameters defaults;
	CostMapParameters p;
	p.traversabilityThreshold = node.declare_parameter("traversability_threshold", defaults.traversabilityThreshold);
	p.lethalCost = (float)node.declare_parameter("lethal_cost", (double)defaults.lethalCost);
	p.inflationRadius = node.declare_parameter("inflation_radius", defaults.inflationRadius);
	std::string policy = node.declare_parameter("unknown_policy", getUnknownPolicyName(defaults.unknownPolicy));
	if (!parseUnknownPolicy(policy, p.unknownPolicy)) {
		RCLCPP_WARN(node.get_logger(), "unknown_policy \"%s\" is not lethal / fixed_cost / free; using lethal", policy.c_str());
		p.unknownPolicy = UnknownPolicy::Lethal;
	}
	p.unknownCost = (float)node.declare_parameter("unknown_cost", (double)defaults.unknownCost);
	return p;
}

PlannerParameters declarePlannerParameters(rclcpp::Node& node) {
	const PlannerParameters defaults;
	PlannerParameters p;
	p.lethalCost = (float)node.declare_parameter("lethal_cost", (double)defaults.lethalCost);
	p.costWeight = node.declare_parameter("cost_weight", defaults.costWeight);
	p.allowCornerCutting = node.declare_parameter("allow_corner_cutting", defaults.allowCornerCutting);
	return p;
}

/**
 * Set a number field from a parameter, refusing negative values.
 *
 * @param parameter  The changed parameter (a double).
 * @param field      The struct field to set.
 * @param reason     Set when the value is refused.
 * @return           False if the value is negative.
 */
static bool setNonNegative(const rclcpp::Parameter& parameter, double& field, std::string& reason) {
	double value = parameter.as_double();
	if (value < 0) { reason = parameter.get_name() + " must be >= 0"; return false; }
	field = value;
	return true;
}

/**
 * Set lethal_cost from a parameter, refusing values <= 0.
 *
 * @param parameter  The changed parameter (a double).
 * @param field      The struct's lethalCost.
 * @param reason     Set when the value is refused.
 * @return           False if the value is <= 0.
 */
static bool setLethalCost(const rclcpp::Parameter& parameter, float& field, std::string& reason) {
	if (parameter.as_double() <= 0) { reason = "lethal_cost must be > 0"; return false; }
	field = (float)parameter.as_double();
	return true;
}

bool applyTraversabilityParameter(const rclcpp::Parameter& parameter, TraversabilityParameters& p, std::string& reason) {
	const std::string& name = parameter.get_name();
	try {
		if (name == "zero_if_any_critical") { p.zeroIfAnyCritical = parameter.as_bool(); return true; }
		double* field = nullptr;
		if (name == "slope_radius") field = &p.slopeRadius;
		else if (name == "roughness_radius") field = &p.roughnessRadius;
		else if (name == "step_radius") field = &p.stepRadius;
		else if (name == "critical_slope") field = &p.criticalSlope;
		else if (name == "critical_roughness") field = &p.criticalRoughness;
		else if (name == "critical_step") field = &p.criticalStep;
		else if (name == "weight_slope") field = &p.slopeWeight;
		else if (name == "weight_roughness") field = &p.roughnessWeight;
		else if (name == "weight_step") field = &p.stepWeight;
		if (field) return setNonNegative(parameter, *field, reason);
	}
	catch (const rclcpp::ParameterTypeException& error) {
		reason = name + ": " + error.what();
		return false;
	}
	return true; //another module's parameter
}

bool applyCostMapParameter(const rclcpp::Parameter& parameter, CostMapParameters& p, std::string& reason) {
	const std::string& name = parameter.get_name();
	try {
		if (name == "unknown_policy") {
			if (!parseUnknownPolicy(parameter.as_string(), p.unknownPolicy)) {
				reason = "unknown_policy must be lethal, fixed_cost or free";
				return false;
			}
			return true;
		}
		if (name == "traversability_threshold") return setNonNegative(parameter, p.traversabilityThreshold, reason);
		if (name == "inflation_radius") return setNonNegative(parameter, p.inflationRadius, reason);
		if (name == "lethal_cost") return setLethalCost(parameter, p.lethalCost, reason);
		if (name == "unknown_cost") { p.unknownCost = (float)parameter.as_double(); return true; }
	}
	catch (const rclcpp::ParameterTypeException& error) {
		reason = name + ": " + error.what();
		return false;
	}
	return true; //another module's parameter
}

bool applyPlannerParameter(const rclcpp::Parameter& parameter, PlannerParameters& p, std::string& reason) {
	const std::string& name = parameter.get_name();
	try {
		if (name == "allow_corner_cutting") { p.allowCornerCutting = parameter.as_bool(); return true; }
		if (name == "cost_weight") return setNonNegative(parameter, p.costWeight, reason);
		if (name == "lethal_cost") return setLethalCost(parameter, p.lethalCost, reason);
	}
	catch (const rclcpp::ParameterTypeException& error) {
		reason = name + ": " + error.what();
		return false;
	}
	return true; //another module's parameter
}

} // namespace terrain_planner
