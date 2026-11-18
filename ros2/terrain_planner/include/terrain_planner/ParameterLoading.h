#pragma once
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include "CostMapParameters.h"
#include "PathPlanner.h"
#include "PlannerParameters.h"
#include "TraversabilityParameters.h"

// ROS parameters <-> the core modules' parameter structs, one set per module, so each node declares only the modules it
// runs (cost_map_node: traversability_estimation + costmap; planner_node: path_planner). The names are the snake_case
// forms of the struct fields (config/*.yaml), and the defaults are the structs' own, so the app, the core tests and
// the robot agree. lethal_cost is declared by both costmap and path_planner: keep it in the shared "/**" section.
namespace terrain_planner {

//declare every field of the module on the node and return the values it was started with
TraversabilityParameters declareTraversabilityParameters(rclcpp::Node& node);
CostMapParameters declareCostMapParameters(rclcpp::Node& node);
PlannerParameters declarePlannerParameters(rclcpp::Node& node);

//apply one changed parameter; false (with a reason) if it isn't valid. Names of other modules are ignored (true).
bool applyTraversabilityParameter(const rclcpp::Parameter& parameter, TraversabilityParameters& parameters, std::string& reason);
bool applyCostMapParameter(const rclcpp::Parameter& parameter, CostMapParameters& parameters, std::string& reason);
bool applyPlannerParameter(const rclcpp::Parameter& parameter, PlannerParameters& parameters, std::string& reason);

/**
 * Apply a whole set (from an on_set_parameters callback) to a copy of one module's parameters; copy back only if all
 * are valid.
 *
 * @param changed     The changed parameters.
 * @param parameters  The module's parameters, updated if every change is valid.
 * @param apply       applyTraversabilityParameter, applyCostMapParameter or applyPlannerParameter.
 * @return            The callback's result (successful, or the first reason).
 */
template <typename Parameters>
rcl_interfaces::msg::SetParametersResult applyParameters(const std::vector<rclcpp::Parameter>& changed, Parameters& parameters,
	bool (*apply)(const rclcpp::Parameter&, Parameters&, std::string&)) {
	rcl_interfaces::msg::SetParametersResult result;
	result.successful = true;
	Parameters updated = parameters;
	for (const rclcpp::Parameter& parameter : changed) {
		if (!apply(parameter, updated, result.reason)) {
			result.successful = false;
			return result;
		}
	}
	parameters = updated;
	return result;
}

//"astar" | "dijkstra" | "bfs" | "dfs" -> PathAlgorithm; false if it isn't one of them
bool parsePathAlgorithm(const std::string& name, PathAlgorithm& algorithm);
//"lethal" | "fixed_cost" | "free" -> UnknownPolicy
bool parseUnknownPolicy(const std::string& name, UnknownPolicy& policy);

} // namespace terrain_planner
