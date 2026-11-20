#pragma once
#include <string>
#include <vector>
#include "AStar.hpp"
#include "Cell.hpp"
#include "Grid.hpp"
#include "PathResult.hpp"
#include "TraversabilityAStar.hpp"


// One entry point for the app: holds both planners (each keeps its workspace between calls), runs the chosen one,
// and says why a plan failed. The planners themselves report only found / no_path (PathResult.hpp).
//
// To add an algorithm: add it to PathAlgorithm, get_path_algorithm_names() and get_path_algorithm_keys() (same order),
// give it a class of its own like AStar, and call it from PathPlanner::solve_path.
namespace path_planner
{


enum class PathAlgorithm
{
    a_star,                // distance only
    traversability_a_star  // distance weighted by 1 + w_T * ( 1 - T )
};


/**
 * Get the display names of the algorithms.
 *
 * @return  The names, in PathAlgorithm order ("A*", "Traversability A*").
 */
std::vector<std::string> get_path_algorithm_names();


/**
 * Get the configuration keys of the algorithms, as written in the YAML file.
 *
 * @return  The keys, in PathAlgorithm order ("a_star", "traversability_a_star").
 */
std::vector<std::string> get_path_algorithm_keys();


/**
 * Get the algorithm a configuration key names.
 *
 * @param key  "a_star" or "traversability_a_star".
 * @return     The algorithm; traversability_a_star for an unrecognized key.
 */
PathAlgorithm get_path_algorithm( const std::string & key );


// Why a plan has no path. The endpoint reasons follow the same rules as the planners' endpoint checks, including the
// start-cell policy, so the app can frame the cell at fault.
enum class FailureReason
{
    none,                    // the plan found a path
    start_outside,
    start_unknown,           // only with the strict check: the start-cell policy accepts an unknown start
    start_not_traversable,
    target_outside,
    target_unknown,
    target_not_traversable,
    no_path                  // both endpoints are fine, but OPEN ran out
};


/**
 * Get a short description of a failure reason, for the app's panel.
 *
 * @param reason  The reason.
 * @return        For example "start is unknown".
 */
std::string get_failure_reason_text( FailureReason reason );


class PathPlanner
{
public:
    /**
     * Create both planners.
     *
     * @param w_T                  Traversability weight of TraversabilityAStar, finite and >= 0.
     * @param allow_unknown_start  True for the start-cell policy (an unknown start is accepted), in both planners.
     */
    PathPlanner( double w_T, bool allow_unknown_start );


    /**
     * Run the chosen planner.
     *
     * @param algorithm  Which planner.
     * @param grid       Traversability grid.
     * @param start      Start cell, possibly outside the grid.
     * @param target     Target cell, possibly outside the grid.
     * @return           The planner's result.
     */
    PathResult solve_path( PathAlgorithm algorithm, const Grid & grid, const Cell & start, const Cell & target );


    /**
     * Say why a plan from start to target has no path.
     *
     * @param grid    Traversability grid.
     * @param start   Start cell, possibly outside the grid.
     * @param target  Target cell, possibly outside the grid.
     * @param result  The planner's result for this start and target.
     * @return        none if a path was found; else the first endpoint rule that fails, or no_path.
     */
    FailureReason get_failure_reason( const Grid & grid, const Cell & start, const Cell & target, const PathResult & result ) const;


    /**
     * Check whether the start-cell policy is on.
     *
     * @return  True if an unknown start cell is accepted.
     */
    bool get_allow_unknown_start() const;


private:
    AStar               a_star;
    TraversabilityAStar traversability_a_star;
    bool                allow_unknown_start;
};


} // namespace path_planner
