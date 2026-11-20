#pragma once
#include <string>
#include <vector>
#include "AStar.hpp"
#include "Cell.hpp"
#include "FailureReason.hpp"
#include "Grid.hpp"
#include "PathResult.hpp"
#include "TraversabilityAStar.hpp"


// One entry point for the planners: the algorithms to choose from (with their YAML keys), both planners (each keeps its
// workspace between calls), which cells may be a start or a goal, and why a plan failed. The planners themselves report
// only found / no_path, in a PathResult. (merged with PathAlgorithm.hpp / .cpp; PathStatus, PathResult and FailureReason
// have headers of their own, so the planners need not include this one)
//
// To add an algorithm: add it to PathAlgorithm and getPathAlgorithmKeys() (same order), give it a class of its own in
// Algorithms/ like AStar, and call it from PathPlanner::solvePath. Its display name is the app's (PlannerLabels).
namespace path_planner
{


enum class PathAlgorithm
{
    a_star,                // distance only
    traversability_a_star  // distance weighted by 1 + w_T * ( 1 - T )
};


/**
 * Get the configuration keys of the algorithms, as written in the YAML file.
 *
 * @return  The keys, in PathAlgorithm order ("a_star", "traversability_a_star").
 */
std::vector<std::string> getPathAlgorithmKeys();


/**
 * Get the algorithm a configuration key names.
 *
 * @param key  "a_star" or "traversability_a_star".
 * @return     The algorithm; traversability_a_star for an unrecognized key.
 */
PathAlgorithm getPathAlgorithm( const std::string & key );


class PathPlanner
{
public:
    /**
     * Create both planners.
     *
     * @param w_T  Traversability weight of TraversabilityAStar, finite and >= 0.
     */
    explicit PathPlanner( double w_T );


    /**
     * Run the chosen planner.
     *
     * @param algorithm  Which planner.
     * @param map        The grid map (its traversability layer).
     * @param start      Start cell, possibly outside the map.
     * @param goal       Goal cell, possibly outside the map.
     * @return           The planner's result.
     */
    PathResult solvePath( PathAlgorithm algorithm, const Grid & map, const Cell & start, const Cell & goal );


    /**
     * Check whether a cell may be a start: traversable (inside, known, not lethal). An unknown start is refused.
     * The app offers Start only on such cells; getFailureReason uses the same rule.
     *
     * @param map   The grid map (its traversability layer).
     * @param cell  Cell, possibly outside the map.
     * @return      True if the planners accept it as a start.
     */
    bool isValidStart( const Grid & map, const Cell & cell ) const;


    /**
     * Check whether a cell may be a goal: traversable (inside, known, not lethal).
     *
     * @param map   The grid map (its traversability layer).
     * @param cell  Cell, possibly outside the map.
     * @return      True if the planners accept it as a goal.
     */
    bool isValidGoal( const Grid & map, const Cell & cell ) const;


    /**
     * Say why a plan from start to goal has no path.
     *
     * @param map     The grid map (its traversability layer).
     * @param start   Start cell, possibly outside the map.
     * @param goal    Goal cell, possibly outside the map.
     * @param result  The planner's result for this start and goal.
     * @return        none if a path was found; else why isValidStart or isValidGoal fails, or no_path.
     */
    FailureReason getFailureReason( const Grid & map, const Cell & start, const Cell & goal, const PathResult & result ) const;


private:
    AStar               a_star;
    TraversabilityAStar traversability_a_star;
};


} // namespace path_planner
