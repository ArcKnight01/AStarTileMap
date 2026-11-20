#pragma once
#include <string>
#include <vector>
#include "AStar.hpp"
#include "Cell.hpp"
#include "FailureReason.hpp"
#include "GridMap.hpp"
#include "PathAlgorithm.hpp"
#include "PathResult.hpp"
#include "TraversabilityAStar.hpp"


// One entry point for the app: holds both planners (each keeps its workspace between calls), runs the chosen one,
// and says why a plan failed. The planners themselves report only found / no_path (PathResult.hpp).
//
// To add an algorithm: add it to PathAlgorithm, getPathAlgorithmNames() and getPathAlgorithmKeys() (same order, in
// PathAlgorithm.hpp / .cpp), give it a class of its own like AStar, and call it from PathPlanner::solvePath.
namespace path_planner
{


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
     * @param map        The grid map (its traversability layer).
     * @param start      Start cell, possibly outside the map.
     * @param target     Target cell, possibly outside the map.
     * @return           The planner's result.
     */
    PathResult solvePath( PathAlgorithm algorithm, const GridMap & map, const Cell & start, const Cell & target );


    /**
     * Check whether a cell may be a start: traversable, or unknown with the start-cell policy.
     * The app offers Start only on such cells; getFailureReason uses the same rule.
     *
     * @param map   The grid map (its traversability layer).
     * @param cell  Cell, possibly outside the map.
     * @return      True if the planners accept it as a start.
     */
    bool isValidStart( const GridMap & map, const Cell & cell ) const;


    /**
     * Check whether a cell may be a target: inside, known and traversable.
     *
     * @param map   The grid map (its traversability layer).
     * @param cell  Cell, possibly outside the map.
     * @return      True if the planners accept it as a target.
     */
    bool isValidTarget( const GridMap & map, const Cell & cell ) const;


    /**
     * Say why a plan from start to target has no path.
     *
     * @param map     The grid map (its traversability layer).
     * @param start   Start cell, possibly outside the map.
     * @param target  Target cell, possibly outside the map.
     * @param result  The planner's result for this start and target.
     * @return        none if a path was found; else why isValidStart or isValidTarget fails, or no_path.
     */
    FailureReason getFailureReason( const GridMap & map, const Cell & start, const Cell & target, const PathResult & result ) const;


    /**
     * Check whether the start-cell policy is on.
     *
     * @return  True if an unknown start cell is accepted.
     */
    bool getAllowUnknownStart() const;


private:
    AStar               a_star;
    TraversabilityAStar traversability_a_star;
    bool                allow_unknown_start;
};


} // namespace path_planner
