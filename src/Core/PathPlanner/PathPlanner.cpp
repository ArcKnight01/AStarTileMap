#include "PathPlanner.hpp"


namespace path_planner
{


std::vector<std::string> getPathAlgorithmKeys()
{
    return { "a_star", "traversability_a_star" };
}


PathAlgorithm getPathAlgorithm( const std::string & key )
{


    // pseudo-code:
    // the algorithm whose key equals key; traversability_a_star if none does


    std::vector<std::string> keys = getPathAlgorithmKeys();

    for ( std::size_t k = 0; k < keys.size(); k++ )
    {
        if ( keys[ k ] == key )
        {
            return (PathAlgorithm)k;
        }
    }


    return PathAlgorithm::traversability_a_star;
}


PathPlanner::PathPlanner( double w_T ) : traversability_a_star( w_T )
{
}


PathResult PathPlanner::solvePath( PathAlgorithm algorithm, const Grid & map, const Cell & start, const Cell & goal )
{
    switch ( algorithm )
    {
    case PathAlgorithm::a_star:                return a_star.solvePath( map, start, goal );
    case PathAlgorithm::traversability_a_star: return traversability_a_star.solvePath( map, start, goal );
    }
    return traversability_a_star.solvePath( map, start, goal );
}


bool PathPlanner::isValidStart( const Grid & map, const Cell & cell ) const
{


    // pseudo-code:
    // return cell is traversable          (inside, known, 0 < T <= 1; an unknown start is refused)


    return map.isTraversable( cell );
}


bool PathPlanner::isValidGoal( const Grid & map, const Cell & cell ) const
{


    // pseudo-code:
    // return cell is traversable          (inside, known, 0 < T <= 1)


    return map.isTraversable( cell );
}


FailureReason PathPlanner::getFailureReason( const Grid & map, const Cell & start, const Cell & goal, const PathResult & result ) const
{


    // pseudo-code:
    // found                        -> none
    // start not valid:  outside -> start_outside,  unknown -> start_unknown,  else -> start_lethal
    // goal not valid:   outside -> goal_outside,   unknown -> goal_unknown,   else -> goal_lethal
    // otherwise                    -> no_path        (both endpoints are valid, but OPEN ran out)


    if ( result.status == PathStatus::found )
    {
        return FailureReason::none;
    }


    if ( !isValidStart( map, start ) )
    {
        if ( !map.isInside( start ) )  return FailureReason::start_outside;
        if ( map.isUnknown( start ) )  return FailureReason::start_unknown;
        return FailureReason::start_lethal;
    }


    if ( !isValidGoal( map, goal ) )
    {
        if ( !map.isInside( goal ) )   return FailureReason::goal_outside;
        if ( map.isUnknown( goal ) )   return FailureReason::goal_unknown;
        return FailureReason::goal_lethal;
    }


    return FailureReason::no_path;
}


} // namespace path_planner
