#include "PathPlanner.hpp"


namespace path_planner
{


PathPlanner::PathPlanner( double w_T, bool allow_unknown_start )
    : a_star( allow_unknown_start ),
      traversability_a_star( w_T, allow_unknown_start )
{
    this->allow_unknown_start = allow_unknown_start;
}


PathResult PathPlanner::solvePath( PathAlgorithm algorithm, const GridMap & map, const Cell & start, const Cell & target )
{
    switch ( algorithm )
    {
    case PathAlgorithm::a_star:                return a_star.solvePath( map, start, target );
    case PathAlgorithm::traversability_a_star: return traversability_a_star.solvePath( map, start, target );
    }
    return traversability_a_star.solvePath( map, start, target );
}


bool PathPlanner::isValidStart( const GridMap & map, const Cell & cell ) const
{


    // pseudo-code:
    // return cell is traversable, or ( cell is unknown and allow_unknown_start )


    return map.isTraversable( cell ) || ( map.isUnknown( cell ) && allow_unknown_start );
}


bool PathPlanner::isValidTarget( const GridMap & map, const Cell & cell ) const
{


    // pseudo-code:
    // return cell is traversable          (inside, known, 0 < T <= 1)


    return map.isTraversable( cell );
}


FailureReason PathPlanner::getFailureReason( const GridMap & map, const Cell & start, const Cell & target, const PathResult & result ) const
{


    // pseudo-code:
    // found                          -> none
    // start not valid:   outside -> start_outside,   unknown -> start_unknown,   else -> start_lethal
    // target not valid:  outside -> target_outside,  unknown -> target_unknown,  else -> target_lethal
    // otherwise                      -> no_path        (both endpoints are valid, but OPEN ran out)


    if ( result.status == PlanStatus::found )
    {
        return FailureReason::none;
    }


    if ( !isValidStart( map, start ) )
    {
        if ( !map.isInside( start ) )  return FailureReason::start_outside;
        if ( map.isUnknown( start ) )  return FailureReason::start_unknown;
        return FailureReason::start_lethal;
    }


    if ( !isValidTarget( map, target ) )
    {
        if ( !map.isInside( target ) ) return FailureReason::target_outside;
        if ( map.isUnknown( target ) ) return FailureReason::target_unknown;
        return FailureReason::target_lethal;
    }


    return FailureReason::no_path;
}


bool PathPlanner::getAllowUnknownStart() const
{
    return allow_unknown_start;
}


} // namespace path_planner
