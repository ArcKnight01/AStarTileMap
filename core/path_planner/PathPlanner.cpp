#include "PathPlanner.hpp"


namespace path_planner
{


std::vector<std::string> get_path_algorithm_names()
{
    return { "A*", "Traversability A*" };
}


std::vector<std::string> get_path_algorithm_keys()
{
    return { "a_star", "traversability_a_star" };
}


PathAlgorithm get_path_algorithm( const std::string & key )
{


    // pseudo-code:
    // the algorithm whose key equals key; traversability_a_star if none does


    std::vector<std::string> keys = get_path_algorithm_keys();

    for ( std::size_t k = 0; k < keys.size(); k++ )
    {
        if ( keys[ k ] == key )
        {
            return (PathAlgorithm)k;
        }
    }


    return PathAlgorithm::traversability_a_star;
}


std::string get_failure_reason_text( FailureReason reason )
{
    switch ( reason )
    {
    case FailureReason::none:                   return "path found";
    case FailureReason::start_outside:          return "start is outside the map";
    case FailureReason::start_unknown:          return "start is unknown";
    case FailureReason::start_not_traversable:  return "start is not traversable";
    case FailureReason::target_outside:         return "end is outside the map";
    case FailureReason::target_unknown:         return "end is unknown";
    case FailureReason::target_not_traversable: return "end is not traversable";
    case FailureReason::no_path:                return "no path";
    }
    return "no path";
}


PathPlanner::PathPlanner( double w_T, bool allow_unknown_start )
    : a_star( allow_unknown_start ),
      traversability_a_star( w_T, allow_unknown_start )
{
    this->allow_unknown_start = allow_unknown_start;
}


PathResult PathPlanner::solve_path( PathAlgorithm algorithm, const Grid & grid, const Cell & start, const Cell & target )
{
    switch ( algorithm )
    {
    case PathAlgorithm::a_star:                return a_star.solve_path( grid, start, target );
    case PathAlgorithm::traversability_a_star: return traversability_a_star.solve_path( grid, start, target );
    }
    return traversability_a_star.solve_path( grid, start, target );
}


FailureReason PathPlanner::get_failure_reason( const Grid & grid, const Cell & start, const Cell & target, const PathResult & result ) const
{


    // pseudo-code:
    // found                                           -> none
    // start outside                                   -> start_outside
    // start unknown        (only with the strict check) -> start_unknown
    // start blocked                                   -> start_not_traversable
    // target outside / unknown / blocked              -> target_...
    // otherwise                                       -> no_path        (OPEN ran out)


    if ( result.status == PlanStatus::found )
    {
        return FailureReason::none;
    }


    if ( !grid.is_inside( start ) )
    {
        return FailureReason::start_outside;
    }

    if ( grid.is_unknown( start ) && !allow_unknown_start )
    {
        return FailureReason::start_unknown;
    }

    if ( !grid.is_unknown( start ) && !grid.is_traversable( start ) )
    {
        return FailureReason::start_not_traversable;
    }


    if ( !grid.is_inside( target ) )
    {
        return FailureReason::target_outside;
    }

    if ( grid.is_unknown( target ) )
    {
        return FailureReason::target_unknown;
    }

    if ( !grid.is_traversable( target ) )
    {
        return FailureReason::target_not_traversable;
    }


    return FailureReason::no_path;
}


bool PathPlanner::get_allow_unknown_start() const
{
    return allow_unknown_start;
}


} // namespace path_planner
