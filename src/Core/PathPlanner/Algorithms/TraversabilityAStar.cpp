#include "TraversabilityAStar.hpp"
#include <algorithm>
#include "Graph.hpp"


namespace path_planner
{


TraversabilityAStar::TraversabilityAStar( double w_T )
{


    // pseudo-code:
    // store finite weight w_T >= 0


    this->w_T = w_T;
}


PathResult TraversabilityAStar::solvePath( const Grid & map, const Cell & start, const Cell & target )
{


    // pseudo-code:
    // if the start node or target node is outside the map, unknown, or not traversable
    //     return no_path
    //
    // OPEN   // the set of nodes to be evaluated
    // CLOSED // the set of nodes already evaluated
    //
    // set g_cost of start to 0
    // set h_cost of start to D(start, target)
    // add the start node to OPEN
    //
    // while OPEN is not empty
    //     current = node in OPEN with the lowest f_cost
    //     remove current from OPEN
    //     add current to CLOSED
    //
    //     if current is the target node // path has been found
    //         return
    //
    //     foreach neighbour of the current node
    //         if neighbour is outside the map or neighbour is unknown
    //            or neighbour is not traversable or neighbour is in CLOSED
    //             skip to the next neighbour
    //
    //         if neighbour is not in OPEN OR
    //            g_cost of current + D(current, neighbour) * (1 + w_T * (1 - T(neighbour))) < g_cost of neighbour
    //             set g_cost of neighbour to
    //                 g_cost of current + D(current, neighbour) * (1 + w_T * (1 - T(neighbour)))
    //             set h_cost of neighbour to D(neighbour, target)
    //             set parent of neighbour to current
    //
    //             if neighbour is not in OPEN
    //                 add neighbour to OPEN
    //
    // return no_path


    Graph graph( map );


    // if the start node or target node is outside the map, unknown, or not traversable
    if ( !map.isInside( start )  || map.isUnknown( start )  || !map.isTraversable( start )
      || !map.isInside( target ) || map.isUnknown( target ) || !map.isTraversable( target ) )
    {
        return PathResult(); // no_path
    }


    // OPEN   the set of nodes to be evaluated    (open, with the flags in_open)
    // CLOSED the set of nodes already evaluated  (the flags in_closed)
    // (the buffers are kept between calls, so only their capacity is reused; every search starts them afresh)
    int cell_count = map.getCellCount();
    g_cost.resize( cell_count );
    h_cost.resize( cell_count );
    parent.resize( cell_count );
    open.clear();
    in_open.assign( cell_count, false );
    in_closed.assign( cell_count, false );


    int start_index = map.getIndexFromCell( start );
    g_cost[ start_index ] = 0.0;
    h_cost[ start_index ] = graph.getDistance( start, target );
    parent[ start_index ] = std::nullopt;
    open.push_back( start );
    in_open[ start_index ] = true;


    while ( !open.empty() )
    {
        // current = node in OPEN with the lowest f_cost   ( f_cost = g_cost + h_cost )
        std::size_t best = 0;

        for ( std::size_t k = 1; k < open.size(); k++ )
        {
            int candidate_index = map.getIndexFromCell( open[ k ] );
            int best_index      = map.getIndexFromCell( open[ best ] );

            if ( g_cost[ candidate_index ] + h_cost[ candidate_index ] < g_cost[ best_index ] + h_cost[ best_index ] )
            {
                best = k;
            }
        }

        Cell current       = open[ best ];
        int  current_index = map.getIndexFromCell( current );

        // remove current from OPEN;  add current to CLOSED
        open.erase( open.begin() + best );
        in_open[ current_index ]   = false;
        in_closed[ current_index ] = true;


        if ( current.equals( target ) ) // path has been found
        {
            return buildResult( map, target );
        }


        for ( const Cell & neighbour : graph.getNeighbours( current ) )
        {
            if ( !map.isInside( neighbour ) || map.isUnknown( neighbour )
              || !map.isTraversable( neighbour ) || in_closed[ map.getIndexFromCell( neighbour ) ] )
            {
                continue;
            }

            int    neighbour_index  = map.getIndexFromCell( neighbour );
            double tentative_g_cost = g_cost[ current_index ]
                                    + graph.getDistance( current, neighbour ) * ( 1.0 + w_T * ( 1.0 - map.getTraversability( neighbour ) ) );

            if ( !in_open[ neighbour_index ] || tentative_g_cost < g_cost[ neighbour_index ] )
            {
                g_cost[ neighbour_index ] = tentative_g_cost;
                h_cost[ neighbour_index ] = graph.getDistance( neighbour, target );
                parent[ neighbour_index ] = current;

                if ( !in_open[ neighbour_index ] )
                {
                    open.push_back( neighbour );
                    in_open[ neighbour_index ] = true;
                }
            }
        }
    }


    return buildResult( map, std::nullopt ); // no_path
}


PathResult TraversabilityAStar::buildResult( const Grid & map, const std::optional<Cell> & target ) const
{


    // pseudo-code:
    // found ( target given ):  cells = follow parent from target back to start, reversed;  total_cost = g_cost( target )
    // no_path:                 no cells, infinite cost
    // open_cells, closed_cells = the cells flagged in OPEN / CLOSED     (for the app to draw)


    PathResult result;

    if ( target )
    {
        for ( std::optional<Cell> cursor = target; cursor; cursor = parent[ map.getIndexFromCell( *cursor ) ] )
        {
            result.cells.push_back( *cursor );
        }

        std::reverse( result.cells.begin(), result.cells.end() );
        result.status     = PathStatus::found;
        result.total_cost = g_cost[ map.getIndexFromCell( *target ) ];
    }

    for ( int index = 0; index < map.getCellCount(); index++ )
    {
        if ( in_open[ index ] )   result.open_cells.push_back( map.getCellFromIndex( index ) );
        if ( in_closed[ index ] ) result.closed_cells.push_back( map.getCellFromIndex( index ) );
    }


    return result;
}


} // namespace path_planner
