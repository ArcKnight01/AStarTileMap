#include "TraversabilityAStar.hpp"
#include <algorithm>
#include "Graph.hpp"


namespace path_planner
{


TraversabilityAStar::TraversabilityAStar( double w_T, bool allow_unknown_start )
{


    // pseudo-code:
    // store finite weight w_T >= 0


    this->w_T                 = w_T;
    this->allow_unknown_start = allow_unknown_start;
}


PathResult TraversabilityAStar::solvePath( const GridMap & map, const Cell & start, const Cell & target )
{


    // pseudo-code:
    // graph = Graph( grid )
    // if start or target is outside the map, unknown, or not traversable          (strict check)
    //     return PathResult( no_path, [], infinity )
    // (with allow_unknown_start, the start-cell policy replaces this check: see the block below)
    //
    // resize workspace for map.cellCount() if needed
    // clear OPEN
    // clear OPEN and CLOSED membership flags
    //
    // g_cost[ start ] = 0
    // h_cost[ start ] = D( start, target )
    // parent[ start ] = none
    // add start to OPEN and mark it open
    //
    // while OPEN is not empty
    //     current = node in OPEN with the lowest f_cost
    //     if tied, choose the node with lower h_cost
    //     remove current from OPEN and mark it closed
    //
    //     if current == target
    //         path = follow parent from target back to start, reversed
    //         return PathResult( found, path, g_cost[ target ] )
    //
    //     foreach neighbour in graph.getNeighbours( current )
    //         if neighbour is in CLOSED
    //             skip to the next neighbour
    //
    //         if neighbour is not in OPEN OR
    //            g_cost[ current ] + D( current, neighbour ) * ( 1 + w_T * ( 1 - T( neighbour ) ) ) < g_cost[ neighbour ]
    //             set g_cost[ neighbour ] to
    //                 g_cost[ current ] + D( current, neighbour ) * ( 1 + w_T * ( 1 - T( neighbour ) ) )
    //             set h_cost[ neighbour ] to D( neighbour, target )
    //             set parent[ neighbour ] to current
    //
    //             if neighbour is not in OPEN
    //                 add neighbour to OPEN and mark it open
    //
    // return PathResult( no_path, [], infinity )


    Graph      graph( map );
    PathResult no_path;


    if ( allow_unknown_start )
    {
        // start-cell policy:
        // if start is outside the map                       return no_path
        // if start is neither traversable nor unknown       return no_path
        // if target is outside the map                      return no_path
        // if start == target and start is unknown           return found with [ start ] and cost 0
        // if target is unknown or not traversable           return no_path
        // (the first move must enter a known traversable cell and pass the corner rule: Graph does that)

        if ( !map.isInside( start ) )
        {
            return no_path;
        }

        if ( !map.isTraversable( start ) && !map.isUnknown( start ) )
        {
            return no_path;
        }

        if ( !map.isInside( target ) )
        {
            return no_path;
        }

        if ( start.equals( target ) && map.isUnknown( start ) )
        {
            PathResult found;
            found.status     = PlanStatus::found;
            found.cells      = { start };
            found.total_cost = 0.0;
            return found;
        }

        if ( map.isUnknown( target ) || !map.isTraversable( target ) )
        {
            return no_path;
        }
    }
    else if ( !map.isTraversable( start ) || !map.isTraversable( target ) )
    {
        // isTraversable is false outside the map, on unknown cells, and on lethal cells
        return no_path;
    }


    int cell_count = map.getCellCount();

    if ( (int)g_cost.size() != cell_count )
    {
        g_cost.resize( cell_count );
        h_cost.resize( cell_count );
        parent.resize( cell_count );
    }

    open.clear();
    in_open.assign( cell_count, false );
    in_closed.assign( cell_count, false );
    // each discovered cell gets fresh costs and a parent before use


    std::vector<Cell> closed_cells;
    int               start_index = map.getIndexFromCell( start );

    g_cost[ start_index ] = 0.0;
    h_cost[ start_index ] = graph.getDistance( start, target );
    parent[ start_index ] = std::nullopt;
    open.push_back( start );
    in_open[ start_index ] = true;


    while ( !open.empty() )
    {
        // current = node in OPEN with the lowest f_cost (f = g + h, computed from the current values); ties: lower h_cost
        std::size_t best = 0;

        for ( std::size_t k = 1; k < open.size(); k++ )
        {
            int    candidate_index = map.getIndexFromCell( open[ k ] );
            int    best_index      = map.getIndexFromCell( open[ best ] );
            double f_candidate     = g_cost[ candidate_index ] + h_cost[ candidate_index ];
            double f_best          = g_cost[ best_index ] + h_cost[ best_index ];

            if ( f_candidate < f_best || ( f_candidate == f_best && h_cost[ candidate_index ] < h_cost[ best_index ] ) )
            {
                best = k;
            }
        }

        Cell current       = open[ best ];
        int  current_index = map.getIndexFromCell( current );

        open.erase( open.begin() + best );
        in_open[ current_index ]   = false;
        in_closed[ current_index ] = true;
        closed_cells.push_back( current );


        if ( current.equals( target ) )
        {
            std::vector<Cell>   path;
            std::optional<Cell> cursor = target;

            while ( cursor )
            {
                path.push_back( *cursor );
                cursor = parent[ map.getIndexFromCell( *cursor ) ];
            }

            std::reverse( path.begin(), path.end() );


            PathResult found;
            found.status       = PlanStatus::found;
            found.cells        = path;
            found.total_cost   = g_cost[ map.getIndexFromCell( target ) ];
            found.open_cells   = open;
            found.closed_cells = closed_cells;
            return found;
        }


        for ( const Cell & neighbour : graph.getNeighbours( current ) )
        {
            // Graph has skipped outside, unknown, and non-traversable cells
            int neighbour_index = map.getIndexFromCell( neighbour );

            if ( in_closed[ neighbour_index ] )
            {
                continue;
            }


            double tentative_g_cost = g_cost[ current_index ]
                                    + graph.getDistance( current, neighbour ) * ( 1.0 + w_T * ( 1.0 - map.getTraversability( neighbour ) ) );

            // the left side of the OR handles a first visit without reading its previous cost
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


    no_path.closed_cells = closed_cells; // OPEN ran out: open_cells stays empty


    return no_path;
}


} // namespace path_planner
