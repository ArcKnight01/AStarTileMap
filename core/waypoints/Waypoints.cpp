#include "Waypoints.hpp"
#include <cmath>


namespace path_planner
{


std::vector<Cell> prune_collinear_cells( const std::vector<Cell> & cells )
{


    // pseudo-code:
    // if cell count is less than 3
    //     return cells
    //
    // retained = [ first cell ]
    // foreach consecutive triple (previous, current, next) in the original cells
    //     incoming = ( current.row - previous.row, current.column - previous.column )
    //     outgoing = ( next.row - current.row, next.column - current.column )
    //     if incoming differs from outgoing
    //         append current to retained
    //
    // append last cell to retained
    // return retained


    if ( cells.size() < 3 )
    {
        return cells;
    }


    std::vector<Cell> retained = { cells.front() };

    for ( std::size_t k = 1; k + 1 < cells.size(); k++ )
    {
        const Cell & previous = cells[ k - 1 ];
        const Cell & current  = cells[ k ];
        const Cell & next     = cells[ k + 1 ];

        Cell incoming = { current.row - previous.row, current.column - previous.column };
        Cell outgoing = { next.row - current.row,     next.column - current.column };

        if ( !incoming.equals( outgoing ) )
        {
            retained.push_back( current );
        }
    }

    retained.push_back( cells.back() );


    return retained;
}


std::vector<Waypoint> make_waypoints( const std::vector<Eigen::Vector2d> & positions, double goal_yaw )
{


    // pseudo-code:
    // waypoints = empty vector
    //
    // foreach position with a next position
    //     yaw = atan2( next.y - position.y, next.x - position.x )
    //     append Waypoint( position.x, position.y, yaw )
    //
    // if positions is not empty
    //     append Waypoint( last.x, last.y, goalYaw )
    //
    // return waypoints


    std::vector<Waypoint> waypoints;

    for ( std::size_t k = 0; k + 1 < positions.size(); k++ )
    {
        const Eigen::Vector2d & position = positions[ k ];
        const Eigen::Vector2d & next     = positions[ k + 1 ];

        double yaw = std::atan2( next.y() - position.y(), next.x() - position.x() );
        waypoints.push_back( { position.x(), position.y(), yaw } );
    }

    if ( !positions.empty() )
    {
        waypoints.push_back( { positions.back().x(), positions.back().y(), goal_yaw } );
    }


    return waypoints;
}


} // namespace path_planner
