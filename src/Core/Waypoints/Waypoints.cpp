#include "Waypoints.hpp"
#include <cmath>


namespace path_planner
{


std::vector<Cell> pruneCollinearCells( const std::vector<Cell> & cells )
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

        int incoming_row    = current.getRow() - previous.getRow(),    incoming_column = current.getColumn() - previous.getColumn();
        int outgoing_row    = next.getRow() - current.getRow(),        outgoing_column = next.getColumn() - current.getColumn();

        if ( incoming_row != outgoing_row || incoming_column != outgoing_column )
        {
            retained.push_back( current );
        }
    }

    retained.push_back( cells.back() );


    return retained;
}


std::vector<Waypoint> makeWaypoints( const std::vector<Eigen::Vector3f> & positions, const Eigen::Quaternionf & goal_orientation )
{


    // pseudo-code:
    // waypoints = empty vector
    //
    // foreach position with a next position
    //     yaw = atan2( next.y - position.y, next.x - position.x )
    //     append Waypoint( position, orientation from yaw )
    //
    // if positions is not empty
    //     append Waypoint( last position, goal orientation )
    //
    // return waypoints


    std::vector<Waypoint> waypoints;

    for ( std::size_t k = 0; k + 1 < positions.size(); k++ )
    {
        const Eigen::Vector3f & position = positions[ k ];
        const Eigen::Vector3f & next     = positions[ k + 1 ];

        double   yaw = std::atan2( next.y() - position.y(), next.x() - position.x() );
        Waypoint waypoint;
        waypoint.position    = position;
        waypoint.orientation = buildPose( 0.0, 0.0, yaw ).orientation;
        waypoints.push_back( waypoint );
    }

    if ( !positions.empty() )
    {
        Waypoint last;
        last.position    = positions.back();
        last.orientation = goal_orientation;
        waypoints.push_back( last );
    }


    return waypoints;
}


Path buildPath( const std::vector<Cell> & cells, const std::optional<GoalPose> & goal )
{


    // pseudo-code:
    // retained    = pruneCollinearCells( cells )
    // positions   = centres of the retained cells, z = 0
    // orientation = the goal's, or the last stretch's heading if there is no goal (+x for one cell)
    // waypoints   = makeWaypoints( positions, orientation )


    std::vector<Cell>            retained = pruneCollinearCells( cells );
    std::vector<Eigen::Vector3f> positions;

    for ( const Cell & cell : retained )
    {
        Eigen::Vector2d centre = cell.getPosition();
        positions.push_back( Eigen::Vector3f( (float)centre.x(), (float)centre.y(), 0.f ) );
    }


    Eigen::Quaternionf goal_orientation = Eigen::Quaternionf::Identity();

    if ( goal )
    {
        goal_orientation = goal->orientation;
    }
    else if ( positions.size() >= 2 )
    {
        Eigen::Vector3f last_stretch = positions.back() - positions[ positions.size() - 2 ];
        goal_orientation = buildPose( 0.0, 0.0, std::atan2( last_stretch.y(), last_stretch.x() ) ).orientation;
    }


    Path path;
    path.waypoints = makeWaypoints( positions, goal_orientation );


    return path;
}


double computePathLength( const Path & path )
{


    // pseudo-code:
    // length = sum over k of | p_k - p_{k-1} |       (waypoint positions)


    double length = 0.0;

    for ( std::size_t k = 1; k < path.waypoints.size(); k++ )
    {
        length += ( path.waypoints[ k ].position - path.waypoints[ k - 1 ].position ).norm();
    }


    return length;
}


} // namespace path_planner
