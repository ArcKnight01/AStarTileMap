// Tests of the path planner core (no SFML, no ROS), in the design document's implementation order:
//   1. Grid geometry, Cell (position, resolution, bounds), the conversions, the contract, and the neighbour rules,
//      on a non-square hand-built map
//   2. distance-only A* against a route with known orthogonal and diagonal costs
//   3. weighted A* with w_T = 0 against distance-only A*, then with a positive weight on two competing routes
//   4. straight-run pruning keeps the endpoints and turns; waypoint poses
// plus unknown cells (an unknown start is always refused), cells outside the map, valid start / goal and failure
// reasons, the grid_map message round trip, the configuration, and the app's non-drawing pieces (settings, map files,
// blank maps) on every example map.
// Run: ctest --test-dir build --output-on-failure      (or ./build/test_path_planner)
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include "AStar.hpp"
#include "Configuration.hpp"
#include "Graph.hpp"
#include "Grid.hpp"
#include "MapFile.h"
#include "PathPlanner.hpp"
#include "TerrainGenerator.h"
#include "TraversabilityAStar.hpp"
#include "UserInterfaceConfiguration.h"
#include "Waypoints.hpp"
#include "YamlReader.hpp"
#include "YamlWriter.hpp"

using path_planner::Cell;
using path_planner::FailureReason;
using path_planner::Graph;
using path_planner::Grid;
using path_planner::PathAlgorithm;
using path_planner::PathResult;
using path_planner::PathStatus;

static const double N        = std::numeric_limits<double>::quiet_NaN();
static const double ROOT_TWO = std::sqrt( 2.0 );
static int          failures = 0;


/**
 * Record one check: print it, and count it if it failed.
 *
 * @param passed  Whether the check passed.
 * @param what    What was checked.
 */
static void check( bool passed, const std::string & what )
{
    std::printf( "  %s  %s\n", passed ? "ok  " : "FAIL", what.c_str() );

    if ( !passed )
    {
        failures++;
    }
}


/**
 * Check whether two numbers agree to within a tolerance.
 *
 * @param a          First number.
 * @param b          Second number.
 * @param tolerance  Largest difference allowed (1e-9 for doubles; 1e-5 for values that went through float poses).
 * @return           True if |a - b| <= tolerance.
 */
static bool near( double a, double b, double tolerance = 1e-9 )
{
    return std::fabs( a - b ) <= tolerance;
}


/**
 * Check whether a sequence of cells contains a cell (same row and column).
 *
 * @param cells  The cells.
 * @param cell   The cell looked for.
 * @return       True if some cell equals it.
 */
static bool contains( const std::vector<Cell> & cells, const Cell & cell )
{
    for ( const Cell & other : cells )
    {
        if ( other.equals( cell ) )
        {
            return true;
        }
    }
    return false;
}


/**
 * Build a map whose traversability layer is written out by hand, row by row.
 *
 * @param rows        The rows, top first (NaN unknown, 0 lethal, (0, 1] traversable).
 * @param resolution  Side length of a cell, in metres.
 * @return            The map, with only a "traversability" layer.
 */
static Grid buildMap( const std::vector<std::vector<double>> & rows, double resolution )
{
    Grid map( (int)rows.size(), (int)rows[ 0 ].size(), resolution );
    map.addLayer( "traversability" );

    for ( int r = 0; r < (int)rows.size(); r++ )
    {
        for ( int c = 0; c < (int)rows[ r ].size(); c++ )
        {
            map.setValue( "traversability", map.getCell( r, c ), (float)rows[ r ][ c ] );
        }
    }
    return map;
}


/**
 * Check that a path is a chain of legal moves from start to goal.
 *
 * @param map    The map.
 * @param path   Cells of the path.
 * @param start  Expected first cell.
 * @param goal   Expected last cell.
 * @return       True if it starts and ends right and every step is to a traversable neighbour Graph allows.
 */
static bool isLegalPath( const Grid & map, const std::vector<Cell> & path, const Cell & start, const Cell & goal )
{
    if ( path.empty() || !path.front().equals( start ) || !path.back().equals( goal ) )
    {
        return false;
    }

    Graph graph( map );

    for ( std::size_t k = 1; k < path.size(); k++ )
    {
        if ( !contains( graph.getNeighbours( path[ k - 1 ] ), path[ k ] ) || !map.isTraversable( path[ k ] ) )
        {
            return false;
        }
    }
    return true;
}


int main()
{
    const double r = 0.1;


    std::printf( "1. Grid, Cell, conversions, contract, neighbours (3 rows x 5 columns)\n" );
    {
        //  column:            0    1    2    3    4
        Grid map = buildMap( { { 1.0, 1.0, 0.0, 1.0, N   },     // row 0
                                  { 1.0, 0.5, 1.0, 1.0, 1.0 },     // row 1
                                  { 1.0, 1.0, 1.0, 2.0, -1. } },   // row 2: 2.0 and -1 are outside the contract
                                r );
        auto  C = [ & ]( int row, int column ) { return map.getCell( row, column ); };
        Graph graph( map );

        check( map.getCellCount() == 15 && map.getRowCount() == 3 && map.getColumnCount() == 5, "3 rows x 5 columns = 15 cells" );

        // Cell: its grid position, its centre, its resolution and its bounds
        Cell middle = C( 1, 2 );
        check( middle.getRow() == 1 && middle.getColumn() == 2, "Cell keeps its row and column" );
        check( near( middle.getPosition().x(), 0.0 ) && near( middle.getPosition().y(), 0.0 ), "the middle cell's centre is (0, 0)" );
        check( near( C( 0, 0 ).getPosition().x(), -0.2 ) && near( C( 0, 0 ).getPosition().y(), 0.1 ),
               "cell (0, 0) is top left: x = -2 r, y = +1 r" );
        check( near( middle.getResolution(), r ), "Cell carries the resolution" );
        Eigen::AlignedBox2d bounds = C( 2, 4 ).getBounds();
        check( near( bounds.min().x(), 0.15 ) && near( bounds.max().x(), 0.25 ) && near( bounds.min().y(), -0.15 )
            && near( bounds.max().y(), -0.05 ), "bounds of (2, 4): centre (0.2, -0.1) +/- r / 2" );
        check( near( C( -1, 0 ).getPosition().y(), 0.2 ), "a cell outside the grid still has the centre it would have" );

        // conversions: position <-> index <-> cell
        check( map.getIndexFromCell( C( 2, 1 ) ) == 11 && map.getCellFromIndex( 11 ).equals( C( 2, 1 ) ), "cell (2, 1) <-> index 11" );
        Eigen::Vector2d position = map.getPositionFromIndex( 11 );
        check( near( position.x(), -0.1 ) && near( position.y(), -0.1 ), "index 11 -> its centre (-0.1, -0.1)" );
        check( map.getIndexFromPosition( position ) == std::optional<int>( 11 ), "its centre -> index 11" );
        check( map.getIndexFromPosition( Eigen::Vector2d( -0.149, -0.051 ) ) == std::optional<int>( 11 ), "a point near the corner -> the same cell" );
        check( !map.getIndexFromPosition( Eigen::Vector2d( 0.26, 0.0 ) ) && !map.getCellFromPosition( Eigen::Vector2d( 0.0, 0.16 ) ),
               "a position off the map -> none" );
        check( map.getCellFromPosition( Eigen::Vector2d( 0.21, 0.09 ) )->equals( C( 0, 4 ) ), "position -> cell (0, 4)" );

        // bounds and the contract
        check( map.isInside( C( 2, 4 ) ) && !map.isInside( C( 3, 0 ) ) && !map.isInside( C( 0, 5 ) )
            && !map.isInside( C( -1, 0 ) ) && !map.isInside( C( 0, -1 ) ), "isInside: every edge, both signs" );
        check( !map.isInside( C( 0, 5 ) ) && map.isInside( C( 1, 0 ) ), "column 5 of row 0 is outside, not wrapped into (1, 0)" );
        check( map.isUnknown( C( 0, 4 ) ) && !map.isTraversable( C( 0, 4 ) ) && !map.isLethal( C( 0, 4 ) ), "NaN is unknown, not lethal" );
        check( map.isLethal( C( 0, 2 ) ) && !map.isUnknown( C( 0, 2 ) ), "0 is lethal" );
        check( map.isLethal( C( 2, 3 ) ) && map.isLethal( C( 2, 4 ) ), "2.0 and -1 (known, outside the contract) are lethal" );
        check( !map.isUnknown( C( -1, 0 ) ) && !map.isTraversable( C( -1, 0 ) ) && !map.isLethal( C( -1, 0 ) ),
               "outside is none of unknown, traversable, lethal" );

        // neighbours: the cells around, without corner cuts; the planner skips those it may not enter
        std::vector<Cell> corner = graph.getNeighbours( C( 0, 0 ) );
        int inside = 0;
        for ( const Cell & cell : corner ) inside += map.isTraversable( cell ) ? 1 : 0;
        check( contains( corner, C( -1, 0 ) ) && inside == 3, "corner (0, 0): the outside cells are left to the planner; three to enter" );
        check( !contains( corner, C( -1, -1 ) ) && !contains( corner, C( 1, -1 ) ), "no diagonal past an outside side cell" );
        std::vector<Cell> around = graph.getNeighbours( C( 1, 2 ) );
        check( contains( around, C( 0, 2 ) ) && map.isLethal( C( 0, 2 ) ), "a lethal neighbour is returned, for the planner to skip" );
        check( !contains( around, C( 0, 1 ) ) && !contains( around, C( 0, 3 ) ), "no diagonal cuts past the lethal (0, 2)" );
        check( contains( around, C( 2, 3 ) ) && !map.isTraversable( C( 2, 3 ) ), "(2, 3) = 2.0 is returned but not traversable" );
        check( contains( around, C( 2, 1 ) ) && contains( around, C( 1, 1 ) ) && contains( around, C( 1, 3 ) ), "open neighbours are kept" );
        check( map.isUnknown( C( 0, 4 ) ) && !map.isTraversable( C( 0, 4 ) ), "an unknown neighbour is not traversable" );
        check( graph.getNeighbours( C( 1, 1 ) )[ 0 ].getPosition().isApprox( C( 0, 0 ).getPosition() ),
               "neighbours carry their positions" );

        check( near( graph.getDistance( C( 0, 0 ), C( 0, 3 ) ), 3 * r ), "D: three straight steps = 3 r" );
        check( near( graph.getDistance( C( 0, 0 ), C( 2, 2 ) ), 2 * ROOT_TWO * r ), "D: two diagonal steps = 2 sqrt(2) r" );
        check( near( graph.getDistance( C( 0, 0 ), C( 2, 4 ) ), ( 2 * ROOT_TWO + 2 ) * r ), "D: octile, 2 diagonal + 2 straight" );
    }


    std::printf( "2. distance-only A*\n" );
    {
        // a wall in column 2 with a gap in row 4: the route must go down, through the gap, and up again
        Grid map = buildMap( { { 1, 1, 0, 1, 1 },
                                  { 1, 1, 0, 1, 1 },
                                  { 1, 1, 0, 1, 1 },
                                  { 1, 1, 0, 1, 1 },
                                  { 1, 1, 1, 1, 1 } }, r );
        auto C = [ & ]( int row, int column ) { return map.getCell( row, column ); };
        path_planner::AStar a_star;
        PathResult result = a_star.solvePath( map, C( 0, 0 ), C( 0, 4 ) );

        // the gap (4, 2) can only be entered straight from (4, 1): a diagonal from (3, 1) would cut past the lethal cell
        // (3, 2). So (0,0) -> (4,1) is 1 diagonal + 3 straight, (4,2), (4,3) 2 straight, (4,3) -> (0,4) 1 diagonal +
        // 3 straight:  2 diagonal + 8 straight in all.
        check( result.status == PathStatus::found, "a path is found" );
        check( isLegalPath( map, result.cells, C( 0, 0 ), C( 0, 4 ) ), "every step is a legal move" );
        check( near( result.total_cost, ( 2 * ROOT_TWO + 8 ) * r ), "cost is 2 diagonal + 8 straight (no corner cut into the gap)" );
        check( contains( result.cells, C( 4, 1 ) ) && contains( result.cells, C( 4, 3 ) ), "the gap is entered and left straight" );
        check( !contains( result.closed_cells, C( 0, 2 ) ), "a lethal cell is never expanded" );

        PathResult again = a_star.solvePath( map, C( 0, 0 ), C( 0, 4 ) );
        check( again.cells.size() == result.cells.size() && near( again.total_cost, result.total_cost ),
               "a second call on the reused workspace gives the same result" );

        PathResult same = a_star.solvePath( map, C( 4, 4 ), C( 4, 4 ) );
        check( same.status == PathStatus::found && same.cells.size() == 1 && same.total_cost == 0.0, "start == goal: one cell, cost 0" );

        Grid walled = buildMap( { { 1, 0, 1 },
                                     { 1, 0, 1 } }, r );
        PathResult none = a_star.solvePath( walled, walled.getCell( 0, 0 ), walled.getCell( 0, 2 ) );
        check( none.status == PathStatus::no_path && none.cells.empty() && std::isinf( none.total_cost ),
               "no way through: no_path, no cells, infinite cost" );
        check( none.closed_cells.size() == 2 && none.open_cells.empty(), "OPEN ran out after closing the two reachable cells" );
    }


    std::printf( "3. traversability-weighted A*\n" );
    {
        // two routes from (1, 0) to (1, 4): straight through row 1 (T = 0.2) or around via row 0 (T = 1)
        Grid map = buildMap( { { 1, 1,   1,   1,   1 },
                                  { 1, 0.2, 0.2, 0.2, 1 },
                                  { 0, 0,   0,   0,   0 } }, r );
        auto C = [ & ]( int row, int column ) { return map.getCell( row, column ); };

        path_planner::AStar               a_star;
        path_planner::TraversabilityAStar zero_weight( 0.0 );
        PathResult distance = a_star.solvePath( map, C( 1, 0 ), C( 1, 4 ) );
        PathResult weighted = zero_weight.solvePath( map, C( 1, 0 ), C( 1, 4 ) );
        check( near( distance.total_cost, weighted.total_cost, 1e-6 ) && near( distance.total_cost, 4 * r, 1e-6 ),
               "w_T = 0 gives distance-only costs (straight route, 4 r)" );

        path_planner::TraversabilityAStar heavy( 2.0 );
        PathResult around = heavy.solvePath( map, C( 1, 0 ), C( 1, 4 ) );
        // straight: 3 moves into T = 0.2 cost r ( 1 + 2 * 0.8 ) = 2.6 r each, plus r = 8.8 r
        // around:   (0,1) d, (0,2) s, (0,3) s, (1,4) d into T = 1: ( 2 sqrt(2) + 2 ) r = 4.83 r
        check( around.status == PathStatus::found && !contains( around.cells, C( 1, 2 ) ), "w_T = 2 goes around the poor row" );
        check( near( around.total_cost, ( 2 * ROOT_TWO + 2 ) * r, 1e-6 ), "its cost is the around route's 2 diagonal + 2 straight" );
        check( isLegalPath( map, around.cells, C( 1, 0 ), C( 1, 4 ) ), "every step is a legal move" );

        path_planner::TraversabilityAStar light( 0.3 );
        PathResult through = light.solvePath( map, C( 1, 0 ), C( 1, 4 ) );
        // straight: 3 r * ( 1 + 0.3 * 0.8 ) + r = 4.72 r  <  4.83 r around  (T is stored as float: compare to 1e-6)
        check( contains( through.cells, C( 1, 2 ) ) && near( through.total_cost, 4.72 * r, 1e-6 ), "w_T = 0.3: straight through is cheaper (4.72 r)" );
    }


    std::printf( "4. pruning, waypoints, poses, paths\n" );
    {
        Grid map( 4, 5, 0.5 );
        auto C = [ & ]( int row, int column ) { return map.getCell( row, column ); };

        std::vector<Cell> cells = { C( 0, 0 ), C( 0, 1 ), C( 0, 2 ), C( 1, 3 ), C( 2, 4 ), C( 3, 4 ) };
        std::vector<Cell> kept  = path_planner::pruneCollinearCells( cells );
        check( kept.size() == 4 && kept.front().equals( C( 0, 0 ) ) && kept.back().equals( C( 3, 4 ) ), "6 cells -> 4, endpoints kept" );
        check( contains( kept, C( 0, 2 ) ) && contains( kept, C( 2, 4 ) ), "both turns kept" );
        check( path_planner::pruneCollinearCells( { C( 0, 0 ), C( 1, 1 ) } ).size() == 2, "fewer than 3 cells: unchanged" );

        std::vector<Eigen::Vector3f> positions = { { 0.f, 0.f, 0.f }, { 1.f, 0.f, 0.f }, { 1.f, 1.f, 0.f } };
        Eigen::Quaternionf goal_orientation = path_planner::buildPose( 0.0, 0.0, 0.25 ).orientation;
        std::vector<path_planner::Waypoint> waypoints = path_planner::makeWaypoints( positions, goal_orientation );
        check( waypoints.size() == 3 && near( path_planner::getYaw( waypoints[ 0 ] ), 0.0, 1e-5 )
            && near( path_planner::getYaw( waypoints[ 1 ] ), M_PI / 2, 1e-5 ), "each waypoint faces the next" );
        check( near( path_planner::getYaw( waypoints[ 2 ] ), 0.25, 1e-5 ) && waypoints[ 2 ].position.x() == 1.f,
               "the last takes the goal orientation" );
        check( path_planner::makeWaypoints( {}, goal_orientation ).empty(), "no positions: no waypoints" );

        path_planner::Pose pose = path_planner::buildPose( 1.0, -2.0, -2.5 );
        check( near( path_planner::getYaw( pose ), -2.5, 1e-5 ) && pose.position.z() == 0.f
            && near( pose.orientation.norm(), 1.0, 1e-6 ), "pose: yaw round trip, ground plane, unit quaternion" );

        // buildPath: positions come from the cells themselves
        std::vector<Cell> route = { C( 0, 0 ), C( 0, 1 ), C( 0, 2 ), C( 1, 3 ) };
        path_planner::Path path = path_planner::buildPath( route );
        check( path.waypoints.size() == 3, "path: 4 cells -> 3 waypoint poses" );
        check( path.waypoints[ 0 ].position.head<2>().cast<double>().isApprox( C( 0, 0 ).getPosition() ), "the first pose is the start cell's centre" );
        check( near( path_planner::computePathLength( path ), 0.5 * ( 2 + ROOT_TWO ), 1e-5 ),
               "path length from the poses = the full path: 2 straight + 1 diagonal step of 0.5 m" );
        check( near( path_planner::getYaw( path.waypoints[ 2 ] ), -M_PI / 4, 1e-5 ), "without a goal pose, the last keeps the last stretch's heading" );
        path_planner::GoalPose goal;
        goal.orientation = path_planner::buildPose( 0.0, 0.0, 1.0 ).orientation;
        check( near( path_planner::getYaw( path_planner::buildPath( route, goal ).waypoints.back() ), 1.0, 1e-5 ),
               "a goal pose's orientation is used for the last waypoint" );
        check( path_planner::buildPath( {} ).waypoints.empty(), "no cells: an empty path" );
    }


    std::printf( "5. unknown cells, valid start / goal, failure reasons\n" );
    {
        Grid map = buildMap( { { N, 1, 1 },
                                  { 1, 1, 1 },
                                  { 1, 1, N } }, r );
        auto C = [ & ]( int row, int column ) { return map.getCell( row, column ); };
        path_planner::AStar       a_star;
        path_planner::PathPlanner planner( 2.0 );

        check( a_star.solvePath( map, C( 0, 0 ), C( 1, 2 ) ).status == PathStatus::no_path, "an unknown start is refused" );
        check( a_star.solvePath( map, C( 0, 0 ), C( 0, 0 ) ).status == PathStatus::no_path, "even when start == goal" );
        check( a_star.solvePath( map, C( 1, 1 ), C( 2, 2 ) ).status == PathStatus::no_path, "an unknown goal is refused" );

        Grid corner = buildMap( { { 1, N }, { 1, 1 } }, r );
        check( !contains( Graph( corner ).getNeighbours( corner.getCell( 0, 0 ) ), corner.getCell( 1, 1 ) ), "no diagonal cut past an unknown side cell" );

        Grid row = buildMap( { { N, 1, 0 } }, r );
        check( !planner.isValidStart( row, row.getCell( 0, 0 ) ) && planner.isValidStart( row, row.getCell( 0, 1 ) ), "valid start: traversable only" );
        check( !planner.isValidGoal( row, row.getCell( 0, 2 ) ) && !planner.isValidGoal( row, row.getCell( 0, 3 ) ), "lethal or outside: never valid" );

        auto reason = [ & ]( const Grid & m, const Cell & start, const Cell & goal_cell )
        {
            PathResult result = planner.solvePath( PathAlgorithm::a_star, m, start, goal_cell );
            return planner.getFailureReason( m, start, goal_cell, result );
        };
        check( reason( map, C( 0, 0 ), C( 1, 2 ) ) == FailureReason::start_unknown, "failure reason: start_unknown" );
        check( reason( map, C( 1, 1 ), C( 2, 2 ) ) == FailureReason::goal_unknown, "failure reason: goal_unknown" );
        check( reason( row, row.getCell( 0, 2 ), row.getCell( 0, 1 ) ) == FailureReason::start_lethal, "failure reason: start_lethal" );
        check( reason( row, row.getCell( 0, 1 ), row.getCell( 0, 2 ) ) == FailureReason::goal_lethal, "failure reason: goal_lethal" );
        check( reason( map, C( 1, 1 ), C( 1, 2 ) ) == FailureReason::none, "failure reason: none when found" );
        Grid walled = buildMap( { { 1, 0, 1 } }, r );
        check( reason( walled, walled.getCell( 0, 0 ), walled.getCell( 0, 2 ) ) == FailureReason::no_path, "failure reason: no_path" );
    }


    std::printf( "6. outside the map\n" );
    {
        Grid map = buildMap( { { 1, 1, 1 },
                                  { 1, 1, 1 } }, r );
        auto C = [ & ]( int row, int column ) { return map.getCell( row, column ); };
        path_planner::AStar               a_star;
        path_planner::TraversabilityAStar weighted( 1.0 );
        path_planner::PathPlanner         planner( 1.0 );

        check( a_star.solvePath( map, C( -1, 0 ), C( 1, 1 ) ).status == PathStatus::no_path, "start above the map: no_path" );
        check( a_star.solvePath( map, C( 0, 0 ), C( 0, 3 ) ).status == PathStatus::no_path, "goal right of the map: no_path (not wrapped)" );
        check( weighted.solvePath( map, C( 2, 0 ), C( 0, 0 ) ).status == PathStatus::no_path, "start below the map: no_path" );
        check( weighted.solvePath( map, C( 0, 0 ), C( 0, -1 ) ).status == PathStatus::no_path, "goal left of the map: no_path" );

        PathResult outside = planner.solvePath( PathAlgorithm::a_star, map, C( 0, 0 ), C( 0, 3 ) );
        check( planner.getFailureReason( map, C( 0, 0 ), C( 0, 3 ), outside ) == FailureReason::goal_outside, "failure reason: goal_outside" );
        PathResult start_outside = planner.solvePath( PathAlgorithm::a_star, map, C( -1, 0 ), C( 0, 0 ) );
        check( planner.getFailureReason( map, C( -1, 0 ), C( 0, 0 ), start_outside ) == FailureReason::start_outside, "failure reason: start_outside" );
        check( outside.open_cells.empty() && outside.closed_cells.empty(), "a refused search expands nothing" );
    }


    std::printf( "7. layers, normalization, the message file, configuration, example maps\n" );
    {
        Grid map( 2, 3, 0.2 );
        map.addLayer( "traversability", 1.f );
        map.setValue( "traversability", map.getCell( 0, 2 ), Grid::getUnknownValue() );
        map.setValue( "traversability", map.getCell( 1, 0 ), -0.5f );
        map.setValue( "traversability", map.getCell( 1, 1 ), 1.5f );
        map.normalizeTraversabilityLayer();
        check( map.isUnknown( map.getCell( 0, 2 ) ), "normalize keeps NaN unknown" );
        check( map.getTraversability( map.getCell( 1, 0 ) ) == 0.0 && map.getTraversability( map.getCell( 1, 1 ) ) == 1.0,
               "normalize: -0.5 -> 0, 1.5 -> 1" );

        std::vector<std::string> added = map.addMissingLayers( { "traversability", "elevation", "variance" } );
        check( added.size() == 2 && Grid::isUnknownValue( map.getValue( "elevation", map.getCell( 0, 0 ) ) ), "missing layers are added as unknown" );

        // the grid_map message: build it, save it as YAML, read it back with yaml-cpp, update a map from it
        map.setValue( "elevation", map.getCell( 1, 2 ), 0.125f );
        std::string file = ( std::filesystem::temp_directory_path() / "test_path_planner.gridmap" ).string();
        check( path_planner::saveGridMapMessage( file, map.buildMessage( map.getLayerNames() ) ), "message saved (YamlWriter)" );
        std::optional<path_planner::GridMapMessage> message = path_planner::loadGridMapMessage( file );
        Grid loaded;
        check( message && loaded.updateFromMessage( *message ) && loaded.getRowCount() == 2 && loaded.getColumnCount() == 3
            && near( loaded.getResolution(), 0.2 ), "message read (YamlReader) and the map updated from it: rows, columns, resolution" );
        check( loaded.getValue( "elevation", loaded.getCell( 1, 2 ) ) == 0.125f && loaded.isUnknown( loaded.getCell( 0, 2 ) )
            && loaded.getLayerNames().size() == 3, "every layer and value round-trips, NaN included" );
        check( map.getMessageIndex( map.getCell( 0, 0 ) ) == 2 && map.getMessageIndex( map.getCell( 1, 2 ) ) == 3,
               "grid_map storage order: index (0, 0) at the largest x" );
        std::filesystem::remove( file );
        check( !path_planner::loadGridMapMessage( "maps/no_such_map.gridmap" ), "a missing map file gives no message" );

        // an incoming message from a rolling window: the data is shifted by the start indices, and updateFromMessage
        // must undo it. Shift the built message's data by one column and say so with outer_start_index = 1.
        path_planner::GridMapMessage shifted = map.buildMessage( { "elevation" } );
        std::vector<float> & values = shifted.data[ 0 ].data;      // column-major: data[ j * columns + i ], columns = 3
        std::vector<float>   unshifted = values;
        for ( int j = 0; j < 2; j++ )
        {
            for ( int i = 0; i < 3; i++ )
            {
                values[ j * 3 + ( i + 1 ) % 3 ] = unshifted[ j * 3 + i ];
            }
        }
        shifted.outer_start_index = 1;
        Grid rolled;
        check( rolled.updateFromMessage( shifted ) && rolled.getValue( "elevation", rolled.getCell( 1, 2 ) ) == 0.125f,
               "updateFromMessage undoes a circular-buffer shift" );
        path_planner::GridMapMessage short_message = shifted;
        short_message.data[ 0 ].data.pop_back();
        check( !rolled.updateFromMessage( short_message ) && rolled.getRowCount() == 2, "a malformed message is refused; the map is unchanged" );

        Grid blank = buildFlatGridMap( 3, 4, 0.1, "elevation", "traversability", "variance" );
        Eigen::MatrixXd elevation = getElevationMatrix( blank, "elevation" );
        check( elevation.rows() == 3 && elevation.cols() == 4 && elevation.isZero() && blank.getLayerNames().size() == 3,
               "blank map: 3 rows x 4 columns, flat, the three layers" );

        path_planner::Configuration configuration = path_planner::loadConfiguration( "config/path_planner.yaml" );
        check( configuration.loaded && configuration.grid_map.traversability_layer == "traversability"
            && configuration.planner.traversability_weight >= 0.0, "config/path_planner.yaml loads (layers, weight)" );
        check( !path_planner::loadConfiguration( "config/no_such_file.yaml" ).loaded, "a missing file keeps the defaults" );
        UserInterfaceConfiguration interface_configuration = loadUserInterfaceConfiguration( "config/path_planner.yaml" );
        check( interface_configuration.loaded && path_planner::getPathAlgorithm( interface_configuration.algorithm ) == PathAlgorithm::traversability_a_star,
               "the app's user_interface section loads" );

        const char * names[] = { "flat", "rugged", "dungeon", "hybrid", "patchy" };
        for ( const char * name : names )
        {
            Grid example;
            int     start_index, goal_index;
            bool    found  = false;
            bool    layers = loadGridMap( std::string( "maps/" ) + name + ".gridmap", example, start_index, goal_index )
                          && example.hasLayer( "elevation" ) && example.hasLayer( "traversability" )
                          && example.hasLayer( "variance" ) && example.getLayerNames().size() == 3;

            if ( layers && start_index >= 0 && goal_index >= 0 )
            {
                path_planner::PathPlanner planner( configuration.planner.traversability_weight );
                found = planner.solvePath( PathAlgorithm::traversability_a_star, example, example.getCellFromIndex( start_index ),
                                           example.getCellFromIndex( goal_index ) ).status == PathStatus::found;
            }
            check( layers && found, std::string( "maps/" ) + name + ".gridmap: three layers, a path from start to goal" );
        }
    }


    std::printf( "8. the app's endpoints file\n" );
    {
        Grid map( 3, 4, 0.5 );
        std::string file = ( std::filesystem::temp_directory_path() / "test_path_planner.endpoints.yaml" ).string();
        check( saveEndpoints( file, map, 6, 11 ), "endpoints saved" );
        int start_index = -2, goal_index = -2;
        loadEndpoints( file, map, start_index, goal_index );
        check( start_index == 6 && goal_index == 11, "start and goal read back to the same cells" );
        Grid smaller( 2, 2, 0.5 );
        loadEndpoints( file, smaller, start_index, goal_index );
        check( start_index == 3 && goal_index == -1, "a goal outside a smaller map is dropped (-1)" );
        std::filesystem::remove( file );
        check( getEndpointsFilename( "maps/x.gridmap" ) == "maps/x.endpoints.yaml", "endpoints file name" );
    }


    std::printf( failures == 0 ? "all passed\n" : "%d FAILED\n", failures );


    return failures == 0 ? 0 : 1;
}
