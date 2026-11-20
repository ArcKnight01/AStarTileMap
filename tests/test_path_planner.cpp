// Tests of the path planner core (no SFML, no ROS), in the design document's implementation order:
//   1. matrix indexing and neighbour rules on a non-square hand-built grid
//   2. distance-only A* against a small route with known orthogonal and diagonal costs
//   3. weighted A* with w_T = 0 against distance-only A*, then with a positive weight on two competing routes
//   4. straight-run pruning keeps the endpoints and turns
// plus the unknown (NaN) cells, cells outside the map, the start-cell policy, and the GridMap -> Grid boundary.
// Run: ctest --test-dir build --output-on-failure      (or ./build/test_path_planner)
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include "AStar.hpp"
#include "Configuration.hpp"
#include "Graph.hpp"
#include "Grid.hpp"
#include "GridMap.h"
#include "GridMapFile.h"
#include "PathPlanner.hpp"
#include "TerrainGenerator.hpp"
#include "Traversability.hpp"
#include "TraversabilityAStar.hpp"
#include "Waypoints.hpp"

using path_planner::Cell;
using path_planner::Grid;
using path_planner::Graph;
using path_planner::PathResult;
using path_planner::PlanStatus;

static const double NOT_KNOWN = std::numeric_limits<double>::quiet_NaN();
static const double ROOT_TWO  = std::sqrt( 2.0 );
static int          failures  = 0;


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
 * Check whether two numbers agree to within 1e-9.
 *
 * @param a  First number.
 * @param b  Second number.
 * @return   True if |a - b| <= 1e-9.
 */
static bool near( double a, double b )
{
    return std::fabs( a - b ) <= 1e-9;
}


/**
 * Check whether a sequence of cells contains a cell.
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
 * Check that a path is a chain of legal moves from start to target.
 *
 * @param grid    The grid.
 * @param path    Cells of the path.
 * @param start   Expected first cell.
 * @param target  Expected last cell.
 * @return        True if it starts and ends right and every step is to a neighbour Graph allows.
 */
static bool is_legal_path( const Grid & grid, const std::vector<Cell> & path, const Cell & start, const Cell & target )
{
    if ( path.empty() || !path.front().equals( start ) || !path.back().equals( target ) )
    {
        return false;
    }

    Graph graph( grid );

    for ( std::size_t k = 1; k < path.size(); k++ )
    {
        if ( !contains( graph.get_neighbours( path[ k - 1 ] ), path[ k ] ) )
        {
            return false;
        }
    }
    return true;
}


/**
 * Build a matrix from rows written out by hand.
 *
 * @param rows  The rows, top first.
 * @return      The matrix.
 */
static Eigen::MatrixXd build_matrix( const std::vector<std::vector<double>> & rows )
{
    Eigen::MatrixXd matrix( rows.size(), rows[ 0 ].size() );

    for ( std::size_t r = 0; r < rows.size(); r++ )
    {
        for ( std::size_t c = 0; c < rows[ r ].size(); c++ )
        {
            matrix( r, c ) = rows[ r ][ c ];
        }
    }
    return matrix;
}


int main()
{
    const double r = 0.1;
    const double N = NOT_KNOWN;


    std::printf( "1. indexing and neighbours (3 rows x 5 columns)\n" );
    {
        //  column:  0    1    2    3    4
        Grid grid( build_matrix( { { 1.0, 1.0, 0.0, 1.0, N   },     // row 0
                                   { 1.0, 0.5, 1.0, 1.0, 1.0 },     // row 1
                                   { 1.0, 1.0, 1.0, 2.0, -1. } } ), // row 2: 2.0 and -1 are outside the contract
                   r );
        Graph graph( grid );

        check( grid.get_cell_count() == 15, "cell count is rows * columns = 15" );
        check( grid.get_row_count() == 3 && grid.get_column_count() == 5, "3 rows, 5 columns (not square)" );
        check( grid.get_index( { 2, 1 } ) == 11, "index of (row 2, column 1) is 2 * 5 + 1 = 11" );
        check( grid.get_traversability( { 1, 1 } ) == 0.5, "matrix( 1, 1 ) is read at row 1, column 1" );
        check( grid.is_inside( { 2, 4 } ) && !grid.is_inside( { 3, 0 } ) && !grid.is_inside( { 0, 5 } )
            && !grid.is_inside( { -1, 0 } ) && !grid.is_inside( { 0, -1 } ), "is_inside: every edge, both signs" );
        check( !grid.is_inside( { 0, 5 } ) && grid.is_inside( { 1, 0 } ),
               "column 5 of row 0 is outside, not wrapped into (row 1, column 0)" );
        check( grid.is_unknown( { 0, 4 } ) && !grid.is_traversable( { 0, 4 } ), "NaN is unknown and not traversable" );
        check( !grid.is_unknown( { 0, 2 } ) && !grid.is_traversable( { 0, 2 } ), "0 is known and not traversable" );
        check( !grid.is_unknown( { -1, 0 } ) && !grid.is_traversable( { -1, 0 } ), "outside is neither unknown nor traversable" );
        check( !grid.is_traversable( { 2, 3 } ) && !grid.is_traversable( { 2, 4 } ), "2.0 and -1 are not traversable (contract)" );

        std::vector<Cell> corner = graph.get_neighbours( { 0, 0 } );
        check( corner.size() == 3 && contains( corner, { 1, 1 } ), "corner (0, 0): three neighbours, none outside" );

        // from (1, 2): up (0, 2) is blocked, so both diagonals up are corner cuts
        std::vector<Cell> middle = graph.get_neighbours( { 1, 2 } );
        check( !contains( middle, { 0, 2 } ), "a blocked cell is not a neighbour" );
        check( !contains( middle, { 0, 1 } ) && !contains( middle, { 0, 3 } ), "no diagonal cuts past the blocked (0, 2)" );
        check( !contains( middle, { 2, 3 } ), "(2, 3) = 2.0 is not entered" );
        check( contains( middle, { 2, 1 } ) && contains( middle, { 1, 1 } ) && contains( middle, { 1, 3 } ), "open neighbours are kept" );

        // from (1, 3): (0, 4) is unknown, so it is not a neighbour and (0, 3) -> diagonal checks use it as a side cell
        std::vector<Cell> next_to_unknown = graph.get_neighbours( { 1, 3 } );
        check( !contains( next_to_unknown, { 0, 4 } ), "an unknown cell is not a neighbour" );

        check( near( graph.get_distance( { 0, 0 }, { 0, 3 } ), 3 * r ), "D: three straight steps = 3 r" );
        check( near( graph.get_distance( { 0, 0 }, { 2, 2 } ), 2 * ROOT_TWO * r ), "D: two diagonal steps = 2 sqrt(2) r" );
        check( near( graph.get_distance( { 0, 0 }, { 2, 4 } ), ( 2 * ROOT_TWO + 2 ) * r ), "D: octile, 2 diagonal + 2 straight" );
    }


    std::printf( "2. distance-only A*\n" );
    {
        // a wall in column 2 with a gap in row 4: the route must go down, through the gap, and up again
        Grid grid( build_matrix( { { 1, 1, 0, 1, 1 },
                                   { 1, 1, 0, 1, 1 },
                                   { 1, 1, 0, 1, 1 },
                                   { 1, 1, 0, 1, 1 },
                                   { 1, 1, 1, 1, 1 } } ), r );
        path_planner::AStar a_star;
        Cell start  = { 0, 0 };
        Cell target = { 0, 4 };
        PathResult result = a_star.solve_path( grid, start, target );

        // the gap (4, 2) can only be entered straight from (4, 1): a diagonal from (3, 1) would cut past the wall cell
        // (3, 2), and the corner rule forbids it. So: (0,0) -> (4,1) is 1 diagonal + 3 straight, (4,2), (4,3) are
        // 2 straight, and (4,3) -> (0,4) is 1 diagonal + 3 straight:  2 diagonal + 8 straight in all.
        check( result.status == PlanStatus::found, "a path is found" );
        check( is_legal_path( grid, result.cells, start, target ), "every step is a legal move" );
        check( near( result.total_cost, ( 2 * ROOT_TWO + 8 ) * r ), "cost is 2 diagonal + 8 straight (no corner cut into the gap)" );
        check( contains( result.cells, { 4, 1 } ) && contains( result.cells, { 4, 3 } ), "the gap is entered and left straight" );
        check( !contains( result.closed_cells, { 0, 2 } ), "a blocked cell is never expanded" );

        PathResult again = a_star.solve_path( grid, start, target );
        check( again.cells.size() == result.cells.size() && near( again.total_cost, result.total_cost ),
               "a second call on the reused workspace gives the same result" );

        PathResult same = a_star.solve_path( grid, { 4, 4 }, { 4, 4 } );
        check( same.status == PlanStatus::found && same.cells.size() == 1 && same.total_cost == 0.0,
               "start == target: one cell, cost 0" );

        Grid walled( build_matrix( { { 1, 0, 1 },
                                     { 1, 0, 1 } } ), r );
        PathResult none = a_star.solve_path( walled, { 0, 0 }, { 0, 2 } );
        check( none.status == PlanStatus::no_path && none.cells.empty() && std::isinf( none.total_cost ),
               "no way through: no_path, no cells, infinite cost" );
        check( none.closed_cells.size() == 2 && none.open_cells.empty(), "OPEN ran out after closing the two reachable cells" );
    }


    std::printf( "3. traversability-weighted A*\n" );
    {
        // two routes from (1, 0) to (1, 4): straight through row 1 (T = 0.2) or around via row 0 / 2 (T = 1)
        Grid grid( build_matrix( { { 1, 1,   1,   1,   1 },
                                   { 1, 0.2, 0.2, 0.2, 1 },
                                   { 0, 0,   0,   0,   0 } } ), r );
        Cell start  = { 1, 0 };
        Cell target = { 1, 4 };

        path_planner::AStar               a_star;
        path_planner::TraversabilityAStar zero_weight( 0.0 );
        PathResult distance = a_star.solve_path( grid, start, target );
        PathResult weighted = zero_weight.solve_path( grid, start, target );
        check( near( distance.total_cost, weighted.total_cost ) && near( distance.total_cost, 4 * r ),
               "w_T = 0 gives distance-only costs (straight route, 4 r)" );

        path_planner::TraversabilityAStar heavy( 2.0 );
        PathResult around = heavy.solve_path( grid, start, target );
        // straight: 3 moves into T = 0.2 cost r * ( 1 + 2 * 0.8 ) = 2.6 r each, and one into T = 1: 7.8 r + r = 8.8 r
        // around:   (0,1) d, (0,2) s, (0,3) s, (1,4) d into T = 1 cells: ( 2 sqrt(2) + 2 ) r = 4.83 r
        check( around.status == PlanStatus::found && !contains( around.cells, { 1, 2 } ), "w_T = 2 goes around the poor row" );
        check( near( around.total_cost, ( 2 * ROOT_TWO + 2 ) * r ), "its cost is the around route's 2 diagonal + 2 straight" );
        check( is_legal_path( grid, around.cells, start, target ), "every step is a legal move" );

        path_planner::TraversabilityAStar light( 0.3 );
        PathResult through = light.solve_path( grid, start, target );
        // straight: 3 * r * 1.24 + r = 4.72 r  <  4.83 r around
        check( contains( through.cells, { 1, 2 } ) && near( through.total_cost, 4.72 * r ), "w_T = 0.3: straight through is cheaper (4.72 r)" );
    }


    std::printf( "4. pruning and waypoints\n" );
    {
        std::vector<Cell> path = { { 0, 0 }, { 0, 1 }, { 0, 2 }, { 1, 3 }, { 2, 4 }, { 3, 4 } };
        std::vector<Cell> kept = path_planner::prune_collinear_cells( path );
        check( kept.size() == 4, "6 cells -> 4 (two straight runs lose their middles)" );
        check( kept.front().equals( { 0, 0 } ) && kept.back().equals( { 3, 4 } ), "endpoints kept" );
        check( contains( kept, { 0, 2 } ) && contains( kept, { 2, 4 } ), "both turns kept" );
        check( path_planner::prune_collinear_cells( { { 0, 0 }, { 1, 1 } } ).size() == 2, "fewer than 3 cells: unchanged" );

        std::vector<Eigen::Vector2d> positions = { { 0.0, 0.0 }, { 1.0, 0.0 }, { 1.0, 1.0 } };
        std::vector<path_planner::Waypoint> waypoints = path_planner::make_waypoints( positions, 0.25 );
        check( waypoints.size() == 3 && near( waypoints[ 0 ].yaw, 0.0 ) && near( waypoints[ 1 ].yaw, M_PI / 2 ),
               "each waypoint faces the next" );
        check( near( waypoints[ 2 ].yaw, 0.25 ) && near( waypoints[ 2 ].x, 1.0 ), "the last takes the goal yaw" );
        check( path_planner::make_waypoints( {}, 0.0 ).empty(), "no positions: no waypoints" );
    }


    std::printf( "5. unknown cells and the start-cell policy\n" );
    {
        Grid grid( build_matrix( { { N, 1, 1 },
                                   { 1, 1, 1 },
                                   { 1, 1, N } } ), r );

        path_planner::AStar strict( false );
        path_planner::AStar policy( true );

        check( strict.solve_path( grid, { 0, 0 }, { 1, 2 } ).status == PlanStatus::no_path, "strict: an unknown start is refused" );
        PathResult from_unknown = policy.solve_path( grid, { 0, 0 }, { 1, 2 } );
        check( from_unknown.status == PlanStatus::found && from_unknown.cells.front().equals( { 0, 0 } ),
               "policy: an unknown start is accepted" );
        check( !grid.is_unknown( from_unknown.cells[ 1 ] ), "policy: the first move enters a known cell" );
        check( policy.solve_path( grid, { 1, 1 }, { 2, 2 } ).status == PlanStatus::no_path, "policy: an unknown target is still refused" );
        PathResult stay = policy.solve_path( grid, { 0, 0 }, { 0, 0 } );
        check( stay.status == PlanStatus::found && stay.cells.size() == 1 && stay.total_cost == 0.0,
               "policy: unknown start == target gives [ start ], cost 0" );

        Grid blocked_start( build_matrix( { { 0, 1 }, { 1, 1 } } ), r );
        check( policy.solve_path( blocked_start, { 0, 0 }, { 1, 1 } ).status == PlanStatus::no_path, "policy: a blocked start is still refused" );

        // unknown side cell: (0, 0) -> (1, 1) would cut past the unknown (0, 1) / (1, 0)
        Grid corner( build_matrix( { { 1, N }, { 1, 1 } } ), r );
        check( !contains( Graph( corner ).get_neighbours( { 0, 0 } ), { 1, 1 } ), "no diagonal cut past an unknown side cell" );

        path_planner::PathPlanner planner( 2.0, false );
        PathResult refused = planner.solve_path( path_planner::PathAlgorithm::a_star, grid, { 0, 0 }, { 1, 2 } );
        check( planner.get_failure_reason( grid, { 0, 0 }, { 1, 2 }, refused ) == path_planner::FailureReason::start_unknown,
               "failure reason: start is unknown (strict)" );
        PathResult to_unknown = planner.solve_path( path_planner::PathAlgorithm::a_star, grid, { 1, 1 }, { 2, 2 } );
        check( planner.get_failure_reason( grid, { 1, 1 }, { 2, 2 }, to_unknown ) == path_planner::FailureReason::target_unknown,
               "failure reason: end is unknown" );
    }


    std::printf( "6. outside the map\n" );
    {
        Grid grid( build_matrix( { { 1, 1, 1 },
                                   { 1, 1, 1 } } ), r );
        path_planner::AStar               strict( false );
        path_planner::TraversabilityAStar policy( 1.0, true );
        path_planner::PathPlanner         planner( 1.0, true );

        check( strict.solve_path( grid, { -1, 0 }, { 1, 1 } ).status == PlanStatus::no_path, "start above the map: no_path" );
        check( strict.solve_path( grid, { 0, 0 }, { 0, 3 } ).status == PlanStatus::no_path, "target right of the map: no_path (not wrapped)" );
        check( policy.solve_path( grid, { 2, 0 }, { 0, 0 } ).status == PlanStatus::no_path, "policy: start below the map: no_path" );
        check( policy.solve_path( grid, { 0, 0 }, { 0, -1 } ).status == PlanStatus::no_path, "policy: target left of the map: no_path" );

        PathResult outside = planner.solve_path( path_planner::PathAlgorithm::a_star, grid, { 0, 0 }, { 0, 3 } );
        check( planner.get_failure_reason( grid, { 0, 0 }, { 0, 3 }, outside ) == path_planner::FailureReason::target_outside,
               "failure reason: end is outside the map" );
        check( outside.open_cells.empty() && outside.closed_cells.empty(), "a refused search expands nothing" );
    }


    std::printf( "7. GridMap -> Grid, configuration, example maps\n" );
    {
        GridMap map( 3, 2, 0.2 );
        map.addLayer( "traversability", 1.f );
        map.at( "traversability", 2, 0 ) = GridMap::getUnknownValue();
        map.at( "traversability", 0, 1 ) = -0.5f;
        map.at( "traversability", 1, 1 ) = 1.5f;
        Grid grid = path_planner::build_grid( map, "traversability" );

        check( grid.get_row_count() == 2 && grid.get_column_count() == 3 && near( grid.get_resolution(), 0.2 ),
               "Grid: GridMap's rows, columns and resolution" );
        check( grid.is_unknown( { 0, 2 } ), "NaN in the layer is unknown in the Grid (row 0, column 2)" );
        check( grid.get_traversability( { 1, 0 } ) == 0.0 && grid.get_traversability( { 1, 1 } ) == 1.0,
               "normalized: -0.5 -> 0, 1.5 -> 1" );

        GridMap blank = path_planner::build_flat_grid_map( 4, 3, 0.1, "elevation", "traversability", "variance" );
        Eigen::MatrixXd elevation = path_planner::get_elevation_matrix( blank, "elevation" );
        check( elevation.rows() == 3 && elevation.cols() == 4 && elevation.isZero(), "blank map: flat elevation, rows x columns" );
        check( blank.hasLayer( "traversability" ) && blank.hasLayer( "variance" ) && blank.getLayerNames().size() == 3,
               "blank map: exactly the three layers" );

        path_planner::Configuration configuration = path_planner::load_configuration( "config/path_planner.yaml" );
        check( configuration.loaded, "config/path_planner.yaml loads" );
        check( configuration.grid_map.traversability_layer == "traversability" && configuration.planner.traversability_weight >= 0.0,
               "it names the traversability layer and a weight >= 0" );
        path_planner::Configuration missing = path_planner::load_configuration( "config/no_such_file.yaml" );
        check( !missing.loaded && missing.planner.algorithm == "traversability_a_star", "a missing file keeps the defaults" );

        const char * names[] = { "flat", "rugged", "dungeon", "hybrid", "patchy" };
        for ( const char * name : names )
        {
            GridMap example;
            int     start_index, end_index;
            bool    loaded = loadGridMap( std::string( "maps/" ) + name + ".gridmap", example, start_index, end_index );
            bool    layers = loaded && example.hasLayer( "elevation" ) && example.hasLayer( "traversability" )
                          && example.hasLayer( "variance" ) && example.getLayerNames().size() == 3;
            bool    found  = false;

            if ( layers && start_index >= 0 && end_index >= 0 )
            {
                Grid                      example_grid = path_planner::build_grid( example, "traversability" );
                path_planner::PathPlanner planner( configuration.planner.traversability_weight, configuration.planner.allow_unknown_start );
                Cell start  = { example.getRow( start_index ), example.getColumn( start_index ) };
                Cell target = { example.getRow( end_index ),   example.getColumn( end_index ) };
                found = planner.solve_path( path_planner::PathAlgorithm::traversability_a_star, example_grid, start, target ).status
                     == PlanStatus::found;
            }
            check( layers && found, std::string( "maps/" ) + name + ".gridmap: three layers, a path from start to end" );
        }
    }


    std::printf( failures == 0 ? "all passed\n" : "%d FAILED\n", failures );


    return failures == 0 ? 0 : 1;
}
