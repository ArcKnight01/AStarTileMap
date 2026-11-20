#pragma once
#include <vector>
#include <Eigen/Dense>
#include "Cell.hpp"


// From a path of cells to (x, y, yaw) waypoints.
//
//   1. prune   on the original adjacent-cell sequence: drop a cell when the step into it and the step out of it are the
//              same (the middle of a straight run). The route is unchanged; endpoints and turns are kept.
//   2. convert the kept cells to metric positions (the caller: it owns the map geometry)
//   3. yaw     each waypoint faces the next one; the last takes the goal's yaw.
//
// Keep the original unpruned path for validation: pruning removes cells the route still passes through.
// (was: core/waypoints/Waypoints.h, which pruned with straight lines across cells (thesis Algorithm 3) and spaced
//  and timed the waypoints)
namespace path_planner
{


struct Waypoint
{
    double x;   // m
    double y;   // m
    double yaw; // rad, direction of travel; the last one: the goal's yaw
};


/**
 * Drop the cells in the middle of straight runs.
 *
 * @param cells  Adjacent cells from start to target (a planner's path).
 * @return       The first cell, every cell where the step direction changes, and the last cell.
 */
std::vector<Cell> prune_collinear_cells( const std::vector<Cell> & cells );


/**
 * Build the waypoints through a sequence of positions.
 *
 * @param positions  Metric positions (x, y) in metres, start to target.
 * @param goal_yaw   Heading at the last position, in radians.
 * @return           One waypoint per position, each facing the next; empty for no positions.
 */
std::vector<Waypoint> make_waypoints( const std::vector<Eigen::Vector2d> & positions, double goal_yaw );


} // namespace path_planner
