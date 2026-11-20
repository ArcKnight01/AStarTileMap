#pragma once
#include <optional>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "Cell.hpp"
#include "GoalPose.hpp"
#include "Path.hpp"
#include "Waypoint.hpp"


// From a path of cells to a Path of Waypoint poses (design.md in this folder).
//
//   1. prune   on the original adjacent-cell sequence: drop a cell when the step into it and the step out of it are the
//              same (the middle of a straight run). The route is unchanged; endpoints and turns are kept.
//   2. place  the kept cells at their centres (each Cell carries its position)
//   3. orient  each waypoint faces the next one; the last takes the goal's orientation.
//
// Keep the original unpruned cells (PathResult::cells) for validation: pruning removes cells the route still passes
// through.
// (was: src/Core/Waypoints/Waypoints.h, which pruned with straight lines across cells (thesis Algorithm 3) and spaced
//  and timed the waypoints)
namespace path_planner
{


/**
 * Drop the cells in the middle of straight runs.
 *
 * @param cells  Adjacent cells from start to target (a planner's path).
 * @return       The first cell, every cell where the step direction changes, and the last cell.
 */
std::vector<Cell> pruneCollinearCells( const std::vector<Cell> & cells );


/**
 * Build the waypoints through a sequence of positions.
 *
 * @param positions         Metric positions (x, y, z) in metres, start to target.
 * @param goal_orientation  Orientation of the last waypoint (the goal's).
 * @return                  One waypoint per position, each facing the next; empty for no positions.
 */
std::vector<Waypoint> makeWaypoints( const std::vector<Eigen::Vector3f> & positions, const Eigen::Quaternionf & goal_orientation );


/**
 * Turn a planner's cells into a Path: prune them, place the kept cells on the map, and give each waypoint its
 * orientation. (was: the second half of Board::replan in the app)
 *
 * @param cells  Adjacent cells from start to target (PathResult::cells; each carries its centre); may be empty.
 * @param goal   The goal pose, whose orientation the last waypoint takes; without one, the last waypoint keeps the
 *               last stretch's heading (and faces +x on a one-cell path).
 * @return       The path; no waypoints for no cells.
 */
Path buildPath( const std::vector<Cell> & cells, const std::optional<GoalPose> & goal = std::nullopt );


/**
 * Get the length of a path.
 *
 * @param path  The path.
 * @return      Sum of the distances between consecutive waypoints, in metres. Pruning only removes the middles of
 *              straight runs, so this equals the length along the full cell path.
 */
double computePathLength( const Path & path );


} // namespace path_planner
