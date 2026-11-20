#pragma once
#include <vector>
#include "Waypoint.hpp"


// A path: the Waypoint poses a follower drives through, start to goal (design.md in this folder; Waypoints.hpp,
// buildPath). (was: also the full cell sequence, the retained cells and the length; the cells are in the planner's
// PathResult, and the length is computePathLength( path ))
namespace path_planner
{


struct Path
{
    std::vector<Waypoint> waypoints;
};


} // namespace path_planner
