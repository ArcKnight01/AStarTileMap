#pragma once
#include "Pose.hpp"


// One pose a follower drives through: its position, facing the next waypoint (the last one: the goal's orientation)
// (design.md in this folder; Waypoints.hpp, makeWaypoints). (was: struct { x, y, yaw })
namespace path_planner
{


struct Waypoint : Pose
{
};


} // namespace path_planner
