#pragma once
#include "Pose.hpp"


// Where the path must end and which way the robot should face there (for example the RViz 2D Goal Pose). Its
// orientation becomes the last waypoint's (design.md in this folder; Waypoints.hpp, buildPath).
namespace path_planner
{


struct GoalPose : Pose
{
};


} // namespace path_planner
