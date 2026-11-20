#pragma once
#include <Eigen/Geometry>


// A pose: where something is and which way it faces, as in geometry_msgs/Pose (design.md in this folder).
//
//   position     Point (x, y, z) in metres, map frame; the planner's poses lie on the ground plane, z = 0
//   orientation  unit quaternion (w, x, y, z); a heading yaw about +z is ( cos(yaw / 2), 0, 0, sin(yaw / 2) )
//
// Waypoint and GoalPose inherit from it.
namespace path_planner
{


struct Pose
{
    Eigen::Vector3f    position    = Eigen::Vector3f::Zero();
    Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
};


/**
 * Build a pose on the ground plane from a position and a heading.
 *
 * @param x    Position x in metres.
 * @param y    Position y in metres.
 * @param yaw  Heading about +z in radians (0 = +x, counter-clockwise).
 * @return     Pose at ( x, y, 0 ) with orientation ( cos(yaw / 2), 0, 0, sin(yaw / 2) ).
 */
Pose buildPose( double x, double y, double yaw );


/**
 * Get the heading of a pose about +z.
 *
 * @param pose  The pose.
 * @return      yaw in radians, in ( -pi, pi ].
 */
double getYaw( const Pose & pose );


} // namespace path_planner
