#include "Pose.hpp"
#include <cmath>


namespace path_planner
{


Pose buildPose( double x, double y, double yaw )
{


    // pseudo-code:
    // position    = ( x, y, 0 )
    // orientation = ( w, x, y, z ) = ( cos( yaw / 2 ), 0, 0, sin( yaw / 2 ) )


    Pose pose;
    pose.position    = Eigen::Vector3f( (float)x, (float)y, 0.f );
    pose.orientation = Eigen::Quaternionf( (float)std::cos( yaw / 2.0 ), 0.f, 0.f, (float)std::sin( yaw / 2.0 ) );


    return pose;
}


double getYaw( const Pose & pose )
{


    // pseudo-code:
    // yaw = atan2( 2 ( w z + x y ),  1 - 2 ( y^2 + z^2 ) )


    const Eigen::Quaternionf & q = pose.orientation;


    return std::atan2( 2.0 * ( q.w() * q.z() + q.x() * q.y() ), 1.0 - 2.0 * ( q.y() * q.y() + q.z() * q.z() ) );
}


} // namespace path_planner
