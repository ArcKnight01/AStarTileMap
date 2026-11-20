#pragma once
#include <string>
#include <vector>


// One layer's data in a grid_map_msgs/msg/GridMap: its std_msgs/Float32MultiArray, without ROS. Only the fields the
// core reads are kept. (GridMapMessage.hpp)
namespace path_planner
{


struct GridMapArray
{
    std::string        outer_label = "column_index"; // layout.dim[0].label: "column_index" = column-major, as grid_map_ros writes
    int                data_offset = 0;              // layout.data_offset
    std::vector<float> data;                         // NaN = unknown
};


} // namespace path_planner
