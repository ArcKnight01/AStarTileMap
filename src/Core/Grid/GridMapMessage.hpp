#pragma once
#include <string>
#include <vector>
#include "GridMapArray.hpp"


// A grid_map_msgs/msg/GridMap (ROS 2 Jazzy) without ROS: the fields Grid::updateFromMessage reads and Grid::buildMessage
// writes. It is the one way a map gets into or out of the core:
//   the app and the tests   read / write it as YAML files      (src/Core/Yaml: YamlReader, YamlWriter)
//   a ROS 2 node (later)    copies it field by field from / to a subscribed / published grid_map_msgs::msg::GridMap
//
// grid_map's storage order: index (i, j) runs from the corner with the largest x and y (i toward -x, j toward -y); with
// dim[0] = column_index the data is column-major: data[ offset + j * size_x + i ]. outer / inner_start_index give a
// circular buffer's shift (a rolling window). The pose is not kept: the core's Grid is always centred on (0, 0).
// TODO (rolling window): keep info.pose.position and map it to the Grid's origin.
namespace path_planner
{


struct GridMapMessage
{
    std::string               frame_id          = "map"; // header.frame_id
    double                    resolution        = 0.1;   // info.resolution, m
    double                    length_x          = 0.0;   // info.length_x, m  ( = columns * resolution )
    double                    length_y          = 0.0;   // info.length_y, m  ( = rows * resolution )
    std::vector<std::string>  layers;                    // layer names, in the order of data
    std::vector<GridMapArray> data;                      // one per layer
    int                       outer_start_index = 0;
    int                       inner_start_index = 0;
};


} // namespace path_planner
