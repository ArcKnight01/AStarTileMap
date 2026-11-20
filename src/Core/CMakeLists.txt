# The core (src/Core/): plain C++17 with Eigen, no SFML and no ROS. One library per module:
#
#   terrain_grid             Grid/: Cell (row, column, centre, resolution, bounds) and Grid (layers, geometry,
#                            conversions, the traversability contract, grid_map_msgs YAML save / load)
#   path_planner             PathPlanner/: Graph, Algorithms/ (AStar, TraversabilityAStar), AStar, TraversabilityAStar, PathPlanner (the planners, on a Grid)
#   terrain_waypoints        Waypoints/: Pose, Waypoint, GoalPose, Path: path of cells -> pruned cells -> Waypoint poses
#   planner_configuration    Configuration/: the parameters, plain structs (header-only)
#   yaml_io                  Yaml/: YamlReader, YamlWriter: configuration and map files with yaml-cpp (app and tests)
#   terrain_core             all of the above (for the app and the tests)
#
# (removed on this branch: traversability_estimation (features), terrain_costmap, terrain_pipeline, terrain_export)
cmake_minimum_required(VERSION 3.16)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)

add_library(terrain_grid STATIC
  Grid/Cell.cpp
  Grid/Grid.cpp)
target_include_directories(terrain_grid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/Grid)
target_compile_features(terrain_grid PUBLIC cxx_std_17)
target_link_libraries(terrain_grid PUBLIC Eigen3::Eigen)

add_library(path_planner STATIC
  PathPlanner/Graph.cpp
  PathPlanner/Algorithms/AStar.cpp
  PathPlanner/Algorithms/TraversabilityAStar.cpp
  PathPlanner/PathPlanner.cpp)
target_include_directories(path_planner PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/PathPlanner ${CMAKE_CURRENT_SOURCE_DIR}/PathPlanner/Algorithms)
target_compile_features(path_planner PUBLIC cxx_std_17)
target_link_libraries(path_planner PUBLIC terrain_grid Eigen3::Eigen)

add_library(terrain_waypoints STATIC
  Waypoints/Pose.cpp
  Waypoints/Waypoints.cpp)
target_include_directories(terrain_waypoints PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/Waypoints)
target_link_libraries(terrain_waypoints PUBLIC terrain_grid Eigen3::Eigen)

add_library(planner_configuration INTERFACE)
target_include_directories(planner_configuration INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/Configuration)

# the YAML front end (yaml-cpp): configuration and map files for the app and the tests. A ROS 2 node would not link it:
# it takes the configuration from parameters and the map from a grid_map_msgs subscription.
add_library(yaml_io STATIC
  Yaml/YamlReader.cpp
  Yaml/YamlWriter.cpp)
target_include_directories(yaml_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/Yaml)
target_link_libraries(yaml_io PUBLIC terrain_grid planner_configuration PRIVATE yaml-cpp::yaml-cpp)

add_library(terrain_core INTERFACE)
target_link_libraries(terrain_core INTERFACE
  terrain_grid path_planner terrain_waypoints planner_configuration yaml_io)
