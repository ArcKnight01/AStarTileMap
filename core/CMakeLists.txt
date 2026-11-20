# The core: plain C++17 with Eigen, no SFML and no ROS. One library per module:
#
#   terrain_grid             GridMap (named layers), GridMapFile (grid_map_msgs YAML save / load),
#                            TerrainGenerator (the elevation layer as the terrain; blank maps)
#   path_planner             Cell, Grid, Graph, AStar, TraversabilityAStar, PathPlanner (the planners, on a Grid)
#   traversability           the traversability layer -> the planner's Grid (bare bones: no estimation)
#   terrain_waypoints        path of cells -> pruned cells -> (x, y, yaw) waypoints
#   planner_configuration    parameters from config/path_planner.yaml (yaml-cpp)
#   terrain_core             all of the above (for the app and the tests)
#
# (removed on this branch: traversability_estimation (features), terrain_costmap, terrain_pipeline, terrain_export)
cmake_minimum_required(VERSION 3.16)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)

add_library(terrain_grid STATIC
  grid/GridMap.cpp
  grid/GridMapFile.cpp
  grid/TerrainGenerator.cpp)
target_include_directories(terrain_grid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/grid)
target_compile_features(terrain_grid PUBLIC cxx_std_17)
target_link_libraries(terrain_grid PUBLIC Eigen3::Eigen)

add_library(path_planner STATIC
  path_planner/Grid.cpp
  path_planner/Graph.cpp
  path_planner/AStar.cpp
  path_planner/TraversabilityAStar.cpp
  path_planner/PathPlanner.cpp)
target_include_directories(path_planner PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/path_planner)
target_compile_features(path_planner PUBLIC cxx_std_17)
target_link_libraries(path_planner PUBLIC Eigen3::Eigen)

add_library(traversability STATIC
  traversability/Traversability.cpp)
target_include_directories(traversability PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/traversability)
target_link_libraries(traversability PUBLIC terrain_grid path_planner)

add_library(terrain_waypoints STATIC
  waypoints/Waypoints.cpp)
target_include_directories(terrain_waypoints PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/waypoints)
target_link_libraries(terrain_waypoints PUBLIC path_planner)

add_library(planner_configuration STATIC
  config/Configuration.cpp)
target_include_directories(planner_configuration PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/config)
target_compile_features(planner_configuration PUBLIC cxx_std_17)
target_link_libraries(planner_configuration PRIVATE yaml-cpp::yaml-cpp)

add_library(terrain_core INTERFACE)
target_link_libraries(terrain_core INTERFACE
  terrain_grid path_planner traversability terrain_waypoints planner_configuration)
