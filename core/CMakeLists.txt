# The core: plain C++17, no SFML and no ROS. One library per module, so each stage can be used (or replaced) on its own:
#
#   terrain_grid               GridMap, CostValues (the lethal rule), GridMapFile (save / load), TerrainGenerator (test terrain)
#   traversability_estimation  elevation -> slope, roughness, step -> traversability   (ETH geometric method)
#   terrain_costmap            traversability -> cost, inflation                        (Rajput Algorithm 1)
#   terrain_pipeline           traversability_estimation + costmap in one call (runCostMapPipeline)
#   path_planner               cost layer -> path of cells                              (A*, Dijkstra's, BFS, DFS)
#   terrain_waypoints          path of cells -> pruned, spaced waypoints
#   terrain_export             ROS 2 message YAML for the app's EXPORT
#   terrain_core               all of the above (for the app, tools and tests)
#
# Used by the top-level CMakeLists.txt and by ros2/terrain_planner (add_subdirectory).
cmake_minimum_required(VERSION 3.16)

set(CMAKE_POSITION_INDEPENDENT_CODE ON) # the ROS package links these into shared component libraries

add_library(terrain_grid STATIC
  grid/GridMap.cpp
  grid/GridMapFile.cpp
  grid/TerrainGenerator.cpp)
target_include_directories(terrain_grid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/grid)
target_compile_features(terrain_grid PUBLIC cxx_std_17)

add_library(traversability_estimation STATIC
  traversability_estimation/TerrainFeatures.cpp
  traversability_estimation/Traversability.cpp)
target_include_directories(traversability_estimation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/traversability_estimation)
target_link_libraries(traversability_estimation PUBLIC terrain_grid)

add_library(terrain_costmap STATIC
  costmap/CostMap.cpp)
target_include_directories(terrain_costmap PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/costmap)
target_link_libraries(terrain_costmap PUBLIC terrain_grid)

add_library(terrain_pipeline STATIC
  pipeline/TerrainPipeline.cpp)
target_include_directories(terrain_pipeline PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/pipeline)
target_link_libraries(terrain_pipeline PUBLIC traversability_estimation terrain_costmap)

add_library(path_planner STATIC
  path_planner/PathPlanner.cpp
  path_planner/AStar.cpp
  path_planner/Dijkstra.cpp
  path_planner/BFS.cpp
  path_planner/DFS.cpp)
target_include_directories(path_planner PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/path_planner)
target_link_libraries(path_planner PUBLIC terrain_grid)

add_library(terrain_waypoints STATIC
  waypoints/Waypoints.cpp)
target_include_directories(terrain_waypoints PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/waypoints)
target_link_libraries(terrain_waypoints PUBLIC path_planner)

add_library(terrain_export STATIC
  export/RosExport.cpp)
target_include_directories(terrain_export PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/export)
target_link_libraries(terrain_export PUBLIC terrain_costmap terrain_waypoints)

add_library(terrain_core INTERFACE)
target_link_libraries(terrain_core INTERFACE
  terrain_grid traversability_estimation terrain_costmap terrain_pipeline path_planner terrain_waypoints terrain_export)
