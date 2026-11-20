cmake_minimum_required(VERSION 3.16)
project(AStarTileMap CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)   # breakpoints work out of the box
endif()

# --- the core: one library per module (src/Core/CMakeLists.txt). Plain C++ with Eigen, no SFML and no ROS.
add_subdirectory(src/Core)

# --- the visualizer (SFML 2.5+; Ubuntu: sudo apt install libsfml-dev)
find_package(SFML 2.5 COMPONENTS graphics window system REQUIRED)
find_package(yaml-cpp REQUIRED)

# the app's non-drawing pieces (no SFML): its settings, map files with the user's start / end, blank maps, display text.
# A library of their own so the tests can use them too.
add_library(user_interface_data STATIC
  src/UserInterface/Configuration/UserInterfaceConfiguration.cpp
  src/UserInterface/Maps/MapFile.cpp
  src/UserInterface/Maps/TerrainGenerator.cpp
  src/UserInterface/Visualization/PlannerLabels.cpp)
target_include_directories(user_interface_data PUBLIC
  ${CMAKE_SOURCE_DIR}/src/UserInterface/Configuration
  ${CMAKE_SOURCE_DIR}/src/UserInterface/Maps
  ${CMAKE_SOURCE_DIR}/src/UserInterface/Visualization)
target_link_libraries(user_interface_data PUBLIC terrain_core PRIVATE yaml-cpp::yaml-cpp)

add_executable(AStarTileMap
  src/UserInterface/Main.cpp
  src/UserInterface/Visualization/Board.cpp
  src/UserInterface/Visualization/MapView.cpp
  src/UserInterface/Visualization/ColorMap.cpp
  src/UserInterface/Visualization/TilePlacement.cpp
  src/UserInterface/Widgets/Button.cpp
  src/UserInterface/Widgets/TextBox.cpp
  src/UserInterface/Widgets/Dropdown.cpp
  src/UserInterface/Widgets/Toggle.cpp
  src/UserInterface/Widgets/Dialog.cpp
  src/UserInterface/Widgets/ControlsList.cpp
  # src/UserInterface/Legacy/Character.cpp   (CHARACTER: a relic of TileMap, not used since the costmap branch)
)
target_include_directories(AStarTileMap PRIVATE
  ${CMAKE_SOURCE_DIR}/src/UserInterface/Visualization
  ${CMAKE_SOURCE_DIR}/src/UserInterface/Widgets)
target_link_libraries(AStarTileMap PRIVATE user_interface_data terrain_core sfml-graphics sfml-window sfml-system)

# --- tests of the core (no SFML).  Run: ctest --test-dir build --output-on-failure
enable_testing()
add_executable(test_path_planner tests/TestPathPlanner.cpp)
target_link_libraries(test_path_planner PRIVATE terrain_core user_interface_data)
add_test(NAME path_planner COMMAND test_path_planner WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# The program loads "Textures/*.png", "Font/Candal.ttf", "maps/<name>.gridmap" and "config/path_planner.yaml" relative to the
# directory it is run from (the build folder). Link those folders back to the
# repo so maps you save land in the repo's maps/ folder, not a copy.
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/assets/Textures ${CMAKE_BINARY_DIR}/Textures SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/assets/Font     ${CMAKE_BINARY_DIR}/Font     SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/maps            ${CMAKE_BINARY_DIR}/maps     SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/config          ${CMAKE_BINARY_DIR}/config   SYMBOLIC COPY_ON_ERROR)
