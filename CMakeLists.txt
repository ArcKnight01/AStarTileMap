cmake_minimum_required(VERSION 3.16)
project(AStarTileMap CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)   # breakpoints work out of the box
endif()

# --- core: one library per module (core/CMakeLists.txt). Plain C++ with Eigen, no SFML and no ROS.
add_subdirectory(core)

# --- the visualizer (SFML 2.5+; Ubuntu: sudo apt install libsfml-dev)
find_package(SFML 2.5 COMPONENTS graphics window system REQUIRED)
add_executable(AStarTileMap
  src/main.cpp
  src/Tile.cpp
  src/TilePlacement.cpp
  src/TerrainBrush.cpp
  src/Button.cpp
  src/TextBox.cpp
  src/Dropdown.cpp
  src/Toggle.cpp
  src/Dialog.cpp
  src/ControlsList.cpp
  # src/character.cpp   (CHARACTER: a relic of TileMap, not used on the costmap branch)
)
target_link_libraries(AStarTileMap PRIVATE terrain_core sfml-graphics sfml-window sfml-system)

# --- tests of the core (no SFML).  Run: ctest --test-dir build --output-on-failure
enable_testing()
add_executable(test_path_planner tests/test_path_planner.cpp)
target_link_libraries(test_path_planner PRIVATE terrain_core)
add_test(NAME path_planner COMMAND test_path_planner WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# The program loads "Textures/*.png", "Font/Candal.ttf", "maps/<name>.gridmap" and "config/path_planner.yaml" relative to the
# directory it is run from (the build folder). Link those folders back to the
# repo so maps you save land in the repo's maps/ folder, not a copy.
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/assets/Textures ${CMAKE_BINARY_DIR}/Textures SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/assets/Font     ${CMAKE_BINARY_DIR}/Font     SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/maps            ${CMAKE_BINARY_DIR}/maps     SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/config          ${CMAKE_BINARY_DIR}/config   SYMBOLIC COPY_ON_ERROR)
