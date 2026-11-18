cmake_minimum_required(VERSION 3.16)
project(AStarTileMap CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)   # breakpoints work out of the box
endif()

# --- core: one library per module (core/CMakeLists.txt). Plain C++, no SFML and no ROS, shared with ros2/terrain_planner.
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
  src/ExportPanel.cpp
  src/ControlsList.cpp
  # src/character.cpp   (CHARACTER: a relic of TileMap, not used on the costmap branch)
)
target_link_libraries(AStarTileMap PRIVATE terrain_core sfml-graphics sfml-window sfml-system)

# --- builds the example maps in maps/ (flat, rugged, dungeon, hybrid). Run from the repo folder: ./build/generate_maps
add_executable(generate_maps tools/generate_maps.cpp)
target_link_libraries(generate_maps PRIVATE terrain_core)

# --- tests of the core (no SFML).  Run: ctest --test-dir build --output-on-failure
enable_testing()
add_executable(test_costmap tests/test_costmap.cpp)
target_link_libraries(test_costmap PRIVATE terrain_core)
add_test(NAME costmap COMMAND test_costmap WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# The program loads "Textures/*.png", "Font/Candal.ttf" and "maps/<name>.gridmap" relative to the
# directory it is run from (the build folder). Link those folders back to the
# repo so maps you save land in the repo's maps/ folder, not a copy.
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/assets/Textures ${CMAKE_BINARY_DIR}/Textures SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/assets/Font     ${CMAKE_BINARY_DIR}/Font     SYMBOLIC COPY_ON_ERROR)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/maps            ${CMAKE_BINARY_DIR}/maps     SYMBOLIC COPY_ON_ERROR)
# EXPORT writes ROS 2 message files to exports/ (git-ignored); made here so the link has something to point at
file(MAKE_DIRECTORY ${CMAKE_SOURCE_DIR}/exports)
file(CREATE_LINK ${CMAKE_SOURCE_DIR}/exports         ${CMAKE_BINARY_DIR}/exports  SYMBOLIC COPY_ON_ERROR)
