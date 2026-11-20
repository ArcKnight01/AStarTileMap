# Design

The planning core and the app that drives it. Per-file pseudocode is in [`core_structure.md`](core_structure.md) and
[`user_interface_structure.md`](user_interface_structure.md); the original planner design is
[`go2_path_planner_structure.md`](go2_path_planner_structure.md) (updated; the original is
[`go2_path_planner_structure_old.md`](go2_path_planner_structure_old.md)), which also lists what the ROS 2 node will
need. Old implementations are in `.archive/` (see its README).

## Terms

| Term | Meaning |
|---|---|
| **elevation map** | the incoming grid map: three separate, independent layers (elevation, variance, traversability); none is derived from another |
| **unknown** | a cell whose traversability is NaN (not observed) |
| **traversable** | a cell with `0 < T ≤ 1` (1 is ideal) |
| **lethal** | a known cell that is not traversable: `T = 0`, or any other known value outside `(0, 1]` |
| **outside** | a cell beyond the map's rows and columns; none of the three above |
| **start**, **goal** | where the path begins and ends (the planners' parameters are `start` and `target`) |

## File structure

```text
AStarTileMap/
├── CMakeLists.txt                          the app, user_interface_data, the tests; add_subdirectory(src/Core)
├── run.sh                                  build and run the app from build/
├── config/
│   └── path_planner.yaml                   grid_map, planner (Core); user_interface (UI)
├── maps/                                   <name>.gridmap (grid_map_msgs/GridMap YAML) + <name>.endpoints.yaml
├── assets/                                 Font/, Textures/ (floor and light sprites, control sprites)
├── docs/
│   ├── design.md                           this file
│   ├── core_structure.md                   Core: every file with its pseudocode
│   ├── user_interface_structure.md         UI: every file with its pseudocode
│   ├── go2_path_planner_structure.md       the planner design, updated; what the ROS 2 node needs
│   ├── go2_path_planner_structure_old.md   the original planner design
│   ├── code_format.md                      the formatting guide
│   ├── ASTAR_COMPARISON.md                 A* versions compared (written for the costmap branch)
│   └── ROS1_REFERENCE_NOTES.md             ROS 1 projects, for reference
├── tests/
│   └── TestPathPlanner.cpp                 Core (+ user_interface_data), no SFML
├── .archive/                               old implementations, not compiled (README.md lists them)
└── src/
    ├── Core/                               plain C++17 + Eigen (+ yaml-cpp for the configuration); no SFML, no ROS
    │   ├── CMakeLists.txt                  one static library per folder; terrain_core = all of them
    │   ├── Grid/                           terrain_grid
    │   │   ├── Cell.hpp / .cpp             class Cell: row, column, centre, resolution, bounds
    │   │   ├── Grid.hpp / .cpp             class Grid: layers, geometry, conversions, the traversability contract
    │   │   │                               (and its normalization); updateFromMessage / buildMessage
    │   │   ├── GridMapMessage.hpp          struct GridMapMessage: a grid_map_msgs/GridMap without ROS
    │   │   └── GridMapArray.hpp            struct GridMapArray: one layer's data
    │   ├── PathPlanner/                    path_planner
    │   │   ├── Graph.hpp / .cpp            class Graph: the cells around (no corner cutting), octile D
    │   │   ├── PathStatus.hpp              enum PathStatus: found, no_path
    │   │   ├── PathResult.hpp              struct PathResult: status, cells, total_cost, OPEN, CLOSED
    │   │   ├── FailureReason.hpp           enum FailureReason: why a plan has no path
    │   │   ├── PathPlanner.hpp / .cpp      enum PathAlgorithm and its YAML keys; class PathPlanner: runs the
    │   │   │                               chosen planner, valid start / goal, failure reasons
    │   │   └── Algorithms/
    │   │       ├── AStar.hpp / .cpp        class AStar: distance-only A*
    │   │       └── TraversabilityAStar.hpp / .cpp  class TraversabilityAStar: traversability-weighted A*
    │   ├── Waypoints/                      terrain_waypoints (design.md in the folder)
    │   │   ├── design.md                   Pose, Waypoint, GoalPose, Path
    │   │   ├── Pose.hpp / .cpp             struct Pose: position (Vector3f), orientation (quaternion); buildPose, getYaw
    │   │   ├── Waypoint.hpp                struct Waypoint : Pose
    │   │   ├── GoalPose.hpp                struct GoalPose : Pose
    │   │   ├── Path.hpp                    struct Path: an array of Waypoints
    │   │   └── Waypoints.hpp / .cpp        pruneCollinearCells, makeWaypoints, buildPath, computePathLength
    │   ├── Configuration/                  planner_configuration (header-only)
    │       ├── GridMapConfiguration.hpp    struct: layer names
    │       ├── PlannerConfiguration.hpp    struct: w_T
    │       └── Configuration.hpp           struct Configuration (plain data; filled from YAML or, later, ROS parameters)
    │   └── Yaml/                           yaml_io (yaml-cpp; the app and the tests only, a ROS node would not link it)
    │       ├── YamlReader.hpp / .cpp       loadConfiguration, loadGridMapMessage
    │       └── YamlWriter.hpp / .cpp       saveGridMapMessage, writeGridMapMessage, getYamlNumberText
    └── UserInterface/                      the SFML app: user input and display
        ├── Main.cpp                        menu and PLAYING screens, the event loop, the side panel
        ├── Configuration/                  user_interface_data (no SFML)
        │   └── UserInterfaceConfiguration.h / .cpp  struct: menu defaults; loadUserInterfaceConfiguration
        ├── Maps/                           user_interface_data (no SFML)
        │   ├── MapFile.h / .cpp            map + the user's start / goal file
        │   └── TerrainGenerator.h / .cpp   blank maps for new names, the elevation matrix
        ├── Visualization/                  the Board: visualizing the elevation map and setting the start and goal
        │   ├── Board.h / .cpp              class Board: loads, plans, draws the views, the legend and the plan
        │   ├── TilePlacement.cpp           Board: selecting a cell, placing the start / goal
        │   ├── MapView.h / .cpp            enum MapView: Terrain, Elevation, Traversability, Variance
        │   ├── ColorMap.h / .cpp           enum ColorMap and the colour scales; the lethal colour
        │   ├── PlacementOption.h           enum PlacementOption: Start, Goal, Clear
        │   └── PlannerLabels.h / .cpp      algorithm names, failure text            (user_interface_data, no SFML)
        ├── Widgets/
        │   ├── Button.h / .cpp, TextBox.h / .cpp, Dropdown.h / .cpp, Toggle.h / .cpp, Dialog.h / .cpp
        │   ├── ControlsList.h / .cpp       the panel's rows of key / mouse sprites
        │   ├── ControlItem.h               struct ControlItem
        │   └── ControlIcon.h               enum ControlIcon
        └── Legacy/
            └── Character.h / .cpp          TileMap's WASD character (not built)
```

## The two algorithms

Both search the same graph and differ only in the cost of a move. `D(a, b)` is the octile distance in metres; the
neighbours of a cell are the eight around it, except a diagonal whose side cells are not both traversable (no corner
cutting). The code follows this pseudocode line for line (it is the comment block at the top of each `solvePath`).

### AStar

```pseudocode
if the start node or target node is outside the map, unknown, or not traversable
    return no_path

OPEN   // the set of nodes to be evaluated
CLOSED // the set of nodes already evaluated

set g_cost of start to 0
set h_cost of start to D(start, target)
add the start node to OPEN

while OPEN is not empty
    current = node in OPEN with the lowest f_cost
    remove current from OPEN
    add current to CLOSED

    if current is the target node // path has been found
        return

    foreach neighbour of the current node
        if neighbour is outside the map or neighbour is unknown
           or neighbour is not traversable or neighbour is in CLOSED
            skip to the next neighbour

        if neighbour is not in OPEN OR g_cost of current + D(current, neighbour) < g_cost of neighbour
            set g_cost of neighbour to g_cost of current + D(current, neighbour)
            set h_cost of neighbour to D(neighbour, target)
            set parent of neighbour to current

            if neighbour is not in OPEN
                add neighbour to OPEN

return no_path
```

### TraversabilityAStar

```pseudocode
if the start node or target node is outside the map, unknown, or not traversable
    return no_path

OPEN   // the set of nodes to be evaluated
CLOSED // the set of nodes already evaluated

set g_cost of start to 0
set h_cost of start to D(start, target)
add the start node to OPEN

while OPEN is not empty
    current = node in OPEN with the lowest f_cost
    remove current from OPEN
    add current to CLOSED

    if current is the target node // path has been found
        return

    foreach neighbour of the current node
        if neighbour is outside the map or neighbour is unknown
           or neighbour is not traversable or neighbour is in CLOSED
            skip to the next neighbour

        if neighbour is not in OPEN OR
           g_cost of current + D(current, neighbour) * (1 + w_T * (1 - T(neighbour))) < g_cost of neighbour
            set g_cost of neighbour to
                g_cost of current + D(current, neighbour) * (1 + w_T * (1 - T(neighbour)))
            set h_cost of neighbour to D(neighbour, target)
            set parent of neighbour to current

            if neighbour is not in OPEN
                add neighbour to OPEN

return no_path
```

Since `T <= 1`, a move costs at least its length, so `h = D` never overestimates and stays consistent. With `w_T = 0`,
or `T = 1` on every traversable cell, it gives the same costs as A*. On "path has been found" the code follows `parent`
back to the start and returns the cells and `g_cost` of the target, with OPEN and CLOSED for the app to draw.

## Dependency rule

**The UI may depend on Core; Core must not depend on the UI.**

- Core includes no UI header, links no UI library, and uses no SFML. It builds and is tested on its own
  (`cmake -S src/Core`, `tests/TestPathPlanner.cpp`), so it can be used as-is by a ROS 2 node or any other front end.
- Anything about user input or display belongs to the UI: the start and goal the user places and their file, the menu's
  defaults, blank maps for new names, colours, and the words shown for Core's enums.
- Core may only *mention* the UI in comments. A Core change must never need a UI change to compile; a UI change may
  follow a Core change.
- Duplication between Core and the UI is acceptable; duplication within either one is not.

```text
UserInterface  ──depends on──▶  Core
     ▲                            │
     └──────── never ─────────────┘
```
