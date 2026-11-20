# terrain_planner: state of things (hand-off for the ROS 2 package)

Snapshot of 2026-11-13, branch `costmap` of `AStarTileMap` (commit `e655e1a`).

This covers what the planning core and the ROS 2 wrapper do, with pseudocode for every stage, how to build and test
them, what's done, and what's open. Background detail is in [ROS2_PLAN.md](ROS2_PLAN.md) (design),
[ASTAR_COMPARISON.md](ASTAR_COMPARISON.md) (A* versus Lague and Rajput), [ROS1_REFERENCE_NOTES.md](ROS1_REFERENCE_NOTES.md)
(Rajput's ROS 1 stack) and [code_format.md](code_format.md) (the house coding style).

---

## Contents

1. [What's in the zip](#1-whats-in-the-zip)
2. [Build and test](#2-build-and-test)
3. [The pipeline at a glance](#3-the-pipeline-at-a-glance)
4. [Core: data and files](#4-core-data-and-files)
5. [Core: cost map pipeline (pseudocode)](#5-core-cost-map-pipeline)
6. [Core: planners (pseudocode)](#6-core-planners)
7. [Core: path to waypoints (pseudocode)](#7-core-path-to-waypoints)
8. [ROS 2 package `terrain_planner`](#8-ros-2-package-terrain_planner)
9. [Parameters](#9-parameters)
10. [Status: done, open, known issues](#10-status)
11. [Suggested next steps for the migration](#11-suggested-next-steps-for-the-migration)

---

## 1. What's in the zip

The repo layout is kept, because the package's CMake finds `core/` two folders up from itself.

```
AStarTileMap_ros2/
    PROJECT_STATE.md           this file
    ROS2_PLAN.md               the design and plan (nodes, topics, steps)
    ASTAR_COMPARISON.md        A* versus Lague's pseudocode and Rajput's Python
    ROS1_REFERENCE_NOTES.md    notes on Rajput's ROS 1 (Noetic) stack on the M4
    code_format.md             coding style (building blocks, pseudocode in every function, ROS 2 rules)
    core/                      plain C++17, no ROS and no SFML: maps, pipeline, planners, waypoints, file I/O
    ros2/terrain_planner/      the ROS 2 Jazzy package (ament_cmake): 3 nodes, conversion, params, launch, RViz, tests
    maps/                      example maps: flat, rugged, dungeon, hybrid (.gridmap + .endpoints.yaml)
    tests/test_costmap.cpp     the core's tests (a plain executable, also run by colcon test)
    src/TerrainBrush.h         only because test_costmap.cpp includes it (the brush kernel tests); header-only, no SFML
    tools/generate_maps.cpp    regenerates maps/*.gridmap from core/TerrainGenerator
```

The SFML app (the rest of `src/`, `assets/`) is not included. It is the interactive editor and viewer of the same
core, and stays in the `AStarTileMap` repo.

---

## 2. Build and test

```bash
sudo apt install ros-jazzy-grid-map                     # grid_map_ros, grid_map_msgs, grid_map_rviz_plugin
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src && unzip ~/AStarTileMap_ros2.zip
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select terrain_planner
colcon test --packages-select terrain_planner && colcon test-result --all
```

Verified on this zip in a fresh workspace: it builds, and all 14 tests pass (`test_conversion`, `test_waypoints` and
`test_costmap`).

- **Conda:** with conda active, CMake uses conda's Python and fails with `No module named 'catkin_pkg'`. Run
  `conda deactivate` first, or drop conda from `PATH`.
- **Moving `core/`:** if `core/` is not two folders above the package, pass `-DTERRAIN_PLANNER_REPO_DIR=<folder holding
  core/, maps/, tests/>`.

Run:

```bash
ros2 launch terrain_planner test_with_file.launch.py map:=hybrid             # no robot: a map file + RViz
ros2 launch terrain_planner planner.launch.py elevation_map:=<mapper topic>  # with the real elevation mapper
```

---

## 3. The pipeline at a glance

```
elevation mapper (on the robot; here a file)          grid_map_msgs/GridMap, layer "elevation" (m)
        |
        v
cost_map_node      runCostMapPipeline()
        |    1. features      slope (rad), roughness (m), step (m)       from elevation over small windows
        |    2. traversability t in [0, 1]                               weighted average of feature scores
        |    3. cost          lethal if t < 0.5, else 1 - t              (Rajput, Algorithm 1)
        |    4. inflation     lethal grown by the robot's half-width
        v
grid_map_msgs/GridMap "cost_map" (every layer)  +  nav_msgs/OccupancyGrid "cost_map_grid" (RViz)
        |
        v
planner_node       start = robot (TF), goal = goal_pose
        |    5. A* (or Dijkstra / BFS / DFS) on "cost"                   step = distance + costWeight * cost
        |    6. prune   the path to its corners                          (Rajput, Algorithm 3)
        |    7. waypoints  sample, heading, arrival time
        v
nav_msgs/Path "planned_path", nav_msgs/Path "waypoints", MarkerArray "searched_cells"
```

The stages follow ETH's elevation-mapping work: `elevation_mapping` and `grid_map` (Fankhauser) for the map, and
`traversability_estimation` (Wermelinger et al., IROS 2016) for the features and the traversability score. The cost map,
step cost and pruning are from Rajput's thesis ("Multimodal Locomotion Costmap Generation"), ground locomotion only.

---

## 4. Core: data and files

### `GridMap` (`core/GridMap.h`)

- Named float layers on a `columns × rows` grid with a `resolution` in metres.
- The cell index is `row * columns + column`, with row 0 at the top.
- The map is **centred on (0, 0)**: x grows with the column, y grows toward row 0. The ROS wrapper adds the real
  position of the map in the world (see `MapPlacement`, §8).
- `NaN` means unknown, tested with `GridMap::isUnknown`.

| Layer | Unit | Made by |
|---|---|---|
| `elevation` | m | the elevation mapper (or a file / generator / the app's brush) |
| `slope` | rad | `computeSlope` |
| `roughness` | m | `computeRoughness` |
| `step` | m | `computeStepHeight` |
| `traversability` | 0 .. 1 | `computeTraversability` |
| `cost` | 0 .. 0.5, or `lethalCost` (60) | `buildCostMap` + `inflateCostMap` (the only layer the planner reads) |

### Files (`core/GridMapFile.h`)

- `<name>.gridmap` is a **`grid_map_msgs/msg/GridMap` (Jazzy) as YAML**, the same text `ros2 topic echo` prints, so
  it can be published directly.
- `<name>.endpoints.yaml` holds the start and end cells next to it.
- `core/RosExport.h` writes `nav_msgs/OccupancyGrid`, `PoseStamped` and `Path` YAML, plus a `ros2 topic pub` command,
  for the app's EXPORT panel.

### Synthetic terrain (`core/TerrainGenerator.h`)

`createFlatMap`, `addDunes`, `addHill` (Gaussian), `addNoise`, `addNoiseInRectangle` and `addBlock`. Each one adds to
the elevation. `tools/generate_maps.cpp` builds the four example maps from them.

---

## 5. Core: cost map pipeline

`runCostMapPipeline(map, parameters)` in `core/CostMap.cpp` runs the four stages below in order.

### 5.1 Terrain features (`core/TerrainFeatures.cpp`)

Every feature looks at a **circular window** around each cell, with a reach of `max(1, round(radius / resolution))`
cells. Unknown heights are skipped, and a cell whose own height is unknown gets an unknown feature.

```
window( cell, radius ) = known elevation points (x, y, z) within reach of cell

slope( cell ):                                         slopeRadius = 0.15 m
    fit the plane z = a x + b y + c to window( cell )  (least squares, about the mean point)
    slope = atan( sqrt( a^2 + b^2 ) )                   angle between the plane's normal and vertical

roughness( cell ):                                     roughnessRadius = 0.15 m
    same plane fit
    roughness = sqrt( mean( ( z_i - ( a x_i + b y_i + c ) )^2 ) )     spread of the heights around the plane

step( cell ):                                          stepRadius = 0.10 m
    step = max( z ) - min( z ) over window( cell )
```

The plane fit solves the 2 × 2 normal equations about the mean point, and returns false when there are fewer than
3 points or they lie on one line.

### 5.2 Traversability (`core/Traversability.cpp`)

From Wermelinger et al. (IROS 2016) and ETH's `traversability_estimation`:

```
score( value, critical ) = 1 - value / critical    if value < critical
                         = 0                        otherwise

t = wSlope * score( slope, criticalSlope )               criticalSlope     = 0.40 rad
  + wRough * score( roughness, criticalRoughness )       criticalRoughness = 0.05 m
  + wStep  * score( step, criticalStep )                 criticalStep      = 0.12 m
                                                          weights 1/3 each (ETH default)
if zeroIfAnyCritical and any feature >= its critical value:  t = 0     (stricter variant, off by default)
t is unknown if any feature is unknown
```

### 5.3 Cost (`core/CostMap.cpp`, Rajput Algorithm 1, ground only)

```
for each cell:
    t unknown                     ->  cost = lethalCost | unknownCost | 0      (unknownPolicy, default lethal)
    t < traversabilityThreshold   ->  cost = lethalCost  (60)                  (0.5; on the M4 this meant "fly")
    otherwise                     ->  cost = 1 - t        (0 ideal .. 0.5 worst walkable)

isLethal( cost ) = not ( cost < lethalCost )      (NaN counts as lethal)
```

### 5.4 Inflation

```
reach = round( inflationRadius / resolution )            inflationRadius = 0.2 m (Go2 half-width + margin)
inflated = copy of cost
for each lethal cell, for each cell within a circle of radius reach around it:
    inflated( cell ) = lethalCost
cost = inflated                                          (a separate copy, so new lethal cells don't spread again)
```

---

## 6. Core: planners

All planners are in `core/PathPlanner.cpp` and return `PathResult { path, searchedCells, cost }`.
`findPath(map, parameters, algorithm, start, end)` picks one of them.

### Shared pieces

```
nav graph:  every walkable cell, linked to its walkable 8-neighbours           (buildNavGraph)
h( a, b ) = euclidean distance in cells                                       (getHeuristic)
step( a, b ) = h( a, b ) + costWeight * cost( b )                             (getStepCost, Rajput eq. 3.8)
plannable:  start and end are on the map and walkable
```

### A* (`pathfindingAstar`), after Sebastian Lague's pseudocode

```
OPEN = [ start ],  CLOSED = { },  h( start ) = h( start, end )

while OPEN is not empty
    current = cell in OPEN with the lowest f = g + h      (tie: lowest h; a linear scan of OPEN)
    move current from OPEN to CLOSED, record it as searched

    if current == end
        return the parents retraced from end, the path cost, and the searched cells

    for each neighbour of current in the nav graph, not in CLOSED
        g_new = g( current ) + step( current, neighbour )
        if g_new < g( neighbour ) or neighbour is not in OPEN
            g( neighbour ) = g_new,  h( neighbour ) = h( neighbour, end ),  parent( neighbour ) = current
            add neighbour to OPEN if it is not there

return no path
```

### The others

| Algorithm | Difference from A* | Optimal? |
|---|---|---|
| Dijkstra | `h = 0`: always expands the cheapest `g` found so far | yes (same cost as A*) |
| BFS | a FIFO queue and no costs: the fewest steps | in steps only |
| DFS | a stack: the first path it finds | no |

The tests check A* and Dijkstra against a brute-force Dijkstra (with a priority queue) on 400 random maps.

---

## 7. Core: path to waypoints

All of this is in `core/Waypoints.cpp`. `makeWaypoints(map, path, parameters, goalYaw)` runs the steps below in order.

### 7.1 Prune (Rajput Algorithm 3, after Noreen et al. 2019)

```
kept = [ path[0] ],  anchor = path[0]
for i = 1 .. n-1:
    if the segment anchor -> path[i+1] is NOT allowed:
        kept.append( path[i] ),  anchor = path[i]
kept.append( path[n] )

allowed( a, b ):
    cells = getCellsOnSegment( a, b )                 (exact grid traversal, Amanatides & Woo 1987)
    no cell is lethal or unknown                      (touching a lethal cell's corner is allowed, as A* allows)
    and computeSegmentCost( a, b ) <= the path's own cost from a to b      (our rule: never cut across costly ground)
```

The printed Algorithm 3 has two index slips, fixed here (see the comment in `core/Waypoints.h`).

### 7.2 Sample, heading, time

```
positions:  every kept corner is a waypoint; each straight stretch is split into equal pieces <= spacing (0.4 m)
yaw[k]   = atan2( y[k+1] - y[k], x[k+1] - x[k] );   the last one takes goalYaw (or keeps the last heading)
time[0]  = 0
time[k]  = time[k-1] + length( piece ) / speed,     speed = nominalSpeed / ( 1 + costSlowdown * cost( arrival cell ) )
```

Results on the example maps:

| Map | A* cells | Pruned | Waypoints |
|---|---|---|---|
| `flat` | 39 | 2 | 11 |
| `rugged` | 35 | 7 | 14 |
| `dungeon` | 163 | 34 | 65 |
| `hybrid` | 138 | 14 | 44 |

---

## 8. ROS 2 package `terrain_planner`

`ros2/terrain_planner/` is ROS 2 Jazzy, `ament_cmake`, about 800 lines. It **only converts messages and parameters**:
all the planning is `core/`, built into a static library `costmap_core` from `../../core`.

### Nodes

| Node | In | Out |
|---|---|---|
| `cost_map_node` | `elevation_map` (`grid_map_msgs/GridMap`, layer `elevation`) | `cost_map` (GridMap, every layer), `cost_map_grid` (`OccupancyGrid`) |
| `planner_node` | `cost_map` (transient local), `goal_pose` (`PoseStamped`), TF cost-map frame → `base_link` | `planned_path`, `waypoints` (`nav_msgs/Path`), `searched_cells` (`MarkerArray`) |
| `gridmap_file_publisher` | a `maps/*.gridmap` file | `elevation_map` or `cost_map`, a static TF at the start cell, `goal_pose` at the end cell |

### `cost_map_node`

```
on elevation_map( message ):
    map, placement = fromGridMapMessage( message, layer "elevation" )
    runCostMapPipeline( map, parameters )                     (the newest map only; older ones are dropped)
    publish toGridMapMessage( map, placement ) on cost_map
    publish the cost layer as an OccupancyGrid on cost_map_grid    (unknown -1, lethal 100, cost 0 .. 0.5 -> 0 .. 99)
parameters can be changed while it runs (ros2 param set); the next map uses them
```

### `planner_node`

```
on cost_map:   store map + placement;  mark for re-planning
on goal_pose:  store the goal;          mark for re-planning
every 1 / replan_rate s (2 Hz), if marked:
    robot = TF( cost map frame -> robot_frame ),   goal = goal_pose in the cost map frame
    if |goal - robot| <= goal_tolerance (0.2 m):   publish empty paths, stop
    start = cell of robot
    if start is lethal (the robot often stands in inflation):
        start = nearest walkable cell within start_search_radius (0.5 m), or give up with a warning
    end = cell of goal
    result = findPath( map, parameters, algorithm, start, end )     (the same function as the app)
    publish planned_path (every cell), waypoints = makeWaypoints( ... ) with stamp = now + arrival time,
            searched_cells (purple markers)
```

### Conversion (`GridMapConversion.h/.cpp`)

```
MapPlacement = { frameId, center (x, y) }                world position = placement.center + core position
fromGridMapMessage:  for each core cell centre: value = grid_map.atPosition( world position )
toGridMapMessage:    the inverse
```

Cells are copied **by position**, never by index, so grid_map's index order and circular buffer don't matter. NaN stays
NaN.

### Other files

| File | Purpose |
|---|---|
| `ParameterLoading.h/.cpp` | declares every `CostMapParameters` field as a ROS parameter (`declareCostMapParameters`) |
| `config/cost_map.yaml` | shared `/**` parameters (the planner needs `lethal_cost` and `cost_weight` to agree with the cost map) |
| `config/planner.yaml` | planner-only parameters |
| `launch/test_with_file.launch.py` | file publisher + both nodes + RViz, with no robot (`map:=flat\|rugged\|dungeon\|hybrid`) |
| `launch/planner.launch.py` | both nodes, on the real mapper's topic |
| `rviz/terrain_planner.rviz` | cost map, paths, waypoints, searched cells |
| `test/test_conversion.cpp` | round trips put features in the same place (gtest) |
| `test/test_waypoints.cpp` | pruning and waypoints (gtest) |

---

## 9. Parameters

All of these are in `core/CostMapParameters.h` and `core/Waypoints.h`. The ROS names are `snake_case`, and the
defaults are the same in both places.

| Parameter | Default | Meaning |
|---|---|---|
| `slope_radius`, `roughness_radius`, `step_radius` | 0.15, 0.15, 0.10 m | feature windows (at least one cell) |
| `critical_slope`, `critical_roughness`, `critical_step` | 0.40 rad, 0.05 m, 0.12 m | each feature scores 0 at or above these |
| `weight_slope`, `weight_roughness`, `weight_step` | 1/3 each | write 0.3333333333333333 in YAML, because 0.333 changes the costs |
| `zero_if_any_critical` | false | stricter: any critical feature makes t = 0 |
| `traversability_threshold` | 0.5 | below it a cell is lethal |
| `lethal_cost` | 60 | Rajput's lethal value |
| `inflation_radius` | 0.2 m | Go2 half-width + margin |
| `unknown_policy`, `unknown_cost` | lethal, 0.5 | lethal / fixed_cost / free |
| `cost_weight` | 1.0 | step = distance (cells) + cost_weight · cost; 10 matches Rajput's metres-based version at 0.1 m cells |
| `algorithm` | astar | astar / dijkstra / bfs / dfs |
| `replan_rate` | 2 Hz | at most |
| `robot_frame` | base_link | |
| `goal_tolerance` | 0.2 m | stop planning when this close |
| `start_search_radius` | 0.5 m | how far to look for a walkable start |
| `waypoint_spacing`, `nominal_speed`, `cost_slowdown` | 0.4 m, 0.5 m/s, 1.0 | waypoint sampling and timing |
| `publish_searched_cells` | true | |
| `elevation_layer` (cost_map_node) | elevation | layer name in the incoming map |

---

## 10. Status

### Done (ROS2_PLAN.md §11)

| # | Step | State |
|---|---|---|
| 1 | Core changes (§4) | **Mostly.** Pruning and waypoints are in `core/`. Map position and start-in-inflation are handled in the wrapper (`MapPlacement`, `start_search_radius`) instead of in `core/`. **Not done:** the uncertainty (variance) feature, and timing measurements. |
| 2 | Package skeleton, colcon builds the core | Done; `colcon test` runs the core tests too |
| 3 | `GridMapConversion` + tests | Done |
| 4 | `gridmap_file_publisher` + `cost_map_node` + RViz config | Built and unit-tested |
| 5 | `planner_node` (goal from RViz, start from TF) | Built |
| 6 | Waypoints with heading | Built and tested |
| 7 | Real elevation mapper and VINS (rosbag first) | **Open** |
| 8 | Hand the waypoints to the Go2 controller | **Open** |

Steps 4 to 6 compile, and their unit tests pass. This document doesn't record an end-to-end check in RViz with
`test_with_file.launch.py`, so do that first.

### Open questions (ROS2_PLAN.md §10)

- **Elevation map message:** does the elevation mapper publish `grid_map_msgs/GridMap`, and with which layer names
  (`elevation`, `variance`)?
- **Frames:** the names of the map and robot frames from VINS (`map` / `odom` / `base_link`?), and which frame the
  elevation map is in.
- **Size:** the elevation map's resolution and size. These set the feature radii, which must cover at least one cell.
- **Controller interface:** how `quadruped_ros2_control` takes the waypoints (a topic, an action, or a follower node).
- **Nav2:** whether to wrap this as a Nav2 `GlobalPlanner` plugin plus a costmap layer. Nav2 costmaps are 8-bit, so
  the cost would be quantised.

### Known issues and quirks

- **Corner cutting:** A* steps diagonally between two lethal cells (on `dungeon`, 23 of 75 diagonal steps). With
  inflation those cells are only the safety margin, but `dungeon` has no inflation. Forbidding these diagonal steps in
  `buildNavGraph` would remove them, and pruning would follow.
- **A\* OPEN is a linear scan,** O(n) per pop, which keeps it faithful to Lague. It's fine at 72 × 72 cells. For large
  robot-centric maps, switch to a heap with a CLOSED check.
- **Units of the step cost:** distance is in cells, so the weight of terrain cost depends on the resolution. Rajput's
  Python uses metres. Decide which you want and set `cost_weight` (see ASTAR_COMPARISON.md).
- **The core map is centred on (0, 0).** The world position lives in the wrapper's `MapPlacement`. That works, but
  moving it into `GridMap` (plan §4.1) would let the core reason in world coordinates.
- **`tests/test_costmap.cpp` includes `../src/TerrainBrush.h`** (the app's brush kernel tests). If you drop
  `src/`, delete that block and the include.
- **`ros2/terrain_planner/README.md` is partly stale:** it says `core/` is untouched and Waypoints live in the package.
  Both moved into `core/` since.
- **Style:** headers are `.h`. `code_format.md` §6.2.1 asks for `.hpp` in ROS packages.
- **Conda** breaks colcon's CMake (see §2).

---

## 11. Suggested next steps for the migration

1. **Make the package self-contained.** Move `core/` into the package (for example `terrain_planner/core/`, or a
   separate `terrain_planner_core` package with no ROS dependencies). Point `CORE_DIR` at it, and move `maps/` and
   `tests/test_costmap.cpp` next to it. This removes the "two folders up" assumption and `TERRAIN_PLANNER_REPO_DIR`.
2. **Run `test_with_file.launch.py map:=hybrid`** and compare the path in RViz with the app's path for the same map.
3. **Settle the open questions above** (topic, layers, frames, resolution), then record a rosbag of the real mapper and
   play it through `cost_map_node`.
4. **Add the variance feature** if the mapper publishes `variance`.
5. **Decide `cost_weight`, corner cutting and the OPEN heap** before tuning on sand.
6. **Rename headers to `.hpp`, and add pseudocode blocks** where `code_format.md` asks for them, while the code is
   being moved anyway.
