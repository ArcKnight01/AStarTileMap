# Core structure and pseudocode

The planning core in `src/Core/`: plain C++17 with Eigen (and yaml-cpp for the configuration), no SFML and no ROS. It
holds the elevation map (`Grid`, three separate, independent layers), runs A* or traversability-weighted A* on its
traversability layer, and turns the path into waypoint poses. The app ([`user_interface_structure.md`](user_interface_structure.md))
and the tests call it; a future ROS 2 node would call it the same way. The overall design and the dependency rule are in
[`design.md`](design.md).

Naming: files, classes, structs and enums are PascalCase, one type per header (except `PathPlanner.hpp`, which also
holds the `PathAlgorithm` enum it chooses between); functions and methods are camelCase; the namespace is
`path_planner`.

## File tree

```text
src/Core/
├── CMakeLists.txt                       one static library per folder, plus terrain_core (all of them)
├── Grid/                                terrain_grid
│   ├── Cell.hpp / .cpp                  a cell: row, column, centre, resolution, bounds
│   └── Grid.hpp / .cpp               layers, geometry, conversions, the traversability contract, the message file
├── PathPlanner/                         path_planner
│   ├── Graph.hpp / .cpp                 legal moves and octile distance
│   ├── PathStatus.hpp, PathResult.hpp, FailureReason.hpp   found / no_path, the result, why it failed
│   ├── PathPlanner.hpp / .cpp           PathAlgorithm + YAML keys; runs the chosen planner,
│   │                                    valid start / goal, failure reasons
│   └── Algorithms/
│       ├── AStar.hpp / .cpp             distance-only A*
│       └── TraversabilityAStar.hpp / .cpp  traversability-weighted A*
├── Waypoints/                           terrain_waypoints (follows design.md in the folder)
│   ├── Pose.hpp / .cpp                  position + orientation quaternion; buildPose, getYaw
│   ├── Waypoint.hpp                     Waypoint : Pose
│   ├── GoalPose.hpp                     GoalPose : Pose
│   ├── Path.hpp                         an array of Waypoints
│   └── Waypoints.hpp / .cpp             prune straight runs, orientations, buildPath, computePathLength
└── Configuration/                       planner_configuration (yaml-cpp)
    ├── GridMapConfiguration.hpp         layer names
    ├── PlannerConfiguration.hpp         w_T
    └── Configuration.hpp                both sections (plain data)
Yaml/                                    yaml_io (yaml-cpp; the app and the tests only)
├── YamlReader.hpp / .cpp                loadConfiguration, loadGridMapMessage
└── YamlWriter.hpp / .cpp                saveGridMapMessage, writeGridMapMessage, getYamlNumberText
```

Dependencies: `path_planner` and `terrain_waypoints` → `terrain_grid`; `planner_configuration` stands alone.

## The traversability contract

| Value | Meaning | `isUnknown` | `isTraversable` | `isLethal` |
|---|---|---|---|---|
| NaN | unknown (not observed) | true | false | false |
| 0 < T ≤ 1 | traversable, 1 ideal | false | true | false |
| 0, or any other known value | lethal | false | false | true |
| outside the grid | — | false | false | false |

Only the traversability layer is read by the planners. Elevation and variance are independent layers the app shows.

---

## Grid/

### Cell.hpp / .cpp

```text
class Cell                               made by a Grid, so its position matches the map
    private row, column                  signed: may lie outside the grid
    private position                     centre ( x, y ) in metres, map frame
    private resolution                   side length in metres

    getRow(), getColumn(), getPosition(), getResolution()
    getBounds()   return the box  position -/+ ( resolution / 2, resolution / 2 )
    equals(other) return row == other.row and column == other.column
```

### Grid.hpp / .cpp

```text
class Grid
    private rows, columns, resolution
    private layers: name -> vector of float, indexed row * columns + column
    private traversability_layer = "traversability"

geometry
    getRowCount(), getColumnCount(), getCellCount() = rows * columns, getResolution()
    getCell(row, column)
        x = ( column - ( columns - 1 ) / 2 ) * resolution          map centred on (0, 0), x to the right
        y = ( ( rows - 1 ) / 2 - row ) * resolution                y upward, row 0 at the top
        return Cell(row, column, (x, y), resolution)
    isInside(cell)   return 0 <= row < rows and 0 <= column < columns

conversions: position (m) <-> cell index <-> Cell
    getIndexFromCell(cell)          return row * columns + column                      (inside only)
    getCellFromIndex(index)         return getCell( index / columns, index mod columns )
    getPositionFromIndex(index)     return getCellFromIndex(index).position
    getCellFromPosition(position)
        column = floor( x / resolution + columns / 2 );  row = floor( rows / 2 - y / resolution )
        return getCell(row, column) if inside, else none
    getIndexFromPosition(position)  return the index of getCellFromPosition(position), or none

layers
    addLayer(name, value), hasLayer, getLayer (throws if missing), getLayerNames, getValue / setValue(name, cell)
    addMissingLayers(names)         add each missing layer as NaN; return the names added
    getUnknownValue() = NaN,  isUnknownValue(value)

the traversability contract (on traversability_layer)
    setTraversabilityLayer(name), getTraversabilityLayer()
    getTraversability(cell)         return traversability_layer(cell)                  (inside only)
    isUnknown(cell)                 return inside and T is NaN
    isTraversable(cell)             return inside and T is finite and 0 < T <= 1
    isLethal(cell)                  return inside and not unknown and not traversable
    normalizeTraversabilityLayer()  foreach T: NaN stays;  T = clamp(T, 0, 1)          (for an outside producer)

the grid_map_msgs/GridMap message (GridMapMessage: a ROS-free copy of the message; GridMapArray: one layer's data)
    getMessageIndex(cell)           return row * columns + ( columns - 1 - column )   (grid_map: (0, 0) at the largest x, y)
    updateFromMessage(message)      (a ROS 2 node calls this from its grid_map_msgs subscription; the app from YamlReader)
        rows = round( length_y / resolution ),  columns = round( length_x / resolution )
        foreach layer, foreach j < rows, i < columns
            storage index of (i, j), shifted by the start indices (undo a circular buffer), in either storage order
            value( row = j, column = columns - 1 - i ) = data[ storage index ]
        replace this map (keeping traversability_layer); false (map unchanged) if the message is malformed
    buildMessage(names, frame_id)
        resolution, length_x = columns * resolution, length_y = rows * resolution
        per layer: column-major data, data[ getMessageIndex(cell) ] = value(cell);  start indices 0
```

---

## PathPlanner/

### Graph.hpp / .cpp

```text
class Graph                              a read-only reference to a Grid

getNeighbours(current)
    foreach of the eight (deltaRow, deltaColumn) offsets in a fixed order
        neighbour = map.getCell( current.row + deltaRow, current.column + deltaColumn )
        if the move is diagonal and either side cell is not traversable    skip   (no corner cutting)
        append neighbour
    (whether a neighbour may be entered, outside / unknown / lethal / CLOSED, is the planner's check)

getDistance(first, second)
    return resolution * ( sqrt(2) * min(dr, dc) + |dr - dc| )
```

Derived from the `main` branch's NavGraph, but implicit: neighbours are generated on demand instead of stored.

### PathStatus.hpp, PathResult.hpp, FailureReason.hpp

```text
enum PathStatus      found, no_path
struct PathResult    status, cells (start .. goal), total_cost (infinity if none), open_cells, closed_cells
enum FailureReason   none, start_outside, start_unknown, start_lethal, goal_outside, goal_unknown, goal_lethal, no_path
```

### Algorithms/AStar.hpp / .cpp, Algorithms/TraversabilityAStar.hpp / .cpp

The full loops are in [`design.md`](design.md#the-two-algorithms). Both:

```text
solvePath(map, start, target)
    if start or target is not traversable                   return no_path      (an unknown start is refused)
    search with OPEN as a list scanned for the lowest f, reusing the workspace between calls (see design.md for the
    pseudocode the code follows line for line)
    move cost:  AStar  D(u, v);   TraversabilityAStar(w_T)  D(u, v) * ( 1 + w_T * ( 1 - T(v) ) )
    return found with the cells and g(target), or no_path;  OPEN and CLOSED as they were when it stopped
```

### PathPlanner.hpp / .cpp

```text
enum PathAlgorithm   a_star, traversability_a_star
getPathAlgorithmKeys()         [ "a_star", "traversability_a_star" ]                  (as in the YAML)
getPathAlgorithm(key)          the algorithm with that key; traversability_a_star if none

class PathPlanner              holds AStar and TraversabilityAStar(w_T) through pointers to forward-declared classes
                               (the algorithms include PathPlanner.hpp for PathResult; only PathPlanner.cpp includes them)
    solvePath(algorithm, map, start, goal)     run the chosen planner
    isValidStart(map, cell)                    return cell is traversable
    isValidGoal(map, cell)                     return cell is traversable
    getFailureReason(map, start, goal, result)
        found                                   -> none
        start not valid:  outside -> start_outside,  unknown -> start_unknown,  else -> start_lethal
        goal not valid:   outside -> goal_outside,   unknown -> goal_unknown,   else -> goal_lethal
        otherwise                               -> no_path
```

---

## Waypoints/

Follows the `design.md` in the folder: `Waypoint` and `GoalPose` inherit from `Pose`; a `Path` is an array of `Waypoint`s.

```text
struct Pose            Vector3f position (x, y, z; z = 0 on the ground);  Quaternionf orientation (w, x, y, z)
buildPose(x, y, yaw)   position (x, y, 0);  orientation ( cos(yaw / 2), 0, 0, sin(yaw / 2) )
getYaw(pose)           atan2( 2 (w z + x y),  1 - 2 (y^2 + z^2) )
struct Waypoint : Pose,  struct GoalPose : Pose,  struct Path { vector of Waypoint waypoints }

pruneCollinearCells(cells)
    keep the first cell, every cell where the step direction changes, and the last cell

makeWaypoints(positions, goalOrientation)
    each waypoint faces the next ( yaw = atan2(dy, dx) );  the last takes goalOrientation

buildPath(cells, goal = none)
    retained    = pruneCollinearCells(cells)
    positions   = ( cell.position, z = 0 ) for each retained cell
    orientation = goal's, or the last stretch's heading (+x for one cell)
    return Path( makeWaypoints(positions, orientation) )

computePathLength(path)
    sum of | p_k - p_{k-1} | over the waypoints  (= the full path's length: pruning removes only straight-run middles)
```

The unpruned cells stay in the planner's `PathResult` for validation.

---

## Configuration/

```text
struct GridMapConfiguration    elevation_layer, traversability_layer, variance_layer
struct PlannerConfiguration    traversability_weight = 2.0
struct Configuration           grid_map, planner, loaded

loadConfiguration(filename)      (Yaml/YamlReader; a ROS 2 node fills the structs from its parameters instead)
    defaults;  if the file exists, take each key present in its grid_map and planner sections (user_interface is the app's)

loadGridMapMessage(filename)     (Yaml/YamlReader, yaml-cpp)
    header.frame_id, info.resolution / length_x / length_y, layers, data[ k ] (dim[0].label, data_offset, data),
    outer / inner_start_index;  none if the file or a needed field is missing
saveGridMapMessage(filename, message), writeGridMapMessage(stream, message)     (Yaml/YamlWriter)
    the message as `ros2 topic echo` prints it; numbers as getYamlNumberText (shortest round trip, .nan, .inf)
```

---

## Data flow

```text
Grid.updateFromMessage( YamlReader or a ROS message ) ──addMissingLayers, normalizeTraversabilityLayer──▶ the three layers
    │
    │   PathPlanner.solvePath(algorithm, map, start, goal)      (start / goal: isValidStart / isValidGoal)
    ▼
PathResult ── cells, OPEN, CLOSED, total_cost
    │
    └──buildPath(cells, goal)──▶ Path (Waypoint poses);  computePathLength(path)
```

Tests: `tests/TestPathPlanner.cpp` checks the map, cells and conversions, both planners, unknown and outside cells, the
failure reasons, waypoints and paths, the message round trip, the configuration and every example map.
