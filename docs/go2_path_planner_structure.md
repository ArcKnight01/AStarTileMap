# Go2 path planner structure

An updated copy of [`go2_path_planner_structure_old.md`](go2_path_planner_structure_old.md), matching the code as it is
now. The core (`src/Core/`) is the planner package's core; the ROS 2 node is not written yet, and the last section
suggests what it needs from the core. The overall source tree and the dependency rule are in [`design.md`](design.md);
every file's pseudocode is in [`core_structure.md`](core_structure.md).

## What changed from the original design

| Original design | Now |
|---|---|
| `Grid` (a traversability matrix) and a separate GridMap | One `Grid` class: named layers (elevation, variance, traversability), geometry, conversions, the traversability contract, and `updateFromMessage` / `buildMessage` for a ROS-free `GridMapMessage` |
| `Cell { row, column }` | `Cell` class made by the `Grid`: row, column, centre position, resolution, bounds |
| `Graph` filters the neighbours a move may enter | `Graph::getNeighbours` returns the cells around (no corner cuts); the planner skips outside, unknown, lethal and CLOSED cells, as in the pseudocode below |
| Start-cell policy (an unknown start accepted) | Removed for now: an unknown start is refused (archived in `.archive/2026-11-20_unknown-start-policy`) |
| `PlanStatus` | `PathStatus` (`PathStatus.hpp`); `PathResult` and `FailureReason` in headers of their own |
| `Waypoint { x, y, yaw }`, `makeWaypoints(positions, goalYaw)` | `Pose` (Vector3f position + quaternion), `Waypoint : Pose`, `GoalPose : Pose`, `Path` = an array of Waypoints; `buildPath(cells, goal)` |
| Parameters, map loading | `Configuration` is plain structs; YAML files are read by `src/Core/Yaml` (app and tests only) |
| "Non-traversable" | **lethal**: a known cell that is not traversable |

## File tree (the core)

```text
src/Core/
├── Grid/            Cell, Grid, GridMapMessage, GridMapArray
├── PathPlanner/     Graph, PathStatus, PathResult, FailureReason, PathPlanner (+ PathAlgorithm)
│   └── Algorithms/  AStar, TraversabilityAStar
├── Waypoints/       Pose, Waypoint, GoalPose, Path; pruneCollinearCells, makeWaypoints, buildPath, computePathLength
├── Configuration/   Configuration, GridMapConfiguration, PlannerConfiguration (plain structs)
└── Yaml/            YamlReader, YamlWriter (yaml-cpp; the app and the tests only)
```

## The traversability contract

| Value of `T` | Cell is |
|---|---|
| NaN | unknown |
| `0 < T ≤ 1` | traversable (1 ideal) |
| 0, or any other known value | lethal |
| a cell beyond the rows and columns | outside (none of the above) |

`D(a, b) = r · ( √2 · min(Δr, Δc) + |Δr − Δc| )`, the octile distance in metres. Neighbours are the eight cells around,
except a diagonal whose side cells are not both traversable (no corner cutting).

## AStar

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

## TraversabilityAStar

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

`T ≤ 1`, so a move costs at least its length and `h = D` stays consistent; with `w_T = 0` both give the same costs.
On "path has been found" the code follows `parent` from the target back to the start and returns the cells (both
endpoints included) and `g_cost` of the target; it also returns OPEN and CLOSED for the app to draw.

## Paths

```pseudocode
buildPath(cells, goal = none)
    retained    = pruneCollinearCells(cells)          keep the endpoints and every turn
    positions   = the retained cells' centres, z = 0
    orientation = goal's orientation, or the last stretch's heading
    return Path( a Waypoint per position, each facing the next; the last takes orientation )
```

A `Path` holds only the poses; keep the planner's `PathResult.cells` to validate the route later (pruning drops cells
the route still crosses).

---

## ROS 2: what the planner node will need (suggestions, not implemented)

The original design's node: a CuPy `grid_map_msgs/msg/GridMap` in (`/elevation_mapping_node/elevation_map_raw`, layer
`traversability`), an RViz `geometry_msgs/msg/PoseStamped` goal (`/goal_pose`), the start from TF (robot base frame into
the map's frame), a `nav_msgs/msg/Path` out (`/waypoints`), replanning on a 2 Hz timer, and an empty Path to tell the
follower to stop. The core is close to that already; these are the gaps and how the pieces would connect.

### What already fits

| Node needs | Core provides |
|---|---|
| Map in, without ROS in the core | `GridMapMessage` mirrors the message field by field; `Grid::updateFromMessage` reads either storage order and undoes the circular-buffer shift (start indices) |
| Parameters from ROS params | `Configuration` is plain structs with the same names as the YAML keys; the node fills them from `declare_parameter`, and does not link `yaml_io` |
| Choosing the planner | `getPathAlgorithm(key)` maps a string parameter (`a_star`, `traversability_a_star`) to `PathAlgorithm` |
| Reusing search buffers across replans | `PathPlanner` keeps both planners and their workspace between calls |
| Goal pose in, Path out | `GoalPose` and `Waypoint` are `Pose`s (Vector3f position + quaternion, like `geometry_msgs/Pose`), so goal → `GoalPose` and `Path` → `nav_msgs/Path` are field copies |
| Saying why there is no path | `FailureReason`, for a log line or a status topic |

### Gaps to close before the node

1. **The map's position in its frame.** `Grid` assumes the map is centred on (0, 0); CuPy's map is robot-centric in
   `odom`, with `info.pose.position` at its centre. Add `origin` (the centre's x, y) and `frame_id` to `Grid` (and
   `pose_position` to `GridMapMessage`), and offset `getCell`, `getCellFromPosition` by it. Without this every
   position the node converts is wrong.
2. **The snapshot's frame and stamp.** Keep `frame_id` and the stamp with the `Grid` (or the node's snapshot struct),
   so TF lookups and the published Path use the map's frame and time.
3. **The start from TF.** The node looks up `base_link` in the map's frame (`tf2_ros::Buffer::lookupTransform(map
   frame, base frame, map stamp or latest)`), takes x, y, and calls `Grid::getCellFromPosition`. Two cases the core
   should decide, not the node:
   - the robot's own cell is often **unknown** (the sensors' blind spot under the body). Right now that refuses the
     plan with `start_unknown`. Either restore the archived start-cell policy behind a parameter (an unknown start is
     accepted; the first move must enter a known traversable cell), or add a core function that picks the nearest
     traversable cell within a small radius. The policy is the simpler and more honest of the two;
   - the start may be **outside** the window (a stale or missing transform): the core already returns
     `start_outside`; the node should keep the request pending, as the original design says.
4. **The goal in another frame.** RViz goals arrive in `map`; transform the `PoseStamped` into the snapshot's frame
   first, then `getCellFromPosition` and a `GoalPose` for the final orientation. A goal outside the window or on an
   unknown cell stays pending (the core returns `goal_outside` / `goal_unknown`).
5. **One call that returns both forms.** The node wants a `Path`; validation and the app want cells. Suggest that
   `PathPlanner::solvePath` (or a wrapper) also fills `PathResult.path = buildPath( cells, goal )`, so one call gives the
   cells (validate, draw) and the poses (publish).
6. **Route validation on a new map.** The original `isRemainingRouteValid`: after each map update, check that the
   published route's remaining cells are still traversable and still pass the corner rule. Suggest a core function
   `isPathStillValid( grid, cells )` (cells re-found from the stored positions with `getCellFromPosition`, since the
   window may have shifted).
7. **Skip what the node does not draw.** `PathResult.open_cells` / `closed_cells` cost a pass over the map each plan.
   A flag (or a separate call) to fill them only for the app keeps the node's replans cheaper.
8. **Threading.** A `PathPlanner` holds its workspace, so it is not reentrant: one planner per thread (or a mutex), and
   plan on a copy of the latest `Grid` snapshot so a map callback can replace it meanwhile.

### Node outline (suggested)

```pseudocode
onGridMap(message)
    gridMapMessage = copy message fields (header.frame_id / stamp, info, layers, data[].layout, start indices)
    snapshot.grid.updateFromMessage(gridMapMessage)      (+ origin, frame, stamp once gap 1 and 2 are closed)
    snapshot.grid.normalizeTraversabilityLayer()
    if a route is published and isPathStillValid(snapshot.grid, route cells) fails
        publish an empty Path
    mark replan pending

onGoal(poseStamped)
    store it;  publish an empty Path;  request a plan now

onTimer()        (2 Hz)
    if a replan is pending
        start = TF base_link in snapshot frame  -> grid.getCellFromPosition
        goal  = goal transformed into snapshot frame -> grid.getCellFromPosition, GoalPose
        result = planner.solvePath(algorithm, grid, start, goal)
        if found:  publish nav_msgs/Path from buildPath(result.cells, goal pose);  keep result.cells
        else:      log getFailureReason(...);  keep pending if start / goal are outside or unknown
```

### Later: D* Lite

For a rolling window, give ground patches stable lattice IDs (world coordinates divided by the resolution) rather than
array indices, so the search state survives a window shift; a keyed map (`std::unordered_map` by lattice ID) fits
there, unlike the dense arrays the current A* uses. Compare D* Lite with fresh A* on a fixed map first.
