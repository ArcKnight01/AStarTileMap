# Go2 path planner structure and pseudocode

The planners share a traversability matrix, legal movement rules, and waypoint generation. **The ROS node handles frames, the rolling window, and publication.** This is a design document for implementing the package in stages.

## File tree

```text
path_planner/
├── include/path_planner/core/
│   ├── Cell.hpp
│   ├── Grid.hpp
│   ├── Graph.hpp
│   ├── PathResult.hpp
│   ├── AStar.hpp
│   ├── TraversabilityAStar.hpp
│   └── Waypoints.hpp
└── src/
    ├── core/
    │   ├── Grid.cpp
    │   ├── Graph.cpp
    │   ├── AStar.cpp
    │   ├── TraversabilityAStar.cpp
    │   └── Waypoints.cpp
    └── ros/
        ├── PathPlannerNode.hpp
        └── PathPlannerNode.cpp
```

Use `path_planner::Graph` for the implicit graph of legal grid moves. It can use the shorter name because the planner owns the namespace, the constructor takes a `Grid`, and this design needs one graph type. The core compiles independently of ROS. Follow the package's current `code_format.md` for implementation casing and formatting.

## Cell.hpp

```text
struct Cell
    signed integer row
    signed integer column

    equals(other)
        return row == other.row and column == other.column
```

A cell belongs to one snapshot. A signed coordinate allows a neighbour candidate to fall outside the grid before the bounds check.

## Grid.hpp

```text
class Grid
    private traversability matrix
    private resolution

    Grid(matrix, resolution)
    cellCount()
    getResolution()
    isInside(cell)
    getIndex(cell)
    getTraversability(cell)
    isUnknown(cell)
    isTraversable(cell)
```

## Grid.cpp

```text
Grid(matrix, resolution)
    require a nonempty rectangular matrix and a finite positive resolution
    store matrix and resolution

cellCount()
    return rows × columns

getResolution()
    return resolution

isInside(cell)
    return 0 <= cell.row < rows and 0 <= cell.column < columns

getIndex(cell)
    return cell.row × columns + cell.column

getTraversability(cell)
    return matrix(cell.row, cell.column)

isUnknown(cell)
    return isInside(cell) and getTraversability(cell) is NaN

isTraversable(cell)
    if cell is outside the grid
        return false
    score = getTraversability(cell)
    return score is finite and 0 < score <= 1
```

The proposed core contract is `NaN` for unknown, `0` for known but non-traversable, and `0 < T <= 1` for traversable. Normalize the input at the ROS boundary if the producer's validity or score convention differs. The planner reads one combined terrain score per cell. Call indexed accessors only after checking bounds.

## Graph.hpp

```text
class Graph
    private read-only reference to Grid

    Graph(grid)
    getNeighbours(current) → sequence of Cell
    getDistance(first, second) → number
```

## Graph.cpp

```text
Graph(grid)
    store the reference to grid

getNeighbours(current)
    neighbours = empty sequence

    foreach of the eight (deltaRow, deltaColumn) offsets in a fixed order
        neighbour = Cell(current.row + deltaRow, current.column + deltaColumn)

        if grid.isTraversable(neighbour) is false
            skip to the next offset

        if the move is diagonal
            sideA = Cell(current.row + deltaRow, current.column)
            sideB = Cell(current.row, current.column + deltaColumn)
            if either side cell is unavailable
                skip to the next offset

        append neighbour

    return neighbours

getDistance(first, second)
    rowDifference = abs(second.row - first.row)
    columnDifference = abs(second.column - first.column)
    diagonalSteps = min(rowDifference, columnDifference)
    straightSteps = abs(rowDifference - columnDifference)
    return grid.getResolution() × (sqrt(2) × diagonalSteps + straightSteps)
```

Both planners use the same eight-connected graph and disallow cutting a diagonal corner through an unavailable side cell. `Graph` generates neighbours on demand. Search membership is managed by the planner.

## PathResult.hpp

```text
enum PlanStatus
    found
    no_path

struct PathResult
    PlanStatus status
    vector of Cell cells
    number totalCost
```

A successful result includes both endpoints and the final `g_cost`. A valid start equal to the target returns one cell with zero cost. A failure has an empty sequence and infinite cost.

## A* costs

Let \(D(a,b)\) be octile distance in horizontal meters and \(r\) be grid resolution. For adjacent cells, \(D=r\) for an orthogonal move and \(D=r\sqrt{2}\) for a diagonal move. More generally, for absolute row and column differences \(\Delta_r,\Delta_c\),

$$
D(a,b)=r\left[\sqrt{2}\min(\Delta_r,\Delta_c)+|\Delta_r-\Delta_c|\right].
$$

| Calculation | Distance-only A* | Traversability-weighted A* |
|---|---|---|
| Start cost | $g(s)=0$ | $g(s)=0$ |
| Cost to neighbour $v$ through current cell $u$ | $g(u)+D(u,v)$ | $g(u)+D(u,v)\,[1+w_T(1-T(v))]$ |
| Heuristic for cell $v$ | $h(v)=D(v,t)$ | $h(v)=D(v,t)$ |
| Priority for cell $v$ | $f(v)=g(v)+h(v)$ | $f(v)=g(v)+h(v)$ |

Here $t$ is the target, $T(v)$ is the destination cell's score, and $w_T\ge0$ is the traversability weight. The accepted move costs at least its geometric length, so octile distance remains a consistent heuristic for both planners. With $w_T=0$, or $T=1$ everywhere traversable, the weighted formula gives the distance-only cost.

Both planner objects may retain allocated workspace across calls. Reset `OPEN` and the membership flags each call. Index workspace by `grid.getIndex(cell)`. Costs and parents are valid for the current search only. The left side of the `OR` handles a first visit without reading its previous cost. The `OPEN` list scan computes $f=g+h$ from the current values each time.

## AStar.hpp

```text
class AStar
    private reusable OPEN, membership, g_cost, h_cost, and parent buffers

    solvePath(grid, start, target) → PathResult
```

## AStar.cpp

```text
solvePath(grid, start, target)
    graph = Graph(grid)
    if start or target is outside the map, unknown, or not traversable
        return PathResult(no_path, [], infinity)

    resize workspace for grid.cellCount() if needed
    clear OPEN
    clear OPEN and CLOSED membership flags
    // Each discovered cell gets fresh costs and a parent before use.

    g_cost[start] = 0
    h_cost[start] = D(start, target)
    parent[start] = none
    add start to OPEN and mark it open

    while OPEN is not empty
        current = node in OPEN with the lowest f_cost
        if tied, choose the node with lower h_cost
        remove current from OPEN and mark it closed

        if current == target
            path = empty sequence
            cursor = target
            while cursor exists
                append cursor to path
                cursor = parent[cursor]
            reverse path
            return PathResult(found, path, g_cost[target])

        foreach neighbour in graph.getNeighbours(current)
            // Graph has skipped outside, unknown, and non-traversable cells.
            if neighbour is in CLOSED
                skip to the next neighbour

            if neighbour is not in OPEN OR
               g_cost[current] + D(current, neighbour) < g_cost[neighbour]
                set g_cost[neighbour] to
                    g_cost[current] + D(current, neighbour)
                set h_cost[neighbour] to D(neighbour, target)
                set parent[neighbour] to current

                if neighbour is not in OPEN
                    add neighbour to OPEN and mark it open

    return PathResult(no_path, [], infinity)
```

## TraversabilityAStar.hpp

```text
class TraversabilityAStar
    private traversability weight w_T
    private reusable OPEN, membership, g_cost, h_cost, and parent buffers

    TraversabilityAStar(w_T)
    solvePath(grid, start, target) → PathResult
```

## TraversabilityAStar.cpp

```text
TraversabilityAStar(weight): store finite weight w_T >= 0

solvePath(grid, start, target)
    graph = Graph(grid)
    if start or target is outside the map, unknown, or not traversable
        return PathResult(no_path, [], infinity)

    resize workspace for grid.cellCount() if needed
    clear OPEN
    clear OPEN and CLOSED membership flags
    // Each discovered cell gets fresh costs and a parent before use.

    g_cost[start] = 0
    h_cost[start] = D(start, target)
    parent[start] = none
    add start to OPEN and mark it open

    while OPEN is not empty
        current = node in OPEN with the lowest f_cost
        if tied, choose the node with lower h_cost
        remove current from OPEN and mark it closed

        if current == target
            path = empty sequence
            cursor = target
            while cursor exists
                append cursor to path
                cursor = parent[cursor]
            reverse path
            return PathResult(found, path, g_cost[target])

        foreach neighbour in graph.getNeighbours(current)
            // Graph has skipped outside, unknown, and non-traversable cells.
            if neighbour is in CLOSED
                skip to the next neighbour

            if neighbour is not in OPEN OR
               g_cost[current] + D(current, neighbour) × (1 + w_T × (1 - T(neighbour))) < g_cost[neighbour]
                set g_cost[neighbour] to
                    g_cost[current] + D(current, neighbour) × (1 + w_T × (1 - T(neighbour)))
                set h_cost[neighbour] to D(neighbour, target)
                set parent[neighbour] to current

                if neighbour is not in OPEN
                    add neighbour to OPEN and mark it open

    return PathResult(no_path, [], infinity)
```

### Start-cell policy

The two reference loops use the strict endpoint check in the supplied pseudocode. To apply the earlier Go2 start assumption when the robot's own sensor blind spot leaves its cell unknown, replace only the endpoint check in both loops with the policy below. Use the same policy to validate the first move of a published route. The terrain matrix stays unchanged.

```text
if start is outside the map
    return no_path

if start is neither traversable nor unknown
    return no_path

if target is outside the map
    return no_path

if start == target and start is unknown
    return found with [start] and cost 0

if target is unknown or not traversable
    return no_path

continue to the normal workspace initialization and OPEN seeding
// The first move must enter a known traversable cell and pass the corner rule.
```

## Waypoints.hpp

```text
struct Waypoint
    x
    y
    yaw

pruneCollinearCells(cells) → vector of Cell
makeWaypoints(positions, goalYaw) → vector of Waypoint
```

## Waypoints.cpp

```text
pruneCollinearCells(cells)
    if cell count is less than 3
        return cells

    retained = [first cell]
    foreach consecutive triple (previous, current, next) in the original cells
        incoming = (current.row - previous.row, current.column - previous.column)
        outgoing = (next.row - current.row, next.column - current.column)
        if incoming differs from outgoing
            append current to retained

    append last cell to retained
    return retained

makeWaypoints(positions, goalYaw)
    waypoints = empty vector

    foreach position with a next position
        yaw = atan2(next.y - position.y, next.x - position.x)
        append Waypoint(position.x, position.y, yaw)

    if positions is not empty
        append Waypoint(last.x, last.y, goalYaw)

    return waypoints
```

Prune on the original adjacent-cell sequence before metric conversion. Removing the middle of a straight run preserves the route. Keep the original unpruned path available for validation.

## PathPlannerNode.hpp

```text
class PathPlannerNode
    private snapshot containing Grid, index mapping, geometry, frame, timestamp
    private active goal PoseStamped and goal revision
    private TF buffer and listener
    private selected planner object
    private published route stored in metric coordinates
    private pending replan flag and map revision
    private GridMap and goal subscriptions, Path publisher, planning timer

    onGridMap(message)
    onGoal(message)
    onPlanningTimer()
    planAndPublish()
    decodeGridMap(message)
    positionToCell(snapshot, position)
    cellToPosition(snapshot, cell)
    isRemainingRouteValid(snapshot, route, robotPose)
    publishPath(frame, waypoints)

main()
    initialize ROS
    construct and spin PathPlannerNode
    shut down ROS
```

## PathPlannerNode.cpp

| Interface | Initial configuration |
|---|---|
| Map input | Configurable CuPy raw topic, initially `/elevation_mapping_node/elevation_map_raw`, type `grid_map_msgs/msg/GridMap`, layer `traversability`. |
| Goal input | Configurable `/goal_pose`, type `geometry_msgs/msg/PoseStamped`, from the RViz 2D Goal Pose tool. |
| Start pose | TF from the configured robot base frame into the snapshot frame. The estimator can supply the odometry transform. |
| Output | Configurable `/waypoints`, type `nav_msgs/msg/Path`. |

```text
decodeGridMap(message)
    decode with grid_map_ros
    reject an invalid message or a missing traversability layer
    resolve circular-buffer indices into logical matrix order
    apply the agreed validity and score convention
    return snapshot with Grid, geometry, index mapping, frame, and timestamp

positionToCell(snapshot, position)
    get the map index using snapshot geometry
    if the position is outside the map
        return no cell
    map the index into logical row and column order

cellToPosition(snapshot, cell)
    map the logical cell to its corresponding map index
    return the center of that cell using snapshot geometry

onGridMap(message)
    decoded = decodeGridMap(message)
    if decoding fails
        return
    store decoded snapshot and increment map revision
    if an active goal exists
        mark replan pending
    if a published route exists
        resolve the latest robot pose in the new snapshot frame
        if the pose is unavailable or isRemainingRouteValid fails
            publish an empty Path and clear the stored route

onGoal(message)
    store the new stamped goal and increment goal revision
    clear any existing published route with an empty Path
    mark replan pending
    request an immediate planning attempt

onPlanningTimer()
    if a replan is pending
        planAndPublish()

planAndPublish()
    if snapshot or active goal is missing, or another search is running
        return with replan pending

    capture one snapshot, goal, and both revisions
    get latest robot pose from TF in the snapshot frame
    transform the stamped goal into the snapshot frame
    if required TF is unavailable
        return with replan pending

    start = positionToCell(snapshot, robot position)
    target = positionToCell(snapshot, transformed goal position)

    if either cell is outside the snapshot
        result = PathResult(no_path, [], infinity)
    else
        result = selected planner.solvePath(snapshot.grid, start, target)

    if goal revision changed
        discard the result
        return with replan pending

    if result is no_path
        if a newer snapshot arrived
            discard this older failure and keep replan pending
        else
            publish an empty Path and clear the stored route
            clear the pending request for this snapshot
        return

    rawRoute = convert all result cells to metric positions using captured snapshot
    retained = pruneCollinearCells(result.cells)
    positions = convert retained cells to metric positions using captured snapshot
    waypoints = makeWaypoints(positions, transformed goal yaw)

    if a newer snapshot arrived
        validate rawRoute against the latest snapshot before publishing
        if invalid or validation inputs are unavailable
            discard the result and keep replan pending
            return

    publishPath(snapshot.frame, waypoints)
    store rawRoute in metric coordinates with its frame
    clear this request if no newer snapshot arrived

isRemainingRouteValid(snapshot, route, robotPose)
    identify the remaining route using the robot's progress
    include the connector from the current robot position to that route
    express it in the snapshot frame
    check all remaining segments, including cells skipped by pruning
    apply the same endpoint and diagonal rules as the selected planner
    return whether the remaining route is valid

publishPath(frame, waypoints)
    set Path header frame and publication stamp
    for each waypoint
        append PoseStamped with matching frame and stamp
        set position to (x, y, 0) and orientation from yaw
    publish Path
    // Zero poses signals the follower to clear its route.
```

Start with a configurable **2 Hz** timer for map-triggered replans and an immediate request for a new goal. TF updates supply the start for the next attempt. Keep an unknown or out-of-window goal pending for a later map update. Both search and waypoint conversion use the captured snapshot. In an asynchronous implementation, serialize publication with goal and map revision updates. If the frame changes, re-express the route before checking it, or discard it and plan again. The final waypoint position is the target cell center.

## Rolling-window example and D* Lite extension

| Fixed ground patch | A | B | C | D |
|---|---:|---:|---:|---:|
| Snapshot 1 local column | 0 | 1 | 2 | Outside |
| Snapshot 2 local column | Outside | 0 | 1 | 2 |

Patch B moves from local column 1 to 0 while keeping its physical position. A* can reuse buffer capacity across snapshots because each new search resets its state. For a future D* Lite implementation, give overlapping ground patches stable integer lattice IDs and report edge changes by those IDs. An index change alone is separate from a terrain change. Entering and leaving cells, traversability changes, and diagonal corner dependencies can all change directed edges. If the unknown-start exception is enabled, moving it also changes which outgoing edges are available.

Keep persistent goal-rooted search state in a future D* Lite planner. Share the grid and movement policy, and add directed transition-cost and predecessor queries when needed. First compare D* Lite against fresh A* on a fixed grid, then add rolling-window updates. Reset incremental state if the goal cell or lattice changes incompatibly.

## Implementation order

1. Verify matrix indexing and neighbour rules on a non-square hand-built grid.
2. Verify distance-only A* against a small route with known orthogonal and diagonal costs.
3. Verify weighted A* with $w_T=0$ against distance-only A*, then with positive weight on two competing routes.
4. Verify straight-run pruning preserves endpoints and turns.
5. Connect the ROS node and replay a window shift. Check that the same patch changes matrix index while keeping its metric position.

## References

- [AStarTileMap main search loop](https://github.com/ArcKnight01/AStarTileMap/blob/main/src/Pathfinding.cpp)
- [AStarTileMap waypoint implementation](https://github.com/ArcKnight01/AStarTileMap/blob/costmap/core/Waypoints.cpp)
- [CuPy ROS 2 raw map publisher configuration](https://github.com/leggedrobotics/elevation_mapping_cupy/blob/ros2/elevation_mapping_cupy/config/setups/menzi/base.yaml)
- [Koenig and Likhachev, D* Lite](https://publications.ri.cmu.edu/d-lite)
