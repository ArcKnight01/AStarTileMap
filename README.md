# AStarTileMap: `refactor_pathplanning` branch

A* path planning on a **traversability grid**, the planning side of the EECE 5554 project (terrain-aware elevation mapping
and A* path planning for a Unitree Go2 on sand). This branch simplifies the `costmap` branch down to the path-planning core
described in [`go2_path_planner_structure.md`](go2_path_planner_structure.md):

```
grid_map (elevation, traversability, variance)  ─▶  Grid (traversability matrix)  ─▶  A* / Traversability A*  ─▶  cells  ─▶  waypoints
```

Traversability is **not estimated here**. The incoming grid map already carries it (for example Elevation Mapping
CuPy's `traversability` layer), and the planner reads that layer as it is. Every map has three layers:

| Layer | Meaning | Used by |
|---|---|---|
| `elevation` | height in metres, NaN unknown | the Terrain and Elevation views |
| `traversability` | **NaN unknown, 0 known but blocked, 0 < T ≤ 1 traversable** (1 ideal) | the planners, the Traversability view |
| `variance` | the elevation's variance in m², NaN unknown | the Variance view |

The core lives in **`core/`**: plain C++17 with Eigen, no SFML and no ROS. The SFML app in `src/` only loads, draws and
plans by calling `core/`. Every parameter comes from **`config/path_planner.yaml`**.

Removed on this branch, compared with `costmap`: feature estimation (slope, roughness, step), the cost map and its
inflation, the pipeline module, EXPORT (ROS 2 message files), Dijkstra's / BFS / DFS, and `tools/generate_maps`.
The tile-map version and its history (TileMap / OriginalTileMap / the iD Tech NavGraph) are on the `main` branch.

---

## Running it

### What you need
A C++17 compiler, CMake ≥ 3.16, SFML 2.5 or 2.6, Eigen 3.3+ and yaml-cpp. On Ubuntu:
```bash
sudo apt install build-essential cmake libsfml-dev libeigen3-dev libyaml-cpp-dev
```

### Quickest: `run.sh`
```bash
./run.sh
```
This builds (only what changed) and opens the **menu**. `./run.sh patchy` opens it with "patchy" already in the map name box,
and `./run.sh --clean` rebuilds from scratch first.

### Tests
```bash
cmake --build build && ctest --test-dir build --output-on-failure
```
`tests/test_path_planner.cpp` tests `core/` only (no SFML), in the design document's implementation order:
1. matrix indexing and neighbour rules on a non-square hand-built grid (bounds on every edge, the corner rule, unknown and
   out-of-contract scores);
2. distance-only A* against a route with known orthogonal and diagonal costs (including the corner rule at a gap), reuse of
   the workspace, start = target, and no path;
3. Traversability A* with `w_T = 0` against distance-only A*, then two competing routes at a high and a low weight;
4. straight-run pruning keeps the endpoints and turns, and the waypoints' headings;
5. unknown cells: the strict check against the start-cell policy, unknown targets, unknown side cells, failure reasons;
6. cells outside the map on every side, for both planners;
7. GridMap → Grid normalization, the blank map, the YAML configuration, and a path on every example map.

---

## Configuration: `config/path_planner.yaml`

Loaded by `path_planner::load_configuration()` (`core/config/Configuration.hpp`) when the app starts. A key left out keeps
its default from that header; a missing file keeps all of them (the app says so in the terminal).

| Section | Key | Default | Meaning |
|---|---|---|---|
| `grid_map` | `elevation_layer`, `traversability_layer`, `variance_layer` | `elevation`, `traversability`, `variance` | layer names in the incoming GridMap |
| | `new_map_size`, `new_map_resolution` | 36, 0.1 m | a new (blank) map: cells per side, metres per cell |
| `planner` | `algorithm` | `traversability_a_star` | the menu's first choice: `a_star` or `traversability_a_star` |
| | `traversability_weight` | 2.0 | `w_T ≥ 0`: a move into `v` costs `D · (1 + w_T · (1 − T(v)))` |
| | `allow_unknown_start` | true | the Go2 start-cell policy (below) |
| `brush` | `traversability_step`, `traversability_big_step` | 0.05, 0.25 | ↑ / ↓ (and with Shift) change the brush value |

---

## The planners (`core/path_planner/`)

Both planners share the grid, the legal moves and the heuristic, and differ only in the move cost. Let `D(a, b)` be the
octile distance in metres, `r` the resolution and `Δr, Δc` the absolute row and column differences:

```
D(a, b) = r · ( √2 · min(Δr, Δc) + |Δr − Δc| )
```

| | A* (`AStar`) | Traversability A* (`TraversabilityAStar`) |
|---|---|---|
| Start cost | `g(s) = 0` | `g(s) = 0` |
| Cost to neighbour `v` through `u` | `g(u) + D(u, v)` | `g(u) + D(u, v) · [1 + w_T (1 − T(v))]` |
| Heuristic | `h(v) = D(v, t)` | `h(v) = D(v, t)` |
| OPEN picks | lowest `f = g + h`, ties by lower `h` | same |

A move costs at least its length (`T ≤ 1`), so the octile distance stays a consistent heuristic for both. With `w_T = 0`,
or `T = 1` everywhere traversable (the dungeon), both give the same cost.

**Legal moves** (`Graph`): eight-connected; a move enters only a traversable cell; a diagonal move also needs both side
cells traversable, so a path never cuts a corner past a blocked, unknown or off-map cell.

**OPEN** is a plain list scanned for the lowest `f`, as in the `main` branch's A* (Sebastian Lague's version), and both
planners keep their buffers between calls, resetting OPEN and the membership flags each search.

**Unknown and outside.** A cell is a signed `Cell{row, column}`, so a neighbour candidate can fall outside the grid and is
rejected by `Grid::is_inside`. (On `costmap` cells were flat indices `row · columns + column`: a column past the right
edge would have wrapped into the next row, and "outside" was a `-1` sentinel.) Outside the grid is neither unknown nor
traversable. Unknown (NaN) is its own state: it is never entered, and it is never confused with blocked (`costmap` treated
NaN as lethal, so the panel could not tell them apart).

**Start-cell policy** (`allow_unknown_start`). The robot's own cell is often unknown (a sensor blind spot), so the start
may be unknown; it must not be blocked or outside, and the first move must still enter a known traversable cell and pass
the corner rule. An unknown start equal to the target returns that one cell at cost 0. The target must always be known and
traversable. With the policy off, the strict check applies: both endpoints traversable.

**Waypoints** (`core/waypoints/`): `prune_collinear_cells` drops the middles of straight runs (endpoints and turns stay),
the app converts the kept cells to metric positions, and `make_waypoints` gives each one the heading to the next; the last
takes the goal yaw (the app has none, so it keeps the last stretch's).

---

## The maps (in `maps/`)

All are 72 × 72 cells at 0.1 m per cell. They were converted once from the `costmap` branch's maps: a lethal cell
(inflation included) became `T = 0`, a walkable one `T = 1 − cost`, and `variance = roughness²`.

| Map | What it shows |
|---|---|
| **flat** | `T = 1` everywhere: the plain-distance baseline |
| **rugged** | dunes and hills; hill cores blocked, the rest `0.5 ≤ T ≤ 1`, so the two planners take different routes |
| **dungeon** | walls blocked, floor `T = 1`: both planners give the same path and cost |
| **hybrid** | a walled zone, a ridge with three rugged passes, flat ground below |
| **patchy** | rugged with **unknown** patches: a strip along the top edge (like a rolling window's edge), four blobs, and the **start cell itself** (exercises the start-cell policy) |

The menu lists every `.gridmap` in `maps/`. A new name starts a blank map (flat, `T = 1`, variance 0) of the menu's size.
The five example maps are **protected**: SAVE on one asks for a name and saves a copy (the tests read them).

### File format: `grid_map_msgs/msg/GridMap` (ROS 2 Jazzy) in YAML
- **`<name>.gridmap`** is a [`grid_map_msgs/msg/GridMap`](https://github.com/ANYbotics/grid_map/tree/jazzy/grid_map_msgs/msg)
  written as YAML in the shape `ros2 topic echo` prints it, so the file *is* the message:
  ```bash
  ros2 topic pub --once /elevation_map grid_map_msgs/msg/GridMap "$(cat maps/rugged.gridmap)"
  ```
  Storage order as `grid_map_ros` writes it: column-major, `dim[0] = column_index`, index (0, 0) at the corner with the
  largest x and y. Unknown values are `.nan`. Either storage order and non-zero start indices are accepted when reading.
- **`<name>.endpoints.yaml`** holds the start and end as world positions in metres in the `map` frame. A start or end
  outside the loaded map is dropped, and the app now says so in the terminal.

A map missing one of the three layers gets it filled as unknown when it loads (nothing is made up).

---

## Screens and controls

**MENU:** the map name, the algorithm (**A\*** or **Traversability A\***, starting on the configuration's choice), the
size of a new map (5–180 cells per side), **START** and **EXIT** (or Esc).

**PLAYING:** the map, the colour-scale legend of the current view, and the side panel: map, size, the **algorithm**,
**view**, **colours** and **left click** dropdowns (plus **traversability** and **brush** with *Set traversability*), the
**Open** / **Closed** / **Waypoints** toggles, the path (cells, metres), its cost, the OPEN and CLOSED counts, and the
controls. When there is no path, the panel says why (for example *start is not traversable*, *end is unknown*, *end is
outside the map*), and a refused start or end gets a red frame.

| Input | Effect |
|---|---|
| **Algorithm** dropdown | A\* or Traversability A\*; the path re-plans at once |
| **Left click** dropdown | **Place start / end** or **Set traversability** |
| *Set traversability:* **left click** or **drag** | Blends the traversability inside the brush box toward the chosen value with a tapered Gaussian: `T ← T + w · (value − T)` (`w` is 1 at the centre, 0 at the border; an unknown cell takes the value). The **Unknown** preset makes the inner part of the box unknown. Presets: Unknown, Blocked 0, 0.25, 0.5, 0.75, Ideal 1. **Brush**: 1, 3 × 3, 5 × 5 or 9 × 9 cells. Saved with the map. *(was "Set terrain", which painted elevation; with no feature estimation, elevation no longer changes what A\* sees, so the brush paints the layer the planners read)* |
| *Set traversability:* **↑ / ↓** | Raise / lower the brush value by 0.05 (**Shift**: 0.25), kept within 0 … 1 |
| *Place start / end:* **left click** a cell | Select it: **Start** on a traversable cell (or an unknown one, with the start-cell policy), **End** on a traversable cell, **Clear** on the start or end. Blocked cells can't be selected. |
| *Place start / end:* **↑ / ↓**, then click again or **Enter** | Choose, then place; the path re-plans |
| **Right click**, **Backspace** or **Esc** | Unselect (Esc goes back to the menu when nothing is selected) |
| **O**, or the **Open** toggle | Show / hide **OPEN** in **orange**: the frontier found but not expanded when the search stopped |
| **S**, or the **Closed** toggle | Show / hide **CLOSED** in **purple**: every cell the search expanded |
| **W**, or the **Waypoints** toggle | Draw the path as its waypoints (yellow) instead of every cell (blue) |
| **V**, or the view dropdown | **Terrain**, **Elevation**, **Traversability**, **Variance** |
| **Colours** dropdown | red-yellow-green, viridis, or grayscale |
| **SAVE**, or **Ctrl+S** | Save to `maps/<name>.gridmap` (a copy, on an example map) |
| **MENU**, or **Esc** | Back to the menu, asking *Save changes?* if there are unsaved edits |

**The views.** Terrain shows the elevation on the floor sprite (dark brown low, grey high); Elevation the same with the
colour map; Traversability `1 → 0+` with blocked cells (`T = 0`) in a darker red with their own legend swatch; Variance
`0 →` the largest on the map. Unknown cells are black in every view. Lights stay on top: green start, red end, blue path,
yellow waypoints, purple CLOSED, orange OPEN.

---

## `core/`

```
core/                        one library per module (core/CMakeLists.txt)
  grid/                      (terrain_grid)
    GridMap.h/.cpp             size, resolution, centred world coordinates, named float layers (NaN = unknown)
    GridMapFile.h/.cpp         save / load maps as grid_map_msgs/GridMap YAML (+ <name>.endpoints.yaml)
    TerrainGenerator.hpp/.cpp  the elevation layer as the terrain matrix; the blank three-layer map
  path_planner/              (path_planner)
    Cell.hpp                   signed (row, column)
    Grid.hpp/.cpp              the traversability matrix: is_inside, is_unknown, is_traversable
    Graph.hpp/.cpp             eight-connected legal moves (corner rule), octile distance D
    PathResult.hpp             found / no_path, cells, total_cost (+ OPEN and CLOSED for the app)
    AStar.hpp/.cpp             distance-only A*
    TraversabilityAStar.hpp/.cpp  traversability-weighted A*
    PathPlanner.hpp/.cpp       the app's entry point: algorithm choice, failure reasons
  traversability/            (traversability) bare bones: normalize to the contract, GridMap layer -> Grid
  waypoints/                 (terrain_waypoints) prune_collinear_cells, make_waypoints
  config/                    (planner_configuration) load_configuration from YAML (yaml-cpp)
```

The core follows [`code_format.md`](code_format.md): snake_case functions, `.hpp` headers with Doxygen blocks, and the
pseudocode of `go2_path_planner_structure.md` at the top of each body. The app in `src/` keeps its existing style.

## Adding things

| To add | Do this |
|---|---|
| **An algorithm** | Add it to `PathAlgorithm`, `get_path_algorithm_names()` and `get_path_algorithm_keys()` in `core/path_planner/PathPlanner.hpp`, give it a class like `AStar`, and call it from `PathPlanner::solve_path`. The dropdowns pick it up. |
| **A view** | Add it to `enum class MapView` and `getMapViewNames()` in `src/Tile.h`, and a case in `Board::getViewLayer()`, `Board::getViewRange()` and `Board::drawLegend()`. |
| **A parameter** | A field with its default in `core/config/Configuration.hpp`, a `load_value` line in `Configuration.cpp`, and the key in `config/path_planner.yaml`. |

### Not on this branch
- **The character** (WASD movement) is a relic of TileMap, commented out in `main.cpp` and the CMake file.
- **The ROS 2 node** (`PathPlannerNode`, rolling window, TF, D\* Lite) from `go2_path_planner_structure.md` comes after
  the core.
