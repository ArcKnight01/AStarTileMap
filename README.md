<h1 align="center">AStarTileMap — refactor_pathplanning</h1>

<p align="center">
  <a href="https://isocpp.org/"><img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17"></a>
  <a href="https://cmake.org/"><img src="https://img.shields.io/badge/CMake-3.16%2B-064F8C" alt="CMake 3.16+"></a>
  <a href="https://www.sfml-dev.org/"><img src="https://img.shields.io/badge/SFML-2.5%2B-8CC445" alt="SFML 2.5+"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-blue" alt="MIT"></a>
</p>

**Key Dependencies:** [CMake](https://cmake.org/) · [SFML](https://www.sfml-dev.org/) · [Eigen](https://eigen.tuxfamily.org/) · [yaml-cpp](https://github.com/jbeder/yaml-cpp)

**Documentation:** [Design](docs/design.md) · [Core](docs/core_structure.md) · [User interface](docs/user_interface_structure.md) · [Project portfolio](https://www.aidanrc.com/tilemap-sfml-project/)

A separate C++ terrain-map path-planning core and SFML visualizer, comparing A* and traversability-weighted A*.

## Table of Contents

- [Description](#description)
- [Software Architecture](#software-architecture)
- [Dependencies](#dependencies)
- [Quick Start](#quick-start)
- [Installation](#installation)
- [Build](#build)
- [Usage](#usage)
- [Configuration](#configuration)
- [Tests](#tests)
- [Implementation Status](#implementation-status)
- [Authors and Contributors](#authors-and-contributors)
- [References](#references)
- [License](#license)
- [Related Repositories](#related-repositories)

## Description

A* path planning on an **elevation map** with a traversability layer, the planning side of the EECE 5554 project
(terrain-aware elevation mapping and A* path planning for a Unitree Go2 on sand). This branch is the path-planning core
described in [`docs/go2_path_planner_structure.md`](docs/go2_path_planner_structure.md), plus an SFML app that
visualizes the map and lets you set the start and goal:

```
elevation map (elevation, variance, traversability)  ─▶  A* / Traversability A*  ─▶  cells  ─▶  Path (waypoint poses)
```

The map carries three **separate, independent** layers; none is derived from another, and traversability is not
estimated here (it arrives with the map, for example Elevation Mapping CuPy's):

| Layer | Meaning | Used by |
|---|---|---|
| `elevation` | height in metres, NaN unknown | the Terrain and Elevation views |
| `variance` | the elevation's variance in m², NaN unknown | the Variance view |
| `traversability` | **NaN unknown, 0 < T ≤ 1 traversable, any other known value lethal** | the planners, the Traversability view |

The overall design (the source tree, both algorithms, and the rule that the UI may depend on Core but never the
reverse) is [`docs/design.md`](docs/design.md). Every file, with its pseudocode, is in
[`docs/core_structure.md`](docs/core_structure.md) and [`docs/user_interface_structure.md`](docs/user_interface_structure.md).
Old implementations are kept in [`.archive/`](.archive/README.md).

<p align="center"><img src="docs/images/astar-current-dungeon.png" alt="Refactored terrain-map visualizer: dungeon example (existing portfolio screenshot)." width="760"></p>

*Refactored terrain-map visualizer: dungeon example (existing portfolio screenshot).*

## Software Architecture

- **Language:** C++17.
- **Key Libraries:** SFML for the GUI; Eigen and yaml-cpp for the core and configuration.
- **Runtime Orchestration:** [Main.cpp](src/UserInterface/Main.cpp) coordinates the SFML app.

### Key Modules

- [Core](src/Core/) — map representation, planners and waypoint construction.
- [UserInterface](src/UserInterface/) — visualization, user input and map files.

### Data Flow

```mermaid
flowchart LR
    MAP["Grid-map layers"] --> CORE["Core planner"] --> PATH["Cell path and waypoints"] --> UI["SFML visualization"]
```

### The planners


Both share the map, the legal moves and the heuristic, and differ only in the move cost (`D` is the octile distance in
metres; the full loops are in [`docs/design.md`](docs/design.md#the-two-algorithms)):

| | A* (`AStar`) | Traversability A* (`TraversabilityAStar`) |
|---|---|---|
| Cost to neighbour `v` through `u` | `g(u) + D(u, v)` | `g(u) + D(u, v) · [1 + w_T (1 − T(v))]` |
| Heuristic | `h(v) = D(v, goal)` | the same |
| OPEN picks | lowest `f = g + h` | the same |

- **Legal moves:** eight-connected; a move enters only a traversable cell; a diagonal also needs both side cells
  traversable, so a path never cuts a corner past a lethal, unknown or off-map cell.
- **Start and goal** must be traversable. An unknown start is refused (the earlier start-cell policy is archived).
- **Cells** come from the map (`Grid::getCell`) and carry their row, column, centre, resolution and bounds; the map
  converts between positions, cell indices and cells. A cell outside the map is representable and simply rejected.
- **Paths** (`src/Core/Waypoints/`): `buildPath(cells, goal)` prunes the middles of straight runs and returns a `Path`,
  an array of `Waypoint` poses (position + orientation), each facing the next; the last takes the `GoalPose`'s
  orientation, or keeps the last stretch's heading. `computePathLength(path)` gives its length.

## Dependencies

A C++17 compiler, CMake ≥ 3.16, SFML 2.5 or 2.6, Eigen 3.3+ and yaml-cpp. On Ubuntu:
```bash
sudo apt install build-essential cmake libsfml-dev libeigen3-dev libyaml-cpp-dev
```

## Quick Start

```bash
./run.sh
```
This builds (only what changed) and opens the **menu**. `./run.sh patchy` opens it with "patchy" already in the map name
box, and `./run.sh --clean` rebuilds from scratch first.

## Installation

From a development directory, clone the documented branch and install the prerequisites listed under [Dependencies](#dependencies).

```bash
git clone --branch refactor_pathplanning https://github.com/ArcKnight01/AStarTileMap.git
cd AStarTileMap
```

## Build

[run.sh](run.sh) configures and builds the executable in `build/` before launching. The same build can be invoked from the repository root with:

```bash
cmake -S . -B build
cmake --build build
```

## Usage

### The maps (in `maps/`)


All are 72 × 72 cells at 0.1 m per cell, converted once from the `costmap` branch's maps.

| Map | What it shows |
|---|---|
| **flat** | `T = 1` everywhere: the plain-distance baseline |
| **rugged** | dunes and hills; hill cores lethal, the rest `0.5 ≤ T ≤ 1`, so the two planners take different routes |
| **dungeon** | walls lethal, floor `T = 1`: both planners give the same path and cost |
| **hybrid** | a walled zone, a ridge with three rugged passes, flat ground below |
| **patchy** | rugged with **unknown** patches (a strip along the top edge, like a rolling window's edge, and four blobs) |

The menu lists every `.gridmap` in `maps/`; a new name starts a blank map (flat, `T = 1`, variance 0). The five example
maps are **protected**: SAVE on one asks for a name and saves a copy (the tests read them).

**File format.** `<name>.gridmap` is a [`grid_map_msgs/msg/GridMap`](https://github.com/ANYbotics/grid_map/tree/jazzy/grid_map_msgs/msg)
(ROS 2 Jazzy) written as YAML in the shape `ros2 topic echo` prints it, so the file *is* the message
(`ros2 topic pub --once /elevation_map grid_map_msgs/msg/GridMap "$(cat maps/rugged.gridmap)"`); unknown values are
`.nan`. `<name>.endpoints.yaml` holds the start and goal the user placed, as world positions in metres. A map missing
one of the three layers gets it filled as unknown when it loads.

---


### Screens and controls


**MENU:** the map name, the algorithm, the size of a new map (5–180 cells per side), **START** and **EXIT** (or Esc).

**PLAYING:** the map, the colour-scale legend of the current view, and the side panel: map, size, the **algorithm**,
**view** and **colours** dropdowns, the **Open** / **Closed** / **Waypoints** toggles, the path (cells, metres), its
cost, the OPEN and CLOSED counts, the waypoint count, and the controls. When there is no path, the panel says why (for
example *start is unknown*, *goal is lethal*, *goal is outside the map*), and a refused start or goal gets a red frame.

| Input | Effect |
|---|---|
| **Left click** a cell | Select it: **Start** / **Goal** on a traversable cell (**Move start** / **Move goal** when they exist), **Clear** on the start or goal |
| **↑ / ↓**, then click again or **Enter** | Choose, then place; the path re-plans |
| **Right click**, **Backspace** or **Esc** | Unselect (Esc goes back to the menu when nothing is selected) |
| **Algorithm** dropdown | A\* or Traversability A\*; the path re-plans at once |
| **V**, or the view dropdown | **Terrain**, **Elevation**, **Traversability**, **Variance** |
| **Colours** dropdown | red-yellow-green, viridis, or grayscale |
| **O** / **S** / **W**, or the toggles | Show / hide **OPEN** (orange), **CLOSED** (purple), and the path as **waypoints** (yellow) instead of every cell (blue) |
| **SAVE**, or **Ctrl+S** | Save to `maps/<name>.gridmap` (a copy, on an example map) |
| **MENU**, or **Esc** | Back to the menu, asking *Save changes?* if the start or goal changed |

**The views** show one layer at a time. Terrain draws the elevation on the floor sprite (dark brown low, grey high);
Elevation the same with the colour map; Traversability `1 → 0+` with lethal cells in a darker red and their own legend
swatch; Variance `0 →` the largest on the map. Unknown cells are black in every view. The map itself is not edited
(terrain editing is archived).


<p align="center"><img src="docs/images/astar-rugged-distance.png" alt="Distance-only A* on the rugged traversability map (existing portfolio screenshot)." width="760"></p>

*Distance-only A* on the rugged traversability map (existing portfolio screenshot).*

<p align="center"><img src="docs/images/astar-rugged-weighted.png" alt="Traversability-weighted A* on the same map (existing portfolio screenshot)." width="760"></p>

*Traversability-weighted A* on the same map (existing portfolio screenshot).*


### `run.sh` — arguments

| Argument | Default | Description |
|---|---|---|
| `--clean` | Off | Rebuild from scratch before launching. |
| Positional map name | Empty | Prefill the map name in the menu. |

## Configuration

One file, three sections. The core loads `grid_map` and `planner` (`path_planner::loadConfiguration`, in `src/Core/Yaml`; a
ROS 2 node would fill the same structs from its parameters); the app loads
`user_interface` (`loadUserInterfaceConfiguration`). A key left out keeps its default; a missing file keeps all of them.

| Section | Key | Default | Meaning |
|---|---|---|---|
| `grid_map` | `elevation_layer`, `traversability_layer`, `variance_layer` | `elevation`, `traversability`, `variance` | layer names in the incoming map |
| `planner` | `traversability_weight` | 2.0 | `w_T ≥ 0`: a move into `v` costs `D · (1 + w_T · (1 − T(v)))` |
| `user_interface` | `algorithm` | `traversability_a_star` | the menu's first choice: `a_star` or `traversability_a_star` |
| | `new_map_size`, `new_map_resolution` | 36, 0.1 m | a map the menu creates: cells per side, metres per cell |

## Tests

```bash
cmake --build build && ctest --test-dir build --output-on-failure
```
`tests/TestPathPlanner.cpp` checks the core (no SFML), in the design document's implementation order: the map, cells,
conversions and neighbour rules on a non-square map; distance-only A* against hand-computed costs (including the
corner rule at a gap); Traversability A* at zero, high and low weights; pruning, waypoint poses and paths; unknown and
outside cells and every failure reason; the message round trip; the configuration; and a path on every example map.

## Implementation Status

### Not on this branch

- **Terrain editing**, the **start-cell policy**, and the **pit / wall** drawing: archived in `.archive/`.
- **The character** (WASD movement): a relic of TileMap in `src/UserInterface/Legacy/`, not built.
- **The ROS 2 node** (`PathPlannerNode`, rolling window, TF, D\* Lite) from the design doc comes after the core.

## Authors and Contributors

Aidan Carrier — project author.

## References

[ROS 2 GridMap message reference](https://github.com/ANYbotics/grid_map/tree/jazzy/grid_map_msgs/msg) · [Core design](docs/design.md).

## License

[MIT License](LICENSE).

## Related Repositories

[Main branch](https://github.com/ArcKnight01/AStarTileMap/tree/main) — earlier tile-map graph-search visualizer.
