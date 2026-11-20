# .archive

Old implementations kept for reference. Nothing here is compiled (no CMakeLists.txt refers to it) and nothing in `src/`
or `tests/` may include it. Git history has every version too; this folder keeps the ones worth reading side by side
with the current code.

| Folder | What it holds | Replaced by |
|---|---|---|
| `2026-11-20_traversability-module/` | The bare-bones `Traversability` module (`normalizeTraversability`, `normalizeTraversabilityLayer`) and its `traversability` library | `GridMap::normalizeTraversabilityLayer` (the map owns the traversability contract) |
| `2026-11-20_pit-wall/` | Visualization-only terms for lethal cells: `buildPitCells` (`LethalAreas`: each connected lethal area was a "pit" or a "wall" by its elevation against its border), `Board::pitCells`, the wall / pit textures and their sprites (`assets/Textures/wall.png`, `pit.png`). `Board` is archived whole as it was with them. | Removed: lethal cells are just lethal (`GridMap::isLethal`), drawn in the lethal colour |
| `2026-11-20_unknown-start-policy/` | The Go2 start-cell policy (`allow_unknown_start`): an unknown start cell (the robot's own sensor blind spot) was accepted if its first move entered a known traversable cell. Its endpoint-check branch in `AStar` / `TraversabilityAStar`, the flag in `PathPlanner` and `PlannerConfiguration`, the YAML key, the app's placement rule, and `maps/patchy.gridmap` with its unknown start cell. | Removed for simplicity: an unknown start is always refused (`FailureReason::start_unknown`) |
| `2026-11-20_terrain-editing/` | The app's terrain editing: the *Set traversability* left-click mode, the tapered Gaussian brush (`TerrainBrush`), its presets (`TraversabilityPreset`), `ClickMode`, `BrushConfiguration` and the `user_interface.brush` YAML section, and the `Main.cpp` / `Board` code that painted, dragged and drew the brush outline. `Main.cpp` and `Board` are archived whole, as they were with the brush. | Removed: the app only views maps and places the start and end |
| `2026-11-20_grid-merge/` | `GridMap` (named layers, `(column, row)` API), `GridMapFile` (message save / load as free functions), `Grid` (the planner's traversability matrix), `Cell` (a plain `{ row, column }` struct), `GridMapBridge` (conversions between them), `Traversability` (normalize, `buildGrid`) | One `GridMap` class (`src/Core/Grid/GridMap.hpp`) and a `Cell` class that carries its centre position and resolution (`src/Core/Grid/Cell.hpp`) |

Each folder mirrors the repository's paths at the time it was archived.
