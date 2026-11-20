# User interface structure and pseudocode

The SFML app in `src/UserInterface/`: a menu, then a PLAYING screen that visualizes the elevation map and lets you set
the start and goal; it plans with the core ([`core_structure.md`](core_structure.md)) whenever they change and draws the
result. The map itself is not edited (terrain editing is archived). Everything the app reads at run time is relative to
the folder it runs in (`build/`, which links `Textures/`, `Font/`, `maps/` and `config/` back to the repository).

Naming: files, classes, structs and enums are PascalCase, one type per header; functions and methods are camelCase. The
app keeps its own style (tabs, `.h`), separate from the core's. The UI depends on Core, never the reverse
([`design.md`](design.md#dependency-rule)).

## File tree

```text
src/UserInterface/
├── Main.cpp                          screens, the event loop, the side panel, saving and leaving
├── Configuration/                    user_interface_data (no SFML)
│   └── UserInterfaceConfiguration.h / .cpp   menu defaults; loadUserInterfaceConfiguration (yaml-cpp)
├── Maps/                             user_interface_data (no SFML)
│   ├── MapFile.h / .cpp              the map file + the user's start / goal file
│   └── TerrainGenerator.h / .cpp     blank maps for new names, the elevation matrix
├── Visualization/                    the Board: visualizing the elevation map and setting the start and goal
│   ├── Board.h / .cpp                class Board: loads, plans, draws the views, the plan and the legend
│   ├── TilePlacement.cpp             Board: selecting a cell and placing the start / goal
│   ├── MapView.h / .cpp              Terrain, Elevation, Traversability, Variance
│   ├── ColorMap.h / .cpp             red-yellow-green, viridis, grayscale; the lethal colour
│   ├── PlacementOption.h             Start, Goal, Clear
│   └── PlannerLabels.h / .cpp        algorithm names, failure text            (user_interface_data, no SFML)
├── Widgets/                          reusable SFML controls, no knowledge of maps
│   ├── Button.h / .cpp, TextBox.h / .cpp, Dropdown.h / .cpp, Toggle.h / .cpp, Dialog.h / .cpp
│   ├── ControlsList.h / .cpp         the panel's rows of key / mouse sprites
│   ├── ControlItem.h                 one item of a row
│   └── ControlIcon.h                 what an item is (text, key, arrow, mouse button)
└── Legacy/
    └── Character.h / .cpp            TileMap's WASD character (not built)
```

The non-SFML pieces (`Configuration/`, `Maps/`, `PlannerLabels`) form the `user_interface_data` library, which the
tests use too.

## Screens

```text
MENU    --START / Enter--------------------------> PLAYING   (loads or creates the named map)
PLAYING --MENU / Esc-----------------------------> MENU      (asks "Save changes?" if the start / goal changed)
PLAYING --window X--------------------------------> closes    (asks the same)
MENU    --EXIT / Esc-----------------------------> closes
```

---

## Main.cpp

```text
main(argc, argv)
    configuration              = loadConfiguration("config/path_planner.yaml")              core: grid_map, planner
    userInterfaceConfiguration = loadUserInterfaceConfiguration("config/path_planner.yaml")  app: user_interface
    create the window, font, menu widgets (map name, algorithm, new map size, START, EXIT)
    create the PLAYING widgets (SAVE, MENU, dialog, toggles Open / Closed / Waypoints,
        dropdowns Algorithm / View / Colours, ControlsList)
    algorithm = getPathAlgorithm(userInterfaceConfiguration.algorithm)

    while the window is open
        // events
        foreach event
            window closed        -> leaveMap(CloseWindow) while PLAYING, else close
            window resized       -> keep the user's size, applyView()
            MENU:     dropdown, text boxes, START -> startGame(), EXIT / Esc -> close
            PLAYING:  an open dialog takes every event (handleDialogChoice)
                      panel dropdowns -> applyPanelChoices();  toggles -> board.showOpen / showSearched / showWaypoints
                      SAVE / Ctrl+S -> saveMap(Stay);  MENU / Esc -> leaveMap(Menu)
                      Up / Down -> placement choice;  Enter / Backspace / right click -> confirm / cancel placement
                      V view,  O open,  S closed,  W waypoints
                      left click on a cell -> beginPlacement(cell), or confirm on the same cell

        // update (PLAYING)
        if board.navDirty              board.replan(algorithm)

        // draw
        MENU:     the menu widgets, the algorithm list last
        PLAYING:  board.drawBoard(), the placement list beside the selected cell, the panel text (map, size,
                  dropdown labels, path length, cost, OPEN / CLOSED counts or the failure reason from
                  getFailureReasonText, waypoint count), ControlsList, the legend, buttons, toggles, dropdowns
                  (bottom first), the toast, the dialog

startGame()
    board = new Board;  board.applyConfiguration(configuration, userInterfaceConfiguration)
    carry over view, colours, toggles;  board.importBoard(name);  layoutForMap(board);  state = PLAYING

layoutForMap(board)
    cell size = the largest of 40, 20, 10, 5 px that fits the screen (else squeeze)
    window = margin + map + margin + legend column + panel + margin, at least playMinHeight tall
    place the board, the panel, layoutPanel(), SAVE and MENU at the bottom of the panel

applyPanelChoices()
    algorithm changed -> navDirty;  view, colours -> board

saveMap(then)
    example map -> dialog "Save a copy as" (a new name; an existing one needs a second click)
    else board.exportBoard(name), toast "Saved maps/<name>.gridmap", then go on to then

leaveMap(where)
    no unsaved changes -> go;  else dialog "Save changes?"  Save / Don't save / Cancel
```

---

## Configuration/

```text
struct UserInterfaceConfiguration
    algorithm = "traversability_a_star", new_map_size = 36, new_map_resolution = 0.1, loaded = false

loadUserInterfaceConfiguration(filename)
    defaults;  if the file exists, take each key present under user_interface
```

## Maps/

### MapFile.h / .cpp

```text
getEndpointsFilename("maps/x.gridmap")  ->  "maps/x.endpoints.yaml"

saveEndpoints(filename, map, start, goal)
    foreach of start, goal that is set:   name: { x, y }   map.getPositionFromIndex(index), metres, map frame

loadEndpoints(filename, map)
    YAML::LoadFile;  foreach of start, goal:  (x, y) -> map.getIndexFromPosition, or -1 if missing or outside

saveGridMap(filename, map, start, goal)    saveGridMapMessage(filename, map.buildMessage(layers)) + saveEndpoints
loadGridMap(filename, map)                 map.updateFromMessage(loadGridMapMessage(filename)) + loadEndpoints
```

### TerrainGenerator.h / .cpp

```text
buildFlatGridMap(rows, columns, resolution, layer names)
    elevation = 0, traversability = 1, variance = 0      everywhere (three independent layers)

getElevationMatrix(map, layer)
    Z(r, c) = layer( getCell(r, c) )     shape (rows, columns); the Terrain / Elevation colour range comes from it
```

---

## Visualization/

The `Board` is the visualization of, and the interaction with, the elevation map: it shows one of the three
independent layers at a time, lets you place the start and goal, plans, and draws the plan.

### Board.h

```text
class Board
    Grid map                         the three layers; the planners read it directly
    Configuration configuration         the core's sections of the YAML
    UserInterfaceConfiguration userInterfaceConfiguration   the app's section
    PathPlanner planner                 built by applyConfiguration
    start / goal (index, exists), placement state
    pathTiles, closedTiles, openTiles (for drawing), Path path (the Waypoint poses), pathCost, failureReason
    view, colorMap, showSearched, showOpen, showWaypoints
    screen geometry (origin, board size, cell size), textures
```

### Board.cpp

```text
Board(height, width, origin)
    loadSprites();  empty map

loadSprites()
    groundTexture = floorTile.png as brightness only (average pixel at GROUND_LEVEL), so a vertex colour retints it
    each light texture = the sprite's pixels that differ from the floor (start, goal, path, closed, open, waypoints)

applyConfiguration(configuration, userInterfaceConfiguration)
    keep both;  planner = PathPlanner(traversability_weight)

importBoard(name)
    name = cleanMapName(name);  map.setTraversabilityLayer(the configured name)
    loadGridMap("maps/<name>.gridmap")              (the message and the user's start / goal)
        or buildFlatGridMap(new map size, user_interface.new_map_resolution)
    map.addMissingLayers(the three layer names) -> say which were added as unknown
    a start or goal missing or outside -> say so
    updateGrid();  navDirty

exportBoard(name)
    saveGridMap("maps/<name>.gridmap", map, start, goal)

updateGrid()
    map.normalizeTraversabilityLayer();  navDirty

replan(algorithm)
    clear the path, OPEN, CLOSED, waypoints
    if both start and goal exist
        start, goal = map.getCellFromIndex(index)
        result = planner.solvePath(algorithm, map, start, goal)
        failureReason = planner.getFailureReason(...)
        path / OPEN / CLOSED cells -> map.getIndexFromCell for drawing
        if found
            path = buildPath(result.cells)        (pruned Waypoint poses; no goal pose, so the last keeps the last
                                                   stretch's heading)

getValueColor(value)
    NaN -> black;  Traversability view and lethal (T <= 0) -> the lethal colour
    amount = ( value - lowest ) / ( highest - lowest )     (Traversability: 1 - amount)
    Terrain: dark brown -> brown -> grey;  others: getColorMapColor(colorMap, amount)

drawBoard(window)
    lights per cell: OPEN (orange) < CLOSED (purple) < path (blue) or waypoints (yellow) < start (green) / goal (red),
        each only if its toggle is on; the selected cell previews the chosen option
    one quad per cell on the ground texture, coloured by getValueColor;  one vertex array per light texture
    a red frame on a refused start / goal;  highlight the selected cell and the cell under the mouse

drawLegend(window, font, area)
    a vertical bar of the view's colours (top = highest), five ticks with units, the title written upward,
    a "lethal" swatch (Traversability view) and an "unknown" swatch

getTileN(x, y), getTilePos(index)
    window pixels <-> cell index          (cell index <-> Cell is Grid's)
```

### TilePlacement.cpp

```text
beginPlacement(cell)
    options = []
    Start  if planner.isValidStart(map, cell) and it is not the start / goal
    Goal   if planner.isValidGoal(map, cell) and it is not the start / goal
    Clear  if the cell is the start or the goal
    none -> cancel;  else select the cell

movePlacementChoice(step)     wrap around the options
confirmPlacement()            place / move / clear;  navDirty;  unsaved;  cancel
cancelPlacement()             unselect
```

### MapView, ColorMap, PlacementOption, PlannerLabels

```text
enum MapView               Terrain, Elevation, Traversability, Variance;      getMapViewNames()
enum ColorMap              RedYellowGreen, Viridis, Grayscale;               getColorMapNames()
    getColorMapColor(colorMap, amount)     blend the two stops either side of amount
    getLethalColor(colorMap)               the lethal colour, set apart from the map's own colours
    blend(a, b, amount)                    linear blend, amount clamped to 0 .. 1
enum PlacementOption       Start, Goal, Clear
getPathAlgorithmNames()    [ "A*", "Traversability A*" ]           in path_planner::PathAlgorithm order
getFailureReasonText(r)    for example "start is unknown", "goal is lethal", "goal is outside the map", "no path"
```

---

## Widgets/

```text
Button      setup(font, text, centre, size);  contains(point);  draw(window, mouse)        (hover highlight)
TextBox     handleEvent: a click activates it; typed printable ASCII appends, Backspace deletes
Dropdown    handleClick(mouse)
                open:   a click on an option selects it and closes;  elsewhere closes (true only on the box)
                closed: a click on the box opens it
Toggle      handleClick flips it;  isOn(), setOn();  a track in its own colour
Dialog      open(message, buttons, centre, text input?);  handleEvent:
                Enter -> 0,  Esc -> last,  a click on button i -> i,  otherwise the text box, -1
ControlsList  draw(window, topLeft, rows): text, or a sprite at whole pixels with a key's label on it
ControlItem   struct: icon, label
ControlIcon   enum: Text, Key, WideKey, ArrowUp / Down / Left / Right, MouseLeft, MouseRight
```

## Legacy/

`Character` is TileMap's WASD character, kept for reference and not built.
