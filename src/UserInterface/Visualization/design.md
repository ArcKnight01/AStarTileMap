# Design

## File Structure

```text
Visualization/
├── design.md
├── Board.h / .cpp
├── TilePlacement.cpp
├── MapView.h / .cpp
├── ColorMap.h / .cpp
├── PlacementOption.h
└── PlannerLabels.h / .cpp
```

### Key classes
- [`Board`](#board) : the visualization of, and the interaction with, the elevation map. It loads and saves a map,
  shows one of its three independent layers (elevation, variance, traversability) at a time, lets the user place the
  start and goal ([TilePlacement](#tileplacement)), asks the core's [`PathPlanner`](../../Core/PathPlanner/PathPlanner.hpp)
  for a plan, and draws the plan (OPEN, CLOSED, the path or its waypoints) and the legend. The map itself is not edited.
- [`MapView`](#mapview) (enum class) : which layer the board shows: Terrain, Elevation, Traversability, Variance.
- [`ColorMap`](#colormap) (enum class) : the colour scale of the data views: red-yellow-green, viridis, grayscale.
- [`PlacementOption`](#placementoption) (enum class) : what can be placed on a selected cell: Start, Goal, Clear.
- [PlannerLabels](#plannerlabels) : functions only; the words the app shows for the core's `PathAlgorithm` and
  `FailureReason`.


### Board

Files: [Board.h](Board.h), [Board.cpp](Board.cpp) (the placement functions are in [TilePlacement.cpp](#tileplacement))

Functions: [fields](#fields) · [Board (constructor)](#board-constructor) · [loadSprites](#loadsprites) ·
[applyConfiguration](#applyconfiguration) · [cleanMapName](#cleanmapname) · [importBoard](#importboard) ·
[exportBoard](#exportboard) · [getSavedMapNames](#getsavedmapnames) · [isExampleMap](#isexamplemap) ·
[updateGrid](#updategrid) · [replan](#replan) · [setScreenArea](#setscreenarea) · [updateGeometry](#updategeometry) ·
[cycleView](#cycleview) · [getViewLayer](#getviewlayer) · [getViewRange](#getviewrange) ·
[updateElevationExtent](#updateelevationextent) · [updateVarianceExtent](#updatevarianceextent) ·
[getValueColor](#getvaluecolor) · [getGroundColor](#getgroundcolor) · [drawBoard](#drawboard) ·
[drawLegend](#drawlegend) · [getTileN](#gettilen) · [getTilePos](#gettilepos)

#### fields
```pseudocode
class Board
    map                          Grid: elevation, variance, traversability; the planner reads it directly
    configuration                the core's YAML sections (layer names, w_T)
    userInterfaceConfiguration   the app's YAML section (new map resolution)
    planner                      PathPlanner( w_T ), built by applyConfiguration
    start, goal                  cell index + exists flag
    pathTiles, openTiles, closedTiles    cell indices of the last plan, for drawing
    path                         the last plan's Waypoint poses
    pathCost, failureReason, navDirty, hasUnsavedChanges
    view, colorMap, showOpen, showSearched (CLOSED), showWaypoints
    origin, boardW / boardH, tileW / tileH, textures
```
Types: [Grid](../../Core/Grid/Grid.hpp) · [Configuration](../../Core/Configuration/Configuration.hpp) ·
[UserInterfaceConfiguration](../Configuration/UserInterfaceConfiguration.h) ·
[PathPlanner](../../Core/PathPlanner/PathPlanner.hpp) · [FailureReason](../../Core/PathPlanner/FailureReason.hpp) · [Path](../../Core/Waypoints/Path.hpp) ·
[MapView](#mapview) · [ColorMap](#colormap)

#### Board (constructor)
```pseudocode
Board( height, width, origin )
    loadSprites()
```
Calls: [loadSprites](#loadsprites)

#### loadSprites
```pseudocode
loadSprites()
    groundTexture = floorTile.png as brightness only (average pixel = GROUND_LEVEL), so a vertex colour retints it
    foreach light: start (green), goal (red), path (blue), CLOSED (purple), OPEN (orange), waypoints (yellow)
        texture = the pixels where its sprite differs from the floor, the rest transparent
```

#### applyConfiguration
```pseudocode
applyConfiguration( configuration, userInterfaceConfiguration )
    keep both
    planner = PathPlanner( configuration.planner.traversability_weight )
```
Calls: [PathPlanner](../../Core/PathPlanner/PathPlanner.hpp)

#### cleanMapName
```pseudocode
cleanMapName( name )
    trim spaces;  drop a leading "maps/" and a trailing ".gridmap"
    if name is empty
        name = "flat"
    return name
```

#### importBoard
```pseudocode
importBoard( name )
    name = cleanMapName( name )
    map.setTraversabilityLayer( configured name )
    if loadGridMap( "maps/<name>.gridmap" ) succeeds         the map, and the user's start / goal
        mapIsNew = false
    else
        map = buildFlatGridMap( newMapSize, newMapSize, new map resolution, the three layer names )
        mapIsNew = true
    foreach layer added by map.addMissingLayers( the three names )
        say it is filled as unknown
    if a start or goal is missing or outside the map
        say so
    updateGeometry();  updateGrid()
    hasUnsavedChanges = false;  navDirty = true
```
Calls: [cleanMapName](#cleanmapname) · [loadGridMap](../Maps/MapFile.h) · [buildFlatGridMap](../Maps/TerrainGenerator.h) ·
[Grid::setTraversabilityLayer, addMissingLayers](../../Core/Grid/Grid.hpp) · [updateGeometry](#updategeometry) ·
[updateGrid](#updategrid)

#### exportBoard
```pseudocode
exportBoard( name )
    saveGridMap( "maps/<name>.gridmap", map, start, goal )
    hasUnsavedChanges = false
```
Calls: [saveGridMap](../Maps/MapFile.h)

#### getSavedMapNames
```pseudocode
getSavedMapNames()
    return the names of the .gridmap files in maps/, without the extension, sorted
```

#### isExampleMap
```pseudocode
isExampleMap( name )
    return name in { flat, rugged, dungeon, hybrid, patchy }          (SAVE then saves a copy instead)
```

#### updateGrid
```pseudocode
updateGrid()
    map.normalizeTraversabilityLayer()
    navDirty = true
```
Calls: [Grid::normalizeTraversabilityLayer](../../Core/Grid/Grid.hpp)

#### replan
```pseudocode
replan( algorithm )
    clear pathTiles, openTiles, closedTiles, path, pathCost;  failureReason = no_path
    if start and goal both exist
        startCell, goalCell = map.getCellFromIndex( start ), map.getCellFromIndex( goal )
        result        = planner.solvePath( algorithm, map, startCell, goalCell )
        failureReason = planner.getFailureReason( map, startCell, goalCell, result )
        pathTiles, closedTiles, openTiles = map.getIndexFromCell( each cell of result )
        if result is found
            pathCost = result.total_cost
            path     = buildPath( result.cells )      (no goal pose: the last waypoint keeps the last stretch's heading)
```
Calls: [Grid::getCellFromIndex, getIndexFromCell](../../Core/Grid/Grid.hpp) ·
[PathPlanner::solvePath, getFailureReason](../../Core/PathPlanner/PathPlanner.hpp) ·
[buildPath](../../Core/Waypoints/Waypoints.hpp)

#### setScreenArea
```pseudocode
setScreenArea( width, height, origin )
    boardW, boardH, origin = width, height, origin
    updateGeometry()
```
Calls: [updateGeometry](#updategeometry)

#### updateGeometry
```pseudocode
updateGeometry()
    tileW = boardW / columns
    tileH = boardH / rows
```

#### cycleView
```pseudocode
cycleView()
    view = the next MapView, wrapping around
```
Uses: [MapView](#mapview)

#### getViewLayer
```pseudocode
getViewLayer()
    Terrain, Elevation  -> the elevation layer
    Traversability      -> the traversability layer
    Variance            -> the variance layer
```

#### getViewRange
```pseudocode
getViewRange()
    Terrain, Elevation:  lowest, highest = -elevationExtent, +elevationExtent
    Traversability:      lowest, highest = 0, 1
    Variance:            lowest, highest = 0, varianceExtent
```
Uses: [updateElevationExtent](#updateelevationextent) · [updateVarianceExtent](#updatevarianceextent)

#### updateElevationExtent
```pseudocode
updateElevationExtent()
    Z = getElevationMatrix( map, elevation layer )
    elevationExtent = max( 0.01, max |Z| over the known cells )
```
Calls: [getElevationMatrix](../Maps/TerrainGenerator.h)

#### updateVarianceExtent
```pseudocode
updateVarianceExtent()
    varianceExtent = max( 0.0001, the largest known variance )
```

#### getValueColor
```pseudocode
getValueColor( value )
    if value is NaN                                  return black (unknown)
    if view is Traversability and value <= 0         return getLethalColor( colorMap )
    lowest, highest = getViewRange()
    amount = ( value - lowest ) / ( highest - lowest )
    if view is Traversability                        amount = 1 - amount          (1 is the good end)
    if view is Terrain                               return dark brown (low) -> brown (0 m) -> grey (high) at amount
    return getColorMapColor( colorMap, amount )
```
Calls: [getLethalColor](#getlethalcolor) · [getViewRange](#getviewrange) · [blend](#blend) ·
[getColorMapColor](#getcolormapcolor)

#### getGroundColor
```pseudocode
getGroundColor( index )
    return getValueColor( the view layer's value at index, or NaN if the map has no such layer )
```
Calls: [getViewLayer](#getviewlayer) · [getValueColor](#getvaluecolor)

#### drawBoard
```pseudocode
drawBoard( window )
    draw the outline of the board
    updateElevationExtent();  updateVarianceExtent()

    lights = none for every cell;  later ones win:
        OPEN cells          if showOpen
        CLOSED cells        if showSearched
        the path's cells, or the cells its waypoints fall in if showWaypoints
        start, goal
    the selected cell previews the highlighted placement option

    foreach cell
        a quad on the ground texture, coloured getGroundColor( cell ) scaled by 255 / GROUND_LEVEL
        a quad on its light's texture, if it has a light
    draw the ground, then each light layer

    frame a start / goal the planner refused (failureReason) in red
    highlight the selected cell and the cell under the mouse
```
Calls: [updateElevationExtent](#updateelevationextent) · [updateVarianceExtent](#updatevarianceextent) ·
[getGroundColor](#getgroundcolor) · [getTilePos](#gettilepos) ·
[Grid::getIndexFromPosition](../../Core/Grid/Grid.hpp) (waypoint cells)

#### drawLegend
```pseudocode
drawLegend( window, font, area )
    lowest, highest = getViewRange()
    a vertical bar of 96 strips, top = highest, each coloured getValueColor( value at the strip )
    five ticks ( highest .. lowest ), labelled, the unit on the top one
    the view's title written upward beside the bar
    Traversability view: a "lethal" swatch above the bar
    every view: an "unknown" (black) swatch below the bar
```
Calls: [getViewRange](#getviewrange) · [getValueColor](#getvaluecolor) · [getLethalColor](#getlethalcolor)

#### getTileN
```pseudocode
getTileN( x, y )
    if ( x, y ) is outside the board        return -1
    column = ( x - origin.x ) / tileW;  row = ( y - origin.y ) / tileH
    return map.getIndexFromCell( map.getCell( row, column ) )
```
Calls: [Grid::getCell, getIndexFromCell](../../Core/Grid/Grid.hpp)

#### getTilePos
```pseudocode
getTilePos( index )
    cell = map.getCellFromIndex( index )
    return origin + ( cell.column * tileW, cell.row * tileH )          top-left corner, window pixels
```
Calls: [Grid::getCellFromIndex](../../Core/Grid/Grid.hpp)


### TilePlacement

Files: [TilePlacement.cpp](TilePlacement.cpp) (methods of [Board](#board), declared in [Board.h](Board.h))

Functions: [beginPlacement](#beginplacement) · [movePlacementChoice](#moveplacementchoice) ·
[confirmPlacement](#confirmplacement) · [cancelPlacement](#cancelplacement) · [getPlacementName](#getplacementname) ·
[getPlacementLabel](#getplacementlabel)

#### beginPlacement
```pseudocode
beginPlacement( tile )
    if tile is outside the map
        cancelPlacement();  return
    cell    = map.getCellFromIndex( tile )
    options = []
    if planner.isValidStart( map, cell ) and tile is neither the start nor the goal     add Start
    if planner.isValidGoal( map, cell )  and tile is neither the start nor the goal     add Goal
    if tile is the start or the goal                                                    add Clear
    if options is empty                                    (a lethal or unknown cell)
        cancelPlacement();  return
    isPlacing = true;  placingTile = tile;  placementChoice = 0
```
Calls: [cancelPlacement](#cancelplacement) · [Grid::getCellFromIndex](../../Core/Grid/Grid.hpp) ·
[PathPlanner::isValidStart, isValidGoal](../../Core/PathPlanner/PathPlanner.hpp) · Uses: [PlacementOption](#placementoption)

#### movePlacementChoice
```pseudocode
movePlacementChoice( step )
    placementChoice = ( placementChoice + step ) mod option count          (wraps in both directions)
```

#### confirmPlacement
```pseudocode
confirmPlacement()
    Start:  start = placingTile          (places it, or moves it here)
    Goal:   goal  = placingTile
    Clear:  remove the start / goal on placingTile
    navDirty = true;  hasUnsavedChanges = true
    cancelPlacement()
```
Calls: [cancelPlacement](#cancelplacement) · Next: [replan](#replan) (Main.cpp calls it when navDirty is set)

#### cancelPlacement
```pseudocode
cancelPlacement()
    isPlacing = false;  placingTile = -1;  options = [];  placementChoice = 0
```

#### getPlacementName
```pseudocode
getPlacementName( option )
    return "Start", "Goal" or "Clear"
```

#### getPlacementLabel
```pseudocode
getPlacementLabel( option )
    if option is Start and the start exists       return "Move start"
    if option is Goal and the goal exists         return "Move goal"
    return getPlacementName( option )
```
Calls: [getPlacementName](#getplacementname)


### MapView

Files: [MapView.h](MapView.h), [MapView.cpp](MapView.cpp)

Functions: [enum MapView](#enum-mapview) · [getMapViewNames](#getmapviewnames)

#### enum MapView
```pseudocode
enum MapView  { Terrain, Elevation, Traversability, Variance }
```

#### getMapViewNames
```pseudocode
getMapViewNames()
    return [ "Terrain", "Elevation", "Traversability", "Variance" ]          (in MapView order)
```


### ColorMap

Files: [ColorMap.h](ColorMap.h), [ColorMap.cpp](ColorMap.cpp)

Functions: [enum ColorMap](#enum-colormap) · [getColorMapNames](#getcolormapnames) · [blend](#blend) ·
[getColorMapColor](#getcolormapcolor) · [getLethalColor](#getlethalcolor)

#### enum ColorMap
```pseudocode
enum ColorMap  { RedYellowGreen, Viridis, Grayscale }
```

#### getColorMapNames
```pseudocode
getColorMapNames()
    return [ "Red-yellow-green", "Viridis", "Grayscale" ]                    (in ColorMap order)
```

#### blend
```pseudocode
blend( a, b, amount )
    amount = clamp( amount, 0, 1 )
    return a + ( b - a ) * amount            (per channel)
```

#### getColorMapColor
```pseudocode
getColorMapColor( colorMap, amount )
    amount = clamp( amount, 0, 1 )
    RedYellowGreen:  green -> yellow ( at 0.5 ) -> red
    Viridis:         blend the two of matplotlib's nine stops either side of amount
    Grayscale:       near-black -> near-white            (pure black is kept for unknown)
```
Calls: [blend](#blend)

#### getLethalColor
```pseudocode
getLethalColor( colorMap )
    RedYellowGreen:  a darker red            (the scale already ends in red)
    otherwise:       plain red
```


### PlacementOption

Files: [PlacementOption.h](PlacementOption.h)

Functions: [enum PlacementOption](#enum-placementoption)

#### enum PlacementOption
```pseudocode
enum PlacementOption  { Start, Goal, Clear }          (Clear removes the start / goal from the selected cell)
```
Used by: [beginPlacement](#beginplacement) · [confirmPlacement](#confirmplacement) ·
[getPlacementLabel](#getplacementlabel)


### PlannerLabels

Files: [PlannerLabels.h](PlannerLabels.h), [PlannerLabels.cpp](PlannerLabels.cpp)

Functions: [getPathAlgorithmNames](#getpathalgorithmnames) · [getFailureReasonText](#getfailurereasontext)

#### getPathAlgorithmNames
```pseudocode
getPathAlgorithmNames()
    return [ "A*", "Traversability A*" ]                                     (in path_planner::PathAlgorithm order)
```
Uses: [PathAlgorithm](../../Core/PathPlanner/PathPlanner.hpp)

#### getFailureReasonText
```pseudocode
getFailureReasonText( reason )
    none          -> "path found"
    start_outside -> "start is outside the map"
    start_unknown -> "start is unknown"
    start_lethal  -> "start is lethal"
    goal_outside  -> "goal is outside the map"
    goal_unknown  -> "goal is unknown"
    goal_lethal   -> "goal is lethal"
    no_path       -> "no path"
```
Uses: [FailureReason](../../Core/PathPlanner/FailureReason.hpp)
