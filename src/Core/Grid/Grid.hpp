#pragma once
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include "Cell.hpp"
#include "GridMapMessage.hpp"


// The one grid type of the core: a grid of square cells with named float layers (in the style of grid_map, Fankhauser
// & Hutter), the planners' traversability contract, the conversions between positions, cell indices and Cells, and the
// grid_map_msgs/GridMap message (GridMapMessage: updateFromMessage, buildMessage). (merged from the classes GridMap and
// Grid, GridMapFile and GridMapBridge, then renamed GridMap -> Grid; the old versions are in .archive/2026-11-20_grid-merge.
// Reading and writing map files as YAML moved out to src/Core/Yaml, so the Grid knows only the message.)
//
// Geometry. rows x columns cells of side resolution (metres), centred on (0, 0):
//   x = ( column - ( columns - 1 ) / 2 ) * resolution        x grows with the column (right)
//   y = ( ( rows - 1 ) / 2 - row ) * resolution              y grows upward (toward row 0)
//   index = row * columns + column                           the position of a cell's value in every layer
//
// Traversability contract, on the traversability layer (setTraversabilityLayer; "traversability" by default):
//   NaN          unknown       (not observed)
//   0 < T <= 1   traversable   (1 is ideal)
//   0, or any other known value: lethal (known, not traversable)
// Every cell on the grid is exactly one of unknown, traversable or lethal. Outside the grid is none of them.
//
// Messages: a grid_map_msgs/msg/GridMap (ROS 2 Jazzy), as a ROS-free GridMapMessage. grid_map's storage order is
//   i = columns - 1 - column, j = row,  data[ j * columns + i ],  dim[0] = column_index (size rows)
// and the start indices undo a circular-buffer shift. Unknown values are NaN.
namespace path_planner
{


class Grid
{
public:
    /**
     * Create an empty map (0 x 0 cells, 0.1 m resolution, no layers).
     */
    Grid();


    /**
     * Create a map with no layers.
     *
     * @param rows        Number of rows (y direction).
     * @param columns     Number of columns (x direction).
     * @param resolution  Side length of a cell, in metres.
     */
    Grid( int rows, int columns, double resolution );


    // --- geometry ---------------------------------------------------------------------------------------------------


    /**
     * Get the number of rows.
     *
     * @return  Rows.
     */
    int getRowCount() const;


    /**
     * Get the number of columns.
     *
     * @return  Columns.
     */
    int getColumnCount() const;


    /**
     * Get the number of cells.
     *
     * @return  rows * columns.
     */
    int getCellCount() const;


    /**
     * Get the side length of a cell.
     *
     * @return  Resolution in metres per cell.
     */
    double getResolution() const;


    /**
     * Get the cell at a row and column, with its centre and resolution.
     *
     * @param row     Row (0 = top); may be outside the grid.
     * @param column  Column (0 = left); may be outside the grid.
     * @return        The cell; its position is the centre it has (or would have, outside the grid).
     */
    Cell getCell( int row, int column ) const;


    /**
     * Check whether a cell lies on the grid.
     *
     * @param cell  Cell, possibly outside.
     * @return      True if 0 <= row < rows and 0 <= column < columns.
     */
    bool isInside( const Cell & cell ) const;


    // --- conversions: position (m) <-> cell index <-> Cell ------------------------------------------------------------


    /**
     * Convert a cell to its index. The cell must be inside.
     *
     * @param cell  Cell on the grid.
     * @return      row * columns + column.
     */
    int getIndexFromCell( const Cell & cell ) const;


    /**
     * Convert a cell index to its cell.
     *
     * @param index  Cell index, 0 <= index < getCellCount().
     * @return       The cell ( index / columns, index mod columns ).
     */
    Cell getCellFromIndex( int index ) const;


    /**
     * Convert a cell index to the position of the cell's centre.
     *
     * @param index  Cell index, 0 <= index < getCellCount().
     * @return       ( x, y ) in metres, map frame.
     */
    Eigen::Vector2d getPositionFromIndex( int index ) const;


    /**
     * Convert a position to the index of the cell that contains it.
     *
     * @param position  ( x, y ) in metres, map frame.
     * @return          The index, or none if the position is outside the map.
     */
    std::optional<int> getIndexFromPosition( const Eigen::Vector2d & position ) const;


    /**
     * Convert a position to the cell that contains it.
     *
     * @param position  ( x, y ) in metres, map frame.
     * @return          The cell, or none if the position is outside the map.
     */
    std::optional<Cell> getCellFromPosition( const Eigen::Vector2d & position ) const;


    // --- layers -----------------------------------------------------------------------------------------------------


    /**
     * Add a layer with every cell set to a value (or reset an existing one).
     *
     * @param name   Name of the layer.
     * @param value  Initial value of every cell (NaN = unknown).
     */
    void addLayer( const std::string & name, float value = 0.f );


    /**
     * Add every listed layer the map lacks, filled as unknown (NaN), so nothing is made up.
     *
     * @param names  The layer names that must exist.
     * @return       The names of the layers that were added.
     */
    std::vector<std::string> addMissingLayers( const std::vector<std::string> & names );


    /**
     * Check whether a layer exists.
     *
     * @param name  Name of the layer.
     * @return      True if the map has the layer.
     */
    bool hasLayer( const std::string & name ) const;


    /**
     * Get a layer's values for writing.
     *
     * @param name  Name of the layer.
     * @return      The values, indexed by getIndexFromCell.
     * @throws std::out_of_range  If the layer does not exist.
     */
    std::vector<float> & getLayer( const std::string & name );


    /**
     * Get a layer's values.
     *
     * @param name  Name of the layer.
     * @return      The values, indexed by getIndexFromCell.
     * @throws std::out_of_range  If the layer does not exist.
     */
    const std::vector<float> & getLayer( const std::string & name ) const;


    /**
     * Get the names of all layers.
     *
     * @return  The names, in alphabetical order.
     */
    std::vector<std::string> getLayerNames() const;


    /**
     * Get one cell's value in a layer. The cell must be inside.
     *
     * @param name  Name of the layer.
     * @param cell  Cell on the grid.
     * @return      The value (NaN = unknown).
     */
    float getValue( const std::string & name, const Cell & cell ) const;


    /**
     * Set one cell's value in a layer. The cell must be inside.
     *
     * @param name   Name of the layer.
     * @param cell   Cell on the grid.
     * @param value  The new value (NaN = unknown).
     */
    void setValue( const std::string & name, const Cell & cell, float value );


    /**
     * Get the value that marks an unknown cell.
     *
     * @return  Quiet NaN.
     */
    static float getUnknownValue();


    /**
     * Check whether a value is unknown.
     *
     * @param value  Cell value.
     * @return       True if the value is NaN.
     */
    static bool isUnknownValue( float value );


    // --- the traversability contract (what the planners read) -------------------------------------------------------


    /**
     * Choose the layer the planners read.
     *
     * @param name  Name of the traversability layer.
     */
    void setTraversabilityLayer( const std::string & name );


    /**
     * Get the name of the layer the planners read.
     *
     * @return  Name of the traversability layer.
     */
    const std::string & getTraversabilityLayer() const;


    /**
     * Bring the traversability layer to the contract, in place: NaN stays NaN (unknown), a value <= 0 becomes 0 (lethal),
     * a value > 1 becomes 1, anything else is kept. Call it on a map from an outside producer whose scores may stray from
     * ( 0, 1 ]. (moved from the Traversability module, archived in .archive/2026-11-20_traversability-module)
     */
    void normalizeTraversabilityLayer();


    /**
     * Get a cell's traversability. The cell must be inside and the layer must exist.
     *
     * @param cell  Cell on the grid.
     * @return      T( cell ); NaN if unknown.
     */
    double getTraversability( const Cell & cell ) const;


    /**
     * Check whether a cell is on the grid and unknown.
     *
     * @param cell  Cell, possibly outside.
     * @return      True if the cell is inside and its traversability is NaN; false outside.
     */
    bool isUnknown( const Cell & cell ) const;


    /**
     * Check whether a cell can be entered.
     *
     * @param cell  Cell, possibly outside.
     * @return      True if the cell is inside and 0 < T <= 1 (finite); false outside, unknown or lethal.
     */
    bool isTraversable( const Cell & cell ) const;


    /**
     * Check whether a cell is lethal: on the grid, known, and not traversable (T = 0, or any other known value outside
     * 0 < T <= 1).
     *
     * @param cell  Cell, possibly outside.
     * @return      True if the cell is inside, not unknown and not traversable; false outside.
     */
    bool isLethal( const Cell & cell ) const;


    // --- the grid_map_msgs/GridMap message ------------------------------------------------------------------------


    /**
     * Get the index of a cell's value in a message's data (grid_map's storage order, column-major).
     *
     * @param cell  Cell on the grid.
     * @return      j * columns + i with i = columns - 1 - column, j = row.
     */
    int getMessageIndex( const Cell & cell ) const;


    /**
     * Replace this map's size, resolution and layers with an incoming grid_map message (the traversability layer's name
     * is kept). Either storage order and non-zero start indices (a circular buffer's shift) are read.
     *
     * ROS 2 (later): the node's grid_map_msgs::msg::GridMap callback copies the message into a GridMapMessage
     * (frame_id, info.resolution / length_x / length_y, layers, each data[ k ].layout.dim[0].label / data_offset /
     * data, outer / inner_start_index) and calls this. The app and the tests get the message from a YAML file instead
     * (YamlReader::loadGridMapMessage).
     *
     * @param message  The map as received.
     * @return         False if the message is malformed (no cells, or a layer with too little data); the map is then
     *                 unchanged.
     */
    bool updateFromMessage( const GridMapMessage & message );


    /**
     * Build the grid_map message of some layers (to publish, or to save with YamlWriter).
     *
     * @param names     Layers to include, in order (each must exist).
     * @param frame_id  header.frame_id, the frame the map is in.
     * @return          The message: column-major data, start indices 0, the map centred on (0, 0).
     */
    GridMapMessage buildMessage( const std::vector<std::string> & names, const std::string & frame_id = "map" ) const;


private:
    int                                        rows       = 0;
    int                                        columns    = 0;
    double                                     resolution = 0.1;
    std::map<std::string, std::vector<float>> layers;
    std::string                                traversability_layer = "traversability";
};


} // namespace path_planner
