#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>


// One cell of a Grid: where it is in the grid (row, column), where it is in the world (its centre, in metres), and how
// big it is (the resolution). Cells are made by the map (Grid::getCell, getCellFromIndex, getCellFromPosition), so
// the position always agrees with the map's geometry.
//
//   row      0 is the top row on screen (largest y); grows downward
//   column   0 is the leftmost column (smallest x); grows to the right
//
// The row and column are signed, so a neighbour candidate can lie outside the grid before the bounds check
// (Grid::isInside); its position is still the centre it would have.
// (was: a plain struct { row, column }; the position came from Grid::getPosition( column, row ))
namespace path_planner
{


class Cell
{
public:
    /**
     * Create a cell. Use Grid::getCell instead, so the position matches the map.
     *
     * @param row         Row (0 = top, largest y); may be outside the grid.
     * @param column      Column (0 = left, smallest x); may be outside the grid.
     * @param position    Centre ( x, y ) in metres, map frame.
     * @param resolution  Side length of the cell in metres.
     */
    Cell( int row, int column, const Eigen::Vector2d & position, double resolution );


    /**
     * Get the row.
     *
     * @return  Row index (0 = top).
     */
    int getRow() const;


    /**
     * Get the column.
     *
     * @return  Column index (0 = left).
     */
    int getColumn() const;


    /**
     * Get the centre of the cell.
     *
     * @return  ( x, y ) in metres, map frame.
     */
    Eigen::Vector2d getPosition() const;


    /**
     * Get the side length of the cell.
     *
     * @return  Resolution in metres.
     */
    double getResolution() const;


    /**
     * Get the square the cell covers.
     *
     * @return  Box from centre - resolution / 2 to centre + resolution / 2 in x and y, metres.
     */
    Eigen::AlignedBox2d getBounds() const;


    /**
     * Check whether this cell and another are the same grid cell.
     *
     * @param other  The other cell.
     * @return       True if the rows and columns are equal.
     */
    bool equals( const Cell & other ) const;


private:
    int             row;
    int             column;
    Eigen::Vector2d position;
    // NOTE: every cell of a map stores the same resolution. It makes getBounds() self-contained, but it is duplicated
    // data the planners never read (they take the resolution from the Grid). Kept for now; if Cell needs to be lighter
    // (for example in the search's workspace), bounds can move to Grid::getCellBounds( cell ) and this field can go.
    double          resolution;
};


} // namespace path_planner
