#pragma once


// A cell of one grid snapshot. The coordinates are signed so that a neighbour candidate can fall outside the grid
// before the bounds check (Grid::is_inside), instead of wrapping into the next row as a flat index would.
//
//   row     0 is the top row on screen (largest y); grows downward
//   column  0 is the leftmost column (smallest x); grows to the right
namespace path_planner
{


struct Cell
{
    int row;
    int column;


    /**
     * Check whether this cell and another have the same row and column.
     *
     * @param other  The other cell.
     * @return       True if row == other.row and column == other.column.
     */
    bool equals( const Cell & other ) const
    {
        return row == other.row && column == other.column;
    }
};


} // namespace path_planner
