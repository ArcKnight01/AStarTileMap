#pragma once
#include <Eigen/Dense>
#include "Cell.hpp"


// The traversability matrix the planners read, with its resolution.
//
// Core contract for one cell's score T:
//   NaN          unknown (not observed)
//   0            known, not traversable
//   0 < T <= 1   traversable (1 is ideal)
// Anything else (negative, above 1, infinite) is not traversable. Normalize the input before building a Grid if the
// producer's convention differs (Traversability.hpp, normalize_traversability).
//
// Outside the grid is neither unknown nor traversable: is_unknown and is_traversable both return false there. Call
// get_index and get_traversability only after is_inside.
namespace path_planner
{


class Grid
{
public:
    /**
     * Create a grid from a traversability matrix.
     *
     * @param matrix      Traversability, shape (rows, columns); NaN unknown, 0 blocked, (0, 1] traversable.
     * @param resolution  Side length of a cell, in metres; finite and positive.
     * @throws std::invalid_argument  If the matrix is empty or the resolution is not finite and positive.
     */
    Grid( const Eigen::MatrixXd & matrix, double resolution );


    /**
     * Get the number of cells.
     *
     * @return  rows * columns.
     */
    int get_cell_count() const;


    /**
     * Get the number of rows.
     *
     * @return  Rows of the matrix.
     */
    int get_row_count() const;


    /**
     * Get the number of columns.
     *
     * @return  Columns of the matrix.
     */
    int get_column_count() const;


    /**
     * Get the side length of a cell.
     *
     * @return  Resolution in metres per cell.
     */
    double get_resolution() const;


    /**
     * Check whether a cell lies on the grid.
     *
     * @param cell  Cell (row, column), possibly outside.
     * @return      True if 0 <= row < rows and 0 <= column < columns.
     */
    bool is_inside( const Cell & cell ) const;


    /**
     * Get the flat index of a cell, for workspace buffers. The cell must be inside.
     *
     * @param cell  Cell on the grid.
     * @return      row * columns + column.
     */
    int get_index( const Cell & cell ) const;


    /**
     * Get the traversability score of a cell. The cell must be inside.
     *
     * @param cell  Cell on the grid.
     * @return      T( cell ); NaN if unknown.
     */
    double get_traversability( const Cell & cell ) const;


    /**
     * Check whether a cell is on the grid and unknown.
     *
     * @param cell  Cell (row, column), possibly outside.
     * @return      True if the cell is inside and its score is NaN; false outside.
     */
    bool is_unknown( const Cell & cell ) const;


    /**
     * Check whether a cell can be entered.
     *
     * @param cell  Cell (row, column), possibly outside.
     * @return      True if the cell is inside and 0 < T <= 1 (finite); false outside, unknown or blocked.
     */
    bool is_traversable( const Cell & cell ) const;


private:
    Eigen::MatrixXd matrix;
    double          resolution;
};


} // namespace path_planner
