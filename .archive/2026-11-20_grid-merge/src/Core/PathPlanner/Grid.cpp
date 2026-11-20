#include "Grid.hpp"
#include <cmath>
#include <stdexcept>


namespace path_planner
{


Grid::Grid( const Eigen::MatrixXd & matrix, double resolution )
{


    // pseudo-code:
    // require a nonempty rectangular matrix and a finite positive resolution
    // store matrix and resolution
    // (an Eigen matrix is always rectangular, so only emptiness is checked)


    if ( matrix.rows() == 0 || matrix.cols() == 0 )
    {
        throw std::invalid_argument( "Grid: the traversability matrix is empty" );
    }

    if ( !std::isfinite( resolution ) || resolution <= 0.0 )
    {
        throw std::invalid_argument( "Grid: the resolution must be finite and positive" );
    }


    this->matrix     = matrix;
    this->resolution = resolution;
}


int Grid::getCellCount() const
{


    // pseudo-code:
    // return rows * columns


    return (int)( matrix.rows() * matrix.cols() );
}


int Grid::getRowCount() const
{
    return (int)matrix.rows();
}


int Grid::getColumnCount() const
{
    return (int)matrix.cols();
}


double Grid::getResolution() const
{
    return resolution;
}


bool Grid::isInside( const Cell & cell ) const
{


    // pseudo-code:
    // return 0 <= cell.row < rows and 0 <= cell.column < columns


    return 0 <= cell.row    && cell.row    < matrix.rows()
        && 0 <= cell.column && cell.column < matrix.cols();
}


int Grid::getIndex( const Cell & cell ) const
{


    // pseudo-code:
    // return cell.row * columns + cell.column


    return cell.row * (int)matrix.cols() + cell.column;
}


double Grid::getTraversability( const Cell & cell ) const
{


    // pseudo-code:
    // return matrix( cell.row, cell.column )


    return matrix( cell.row, cell.column );
}


bool Grid::isUnknown( const Cell & cell ) const
{


    // pseudo-code:
    // return isInside( cell ) and getTraversability( cell ) is NaN


    return isInside( cell ) && std::isnan( getTraversability( cell ) );
}


bool Grid::isTraversable( const Cell & cell ) const
{


    // pseudo-code:
    // if cell is outside the grid
    //     return false
    // score = getTraversability( cell )
    // return score is finite and 0 < score <= 1


    if ( !isInside( cell ) )
    {
        return false;
    }


    double score = getTraversability( cell );


    return std::isfinite( score ) && 0.0 < score && score <= 1.0;
}


} // namespace path_planner
