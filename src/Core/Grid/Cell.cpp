#include "Cell.hpp"


namespace path_planner
{


Cell::Cell( int row, int column, const Eigen::Vector2d & position, double resolution )
{
    this->row        = row;
    this->column     = column;
    this->position   = position;
    this->resolution = resolution;
}


int Cell::getRow() const
{
    return row;
}


int Cell::getColumn() const
{
    return column;
}


Eigen::Vector2d Cell::getPosition() const
{
    return position;
}


double Cell::getResolution() const
{
    return resolution;
}


Eigen::AlignedBox2d Cell::getBounds() const
{


    // pseudo-code:
    // half = resolution / 2
    // box  = [ position - ( half, half ),  position + ( half, half ) ]


    Eigen::Vector2d half( resolution / 2.0, resolution / 2.0 );


    return Eigen::AlignedBox2d( position - half, position + half );
}


bool Cell::equals( const Cell & other ) const
{


    // pseudo-code:
    // return row == other.row and column == other.column


    return row == other.row && column == other.column;
}


} // namespace path_planner
