#include "Graph.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>


namespace path_planner
{


Graph::Graph( const Grid & map ) : map( map )
{
}


std::vector<Cell> Graph::getNeighbours( const Cell & current ) const
{


    // pseudo-code:
    // neighbours = empty sequence
    //
    // foreach of the eight (deltaRow, deltaColumn) offsets in a fixed order
    //     neighbour = Cell( current.row + deltaRow, current.column + deltaColumn )
    //
    //     if the move is diagonal
    //         sideA = Cell( current.row + deltaRow, current.column )
    //         sideB = Cell( current.row, current.column + deltaColumn )
    //         if either side cell is not traversable       (no cutting a corner)
    //             skip to the next offset
    //
    //     append neighbour
    //
    // return neighbours
    //
    // (whether the neighbour itself may be entered, outside / unknown / lethal / CLOSED, is the planner's check)


    static const int offsets[ 8 ][ 2 ] = { { -1, -1 }, { -1, 0 }, { -1, 1 },
                                           {  0, -1 },            {  0, 1 },
                                           {  1, -1 }, {  1, 0 }, {  1, 1 } };

    std::vector<Cell> neighbours;


    for ( const auto & offset : offsets )
    {
        int  delta_row    = offset[ 0 ];
        int  delta_column = offset[ 1 ];
        Cell neighbour    = map.getCell( current.getRow() + delta_row, current.getColumn() + delta_column );

        if ( delta_row != 0 && delta_column != 0 )
        {
            Cell side_a = map.getCell( current.getRow() + delta_row, current.getColumn() );
            Cell side_b = map.getCell( current.getRow(), current.getColumn() + delta_column );

            if ( !map.isTraversable( side_a ) || !map.isTraversable( side_b ) )
            {
                continue;
            }
        }


        neighbours.push_back( neighbour );
    }


    return neighbours;
}


double Graph::getDistance( const Cell & first, const Cell & second ) const
{


    // pseudo-code:
    // rowDifference    = abs( second.row - first.row )
    // columnDifference = abs( second.column - first.column )
    // diagonalSteps    = min( rowDifference, columnDifference )
    // straightSteps    = abs( rowDifference - columnDifference )
    // return map.getResolution() * ( sqrt( 2 ) * diagonalSteps + straightSteps )


    int row_difference    = std::abs( second.getRow() - first.getRow() );
    int column_difference = std::abs( second.getColumn() - first.getColumn() );
    int diagonal_steps    = std::min( row_difference, column_difference );
    int straight_steps    = std::abs( row_difference - column_difference );


    return map.getResolution() * ( std::sqrt( 2.0 ) * diagonal_steps + straight_steps );
}


} // namespace path_planner
