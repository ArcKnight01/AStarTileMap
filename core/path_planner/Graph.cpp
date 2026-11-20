#include "Graph.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>


namespace path_planner
{


Graph::Graph( const Grid & grid ) : grid( grid )
{
}


std::vector<Cell> Graph::get_neighbours( const Cell & current ) const
{


    // pseudo-code:
    // neighbours = empty sequence
    //
    // foreach of the eight (deltaRow, deltaColumn) offsets in a fixed order
    //     neighbour = Cell( current.row + deltaRow, current.column + deltaColumn )
    //
    //     if grid.isTraversable( neighbour ) is false
    //         skip to the next offset
    //
    //     if the move is diagonal
    //         sideA = Cell( current.row + deltaRow, current.column )
    //         sideB = Cell( current.row, current.column + deltaColumn )
    //         if either side cell is unavailable
    //             skip to the next offset
    //
    //     append neighbour
    //
    // return neighbours


    static const int offsets[ 8 ][ 2 ] = { { -1, -1 }, { -1, 0 }, { -1, 1 },
                                           {  0, -1 },            {  0, 1 },
                                           {  1, -1 }, {  1, 0 }, {  1, 1 } };

    std::vector<Cell> neighbours;


    for ( const auto & offset : offsets )
    {
        int  delta_row    = offset[ 0 ];
        int  delta_column = offset[ 1 ];
        Cell neighbour    = { current.row + delta_row, current.column + delta_column };

        if ( !grid.is_traversable( neighbour ) )
        {
            continue;
        }


        if ( delta_row != 0 && delta_column != 0 )
        {
            Cell side_a = { current.row + delta_row, current.column };
            Cell side_b = { current.row, current.column + delta_column };

            if ( !grid.is_traversable( side_a ) || !grid.is_traversable( side_b ) )
            {
                continue;
            }
        }


        neighbours.push_back( neighbour );
    }


    return neighbours;
}


double Graph::get_distance( const Cell & first, const Cell & second ) const
{


    // pseudo-code:
    // rowDifference    = abs( second.row - first.row )
    // columnDifference = abs( second.column - first.column )
    // diagonalSteps    = min( rowDifference, columnDifference )
    // straightSteps    = abs( rowDifference - columnDifference )
    // return grid.getResolution() * ( sqrt( 2 ) * diagonalSteps + straightSteps )


    int row_difference    = std::abs( second.row - first.row );
    int column_difference = std::abs( second.column - first.column );
    int diagonal_steps    = std::min( row_difference, column_difference );
    int straight_steps    = std::abs( row_difference - column_difference );


    return grid.get_resolution() * ( std::sqrt( 2.0 ) * diagonal_steps + straight_steps );
}


} // namespace path_planner
