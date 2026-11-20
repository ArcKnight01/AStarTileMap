#include "Traversability.hpp"
#include <cmath>


namespace path_planner
{


double normalize_traversability( double value )
{


    // pseudo-code:
    // T = NaN       if value is NaN         (unknown)
    //     0         if value <= 0           (blocked)
    //     1         if value > 1
    //     value     otherwise


    if ( std::isnan( value ) )
    {
        return value;
    }

    if ( value <= 0.0 )
    {
        return 0.0;
    }

    if ( value > 1.0 )
    {
        return 1.0;
    }


    return value;
}


Eigen::MatrixXd get_traversability_matrix( const GridMap & map, const std::string & layer )
{


    // pseudo-code:
    // T( r, c ) = normalize( layer( c, r ) )      for every row r and column c


    const std::vector<float> & values = map.getLayer( layer );
    Eigen::MatrixXd            matrix( map.getRows(), map.getColumns() );

    for ( int row = 0; row < map.getRows(); row++ )
    {
        for ( int column = 0; column < map.getColumns(); column++ )
        {
            matrix( row, column ) = normalize_traversability( values[ map.getIndex( column, row ) ] );
        }
    }


    return matrix;
}


Grid build_grid( const GridMap & map, const std::string & layer )
{


    // pseudo-code:
    // return Grid( get_traversability_matrix( map, layer ), map resolution )


    Eigen::MatrixXd matrix = get_traversability_matrix( map, layer );


    return Grid( matrix, map.getResolution() );
}


} // namespace path_planner
