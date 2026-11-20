#include "TerrainGenerator.hpp"


namespace path_planner
{


GridMap build_flat_grid_map( int columns, int rows, double resolution,
                             const std::string & elevation_layer,
                             const std::string & traversability_layer,
                             const std::string & variance_layer )
{


    // pseudo-code:
    // map = columns x rows at resolution
    // elevation = 0,  traversability = 1,  variance = 0      everywhere


    GridMap map( columns, rows, resolution );

    map.addLayer( elevation_layer,      0.f );
    map.addLayer( traversability_layer, 1.f );
    map.addLayer( variance_layer,       0.f );


    return map;
}


Eigen::MatrixXd get_elevation_matrix( const GridMap & map, const std::string & layer )
{


    // pseudo-code:
    // Z( r, c ) = layer( c, r )      for every row r and column c


    const std::vector<float> & values = map.getLayer( layer );
    Eigen::MatrixXd            matrix( map.getRows(), map.getColumns() );

    for ( int row = 0; row < map.getRows(); row++ )
    {
        for ( int column = 0; column < map.getColumns(); column++ )
        {
            matrix( row, column ) = values[ map.getIndex( column, row ) ];
        }
    }


    return matrix;
}


} // namespace path_planner
