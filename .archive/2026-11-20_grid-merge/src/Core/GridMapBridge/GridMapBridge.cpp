#include "GridMapBridge.hpp"


namespace path_planner
{


Cell getCell( const GridMap & map, int index )
{


    // pseudo-code:
    // return Cell( index / columns, index mod columns )


    return { map.getRow( index ), map.getColumn( index ) };
}


int getIndex( const GridMap & map, const Cell & cell )
{


    // pseudo-code:
    // return cell.row * columns + cell.column


    return map.getIndex( cell.column, cell.row );
}


Eigen::Vector2d getCellPosition( const GridMap & map, const Cell & cell )
{


    // pseudo-code:
    // x = ( column - ( columns - 1 ) / 2 ) * resolution
    // y = ( ( rows - 1 ) / 2 - row ) * resolution


    double x, y;
    map.getPosition( cell.column, cell.row, x, y );


    return Eigen::Vector2d( x, y );
}


std::vector<std::string> addMissingLayers( GridMap & map, const std::vector<std::string> & layers )
{


    // pseudo-code:
    // foreach layer name not in the map:  add it with every cell NaN;  remember the name


    std::vector<std::string> added;

    for ( const std::string & layer : layers )
    {
        if ( !map.hasLayer( layer ) )
        {
            map.addLayer( layer, GridMap::getUnknownValue() );
            added.push_back( layer );
        }
    }


    return added;
}


} // namespace path_planner
