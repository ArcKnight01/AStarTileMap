#include "Grid.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>


namespace path_planner
{


// --- geometry ---------------------------------------------------------------------------------------------------------


Grid::Grid() : Grid( 0, 0, 0.1 )
{
}


Grid::Grid( int rows, int columns, double resolution )
{
    this->rows       = rows;
    this->columns    = columns;
    this->resolution = resolution;
}


int Grid::getRowCount() const
{
    return rows;
}


int Grid::getColumnCount() const
{
    return columns;
}


int Grid::getCellCount() const
{


    // pseudo-code:
    // return rows * columns


    return rows * columns;
}


double Grid::getResolution() const
{
    return resolution;
}


Cell Grid::getCell( int row, int column ) const
{


    // pseudo-code:
    // x = ( column - ( columns - 1 ) / 2 ) * resolution
    // y = ( ( rows - 1 ) / 2 - row ) * resolution
    // return Cell( row, column, ( x, y ), resolution )


    double x = ( column - ( columns - 1 ) / 2.0 ) * resolution;
    double y = ( ( rows - 1 ) / 2.0 - row ) * resolution;


    return Cell( row, column, Eigen::Vector2d( x, y ), resolution );
}


bool Grid::isInside( const Cell & cell ) const
{


    // pseudo-code:
    // return 0 <= row < rows and 0 <= column < columns


    return 0 <= cell.getRow()    && cell.getRow()    < rows
        && 0 <= cell.getColumn() && cell.getColumn() < columns;
}


// --- conversions ------------------------------------------------------------------------------------------------------


int Grid::getIndexFromCell( const Cell & cell ) const
{


    // pseudo-code:
    // return row * columns + column


    return cell.getRow() * columns + cell.getColumn();
}


Cell Grid::getCellFromIndex( int index ) const
{


    // pseudo-code:
    // return getCell( index / columns, index mod columns )


    return getCell( index / columns, index % columns );
}


Eigen::Vector2d Grid::getPositionFromIndex( int index ) const
{


    // pseudo-code:
    // return getCellFromIndex( index ).position


    return getCellFromIndex( index ).getPosition();
}


std::optional<int> Grid::getIndexFromPosition( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // cell = getCellFromPosition( position );  return its index, or none outside


    std::optional<Cell> cell = getCellFromPosition( position );

    if ( !cell )
    {
        return std::nullopt;
    }


    return getIndexFromCell( *cell );
}


std::optional<Cell> Grid::getCellFromPosition( const Eigen::Vector2d & position ) const
{


    // pseudo-code:
    // column = floor( x / resolution + columns / 2 )
    // row    = floor( rows / 2 - y / resolution )
    // return getCell( row, column ) if it is inside, else none


    int  column = (int)std::floor( position.x() / resolution + columns / 2.0 );
    int  row    = (int)std::floor( rows / 2.0 - position.y() / resolution );
    Cell cell   = getCell( row, column );

    if ( !isInside( cell ) )
    {
        return std::nullopt;
    }


    return cell;
}


// --- layers -----------------------------------------------------------------------------------------------------------


void Grid::addLayer( const std::string & name, float value )
{
    layers[ name ] = std::vector<float>( getCellCount(), value );
}


std::vector<std::string> Grid::addMissingLayers( const std::vector<std::string> & names )
{


    // pseudo-code:
    // foreach name not in the map:  add it with every cell NaN;  remember the name


    std::vector<std::string> added;

    for ( const std::string & name : names )
    {
        if ( !hasLayer( name ) )
        {
            addLayer( name, getUnknownValue() );
            added.push_back( name );
        }
    }


    return added;
}


bool Grid::hasLayer( const std::string & name ) const
{
    return layers.count( name ) > 0;
}


std::vector<float> & Grid::getLayer( const std::string & name )
{
    auto found = layers.find( name );

    if ( found == layers.end() )
    {
        throw std::out_of_range( "Grid has no layer \"" + name + "\"" );
    }


    return found->second;
}


const std::vector<float> & Grid::getLayer( const std::string & name ) const
{
    auto found = layers.find( name );

    if ( found == layers.end() )
    {
        throw std::out_of_range( "Grid has no layer \"" + name + "\"" );
    }


    return found->second;
}


std::vector<std::string> Grid::getLayerNames() const
{
    std::vector<std::string> names;

    for ( const auto & layer : layers )
    {
        names.push_back( layer.first );
    }


    return names;
}


float Grid::getValue( const std::string & name, const Cell & cell ) const
{
    return getLayer( name )[ getIndexFromCell( cell ) ];
}


void Grid::setValue( const std::string & name, const Cell & cell, float value )
{
    getLayer( name )[ getIndexFromCell( cell ) ] = value;
}


float Grid::getUnknownValue()
{
    return std::numeric_limits<float>::quiet_NaN();
}


bool Grid::isUnknownValue( float value )
{
    return std::isnan( value );
}


// --- the traversability contract --------------------------------------------------------------------------------------


void Grid::setTraversabilityLayer( const std::string & name )
{
    traversability_layer = name;
}


const std::string & Grid::getTraversabilityLayer() const
{
    return traversability_layer;
}


void Grid::normalizeTraversabilityLayer()
{


    // pseudo-code:
    // foreach value T of the traversability layer
    //     T = NaN     if T is NaN        (unknown)
    //         0       if T <= 0          (lethal)
    //         1       if T > 1
    //         T       otherwise


    for ( float & value : getLayer( traversability_layer ) )
    {
        if ( std::isnan( value ) )
        {
            continue;
        }

        value = std::min( 1.f, std::max( 0.f, value ) );
    }
}


double Grid::getTraversability( const Cell & cell ) const
{


    // pseudo-code:
    // return traversability_layer( cell )


    return getValue( traversability_layer, cell );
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


bool Grid::isLethal( const Cell & cell ) const
{


    // pseudo-code:
    // return isInside( cell ) and not isUnknown( cell ) and not isTraversable( cell )


    return isInside( cell ) && !isUnknown( cell ) && !isTraversable( cell );
}


// --- the grid_map_msgs/GridMap message -----------------------------------------------------------------------------


int Grid::getMessageIndex( const Cell & cell ) const
{


    // pseudo-code:
    // i = columns - 1 - column      (grid_map's index i grows toward -x, from the largest x)
    // j = row                       (j grows toward -y, from the largest y = our row 0)
    // index = j * columns + i       (column-major: one matrix column of length columns after another)


    return cell.getRow() * columns + ( columns - 1 - cell.getColumn() );
}


bool Grid::updateFromMessage( const GridMapMessage & message )
{


    // pseudo-code:
    // columns = round( length_x / resolution ),  rows = round( length_y / resolution )
    // foreach layer k, foreach j < rows, i < columns:
    //     ( s_i, s_j ) = ( ( i + outer_start ) mod columns, ( j + inner_start ) mod rows )     undo a circular buffer
    //     column-major: value = data[ offset + s_j * columns + s_i ];  row-major: data[ offset + s_i * rows + s_j ]
    //     layer( row = j, column = columns - 1 - i ) = value
    //
    // ROS 2 (later): called from the node's grid_map_msgs::msg::GridMap subscription, after copying the message into
    // a GridMapMessage (see Grid.hpp).


    int loaded_columns = (int)std::lround( message.length_x / message.resolution );
    int loaded_rows    = (int)std::lround( message.length_y / message.resolution );

    if ( loaded_columns <= 0 || loaded_rows <= 0 || message.data.size() < message.layers.size() )
    {
        return false;
    }


    Grid loaded( loaded_rows, loaded_columns, message.resolution );
    loaded.setTraversabilityLayer( traversability_layer );

    for ( std::size_t k = 0; k < message.layers.size(); k++ )
    {
        const GridMapArray & array        = message.data[ k ];
        bool                 column_major = array.outer_label == "column_index"; // grid_map_ros: dim[0] names the outer index

        if ( (int)array.data.size() < array.data_offset + loaded_columns * loaded_rows )
        {
            return false;
        }

        loaded.addLayer( message.layers[ k ] );
        std::vector<float> & layer = loaded.getLayer( message.layers[ k ] );

        for ( int j = 0; j < loaded_rows; j++ )
        {
            for ( int i = 0; i < loaded_columns; i++ )
            {
                int storage_i = ( i + message.outer_start_index ) % loaded_columns;
                int storage_j = ( j + message.inner_start_index ) % loaded_rows;
                int index     = array.data_offset + ( column_major ? storage_j * loaded_columns + storage_i : storage_i * loaded_rows + storage_j );
                layer[ loaded.getIndexFromCell( loaded.getCell( j, loaded_columns - 1 - i ) ) ] = array.data[ index ];
            }
        }
    }

    *this = loaded;


    return true;
}


GridMapMessage Grid::buildMessage( const std::vector<std::string> & names, const std::string & frame_id ) const
{


    // pseudo-code:
    // info: resolution, length_x = columns * resolution, length_y = rows * resolution
    // per layer: column-major data, data[ getMessageIndex( cell ) ] = layer( cell );  start indices 0


    GridMapMessage message;
    message.frame_id   = frame_id;
    message.resolution = resolution;
    message.length_x   = columns * resolution;
    message.length_y   = rows * resolution;
    message.layers     = names;

    for ( const std::string & name : names )
    {
        GridMapArray array;
        array.data.resize( getCellCount() );

        for ( int index = 0; index < getCellCount(); index++ )
        {
            array.data[ getMessageIndex( getCellFromIndex( index ) ) ] = getLayer( name )[ index ];
        }

        message.data.push_back( array );
    }


    return message;
}


} // namespace path_planner
