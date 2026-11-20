#include "YamlWriter.hpp"
#include <charconv>
#include <cmath>
#include <fstream>


namespace path_planner
{


template <typename Number>
std::string getYamlNumberText( Number value )
{


    // pseudo-code:
    // NaN -> ".nan";  infinity -> ".inf" / "-.inf"
    // otherwise the shortest text that reads back as the same value, with a "." added if it has none
    // (YAML reads "1e-05" and "7" as a string and an integer, which a float32[] field refuses)


    if ( std::isnan( value ) ) return ".nan";
    if ( std::isinf( value ) ) return value > 0 ? ".inf" : "-.inf";

    char                 buffer[ 64 ];
    std::to_chars_result result = std::to_chars( buffer, buffer + sizeof( buffer ), value );
    std::string          text( buffer, result.ptr );

    if ( text.find( '.' ) == std::string::npos )
    {
        std::size_t exponent = text.find( 'e' );
        text.insert( exponent == std::string::npos ? text.size() : exponent, ".0" );
    }


    return text;
}


template std::string getYamlNumberText<float>( float value );
template std::string getYamlNumberText<double>( double value );


void writeGridMapMessage( std::ostream & file, const GridMapMessage & message )
{


    // pseudo-code:
    // header: stamp 0, frame_id
    // info:   resolution, length_x, length_y, pose = identity at (0, 0, 0)
    // layers: names;  basic_layers: []
    // data:   per layer, layout { column_index: rows, stride rows * columns ; row_index: columns, stride columns },
    //         data_offset, then the values, one line per grid_map matrix column
    // outer_start_index, inner_start_index


    int columns = (int)std::lround( message.length_x / message.resolution );
    int rows    = (int)std::lround( message.length_y / message.resolution );


    file << "# grid_map_msgs/msg/GridMap (ROS 2 Jazzy), " << columns << " x " << rows << " cells\n";
    file << "header:\n";
    file << "  stamp:\n";
    file << "    sec: 0\n";
    file << "    nanosec: 0\n";
    file << "  frame_id: " << message.frame_id << "\n";
    file << "info:\n";
    file << "  resolution: " << getYamlNumberText( message.resolution ) << "\n";
    file << "  length_x: " << getYamlNumberText( message.length_x ) << "\n";
    file << "  length_y: " << getYamlNumberText( message.length_y ) << "\n";
    file << "  pose:\n";
    file << "    position:\n";
    file << "      x: 0.0\n";
    file << "      y: 0.0\n";
    file << "      z: 0.0\n";
    file << "    orientation:\n";
    file << "      x: 0.0\n";
    file << "      y: 0.0\n";
    file << "      z: 0.0\n";
    file << "      w: 1.0\n";
    file << "layers:\n";

    for ( const std::string & name : message.layers )
    {
        file << "- " << name << "\n";
    }

    file << "basic_layers: []\n";
    file << "data:\n";

    for ( const GridMapArray & array : message.data )
    {
        file << "- layout:\n";
        file << "    dim:\n";
        file << "    - label: " << array.outer_label << "\n";
        file << "      size: " << rows << "\n";
        file << "      stride: " << rows * columns << "\n";
        file << "    - label: row_index\n";
        file << "      size: " << columns << "\n";
        file << "      stride: " << columns << "\n";
        file << "    data_offset: " << array.data_offset << "\n";
        file << "  data: [";

        for ( std::size_t k = 0; k < array.data.size(); k++ )
        {
            file << ( k == 0 ? "" : ( k % columns == 0 ? ",\n    " : ", " ) ) << getYamlNumberText( array.data[ k ] );
        }

        file << "]\n";
    }

    file << "outer_start_index: " << message.outer_start_index << "\n";
    file << "inner_start_index: " << message.inner_start_index << "\n";
}


bool saveGridMapMessage( const std::string & filename, const GridMapMessage & message )
{
    std::ofstream file( filename );

    if ( !file.is_open() )
    {
        return false;
    }

    writeGridMapMessage( file, message );


    return true;
}


} // namespace path_planner
