#include "YamlReader.hpp"
#include <filesystem>
#include <yaml-cpp/yaml.h>


namespace path_planner
{


/**
 * Read one value if the YAML node has it.
 *
 * @param node   A YAML mapping (may be undefined).
 * @param key    The key to read.
 * @param value  Set to the value if the key exists; left as it is otherwise.
 */
template <typename Value>
static void loadValue( const YAML::Node & node, const std::string & key, Value & value )
{
    if ( node && node[ key ] )
    {
        value = node[ key ].as<Value>();
    }
}


Configuration loadConfiguration( const std::string & filename )
{


    // pseudo-code:
    // configuration = defaults
    // if the file exists: for every key present in its grid_map and planner sections, configuration.section.key = it


    Configuration configuration;

    if ( !std::filesystem::exists( filename ) )
    {
        return configuration;
    }


    YAML::Node file     = YAML::LoadFile( filename );
    YAML::Node grid_map = file[ "grid_map" ];
    YAML::Node planner  = file[ "planner" ];

    loadValue( grid_map, "elevation_layer",       configuration.grid_map.elevation_layer );
    loadValue( grid_map, "traversability_layer",  configuration.grid_map.traversability_layer );
    loadValue( grid_map, "variance_layer",        configuration.grid_map.variance_layer );
    loadValue( planner,  "traversability_weight", configuration.planner.traversability_weight );

    configuration.loaded = true;


    return configuration;
}


std::optional<GridMapMessage> loadGridMapMessage( const std::string & filename )
{


    // pseudo-code:
    // file = YAML::LoadFile( filename )
    // message.frame_id   = header.frame_id
    // message.resolution, length_x, length_y = info.resolution, info.length_x, info.length_y
    // message.layers     = layers
    // foreach data[ k ]:  outer_label = layout.dim[ 0 ].label,  data_offset = layout.data_offset,  data = data
    // outer / inner_start_index if present (0 otherwise)
    // none if a needed field is missing or the file cannot be read


    if ( !std::filesystem::exists( filename ) )
    {
        return std::nullopt;
    }

    try
    {
        YAML::Node file = YAML::LoadFile( filename );
        YAML::Node info = file[ "info" ];

        if ( !info || !info[ "resolution" ] || !info[ "length_x" ] || !info[ "length_y" ] || !file[ "layers" ] || !file[ "data" ] )
        {
            return std::nullopt;
        }


        GridMapMessage message;
        loadValue( file[ "header" ], "frame_id", message.frame_id );
        message.resolution = info[ "resolution" ].as<double>();
        message.length_x   = info[ "length_x" ].as<double>();
        message.length_y   = info[ "length_y" ].as<double>();
        message.layers     = file[ "layers" ].as<std::vector<std::string>>();

        for ( const YAML::Node & entry : file[ "data" ] )
        {
            GridMapArray array;
            YAML::Node   layout = entry[ "layout" ];

            if ( layout && layout[ "dim" ] && layout[ "dim" ].size() > 0 )
            {
                loadValue( layout[ "dim" ][ 0 ], "label", array.outer_label );
            }

            loadValue( layout, "data_offset", array.data_offset );
            array.data = entry[ "data" ].as<std::vector<float>>(); // yaml-cpp reads .nan / .inf
            message.data.push_back( array );
        }

        loadValue( file, "outer_start_index", message.outer_start_index );
        loadValue( file, "inner_start_index", message.inner_start_index );


        return message;
    }
    catch ( const YAML::Exception & )
    {
        return std::nullopt;
    }
}


} // namespace path_planner
