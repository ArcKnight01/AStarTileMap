#include "Configuration.hpp"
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
    // if the file exists: for every section and key present, configuration.section.key = file.section.key


    Configuration configuration;

    if ( !std::filesystem::exists( filename ) )
    {
        return configuration;
    }


    YAML::Node file     = YAML::LoadFile( filename );
    YAML::Node grid_map = file[ "grid_map" ];
    YAML::Node planner  = file[ "planner" ];

    loadValue( grid_map, "elevation_layer",         configuration.grid_map.elevation_layer );
    loadValue( grid_map, "traversability_layer",    configuration.grid_map.traversability_layer );
    loadValue( grid_map, "variance_layer",          configuration.grid_map.variance_layer );

    loadValue( planner,  "traversability_weight",   configuration.planner.traversability_weight );
    loadValue( planner,  "allow_unknown_start",     configuration.planner.allow_unknown_start );


    configuration.loaded = true;


    return configuration;
}


} // namespace path_planner
