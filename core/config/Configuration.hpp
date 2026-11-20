#pragma once
#include <string>


// Every parameter the core and the app read, loaded from a YAML file (config/path_planner.yaml). The defaults below are
// used for a key the file leaves out, and for every key when the file is missing.
namespace path_planner
{


// The incoming GridMap: which layers hold what, and the size of a new (blank) map.
struct GridMapConfiguration
{
    std::string elevation_layer      = "elevation";
    std::string traversability_layer = "traversability";
    std::string variance_layer       = "variance";
    int         new_map_size         = 36;  // cells per side of a new map (a loaded map keeps its own size)
    double      new_map_resolution   = 0.1; // m per cell of a new map
};


// The planners.
struct PlannerConfiguration
{
    std::string algorithm             = "traversability_a_star"; // the first algorithm chosen: a_star | traversability_a_star
    double      traversability_weight = 2.0;                     // w_T >= 0 of TraversabilityAStar
    bool        allow_unknown_start   = true;                    // the Go2 start-cell policy: accept an unknown start cell
};


// The app's traversability brush.
struct BrushConfiguration
{
    double traversability_step     = 0.05; // Up / Down change the brush value by this much
    double traversability_big_step = 0.25; // with Shift held
};


struct Configuration
{
    GridMapConfiguration grid_map;
    PlannerConfiguration planner;
    BrushConfiguration   brush;
    bool                 loaded = false; // true if the file was read
};


/**
 * Load the configuration from a YAML file.
 *
 * @param filename  The YAML file (sections grid_map, planner, brush).
 * @return          The configuration; a missing file or key keeps the default, and loaded says whether the file was read.
 * @throws YAML::Exception  If the file exists but is not valid YAML, or a value has the wrong type.
 */
Configuration load_configuration( const std::string & filename );


} // namespace path_planner
