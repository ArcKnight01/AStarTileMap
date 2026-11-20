#pragma once


// Whether a planner found a path (PathResult.hpp). (was PathStatus)
namespace path_planner
{


enum class PathStatus
{
    found,
    no_path
};


} // namespace path_planner
