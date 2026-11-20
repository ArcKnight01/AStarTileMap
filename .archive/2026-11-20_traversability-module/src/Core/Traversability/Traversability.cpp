#include "Traversability.hpp"
#include <cmath>


namespace path_planner
{


double normalizeTraversability( double value )
{


    // pseudo-code:
    // T = NaN       if value is NaN         (unknown)
    //     0         if value <= 0           (lethal)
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


void normalizeTraversabilityLayer( GridMap & map )
{


    // pseudo-code:
    // T( cell ) = normalizeTraversability( T( cell ) )      for every cell


    for ( float & value : map.getLayer( map.getTraversabilityLayer() ) )
    {
        value = (float)normalizeTraversability( value );
    }
}


} // namespace path_planner
