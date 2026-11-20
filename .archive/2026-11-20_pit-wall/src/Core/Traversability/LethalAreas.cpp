#include "LethalAreas.hpp"


namespace path_planner
{


std::vector<bool> buildPitCells( const GridMap & map, const std::string & elevation_layer )
{


    // pseudo-code:
    // for each connected area A of lethal cells (T = 0; 8 neighbours), found by a flood fill:
    //     B = traversable cells next to A (4 neighbours)
    //     pit( A ) = mean elevation( A ) < mean elevation( B )      (known elevations only)
    // no elevation layer, or no known elevations in A or B -> wall


    int               cell_count = map.getCellCount();
    std::vector<bool> pit_cells( cell_count, false );

    if ( !map.hasLayer( elevation_layer ) )
    {
        return pit_cells;
    }


    const std::vector<float> & elevation = map.getLayer( elevation_layer );
    auto is_lethal = [ & ]( int index ) { return map.isLethal( map.getCellFromIndex( index ) ); };
    std::vector<bool> visited( cell_count, false );


    for ( int seed = 0; seed < cell_count; seed++ )
    {
        if ( visited[ seed ] || !is_lethal( seed ) )
        {
            continue;
        }


        // flood fill the lethal area that contains seed, summing its elevation and that of the traversable cells around it
        std::vector<int> area, stack = { seed }, border_cells;
        double           area_sum = 0.0, border_sum = 0.0;
        int              area_known = 0, border_known = 0;
        visited[ seed ] = true;

        while ( !stack.empty() )
        {
            int index = stack.back();
            stack.pop_back();
            area.push_back( index );

            if ( !GridMap::isUnknownValue( elevation[ index ] ) )
            {
                area_sum += elevation[ index ];
                area_known++;
            }

            Cell cell = map.getCellFromIndex( index );

            for ( int delta_row = -1; delta_row <= 1; delta_row++ )
            {
                for ( int delta_column = -1; delta_column <= 1; delta_column++ )
                {
                    Cell neighbour_cell = map.getCell( cell.getRow() + delta_row, cell.getColumn() + delta_column );

                    if ( ( delta_row == 0 && delta_column == 0 ) || !map.isInside( neighbour_cell ) )
                    {
                        continue;
                    }

                    int neighbour = map.getIndexFromCell( neighbour_cell );

                    if ( is_lethal( neighbour ) )
                    {
                        if ( !visited[ neighbour ] )
                        {
                            visited[ neighbour ] = true;
                            stack.push_back( neighbour );
                        }
                    }
                    else if ( ( delta_row == 0 || delta_column == 0 ) && map.isTraversable( neighbour_cell ) )
                    {
                        border_cells.push_back( neighbour ); // may be counted twice; fine for a mean
                    }
                }
            }
        }

        for ( int index : border_cells )
        {
            if ( !GridMap::isUnknownValue( elevation[ index ] ) )
            {
                border_sum += elevation[ index ];
                border_known++;
            }
        }


        bool is_pit = area_known > 0 && border_known > 0 && area_sum / area_known < border_sum / border_known;

        for ( int index : area )
        {
            pit_cells[ index ] = is_pit;
        }
    }


    return pit_cells;
}


} // namespace path_planner
