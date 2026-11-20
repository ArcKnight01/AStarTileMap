#pragma once
#include <SFML/Graphics/Color.hpp>
#include <string>
#include <vector>

// The colour scale of the data views (the panel's "Colours" dropdown). Position 0 is the good / low end, 1 the bad / high end.
enum class ColorMap {
	RedYellowGreen, //green -> yellow -> red (ColorBrewer's RdYlGn, reversed; "traffic light")
	Viridis,        //dark purple -> blue -> green -> yellow (perceptually uniform, readable with colour blindness)
	Grayscale       //black -> white
};
/**
 * Get the name of every colour map, in ColorMap order (as shown in the dropdown).
 *
 * @return  One name per ColorMap value.
 */
std::vector<std::string> getColorMapNames();
/**
 * Get the colour at a position on a colour map.
 *
 * @param colorMap  The colour map.
 * @param amount    Position on the scale, 0 .. 1 (clamped).
 * @return          The colour.
 */
sf::Color getColorMapColor(ColorMap colorMap, double amount);
/**
 * Get the colour for lethal cells (T = 0) in the Traversability view, set apart from the colour map's own colours.
 *
 * @param colorMap  The colour map.
 * @return          The lethal colour.
 */
sf::Color getLethalColor(ColorMap colorMap);
/**
 * Linear blend between two colours (amount 0 -> a, 1 -> b).
 *
 * @param a       Colour at amount 0.
 * @param b       Colour at amount 1.
 * @param amount  Blend fraction, clamped to 0 .. 1.
 * @return        The blended colour.
 */
sf::Color blend(sf::Color a, sf::Color b, double amount);
