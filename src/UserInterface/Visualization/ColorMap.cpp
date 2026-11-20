#include "ColorMap.h"
#include <algorithm>

std::vector<std::string> getColorMapNames() {
	return { "Red-yellow-green", "Viridis", "Grayscale" };
}

sf::Color blend(sf::Color a, sf::Color b, double amount) {
	amount = std::max(0.0, std::min(1.0, amount));
	return sf::Color((sf::Uint8)(a.r + (b.r - a.r) * amount), (sf::Uint8)(a.g + (b.g - a.g) * amount), (sf::Uint8)(a.b + (b.b - a.b) * amount));
}

sf::Color getColorMapColor(ColorMap colorMap, double amount) {


	// pseudo-code:
	// amount = clamp( amount, 0, 1 )
	// the colour map's stops at even spacing; blend the two stops either side of amount


	amount = std::max(0.0, std::min(1.0, amount));
	switch (colorMap) {
	case ColorMap::RedYellowGreen: {
		const sf::Color good(40, 140, 70), middle(225, 200, 60), bad(210, 60, 40);
		if (amount < 0.5) return blend(good, middle, amount * 2);
		return blend(middle, bad, (amount - 0.5) * 2);
	}
	case ColorMap::Viridis: {
		//matplotlib's viridis at 0, 1/8, ..., 1
		static const sf::Color stops[] = { sf::Color(68, 1, 84), sf::Color(72, 40, 120), sf::Color(62, 74, 137),
			sf::Color(49, 104, 142), sf::Color(38, 130, 142), sf::Color(31, 158, 137), sf::Color(53, 183, 121),
			sf::Color(109, 205, 89), sf::Color(253, 231, 37) };
		const int last = 8;
		int stop = std::min(last - 1, (int)(amount * last));
		return blend(stops[stop], stops[stop + 1], amount * last - stop);
	}
	case ColorMap::Grayscale:
		return blend(sf::Color(20, 20, 20), sf::Color(235, 235, 235), amount); //not pure black, which means unknown
	}
	return sf::Color::Black;
}

sf::Color getLethalColor(ColorMap colorMap) {
	//red-yellow-green already ends in red, so lethal is a darker red; the others have no red, so lethal is plain red
	return colorMap == ColorMap::RedYellowGreen ? sf::Color(110, 15, 20) : sf::Color(200, 35, 35);
}
