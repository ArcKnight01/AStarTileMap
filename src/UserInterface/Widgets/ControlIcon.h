#pragma once

// What one item of a row is.
enum class ControlIcon {
	Text,       //label is drawn as text
	Key,        //a 20 x 20 keycap with label on it (one or two characters: "V", "S")
	WideKey,    //a 40 x 20 keycap with label on it ("Esc", "Ctrl", "Shift", "Enter", "Back")
	ArrowUp,    //the arrow keys (label unused)
	ArrowDown,
	ArrowLeft,
	ArrowRight,
	MouseLeft,  //a mouse with its left button pressed (label unused)
	MouseRight
};
