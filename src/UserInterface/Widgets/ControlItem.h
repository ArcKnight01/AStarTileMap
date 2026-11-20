#pragma once
#include <string>
#include "ControlIcon.h"

// One item of a row of the side panel's Controls list (ControlsList.h).

// One item of a row: what it is, and its text or key label.
struct ControlItem {
	ControlIcon icon;
	std::string label;
};
