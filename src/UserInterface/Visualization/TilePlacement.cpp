#include "Board.h"

// Placing the start and goal by selecting a cell.
//   1. click a cell                        -> beginPlacement(): it is selected and a list appears next to it
//   2. Up / Down                           -> movePlacementChoice(): the cell previews the highlighted option
//   3. click the same cell again, or Enter -> confirmPlacement()
//   right-click, Backspace or Esc          -> cancelPlacement()
// Start and Goal are offered on every traversable cell (PathPlanner::isValidStart / isValidGoal), moving them there if
// they already exist; never on a lethal or unknown cell. Clear removes the start / goal from the cell they are on.

string Board::getPlacementName(PlacementOption option) {
	switch (option) {
	case PlacementOption::Start: return "Start";
	case PlacementOption::Goal:   return "Goal";
	case PlacementOption::Clear: return "Clear";
	}
	return "Clear";
}

string Board::getPlacementLabel(PlacementOption option) const {
	if (option == PlacementOption::Start && startExists) return "Move start";
	if (option == PlacementOption::Goal && goalExists) return "Move goal";
	return getPlacementName(option);
}

void Board::beginPlacement(int tile) {
	if (tile < 0 || tile >= map.getCellCount()) {
		cancelPlacement();
		return;
	}
	placementOptions.clear();
	//the planner's own rules, so placement and planning can't drift apart
	path_planner::Cell cell = map.getCellFromIndex(tile);
	bool validStart  = planner && planner->isValidStart(map, cell);
	bool validGoal = planner && planner->isValidGoal(map, cell);
	bool isStart = startExists && tile == startPos;
	bool isEnd = goalExists && tile == goalPos;
	//OLD: Start / Goal only while they didn't exist yet, so on a map that has both, only their own cells could be selected
	//if (!startExists && !lethal) placementOptions.push_back(PlacementOption::Start);
	//if (!goalExists && !lethal && !isStart) placementOptions.push_back(PlacementOption::Goal);
	if (validStart && !isStart && !isEnd) placementOptions.push_back(PlacementOption::Start);
	if (validGoal && !isStart && !isEnd) placementOptions.push_back(PlacementOption::Goal);
	if (isStart || isEnd) placementOptions.push_back(PlacementOption::Clear);
	if (placementOptions.empty()) {
		cancelPlacement(); //nothing can be placed on a lethal or unknown cell
		return;
	}
	isPlacing = true;
	placingTile = tile;
	placementChoice = 0;
}

void Board::movePlacementChoice(int step) {
	if (!isPlacing || placementOptions.empty()) {
		return;
	}
	int count = (int)placementOptions.size();
	placementChoice = ((placementChoice + step) % count + count) % count; //wraps around in both directions
}

void Board::confirmPlacement() {
	if (!isPlacing || placementOptions.empty()) {
		return;
	}
	switch (placementOptions[placementChoice]) {
	case PlacementOption::Start: //places it, or moves it here
		startPos = placingTile;
		startExists = true;
		break;
	case PlacementOption::Goal: //places it, or moves it here
		goalPos = placingTile;
		goalExists = true;
		break;
	case PlacementOption::Clear:
		if (startExists && placingTile == startPos) startExists = false;
		if (goalExists && placingTile == goalPos) goalExists = false;
		break;
	}
	navDirty = true;          //re-plan
	hasUnsavedChanges = true; //the start / goal changed
	cancelPlacement();
}

void Board::cancelPlacement() {
	isPlacing = false;
	placingTile = -1;
	placementOptions.clear();
	placementChoice = 0;
}
