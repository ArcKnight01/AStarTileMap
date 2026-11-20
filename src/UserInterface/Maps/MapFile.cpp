#include "MapFile.h"
#include <filesystem>
#include <fstream>
#include <utility>
#include <vector>
#include <yaml-cpp/yaml.h>
#include "YamlReader.hpp"
#include "YamlWriter.hpp"

std::string getEndpointsFilename(const std::string& filename) {


	// pseudo-code:
	// "<path>.gridmap" -> "<path>.endpoints.yaml"   (any other name: append ".endpoints.yaml")


	const std::string extension = ".gridmap";
	bool hasExtension = filename.size() > extension.size() && filename.compare(filename.size() - extension.size(), extension.size(), extension) == 0;
	std::string stem = hasExtension ? filename.substr(0, filename.size() - extension.size()) : filename;


	return stem + ".endpoints.yaml";
}

bool saveEndpoints(const std::string& filename, const path_planner::Grid& map, int startIndex, int goalIndex) {


	// pseudo-code:
	// for start and goal (if set): (x, y) = position of the cell's centre;  write  name: { x, y }


	std::ofstream file(filename);
	if (!file.is_open()) {
		return false;
	}
	file << "# start and goal of the path (not part of grid_map_msgs/GridMap): centre of the cell, metres, map frame\n";
	const std::vector<std::pair<std::string, int>> endpoints = { { "start", startIndex }, { "goal", goalIndex } };
	for (const std::pair<std::string, int>& endpoint : endpoints) {
		if (endpoint.second < 0) continue;
		Eigen::Vector2d position = map.getPositionFromIndex(endpoint.second);
		file << endpoint.first << ":\n";
		file << "  x: " << path_planner::getYamlNumberText(position.x()) << "\n";
		file << "  y: " << path_planner::getYamlNumberText(position.y()) << "\n";
	}


	return true;
}

void loadEndpoints(const std::string& filename, const path_planner::Grid& map, int& startIndex, int& goalIndex) {


	// pseudo-code:
	// for start and goal: (x, y) from the file -> the cell containing it, or -1 if missing / outside the map


	startIndex = -1;
	goalIndex   = -1;
	if (!std::filesystem::exists(filename)) {
		return;
	}
	YAML::Node file = YAML::LoadFile(filename);


	const std::vector<std::pair<std::string, int*>> endpoints = { { "start", &startIndex }, { "goal", &goalIndex } };
	for (const std::pair<std::string, int*>& endpoint : endpoints) {
		YAML::Node position = file[endpoint.first];
		if (!position || !position["x"] || !position["y"]) continue;
		std::optional<int> index = map.getIndexFromPosition(Eigen::Vector2d(position["x"].as<double>(), position["y"].as<double>()));
		if (index) {
			*endpoint.second = *index;
		}
	}
}

bool saveGridMap(const std::string& filename, const path_planner::Grid& map, int startIndex, int goalIndex) {


	// pseudo-code:
	// save the message to filename;  save the endpoints to getEndpointsFilename( filename )


	if (!path_planner::saveGridMapMessage(filename, map.buildMessage(map.getLayerNames()))) {
		return false;
	}


	return saveEndpoints(getEndpointsFilename(filename), map, startIndex, goalIndex);
}

bool loadGridMap(const std::string& filename, path_planner::Grid& map, int& startIndex, int& goalIndex) {


	// pseudo-code:
	// load the message from filename;  load the endpoints from getEndpointsFilename( filename )


	std::optional<path_planner::GridMapMessage> message = path_planner::loadGridMapMessage(filename);
	if (!message || !map.updateFromMessage(*message)) {
		return false;
	}
	loadEndpoints(getEndpointsFilename(filename), map, startIndex, goalIndex);


	return true;
}
