#include "UserInterfaceConfiguration.h"
#include <filesystem>
#include <yaml-cpp/yaml.h>

/**
 * Read one value if the YAML node has it.
 *
 * @param node   A YAML mapping (may be undefined).
 * @param key    The key to read.
 * @param value  Set to the value if the key exists; left as it is otherwise.
 */
template <typename Value>
static void loadValue(const YAML::Node& node, const std::string& key, Value& value) {
	if (node && node[key]) {
		value = node[key].as<Value>();
	}
}

UserInterfaceConfiguration loadUserInterfaceConfiguration(const std::string& filename) {


	// pseudo-code:
	// configuration = defaults
	// if the file exists: for every key present under user_interface (and user_interface.brush), take the file's value


	UserInterfaceConfiguration configuration;
	if (!std::filesystem::exists(filename)) {
		return configuration;
	}


	YAML::Node section = YAML::LoadFile(filename)["user_interface"];
	YAML::Node brush   = section ? section["brush"] : YAML::Node();
	loadValue(section, "algorithm",               configuration.algorithm);
	loadValue(section, "new_map_size",            configuration.new_map_size);
	loadValue(section, "new_map_resolution",      configuration.new_map_resolution);
	loadValue(brush,   "traversability_step",     configuration.brush.traversability_step);
	loadValue(brush,   "traversability_big_step", configuration.brush.traversability_big_step);
	configuration.loaded = true;


	return configuration;
}
