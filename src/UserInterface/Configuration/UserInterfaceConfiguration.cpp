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
	// if the file exists: for every key present under user_interface, take the file's value


	UserInterfaceConfiguration configuration;
	if (!std::filesystem::exists(filename)) {
		return configuration;
	}


	YAML::Node section = YAML::LoadFile(filename)["user_interface"];
	loadValue(section, "algorithm",               configuration.algorithm);
	loadValue(section, "new_map_size",            configuration.new_map_size);
	loadValue(section, "new_map_resolution",      configuration.new_map_resolution);
	configuration.loaded = true;


	return configuration;
}
