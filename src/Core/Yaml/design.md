# Design

## File Structure

```text
Yaml/
├── design.md
├── YamlReader.hpp / .cpp
└── YamlWriter.hpp / .cpp
```

- YamlReader.hpp, YamlReader.cpp: functions only, no class (`loadConfiguration`, `loadGridMapMessage`; yaml-cpp)
- YamlWriter.hpp, YamlWriter.cpp: functions only, no class (`saveGridMapMessage`, `writeGridMapMessage`, `getYamlNumberText`)
- The app's and the tests' front end only: a ROS 2 node takes the configuration from parameters and the map from a
  grid_map_msgs subscription, and does not link this library (`yaml_io`).
