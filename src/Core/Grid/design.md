# Design

## File Structure

```text
Grid/
├── design.md
├── Cell.hpp / .cpp
├── Grid.hpp / .cpp
├── GridMapMessage.hpp
└── GridMapArray.hpp
```

- `Cell` (class): Cell.hpp, Cell.cpp
- `Grid` (class): Grid.hpp, Grid.cpp (`updateFromMessage` takes an incoming map; `buildMessage` gives one back)
- `GridMapMessage` (struct): GridMapMessage.hpp (a grid_map_msgs/GridMap without ROS)
- `GridMapArray` (struct): GridMapArray.hpp (one layer's data in a GridMapMessage)
