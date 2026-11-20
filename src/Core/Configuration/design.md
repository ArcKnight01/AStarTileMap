# Design

## File Structure

```text
Configuration/
├── design.md
├── Configuration.hpp
├── GridMapConfiguration.hpp
└── PlannerConfiguration.hpp
```

- `Configuration` (struct): Configuration.hpp
- `GridMapConfiguration` (struct): GridMapConfiguration.hpp
- `PlannerConfiguration` (struct): PlannerConfiguration.hpp
- Plain data only: the app and the tests fill them from YAML (`loadConfiguration`, in ../Yaml); a ROS 2 node would fill
  them from its parameters.
