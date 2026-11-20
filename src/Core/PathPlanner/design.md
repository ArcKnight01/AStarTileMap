# Design

## File Structure

```text
PathPlanner/
├── design.md
├── Graph.hpp / .cpp
├── PathStatus.hpp
├── PathResult.hpp
├── FailureReason.hpp
├── PathPlanner.hpp / .cpp
└── Algorithms/
    ├── design.md
    ├── AStar.hpp / .cpp
    └── TraversabilityAStar.hpp / .cpp
```

- `Graph` (class): Graph.hpp, Graph.cpp
- `PathStatus` (enum class): PathStatus.hpp
- `PathResult` (struct): PathResult.hpp
- `FailureReason` (enum class): FailureReason.hpp
- `PathPlanner` (class): PathPlanner.hpp, PathPlanner.cpp
- `PathAlgorithm` (enum class): PathPlanner.hpp, PathPlanner.cpp (with the functions `getPathAlgorithmKeys`, `getPathAlgorithm`)
- Algorithms/: see Algorithms/design.md
