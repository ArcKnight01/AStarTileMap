# Design

## File Structure

```text
Legacy/
├── design.md
├── Character.h / .cpp
└── NavGraph.h
```

- `Character` (class): Character.h, Character.cpp (TileMap's WASD character; not built)
- `NavGraph` (class): NavGraph.h, with `vertex` (struct) and `gridcoord` (typedef) (the main branch's search graph;
  not built; replaced by `src/Core/PathPlanner/Graph`)
