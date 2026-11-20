#pragma once
// LEGACY (not built): copied unchanged from the main branch (src/NavGraph.h) for reference. It was filled by
// Board::recalculateNav() / Board::calcNeighbors() in main's src/Tile.cpp (every non-wall tile a vertex, its 8 non-wall
// neighbours its adjacency list) and searched by main's A*. Its role is now src/Core/PathPlanner/Graph (neighbours made
// on demand from the Grid, with no corner cutting). A keyed map like this one would only pay off again for stable
// lattice IDs in a rolling window (D* Lite; docs/go2_path_planner_structure.md).
// Navigation graph, merged from the iD Tech C4-Template / newProjectiles Map.h.
// Every walkable tile becomes a vertex; each vertex lists the walkable tiles
// around it (8 directions). This is the graph A* searches.
//
// Change from the original: calcNeighbors() used to store the neighbour's
// OFFSET (e.g. {-1, 0}) in `adjacent`; it now stores the neighbour's actual
// grid coordinates, so `adjacent` can be used directly as A*'s neighbour list.
#include <map>
#include <utility>
#include <vector>

typedef std::pair<unsigned int, unsigned int> gridcoord; // (x, y)

typedef struct {
	gridcoord coords;                 // this tile
	std::vector<gridcoord> adjacent;  // walkable tiles next to it
} vertex;

class NavGraph
{
	std::map<gridcoord, vertex> vertices;

public:
	void addVertex(unsigned int x, unsigned int y, vertex v) {
		vertices.insert(std::make_pair(std::make_pair(x, y), v));
	}

	// Returns false if (x, y) is not walkable (wall / off the map).
	bool getVertex(int x, int y, vertex& vert) const {
		auto found = vertices.find(std::make_pair(x, y));
		if (found != vertices.end()) {
			vert = found->second;
			return true;
		}
		return false;
	}

	void clear() { vertices.clear(); }
	size_t size() const { return vertices.size(); }
};
