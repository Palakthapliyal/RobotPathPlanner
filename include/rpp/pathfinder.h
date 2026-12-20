#pragma once

#include <memory>
#include <vector>

#include "rpp/grid.h"
#include "rpp/types.h"

namespace rpp {

// Movement costs are kept as integers (x10) to avoid floating point drift:
// a straight step over an empty cell costs 10, a diagonal step costs 14
// (~10 * sqrt(2)). Terrain multiplies these (mud = x5). Reported path costs
// are divided by 10 again so "1 step on empty ground" == 1.0.
constexpr int kStraightCost = 10;
constexpr int kDiagonalCost = 14;

struct Neighbor {
    Position pos;
    int cost;  // scaled cost of moving into pos
};

// Fills `out` with the walkable neighbours of `from` and returns how many.
// Diagonal moves are only allowed when both orthogonal cells are walkable
// (no cutting corners through walls).
int getNeighbors(const Grid& grid, Position from, bool allowDiagonal, Neighbor out[8]);

// Scaled (x10) distance estimate between two cells.
int heuristicEstimate(Heuristic h, Position from, Position to);

// Sum of terrain costs along a path, in unscaled units.
double computePathCost(const Grid& grid, const std::vector<Position>& path);

// Walks a parent table (flattened row*cols+col, -1 = none) from goal to start.
std::vector<Position> reconstructPath(const std::vector<int>& parent, int cols,
                                      Position start, Position goal);

// Strategy interface: every algorithm implements run(); search() adds input
// validation, timing and cost bookkeeping around it (template method).
class PathFinder {
public:
    virtual ~PathFinder() = default;

    virtual const char* name() const = 0;

    SearchResult search(const Grid& grid, Position start, Position goal,
                        const SearchOptions& options) const;

protected:
    virtual SearchResult run(const Grid& grid, Position start, Position goal,
                             const SearchOptions& options) const = 0;
};

std::unique_ptr<PathFinder> makePathFinder(Algorithm algorithm);

}  // namespace rpp
