#pragma once

#include "rpp/pathfinder.h"

namespace rpp {

// Breadth-first search: fewest steps, ignores terrain cost.
class BFSFinder final : public PathFinder {
public:
    const char* name() const override { return "BFS"; }

protected:
    SearchResult run(const Grid&, Position, Position, const SearchOptions&) const override;
};

// Dijkstra: cheapest path by terrain cost, explores uniformly in all directions.
class DijkstraFinder final : public PathFinder {
public:
    const char* name() const override { return "Dijkstra"; }

protected:
    SearchResult run(const Grid&, Position, Position, const SearchOptions&) const override;
};

// A*: Dijkstra guided by a heuristic. Optimal when the heuristic is admissible.
class AStarFinder final : public PathFinder {
public:
    const char* name() const override { return "A*"; }

protected:
    SearchResult run(const Grid&, Position, Position, const SearchOptions&) const override;
};

// Greedy best-first: follows the heuristic only. Fast, but not optimal.
class GreedyFinder final : public PathFinder {
public:
    const char* name() const override { return "Greedy"; }

protected:
    SearchResult run(const Grid&, Position, Position, const SearchOptions&) const override;
};

}  // namespace rpp
