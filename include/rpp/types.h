#pragma once

#include <cstddef>
#include <vector>

namespace rpp {

struct Position {
    int row = 0;
    int col = 0;

    bool operator==(const Position& other) const {
        return row == other.row && col == other.col;
    }
    bool operator!=(const Position& other) const { return !(*this == other); }
};

enum class Terrain : char {
    Empty = '.',  // movement cost 1
    Mud = '~',    // movement cost 5
    Wall = '#'    // impassable
};

enum class Algorithm { BFS, Dijkstra, AStar, Greedy };

enum class Heuristic { Manhattan, Euclidean, Chebyshev, Octile };

struct SearchOptions {
    bool allowDiagonal = false;
    Heuristic heuristic = Heuristic::Manhattan;
};

struct SearchResult {
    bool found = false;
    std::vector<Position> path;     // start -> goal (inclusive)
    std::vector<Position> visited;  // nodes in the order they were expanded
    double pathCost = 0.0;          // sum of terrain costs along the path
    double timeUs = 0.0;            // wall-clock time of the search

    std::size_t nodesExplored() const { return visited.size(); }
};

inline const char* algorithmName(Algorithm a) {
    switch (a) {
        case Algorithm::BFS: return "BFS";
        case Algorithm::Dijkstra: return "Dijkstra";
        case Algorithm::AStar: return "A*";
        case Algorithm::Greedy: return "Greedy";
    }
    return "?";
}

inline const char* heuristicName(Heuristic h) {
    switch (h) {
        case Heuristic::Manhattan: return "Manhattan";
        case Heuristic::Euclidean: return "Euclidean";
        case Heuristic::Chebyshev: return "Chebyshev";
        case Heuristic::Octile: return "Octile";
    }
    return "?";
}

}  // namespace rpp
