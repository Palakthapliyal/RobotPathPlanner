#include "rpp/pathfinder.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

#include "rpp/algorithms.h"

namespace rpp {

int getNeighbors(const Grid& grid, Position from, bool allowDiagonal, Neighbor out[8]) {
    static const int dr[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    static const int dc[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    int count = 0;
    const int limit = allowDiagonal ? 8 : 4;

    for (int i = 0; i < limit; ++i) {
        const int nr = from.row + dr[i];
        const int nc = from.col + dc[i];
        if (!grid.isWalkable(nr, nc)) continue;

        const bool diagonal = i >= 4;
        if (diagonal && (!grid.isWalkable(from.row + dr[i], from.col) ||
                         !grid.isWalkable(from.row, from.col + dc[i])))
            continue;  // would cut a corner

        const int step = diagonal ? kDiagonalCost : kStraightCost;
        out[count++] = Neighbor{Position{nr, nc}, grid.cost(nr, nc) * step};
    }
    return count;
}

int heuristicEstimate(Heuristic h, Position a, Position b) {
    const int dx = std::abs(a.col - b.col);
    const int dy = std::abs(a.row - b.row);

    switch (h) {
        case Heuristic::Manhattan:
            return kStraightCost * (dx + dy);
        case Heuristic::Euclidean:
            return static_cast<int>(kStraightCost * std::sqrt(double(dx * dx + dy * dy)));
        case Heuristic::Chebyshev:
            return kStraightCost * std::max(dx, dy);
        case Heuristic::Octile:
            return kStraightCost * (dx + dy) -
                   (2 * kStraightCost - kDiagonalCost) * std::min(dx, dy);
    }
    return 0;
}

double computePathCost(const Grid& grid, const std::vector<Position>& path) {
    long long total = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const bool diagonal = path[i].row != path[i - 1].row && path[i].col != path[i - 1].col;
        total += static_cast<long long>(grid.cost(path[i].row, path[i].col)) *
                 (diagonal ? kDiagonalCost : kStraightCost);
    }
    return static_cast<double>(total) / kStraightCost;
}

std::vector<Position> reconstructPath(const std::vector<int>& parent, int cols,
                                      Position start, Position goal) {
    std::vector<Position> path;
    const int startId = start.row * cols + start.col;
    int cur = goal.row * cols + goal.col;

    while (cur != -1) {
        path.push_back(Position{cur / cols, cur % cols});
        if (cur == startId) break;
        cur = parent[cur];
    }
    std::reverse(path.begin(), path.end());
    return path;
}

SearchResult PathFinder::search(const Grid& grid, Position start, Position goal,
                                const SearchOptions& options) const {
    if (!grid.isWalkable(start.row, start.col) || !grid.isWalkable(goal.row, goal.col))
        return SearchResult{};

    const auto begin = std::chrono::steady_clock::now();
    SearchResult result = run(grid, start, goal, options);
    const auto end = std::chrono::steady_clock::now();

    result.timeUs = std::chrono::duration<double, std::micro>(end - begin).count();
    result.pathCost = result.found ? computePathCost(grid, result.path) : 0.0;
    return result;
}

std::unique_ptr<PathFinder> makePathFinder(Algorithm algorithm) {
    switch (algorithm) {
        case Algorithm::BFS: return std::make_unique<BFSFinder>();
        case Algorithm::Dijkstra: return std::make_unique<DijkstraFinder>();
        case Algorithm::AStar: return std::make_unique<AStarFinder>();
        case Algorithm::Greedy: return std::make_unique<GreedyFinder>();
    }
    return nullptr;
}

}  // namespace rpp
