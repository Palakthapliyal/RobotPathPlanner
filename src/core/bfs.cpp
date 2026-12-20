#include <queue>

#include "rpp/algorithms.h"

namespace rpp {

SearchResult BFSFinder::run(const Grid& grid, Position start, Position goal,
                            const SearchOptions& options) const {
    SearchResult result;
    const int cols = grid.cols();
    const std::size_t total = static_cast<std::size_t>(grid.rows()) * cols;

    std::vector<int> parent(total, -1);
    std::vector<char> seen(total, 0);
    std::queue<Position> frontier;

    seen[start.row * cols + start.col] = 1;
    frontier.push(start);

    Neighbor neighbors[8];
    while (!frontier.empty()) {
        const Position current = frontier.front();
        frontier.pop();
        result.visited.push_back(current);

        if (current == goal) {
            result.found = true;
            break;
        }

        const int currentId = current.row * cols + current.col;
        const int n = getNeighbors(grid, current, options.allowDiagonal, neighbors);
        for (int i = 0; i < n; ++i) {
            const int id = neighbors[i].pos.row * cols + neighbors[i].pos.col;
            if (seen[id]) continue;
            seen[id] = 1;
            parent[id] = currentId;
            frontier.push(neighbors[i].pos);
        }
    }

    if (result.found) result.path = reconstructPath(parent, cols, start, goal);
    return result;
}

}  // namespace rpp
