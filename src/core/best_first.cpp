#include <limits>
#include <queue>

#include "rpp/algorithms.h"

namespace rpp {
namespace {

struct Entry {
    int priority;     // value the queue is ordered by
    int tie;          // on equal priority prefer the node closer to the goal
    long long order;  // then FIFO, so results are deterministic
    int g;            // cost from start when this entry was pushed
    Position pos;
};

struct Later {
    bool operator()(const Entry& a, const Entry& b) const {
        if (a.priority != b.priority) return a.priority > b.priority;
        if (a.tie != b.tie) return a.tie > b.tie;
        return a.order > b.order;
    }
};

// One engine, three algorithms:
//   Dijkstra : priority = g          (useCost)
//   A*       : priority = g + h      (useCost + useHeuristic)
//   Greedy   : priority = h          (useHeuristic)
SearchResult runBestFirst(const Grid& grid, Position start, Position goal,
                          const SearchOptions& options, bool useCost, bool useHeuristic) {
    constexpr int kInf = std::numeric_limits<int>::max();

    SearchResult result;
    const int cols = grid.cols();
    const std::size_t total = static_cast<std::size_t>(grid.rows()) * cols;

    std::vector<int> gCost(total, kInf);
    std::vector<int> parent(total, -1);
    std::priority_queue<Entry, std::vector<Entry>, Later> open;
    long long counter = 0;

    auto push = [&](Position p, int g) {
        const int h = heuristicEstimate(options.heuristic, p, goal);
        const int priority = (useCost ? g : 0) + (useHeuristic ? h : 0);
        open.push(Entry{priority, useHeuristic ? h : 0, counter++, g, p});
    };

    gCost[start.row * cols + start.col] = 0;
    push(start, 0);

    Neighbor neighbors[8];
    while (!open.empty()) {
        const Entry current = open.top();
        open.pop();

        const int currentId = current.pos.row * cols + current.pos.col;
        if (useCost && current.g > gCost[currentId]) continue;  // stale queue entry

        result.visited.push_back(current.pos);

        if (current.pos == goal) {
            result.found = true;
            break;
        }

        const int n = getNeighbors(grid, current.pos, options.allowDiagonal, neighbors);
        for (int i = 0; i < n; ++i) {
            const int id = neighbors[i].pos.row * cols + neighbors[i].pos.col;
            const int newG = current.g + neighbors[i].cost;

            // Cost-aware searches relax edges; greedy search just discovers each cell once.
            const bool improves = useCost ? newG < gCost[id] : gCost[id] == kInf;
            if (!improves) continue;

            gCost[id] = newG;
            parent[id] = currentId;
            push(neighbors[i].pos, newG);
        }
    }

    if (result.found) result.path = reconstructPath(parent, cols, start, goal);
    return result;
}

}  // namespace

SearchResult DijkstraFinder::run(const Grid& grid, Position start, Position goal,
                                 const SearchOptions& options) const {
    return runBestFirst(grid, start, goal, options, true, false);
}

SearchResult AStarFinder::run(const Grid& grid, Position start, Position goal,
                              const SearchOptions& options) const {
    return runBestFirst(grid, start, goal, options, true, true);
}

SearchResult GreedyFinder::run(const Grid& grid, Position start, Position goal,
                               const SearchOptions& options) const {
    return runBestFirst(grid, start, goal, options, false, true);
}

}  // namespace rpp
