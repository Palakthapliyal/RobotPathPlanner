#include "rpp/grid.h"

#include <algorithm>
#include <random>

namespace rpp {

int lastOddIndex(int n) { return ((n - 1) % 2 == 1) ? n - 1 : n - 2; }

Grid::Grid(int rows, int cols)
    : rows_(std::max(1, rows)),
      cols_(std::max(1, cols)),
      cells_(static_cast<std::size_t>(rows_) * cols_, Terrain::Empty) {}

bool Grid::inBounds(int r, int c) const {
    return r >= 0 && r < rows_ && c >= 0 && c < cols_;
}

bool Grid::isWalkable(int r, int c) const {
    return inBounds(r, c) && cells_[index(r, c)] != Terrain::Wall;
}

Terrain Grid::at(int r, int c) const { return cells_[index(r, c)]; }

int Grid::cost(int r, int c) const {
    switch (cells_[index(r, c)]) {
        case Terrain::Empty: return 1;
        case Terrain::Mud: return kMudCost;
        case Terrain::Wall: return 0;
    }
    return 0;
}

void Grid::set(int r, int c, Terrain t) {
    if (inBounds(r, c)) cells_[index(r, c)] = t;
}

void Grid::clear() { std::fill(cells_.begin(), cells_.end(), Terrain::Empty); }

void Grid::generateMaze(unsigned seed) {
    if (rows_ < 3 || cols_ < 3) {
        clear();
        return;
    }

    std::fill(cells_.begin(), cells_.end(), Terrain::Wall);
    std::mt19937 rng(seed);

    const int lastR = lastOddIndex(rows_);
    const int lastC = lastOddIndex(cols_);
    const int dr[4] = {-2, 2, 0, 0};
    const int dc[4] = {0, 0, -2, 2};

    // Iterative randomised DFS ("recursive backtracker") on odd coordinates.
    std::vector<Position> stack;
    cells_[index(1, 1)] = Terrain::Empty;
    stack.push_back({1, 1});

    while (!stack.empty()) {
        const Position cur = stack.back();
        int order[4] = {0, 1, 2, 3};
        std::shuffle(order, order + 4, rng);

        bool moved = false;
        for (int k : order) {
            const int nr = cur.row + dr[k];
            const int nc = cur.col + dc[k];
            if (nr < 1 || nr > lastR || nc < 1 || nc > lastC) continue;
            if (cells_[index(nr, nc)] != Terrain::Wall) continue;

            cells_[index(cur.row + dr[k] / 2, cur.col + dc[k] / 2)] = Terrain::Empty;
            cells_[index(nr, nc)] = Terrain::Empty;
            stack.push_back({nr, nc});
            moved = true;
            break;
        }
        if (!moved) stack.pop_back();
    }

    // Knock out a few walls that separate two open cells so the maze has loops
    // (otherwise every algorithm finds the one and only path).
    std::uniform_real_distribution<double> chance(0.0, 1.0);
    auto open = [&](int r, int c) { return cells_[index(r, c)] != Terrain::Wall; };
    for (int r = 1; r < rows_ - 1; ++r) {
        for (int c = 1; c < cols_ - 1; ++c) {
            if (open(r, c)) continue;
            const bool horizontal = open(r, c - 1) && open(r, c + 1);
            const bool vertical = open(r - 1, c) && open(r + 1, c);
            if ((horizontal || vertical) && chance(rng) < 0.10)
                cells_[index(r, c)] = Terrain::Empty;
        }
    }
}

void Grid::scatterRandom(double wallDensity, double mudDensity, unsigned seed,
                         const std::vector<Position>& keepClear) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> chance(0.0, 1.0);

    for (auto& cell : cells_) {
        const double x = chance(rng);
        if (x < wallDensity)
            cell = Terrain::Wall;
        else if (x < wallDensity + mudDensity)
            cell = Terrain::Mud;
        else
            cell = Terrain::Empty;
    }

    for (const Position& p : keepClear) set(p.row, p.col, Terrain::Empty);
}

}  // namespace rpp
