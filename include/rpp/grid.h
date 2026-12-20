#pragma once

#include <vector>

#include "rpp/types.h"

namespace rpp {

// Largest odd index that is still inside [0, n). Maze cells live on odd
// coordinates, so this is where the "last" maze cell of a dimension is.
int lastOddIndex(int n);

// A rectangular map of terrain tiles.
class Grid {
public:
    static constexpr int kMudCost = 5;

    Grid(int rows, int cols);

    int rows() const { return rows_; }
    int cols() const { return cols_; }

    bool inBounds(int r, int c) const;
    bool isWalkable(int r, int c) const;  // false when out of bounds or a wall
    Terrain at(int r, int c) const;
    int cost(int r, int c) const;  // terrain cost of entering the cell (0 for walls)

    void set(int r, int c, Terrain t);
    void clear();

    // Randomised depth-first maze (perfect maze plus a few removed walls so
    // that several routes exist). Start at (1,1); goal at the last odd cell.
    void generateMaze(unsigned seed);

    // Random walls and mud. Cells in keepClear are forced to be empty.
    void scatterRandom(double wallDensity, double mudDensity, unsigned seed,
                       const std::vector<Position>& keepClear);

private:
    int index(int r, int c) const { return r * cols_ + c; }

    int rows_;
    int cols_;
    std::vector<Terrain> cells_;
};

}  // namespace rpp
