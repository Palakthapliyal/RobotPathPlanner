#include "rpp/map_io.h"

#include <fstream>
#include <utility>

namespace rpp {

bool saveMap(const std::string& path, const Grid& grid, Position start, Position goal) {
    std::ofstream out(path);
    if (!out) return false;

    out << "RPP-MAP 1\n";
    out << grid.rows() << ' ' << grid.cols() << '\n';
    out << start.row << ' ' << start.col << ' ' << goal.row << ' ' << goal.col << '\n';

    for (int r = 0; r < grid.rows(); ++r) {
        for (int c = 0; c < grid.cols(); ++c) out << static_cast<char>(grid.at(r, c));
        out << '\n';
    }
    return static_cast<bool>(out);
}

std::optional<MapData> loadMap(const std::string& path) {
    std::ifstream in(path);
    if (!in) return std::nullopt;

    std::string magic;
    int version = 0;
    if (!(in >> magic >> version) || magic != "RPP-MAP" || version != 1) return std::nullopt;

    int rows = 0, cols = 0;
    if (!(in >> rows >> cols) || rows < 2 || cols < 2 || rows > 500 || cols > 500)
        return std::nullopt;

    Position start, goal;
    if (!(in >> start.row >> start.col >> goal.row >> goal.col)) return std::nullopt;

    Grid grid(rows, cols);
    for (int r = 0; r < rows; ++r) {
        std::string line;
        if (!(in >> line) || static_cast<int>(line.size()) != cols) return std::nullopt;

        for (int c = 0; c < cols; ++c) {
            switch (line[c]) {
                case '.': grid.set(r, c, Terrain::Empty); break;
                case '~': grid.set(r, c, Terrain::Mud); break;
                case '#': grid.set(r, c, Terrain::Wall); break;
                default: return std::nullopt;
            }
        }
    }

    if (!grid.isWalkable(start.row, start.col) || !grid.isWalkable(goal.row, goal.col) ||
        start == goal)
        return std::nullopt;

    return MapData{std::move(grid), start, goal};
}

}  // namespace rpp
