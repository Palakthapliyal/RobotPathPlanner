#pragma once

#include <optional>
#include <string>

#include "rpp/grid.h"
#include "rpp/types.h"

namespace rpp {

struct MapData {
    Grid grid;
    Position start;
    Position goal;
};

// Plain-text format:
//   RPP-MAP 1
//   <rows> <cols>
//   <start.row> <start.col> <goal.row> <goal.col>
//   <rows lines of '.', '~' and '#'>
bool saveMap(const std::string& path, const Grid& grid, Position start, Position goal);

// Returns std::nullopt for missing files or malformed / inconsistent content.
std::optional<MapData> loadMap(const std::string& path);

}  // namespace rpp
