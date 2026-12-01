#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace aisle {
using Cell = std::pair<int, int>;  // x, y; grid[0] is the southernmost row
using Grid = std::vector<std::string>;
using Path = std::vector<Cell>;

// Throws invalid_argument for malformed grids or invalid endpoints.
std::optional<Path> plan(const Grid& grid, Cell start, Cell goal);
}
