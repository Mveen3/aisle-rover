#include "planner.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace aisle {
std::optional<Path> plan(const Grid& grid, Cell start, Cell goal) {
    if (grid.empty() || grid.front().empty()) {
        throw std::invalid_argument("grid must contain cells");
    }
    for (const auto& row : grid) {
        if (row.size() != grid.front().size() || row.find_first_not_of(".#") != row.npos) {
            throw std::invalid_argument("grid must be rectangular and contain only . and #");
        }
    }
    const int width = static_cast<int>(grid.front().size());
    const int height = static_cast<int>(grid.size());
    const auto free = [&](Cell c) {
        const auto [x, y] = c;
        return x >= 0 && x < width && y >= 0 && y < height && grid[y][x] == '.';
    };
    if (!free(start) || !free(goal)) {
        throw std::invalid_argument("start and goal must be free cells inside the grid");
    }
    const auto index = [width](Cell c) { return c.second * width + c.first; };
    const auto remaining = [goal](Cell c) {
        return std::abs(goal.first - c.first) + std::abs(goal.second - c.second);
    };

    using Entry = std::tuple<int, int, Cell>;  // estimated total, distance so far, cell
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    std::vector<int> distance(grid.size() * grid.front().size(), std::numeric_limits<int>::max());
    std::vector<Cell> parent(distance.size());
    constexpr std::array<Cell, 4> directions{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
    distance[index(start)] = 0;
    open.emplace(remaining(start), 0, start);

    while (!open.empty()) {
        const auto [estimate, cost, cell] = open.top();
        open.pop();
        if (cost != distance[index(cell)]) continue;
        if (cell == goal) {
            Path path{goal};
            while (path.back() != start) path.push_back(parent[index(path.back())]);
            std::reverse(path.begin(), path.end());
            return path;
        }
        for (const auto& [dx, dy] : directions) {
            const Cell next{cell.first + dx, cell.second + dy};
            if (!free(next) || cost + 1 >= distance[index(next)]) continue;
            distance[index(next)] = cost + 1;
            parent[index(next)] = cell;
            open.emplace(cost + 1 + remaining(next), cost + 1, next);
        }
    }
    return std::nullopt;
}
}
