#include "planner.hpp"

#include <iostream>
#include <sstream>
#include <stdexcept>

int main() {
    aisle::Cell start, goal;
    std::string line, extra;
    std::getline(std::cin, line);
    std::istringstream header(line);
    if (!(header >> start.first >> start.second >> goal.first >> goal.second) || header >> extra) {
        std::cerr << "expected start_x start_y goal_x goal_y on line 1\n";
        return 2;
    }
    aisle::Grid grid;
    while (std::getline(std::cin, line)) grid.push_back(line);
    try {
        const auto path = aisle::plan(grid, start, goal);
        if (!path) return 1;
        for (const auto& [x, y] : *path) std::cout << x << ' ' << y << '\n';
    } catch (const std::invalid_argument& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
