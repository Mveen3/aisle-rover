#include "planner.hpp"
#include <gtest/gtest.h>

#include <cstdlib>
#include <stdexcept>

namespace {
using aisle::Cell;
using aisle::Grid;
using aisle::plan;

TEST(Planner, TakesShortestDetourThroughFreeAdjacentCells) {
    const Grid grid{".#..", ".#..", "...."};
    const Cell start{0, 0}, goal{2, 0};
    const auto path = plan(grid, start, goal);
    ASSERT_TRUE(path);
    ASSERT_EQ(path->size(), 7u);  // up twice, right twice, down twice
    EXPECT_EQ(path->front(), start);
    EXPECT_EQ(path->back(), goal);
    for (std::size_t i = 1; i < path->size(); ++i) {
        const auto [x, y] = path->at(i);
        ASSERT_EQ(grid.at(y).at(x), '.');
        const auto [px, py] = path->at(i - 1);
        EXPECT_EQ(std::abs(x - px) + std::abs(y - py), 1);
    }
}

TEST(Planner, StaysAtGoalWhenAlreadyThere) {
    const auto path = plan({"."}, {0, 0}, {0, 0});
    ASSERT_TRUE(path);
    EXPECT_EQ(*path, (aisle::Path{{0, 0}}));
}

TEST(Planner, CannotCrossDiagonalGap) {
    EXPECT_FALSE(plan({".#", "#."}, {0, 0}, {1, 1}));
}

TEST(Planner, HandlesNonsquareGrid) {
    const auto path = plan({"....."}, {4, 0}, {0, 0});
    ASSERT_TRUE(path);
    EXPECT_EQ(path->size(), 5u);
}

TEST(Planner, RejectsMalformedMaps) {
    EXPECT_THROW(plan({}, {0, 0}, {0, 0}), std::invalid_argument);
    EXPECT_THROW(plan({""}, {0, 0}, {0, 0}), std::invalid_argument);
    EXPECT_THROW(plan({"..", "."}, {0, 0}, {0, 0}), std::invalid_argument);
    EXPECT_THROW(plan({".?"}, {0, 0}, {0, 0}), std::invalid_argument);
}

TEST(Planner, RejectsOccupiedAndOutsideEndpoints) {
    EXPECT_THROW(plan({".#"}, {0, 0}, {1, 0}), std::invalid_argument);
    EXPECT_THROW(plan({".."}, {-1, 0}, {1, 0}), std::invalid_argument);
    EXPECT_THROW(plan({".."}, {0, 0}, {0, 1}), std::invalid_argument);
}
}
