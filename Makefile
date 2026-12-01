CXX ?= g++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Wpedantic
PYTHON ?= python3
GTEST_CFLAGS ?= $(shell pkg-config --cflags gtest_main)
GTEST_LIBS ?= $(shell pkg-config --libs gtest_main)

.PHONY: all demo test ros-test
all: build/astar

build/astar: cpp/main.cpp cpp/planner.cpp cpp/planner.hpp
	@mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) cpp/main.cpp cpp/planner.cpp -o $@

build/test_planner: tests/test_planner.cpp cpp/planner.cpp cpp/planner.hpp
	@mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(GTEST_CFLAGS) -Icpp tests/test_planner.cpp cpp/planner.cpp $(GTEST_LIBS) -o $@

demo: all
	$(PYTHON) -m aisle_rover.demo detour

test: all build/test_planner
	./build/test_planner
	$(PYTHON) -m unittest discover -s tests -p 'test_navigation.py' -v

ros-test: all
	$(PYTHON) -m unittest discover -s ros_tests -v
