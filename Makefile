CXX ?= g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2 -Iinclude

.PHONY: all test clean

all: build/solver_demo

build/solver_demo: src/solver.cpp src/demo_main.cpp include/maze_solver/solver.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/solver.cpp src/demo_main.cpp -o $@

build/test_solver: src/solver.cpp tests/test_solver.cpp include/maze_solver/solver.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/solver.cpp tests/test_solver.cpp -o $@

test: build/test_solver
	./build/test_solver

clean:
	rm -rf build
