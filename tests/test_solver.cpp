#include "maze_solver/solver.hpp"

#include <cassert>
#include <iostream>

int main() {
    using namespace maze_solver;
    MazeGrid maze = MazeGrid::sample_16x16();
    const Cell start{1, 1};
    const Cell goal{14, 14};

    const auto wf = MazeSolver::solve_wall_follower(maze, start, goal);
    const auto bfs = MazeSolver::solve_bfs(maze, start, goal);
    const auto astar = MazeSolver::solve_astar(maze, start, goal);

    assert(wf.found && bfs.found && astar.found);
    assert(bfs.path.size() == astar.path.size());
    assert(astar.path.size() <= wf.path.size());
    assert(astar.expanded_nodes <= bfs.expanded_nodes);
    std::cout << "[PASS] WallFollower=" << wf.path.size()
              << " steps, BFS=" << bfs.path.size() << " (expanded=" << bfs.expanded_nodes
              << "), AStar=" << astar.path.size() << " (expanded=" << astar.expanded_nodes << ")\n";
    return 0;
}
