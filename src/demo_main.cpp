#include "maze_solver/solver.hpp"

#include <iostream>

int main() {
    using namespace maze_solver;
    MazeGrid maze = MazeGrid::sample_16x16();
    const Cell start{1, 1};
    const Cell goal{14, 14};

    const auto wf = MazeSolver::solve_wall_follower(maze, start, goal);
    const auto bfs = MazeSolver::solve_bfs(maze, start, goal);
    const auto astar = MazeSolver::solve_astar(maze, start, goal);

    std::cout << "SUMMARY,WallFollower," << wf.found << "," << wf.path.size() << "," << wf.expanded_nodes << "\n";
    std::cout << "SUMMARY,BFS," << bfs.found << "," << bfs.path.size() << "," << bfs.expanded_nodes << "\n";
    std::cout << "SUMMARY,AStar," << astar.found << "," << astar.path.size() << "," << astar.expanded_nodes << "\n";
    for (const auto& c : wf.path) std::cout << "WF," << c.first << "," << c.second << "\n";
    for (const auto& c : astar.path) std::cout << "AS," << c.first << "," << c.second << "\n";
    return 0;
}
