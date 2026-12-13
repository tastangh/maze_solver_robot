#ifndef MAZE_SOLVER_SOLVER_HPP
#define MAZE_SOLVER_SOLVER_HPP

#include <cstddef>
#include <utility>
#include <vector>

namespace maze_solver {

using Cell = std::pair<int, int>;  // (row, col)

struct SolveResult {
    bool found = false;
    std::vector<Cell> path;
    std::size_t expanded_nodes = 0;
};

class MazeGrid {
public:
    explicit MazeGrid(std::vector<std::vector<int>> grid);

    int rows() const { return static_cast<int>(grid_.size()); }
    int cols() const { return grid_.empty() ? 0 : static_cast<int>(grid_[0].size()); }
    bool is_free(int r, int c) const;
    const std::vector<std::vector<int>>& data() const { return grid_; }

    static MazeGrid sample_16x16();

private:
    std::vector<std::vector<int>> grid_;
};

class MazeSolver {
public:
    static SolveResult solve_wall_follower(const MazeGrid& maze, Cell start, Cell goal, std::size_t max_steps = 1000);
    static SolveResult solve_bfs(const MazeGrid& maze, Cell start, Cell goal);
    static SolveResult solve_astar(const MazeGrid& maze, Cell start, Cell goal);
};

}  // namespace maze_solver

#endif  // MAZE_SOLVER_SOLVER_HPP
