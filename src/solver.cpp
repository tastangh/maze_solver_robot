#include "maze_solver/solver.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <set>

namespace maze_solver {

MazeGrid::MazeGrid(std::vector<std::vector<int>> grid) : grid_(std::move(grid)) {}

bool MazeGrid::is_free(int r, int c) const {
    return r >= 0 && r < rows() && c >= 0 && c < cols() && grid_[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)] == 0;
}

MazeGrid MazeGrid::sample_16x16() {
    // 1 = wall, 0 = corridor
    return MazeGrid({
        {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1},
        {1,0,0,0,1,0,0,0,0,0,1,0,0,0,0,1},
        {1,0,1,0,1,0,1,1,1,0,1,0,1,1,0,1},
        {1,0,1,0,0,0,0,0,1,0,0,0,0,1,0,1},
        {1,0,1,1,1,1,1,0,1,1,1,1,0,1,0,1},
        {1,0,0,0,0,0,1,0,0,0,0,1,0,0,0,1},
        {1,1,1,1,1,0,1,1,1,1,0,1,1,1,0,1},
        {1,0,0,0,1,0,0,0,0,1,0,0,0,1,0,1},
        {1,0,1,0,1,1,1,1,0,1,1,1,0,1,0,1},
        {1,0,1,0,0,0,0,1,0,0,0,1,0,0,0,1},
        {1,0,1,1,1,1,0,1,1,1,0,1,1,1,0,1},
        {1,0,0,0,0,1,0,0,0,0,0,0,0,1,0,1},
        {1,1,1,1,0,1,1,1,1,1,1,1,0,1,0,1},
        {1,0,0,0,0,0,0,0,0,0,0,1,0,0,0,1},
        {1,0,1,1,1,1,1,1,1,1,0,0,0,1,0,1},
        {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1},
    });
}

SolveResult MazeSolver::solve_wall_follower(const MazeGrid& maze, Cell start, Cell goal, std::size_t max_steps) {
    // Right-hand rule: dirs = N, E, S, W
    static constexpr int dr[4] = {-1, 0, 1, 0};
    static constexpr int dc[4] = {0, 1, 0, -1};
    int dir = 1;  // Facing East
    Cell cur = start;
    SolveResult res;
    res.path.push_back(cur);

    for (std::size_t step = 0; step < max_steps; ++step) {
        if (cur == goal) {
            res.found = true;
            return res;
        }
        bool moved = false;
        // Try right, straight, left, back
        for (int turn : {1, 0, 3, 2}) {
            const int nd = (dir + turn) % 4;
            const int nr = cur.first + dr[nd];
            const int nc = cur.second + dc[nd];
            if (maze.is_free(nr, nc)) {
                dir = nd;
                cur = {nr, nc};
                res.path.push_back(cur);
                ++res.expanded_nodes;
                moved = true;
                break;
            }
        }
        if (!moved) break;
    }
    res.found = (cur == goal);
    return res;
}

SolveResult MazeSolver::solve_bfs(const MazeGrid& maze, Cell start, Cell goal) {
    static constexpr int dr[4] = {-1, 0, 1, 0};
    static constexpr int dc[4] = {0, 1, 0, -1};
    SolveResult res;
    std::queue<Cell> q;
    std::map<Cell, Cell> parent;
    q.push(start);
    parent[start] = start;

    while (!q.empty()) {
        Cell cur = q.front();
        q.pop();
        ++res.expanded_nodes;
        if (cur == goal) {
            res.found = true;
            for (Cell p = goal; p != start; p = parent[p]) res.path.push_back(p);
            res.path.push_back(start);
            std::reverse(res.path.begin(), res.path.end());
            return res;
        }
        for (int d = 0; d < 4; ++d) {
            Cell nxt{cur.first + dr[d], cur.second + dc[d]};
            if (maze.is_free(nxt.first, nxt.second) && parent.find(nxt) == parent.end()) {
                parent[nxt] = cur;
                q.push(nxt);
            }
        }
    }
    return res;
}

SolveResult MazeSolver::solve_astar(const MazeGrid& maze, Cell start, Cell goal) {
    static constexpr int dr[4] = {-1, 0, 1, 0};
    static constexpr int dc[4] = {0, 1, 0, -1};
    auto h = [&](Cell c) { return std::abs(c.first - goal.first) + std::abs(c.second - goal.second); };

    using Node = std::pair<int, Cell>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
    std::map<Cell, int> g_score;
    std::map<Cell, Cell> parent;
    std::set<Cell> closed;

    g_score[start] = 0;
    parent[start] = start;
    pq.push({h(start), start});

    SolveResult res;
    while (!pq.empty()) {
        Cell cur = pq.top().second;
        pq.pop();
        if (closed.count(cur)) continue;
        closed.insert(cur);
        ++res.expanded_nodes;
        if (cur == goal) {
            res.found = true;
            for (Cell p = goal; p != start; p = parent[p]) res.path.push_back(p);
            res.path.push_back(start);
            std::reverse(res.path.begin(), res.path.end());
            return res;
        }
        for (int d = 0; d < 4; ++d) {
            Cell nxt{cur.first + dr[d], cur.second + dc[d]};
            if (!maze.is_free(nxt.first, nxt.second) || closed.count(nxt)) continue;
            const int tentative = g_score[cur] + 1;
            if (g_score.find(nxt) == g_score.end() || tentative < g_score[nxt]) {
                g_score[nxt] = tentative;
                parent[nxt] = cur;
                pq.push({tentative + h(nxt), nxt});
            }
        }
    }
    return res;
}

}  // namespace maze_solver
