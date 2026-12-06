#include <robot_simulation/path_planner.hpp>
#include <algorithm>
#include <array>
#include <limits>
#include <queue>
#include <stdexcept>

namespace robot_simulation{
    std::vector<SquareId> planPath(const OccupancyGrid& grid, SquareId start, SquareId goal){
        if (grid.isOccupied(start) || grid.isOccupied(goal)){
            throw std::invalid_argument("Start and goal cells must be free");
        }

        const std::size_t columns = grid.getColumnCount();
        const std::size_t rows = grid.getRowCount();
        const std::size_t count = columns * rows;
        const std::size_t unknown = std::numeric_limits<std::size_t>::max();
        const auto index = [columns](SquareId cell){return cell.second * columns + cell.first;};
        const auto cell = [columns](std::size_t id){return SquareId{id % columns, id / columns};};
        const auto heuristic = [goal](SquareId current){
            const std::size_t dx = current.first > goal.first ?
                current.first - goal.first : goal.first - current.first;
            const std::size_t dy = current.second > goal.second ?
                current.second - goal.second : goal.second - current.second;
            return dx + dy;
        };

        struct Entry{
            std::size_t f;
            std::size_t g;
            std::size_t id;
        };
        const auto later = [](const Entry& a, const Entry& b){
            if (a.f != b.f) return a.f > b.f;
            if (a.g != b.g) return a.g > b.g;
            return a.id > b.id;
        };
        std::priority_queue<Entry, std::vector<Entry>, decltype(later)> open(later);
        std::vector<std::size_t> cost(count, unknown);
        std::vector<std::size_t> parent(count, unknown);
        const std::size_t start_id = index(start);
        const std::size_t goal_id = index(goal);
        cost[start_id] = 0;
        open.push({heuristic(start), 0, start_id});

        constexpr std::array<std::pair<int, int>, 4> offsets{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
        while (!open.empty()){
            const Entry current = open.top();
            open.pop();
            if (current.g != cost[current.id]) continue;
            if (current.id == goal_id){
                std::vector<SquareId> path;
                for (std::size_t id = goal_id; id != unknown; id = parent[id]){
                    path.push_back(cell(id));
                }
                std::reverse(path.begin(), path.end());
                return path;
            }
            const SquareId current_cell = cell(current.id);
            for (const auto& offset : offsets){
                const int next_column = static_cast<int>(current_cell.first) + offset.first;
                const int next_row = static_cast<int>(current_cell.second) + offset.second;
                if (next_column < 0 || next_row < 0 ||
                    next_column >= static_cast<int>(columns) || next_row >= static_cast<int>(rows)) continue;
                const SquareId next{static_cast<std::size_t>(next_column),
                    static_cast<std::size_t>(next_row)};
                if (grid.isOccupied(next)) continue;
                const std::size_t next_id = index(next);
                if (current.g + 1 >= cost[next_id]) continue;
                cost[next_id] = current.g + 1;
                parent[next_id] = current.id;
                open.push({cost[next_id] + heuristic(next), cost[next_id], next_id});
            }
        }
        return {};
    }
}
