#pragma once

#include <cstddef>
#include <vector>

#include "Grid.h"

// Independent reference for tests and for `kia_benchmark --verify`: breadth-first search on the cells.
namespace path_check {

// Shortest-path length from s to every cell (row-major), -1 if unreachable. s must be traversable.
inline std::vector<int> distancesFrom(const kia::Grid& grid, const kia::Vertex& s) {
    const int height = static_cast<int>(grid.size());
    const int width = static_cast<int>(grid[0].size());
    std::vector<int> distance(static_cast<std::size_t>(width) * height, -1);
    std::vector<kia::Vertex> queue{s};
    distance[static_cast<std::size_t>(s.y) * width + s.x] = 0;
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const kia::Vertex v = queue[head];
        const int next = distance[static_cast<std::size_t>(v.y) * width + v.x] + 1;
        for (const kia::Vertex& u : {kia::Vertex(v.x - 1, v.y), kia::Vertex(v.x + 1, v.y), kia::Vertex(v.x, v.y - 1),
                                     kia::Vertex(v.x, v.y + 1)}) {
            if (u.x < 0 || u.x >= width || u.y < 0 || u.y >= height || grid[u.y][u.x] != 0) continue;
            int& d = distance[static_cast<std::size_t>(u.y) * width + u.x];
            if (d >= 0) continue;
            d = next;
            queue.push_back(u);
        }
    }
    return distance;
}

// True if `path` leads from s to t over traversable cells by four-connected steps.
inline bool isValidPath(const kia::Grid& grid, const std::vector<kia::Vertex>& path, const kia::Vertex& s,
                        const kia::Vertex& t) {
    if (path.empty() || path.front() != s || path.back() != t) return false;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const kia::Vertex& v = path[i];
        if (v.y < 0 || v.y >= static_cast<int>(grid.size()) || v.x < 0 ||
            v.x >= static_cast<int>(grid[v.y].size()) || grid[v.y][v.x] != 0) {
            return false;
        }
        if (i > 0 && kia::manhattan(path[i - 1], v) != 1) return false;
    }
    return true;
}

}  // namespace path_check
