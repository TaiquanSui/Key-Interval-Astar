#pragma once

#include <cstdlib>
#include <vector>

namespace kia {

// A grid cell: x is the column, y is the row. Rows increase downward.
struct Vertex {
    int x = 0;
    int y = 0;

    Vertex() = default;
    constexpr Vertex(int x, int y) : x(x), y(y) {}

    friend constexpr bool operator==(const Vertex& a, const Vertex& b) { return a.x == b.x && a.y == b.y; }
    friend constexpr bool operator!=(const Vertex& a, const Vertex& b) { return !(a == b); }
};

// grid[y][x] == 0: traversable; any other value: blocked. All rows have the same width.
using Grid = std::vector<std::vector<int>>;

// Manhattan distance d_M(a, b)
inline int manhattan(const Vertex& a, const Vertex& b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

}  // namespace kia
