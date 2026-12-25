// Tests of the key-interval representation and of KIA*, against definitions and breadth-first search evaluated
// directly on the cells. No test framework is needed; the exit code is 0 iff all checks pass.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "KIAStar.h"
#include "KeyIntervalGraph.h"
#include "PathCheck.h"

using kia::Grid;
using kia::KeyIntervalGraph;
using kia::KIAStar;
using kia::Vertex;

namespace {

int failures = 0;

#define CHECK(condition)                                                          \
    do {                                                                          \
        if (!(condition) && ++failures <= 20) {                                   \
            std::printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition);   \
        }                                                                         \
    } while (false)

Grid parse(const std::vector<std::string>& rows) {
    Grid grid;
    for (const auto& row : rows) {
        grid.emplace_back();
        for (char c : row) grid.back().push_back(c == '.' ? 0 : 1);
    }
    return grid;
}

Grid randomGrid(std::mt19937& rng, int width, int height, double density) {
    std::bernoulli_distribution blocked(density);
    Grid grid(height, std::vector<int>(width, 0));
    for (auto& row : grid)
        for (int& cell : row) cell = blocked(rng) ? 1 : 0;
    return grid;
}

// Figure 1 of the paper.
Grid figure1() {
    return parse({".#.....#.",
                  ".......#.",
                  ".......#.",
                  "...##..#.",
                  "...##..#.",
                  ".......#.",
                  ".........",
                  ".#......."});
}

using Interval = std::tuple<int, int, int>;  // x, y_s, y_e

std::set<Interval> keySet(const KeyIntervalGraph& graph) {
    std::set<Interval> keys;
    for (int k = 0; k < graph.keyCount(); ++k) keys.emplace(graph.key(k).x, graph.key(k).start, graph.key(k).end);
    return keys;
}

// ---- the paper's definitions, evaluated naively (obstacle sides are found through gaps, see KeyIntervalGraph.h) ----

// maximal traversable runs of the columns, as (x, y_s, y_e)
std::vector<Interval> columnRuns(const Grid& grid) {
    std::vector<Interval> runs;
    const int height = static_cast<int>(grid.size()), width = static_cast<int>(grid[0].size());
    for (int x = 0; x < width; ++x) {
        for (int y = 0; y < height; ++y) {
            if (grid[y][x] != 0 || (y > 0 && grid[y - 1][x] == 0)) continue;
            int end = y;
            while (end + 1 < height && grid[end + 1][x] == 0) ++end;
            runs.emplace_back(x, y, end);
        }
    }
    return runs;
}

Grid transpose(const Grid& grid) {
    Grid result(grid[0].size(), std::vector<int>(grid.size()));
    for (std::size_t y = 0; y < grid.size(); ++y)
        for (std::size_t x = 0; x < grid[0].size(); ++x) result[x][y] = grid[y][x];
    return result;
}

// direct neighbors of runs[i] in line `line`, sorted by start
std::vector<Interval> neighborsIn(const std::vector<Interval>& runs, const Interval& interval, int line) {
    std::vector<Interval> result;
    for (const Interval& other : runs) {
        if (std::get<0>(other) == line && std::get<1>(other) <= std::get<2>(interval) &&
            std::get<2>(other) >= std::get<1>(interval)) {
            result.push_back(other);
        }
    }
    std::sort(result.begin(), result.end());
    return result;
}

std::set<Interval> keysByDefinition(const Grid& grid) {
    std::set<Interval> keys;
    const auto vertical = columnRuns(grid);
    for (const Interval& interval : vertical) {  // clause (i)
        for (int side : {-1, 1}) {
            if (neighborsIn(vertical, interval, std::get<0>(interval) + side).size() >= 2) keys.insert(interval);
        }
    }
    const auto horizontal = columnRuns(transpose(grid));  // runs of the rows, as (y, x_s, x_e)
    for (const Interval& h : horizontal) {                // clause (ii)
        for (int side : {-1, 1}) {
            const auto neighbors = neighborsIn(horizontal, h, std::get<0>(h) + side);
            for (std::size_t j = 1; j < neighbors.size(); ++j) {
                const int column = std::get<1>(neighbors[j]) - 1;  // rightmost column of the obstacle side
                for (const Interval& interval : vertical) {
                    if (std::get<0>(interval) == column && std::get<1>(interval) <= std::get<0>(h) &&
                        std::get<2>(interval) >= std::get<0>(h)) {
                        keys.insert(interval);
                    }
                }
            }
        }
    }
    return keys;
}

// kappa: number of corners, the points at which exactly one blocked and three traversable cells meet
int cornerCount(const Grid& grid) {
    int corners = 0;
    for (std::size_t y = 1; y < grid.size(); ++y)
        for (std::size_t x = 1; x < grid[0].size(); ++x)
            corners += (grid[y][x] != 0) + (grid[y - 1][x] != 0) + (grid[y][x - 1] != 0) + (grid[y - 1][x - 1] != 0) == 1;
    return corners;
}

// ---- checks ----

void checkRepresentation(const Grid& grid) {
    const KeyIntervalGraph graph(grid);
    const int keys = graph.keyCount(), edges = graph.edgeCount();
    CHECK(graph.intervalCount() == static_cast<int>(columnRuns(grid).size()));
    CHECK(keySet(graph) == keysByDefinition(grid));

    // every edge has a reversed edge, and `entry` is the exit of that edge
    std::multiset<std::tuple<int, int, int, int>> forward, reversed;
    std::vector<int> root(keys);
    std::iota(root.begin(), root.end(), 0);
    auto find = [&](int k) {
        while (root[k] != k) k = root[k];
        return k;
    };
    for (int k = 0; k < keys; ++k) {
        for (const auto* e = graph.edgesBegin(k); e != graph.edgesEnd(k); ++e) {
            forward.emplace(k, graph.neighborId(k, e->exit), e->target, graph.neighborId(e->target, e->entry));
            reversed.emplace(e->target, graph.neighborId(e->target, e->entry), k, graph.neighborId(k, e->exit));
            root[find(k)] = find(e->target);
        }
    }
    CHECK(forward == reversed);

    // Proposition "Graph Size", slightly strengthened: the -2 is counted once per connected component of the graph
    int components = 0;
    for (int k = 0; k < keys; ++k) components += find(k) == k;
    const int kappa = cornerCount(grid);
    CHECK(keys <= std::min(graph.intervalCount(), kappa));
    CHECK(2 * edges <= 4 * keys + kappa - 4 * components);
}

// KIA* against breadth-first search for all pairs of traversable cells
void checkAllPairs(const Grid& grid) {
    const KeyIntervalGraph graph(grid);
    KIAStar solver(graph);
    const int height = static_cast<int>(grid.size()), width = static_cast<int>(grid[0].size());
    for (int s = 0; s < width * height; ++s) {
        const Vertex from(s % width, s / width);
        if (grid[from.y][from.x] != 0) continue;
        const auto distance = path_check::distancesFrom(grid, from);
        for (int t = 0; t < width * height; ++t) {
            const Vertex to(t % width, t / width);
            if (grid[to.y][to.x] != 0) continue;
            const auto path = solver.search(from, to);
            CHECK(static_cast<int>(path.size()) - 1 == distance[t]);
            if (!path.empty()) CHECK(path_check::isValidPath(grid, path, from, to));
        }
    }
}

// ---- tests ----

void testFigure1() {
    const Grid grid = figure1();
    const KeyIntervalGraph graph(grid);
    CHECK((keySet(graph) ==
           std::set<Interval>{{1, 1, 6}, {2, 0, 7}, {4, 0, 2}, {4, 5, 7}, {5, 0, 7}, {7, 6, 7}}));
    for (int k = 0; k < graph.keyCount(); ++k) {  // the crosses of Figure 1(a)
        const auto& key = graph.key(k);
        const int expected = key.x == 1                     ? KeyIntervalGraph::GAP_ABOVE | KeyIntervalGraph::GAP_BELOW
                             : key.x == 4 && key.start == 0 ? KeyIntervalGraph::GAP_BELOW
                             : key.x == 4 || key.x == 7     ? KeyIntervalGraph::GAP_ABOVE
                                                            : 0;
        CHECK(key.gaps == expected);
    }
    KIAStar solver(graph);
    const auto path = solver.search(Vertex(0, 3), Vertex(8, 1));
    CHECK(path.size() == 17);  // length 16
    CHECK(path_check::isValidPath(grid, path, Vertex(0, 3), Vertex(8, 1)));
    CHECK(!solver.stats().direct);
    checkRepresentation(grid);
    checkAllPairs(grid);
}

// The grids that attain both bounds of Proposition "Graph Size".
void testTightSizeBound() {
    for (int h = 1; h <= 6; ++h) {
        Grid grid(3, std::vector<int>(3 * h, 0));
        for (int j = 0; j < h; ++j) grid[1][3 * j + 1] = 1;
        const KeyIntervalGraph graph(grid);
        CHECK(cornerCount(grid) == 4 * h);
        CHECK(graph.keyCount() == 4 * h);
        CHECK(graph.edgeCount() == 10 * h - 2);
    }
}

void testSpecialCases() {
    // no key interval: every query is answered directly
    const Grid open(5, std::vector<int>(7, 0));
    const KeyIntervalGraph openGraph(open);
    CHECK(openGraph.keyCount() == 0 && openGraph.componentCount() == 1);
    KIAStar openSolver(openGraph);
    CHECK(openSolver.search(Vertex(0, 0), Vertex(6, 4)).size() == 11);
    CHECK(openSolver.stats().direct && openSolver.stats().expanded == 0);
    CHECK((openSolver.search(Vertex(2, 2), Vertex(2, 2)) == std::vector<Vertex>{Vertex(2, 2)}));

    // blocked, outside and unreachable endpoints
    const Grid split = parse({"..#..", ".##..", "..#.."});
    const KeyIntervalGraph splitGraph(split);
    KIAStar splitSolver(splitGraph);
    CHECK(splitSolver.search(Vertex(0, 0), Vertex(4, 0)).empty());
    CHECK(splitSolver.search(Vertex(2, 0), Vertex(0, 0)).empty());
    CHECK(splitSolver.search(Vertex(0, 0), Vertex(5, 0)).empty());
    CHECK(splitSolver.search(Vertex(0, -1), Vertex(0, 0)).empty());

    // degenerate grids
    CHECK(KeyIntervalGraph(Grid{}).intervalCount() == 0);
    CHECK(KeyIntervalGraph(Grid(3, std::vector<int>(3, 1))).intervalCount() == 0);
    bool rejected = false;
    try {
        KeyIntervalGraph ragged(Grid{{0, 0, 0}, {0, 0}});
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    CHECK(rejected);
}

void testAllSmallGrids(int width, int height) {
    const int cells = width * height;
    for (std::uint32_t mask = 0; mask < (1u << cells); ++mask) {
        Grid grid(height, std::vector<int>(width));
        for (int i = 0; i < cells; ++i) grid[i / width][i % width] = (mask >> i) & 1u;
        checkRepresentation(grid);
        checkAllPairs(grid);
    }
}

void testRandomGrids() {
    std::mt19937 rng(20270101);
    for (int i = 0; i < 600; ++i) {
        const int width = 5 + static_cast<int>(rng() % 14), height = 5 + static_cast<int>(rng() % 14);
        const Grid grid = randomGrid(rng, width, height, 0.05 + 0.4 * (i % 9) / 8.0);
        checkRepresentation(grid);
        checkAllPairs(grid);
    }
}

}  // namespace

int main() {
    const std::pair<const char*, void (*)()> tests[] = {
        {"figure 1", testFigure1},
        {"tight size bound", testTightSizeBound},
        {"special cases", testSpecialCases},
        {"all 4 x 3 grids", [] { testAllSmallGrids(4, 3); }},
        {"all 3 x 4 grids", [] { testAllSmallGrids(3, 4); }},
        {"random grids", testRandomGrids},
    };
    for (const auto& [name, test] : tests) {
        const int before = failures;
        test();
        std::printf("%-18s %s\n", name, failures == before ? "ok" : "FAILED");
    }
    return failures == 0 ? 0 : 1;
}
