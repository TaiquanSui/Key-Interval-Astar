# Key-Interval A* (KIA*)

C++ implementation of the paper

> **Searching Only Where Paths Branch: Key-Interval Graphs for Optimal Four-Connected Grid Pathfinding**

KIA* finds shortest paths on four-connected grid maps with unit edge costs. Free space is decomposed into maximal
vertical runs of traversable cells (*intervals*). The *key intervals*, which lie beside obstacles where paths can
branch, become the vertices of a graph whose edges realize Manhattan distances. The graph is built in time linear in the
grid size, its own size is linear in the number of obstacle corners, and KIA* searches it with exact arrival-cost
profiles. The search is complete and optimal.

## Build

Requires CMake 3.14 or later and a C++17 compiler. There are no other dependencies.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure   # --test-dir needs CMake 3.20 or later
```

## Use as a library

Link the CMake target `kia`, or add the files in `src/` to your project.

```cpp
#include <vector>

#include "KIAStar.h"
#include "KeyIntervalGraph.h"

int main() {
    // grid[y][x]: 0 = traversable, anything else = blocked; rows increase downward
    const kia::Grid grid = {
        {0, 0, 0, 0},
        {0, 1, 1, 0},
        {0, 0, 0, 0},
    };

    const kia::KeyIntervalGraph graph(grid);  // preprocessing, once per map; the grid is not needed afterwards
    kia::KIAStar solver(graph);

    // all cells of a shortest path from (x, y) = (0, 1) to (3, 1), or an empty vector if there is none
    const std::vector<kia::Vertex> path = solver.search({0, 1}, {3, 1});
    return path.size() == 6 ? 0 : 1;
}
```

A `KIAStar` object reuses its memory between queries and must not be used by several threads at once. Any number of
solvers can share one `KeyIntervalGraph`.

## Run on benchmark maps

`kia_benchmark` reads the map and scenario files of the [MovingAI benchmarks](https://movingai.com/benchmarks/):

```bash
./build/kia_benchmark examples/figure1.map examples/figure1.map.scen --verify
```

It prints the size of the representation, the preprocessing time, the retained memory, and the mean number of expanded
states and query time. Options:

| Option | Effect |
|---|---|
| `--runs N` | number of timed preprocessing runs and timed passes over the queries (default 5); medians are reported |
| `--verify` | check every path cell by cell, and its length against breadth-first search |
| `--csv FILE` | write the path length and the number of expanded states of every query |

## Relation to the paper

| Paper | Code |
|---|---|
| Obstacle sides, key intervals, key-interval graph, non-key components, construction | `src/KeyIntervalGraph.*` |
| States, dominance, initialization, transitions, search, path construction | `src/KIAStar.*` |
| Integer bucket queue with last-in-first-out tie-breaking | `src/BucketQueue.h` |
| Map and scenario reader, benchmark program, breadth-first reference | `tools/` |
| Checks of the definitions, the size bounds, and optimality | `test/kia_test.cpp` |

The search is Algorithm 1 with the two shortcuts described in the paper; they are also listed in `src/KIAStar.h`. The
number of expanded states includes the state whose path is returned, as in the paper.

This is a cleaned-up version of the implementation used in the experiments. It returns paths of the same length with
the same number of expanded states on all 1,732,180 queries of the 753 standard maps and the 35 Iron Harvest maps. The
times in the paper were measured with the original implementation, and they are geometric means over queries and maps,
whereas `kia_benchmark` prints the arithmetic mean over the queries of one map. The baselines are not part of this
repository.

## Citation

The BibTeX entry will be added when the paper is published.

## License

[MIT](LICENSE)
