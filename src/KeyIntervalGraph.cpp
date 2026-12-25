#include "KeyIntervalGraph.h"

#include <algorithm>
#include <climits>
#include <stdexcept>
#include <utility>

namespace kia {

namespace {

constexpr int UNASSIGNED = INT_MIN;

// A maximal run of traversable cells in the row being scanned.
struct RowRun {
    int start, end;
};

void extractRowRuns(const std::vector<int>& row, std::vector<RowRun>& runs) {
    runs.clear();
    const int width = static_cast<int>(row.size());
    int x = 0;
    while (x < width) {
        while (x < width && row[x] != 0) ++x;
        if (x >= width) break;
        const int start = x;
        while (x < width && row[x] == 0) ++x;
        runs.push_back(RowRun{start, x - 1});
    }
}

// Calls onGap(c) for every horizontal obstacle side between a run in `runs` and a gap in the adjacent row `others`,
// where c is the rightmost column of the side. The gap lies between two consecutive runs in `others` that both share a
// column with the run in `runs`.
template <class OnGap>
void forEachGap(const std::vector<RowRun>& runs, const std::vector<RowRun>& others, OnGap onGap) {
    std::size_t low = 0;
    for (const RowRun& run : runs) {
        while (low < others.size() && others[low].end < run.start) ++low;
        std::size_t high = low;
        while (high < others.size() && others[high].start <= run.end) ++high;
        for (std::size_t j = low + 1; j < high; ++j) onGap(others[j].start - 1);
        if (high > low) low = high - 1;
    }
}

KeyIntervalGraph::NeighborRef makeRef(int position, bool left) {
    return (static_cast<KeyIntervalGraph::NeighborRef>(position) << 1) | (left ? 1u : 0u);
}

template <class T>
std::size_t vectorBytes(const std::vector<T>& v) {
    return v.capacity() * sizeof(T);
}

}  // namespace

KeyIntervalGraph::KeyIntervalGraph(const Grid& grid)
    : width_(grid.empty() ? 0 : static_cast<int>(grid[0].size())), height_(static_cast<int>(grid.size())) {
    for (const auto& row : grid) {
        if (static_cast<int>(row.size()) != width_) {
            throw std::invalid_argument("KeyIntervalGraph: all grid rows must have the same width");
        }
    }
    extractIntervals(grid);
    const Neighbors neighbors = findNeighbors();
    selectKeyIntervals(neighbors, findHorizontalGaps(grid));
    traceChains(neighbors);
    indexComponents();
}

int KeyIntervalGraph::findInterval(const Vertex& v) const {
    if (v.x < 0 || v.x >= width_ || v.y < 0 || v.y >= height_) return -1;
    const int* begin = start_.data() + columnBegin_[v.x];
    const int* end = start_.data() + columnBegin_[v.x + 1];
    const int* it = std::upper_bound(begin, end, v.y);
    if (it == begin) return -1;
    const int id = static_cast<int>(it - start_.data()) - 1;
    return end_[id] >= v.y ? id : -1;
}

// Intervals in column-major order, by two row-major passes over the grid.
void KeyIntervalGraph::extractIntervals(const Grid& grid) {
    columnBegin_.assign(static_cast<std::size_t>(width_) + 1, 0);
    for (int y = 0; y < height_; ++y) {
        const int* row = grid[y].data();
        const int* above = y > 0 ? grid[y - 1].data() : nullptr;
        for (int x = 0; x < width_; ++x) {
            if (row[x] == 0 && (!above || above[x] != 0)) ++columnBegin_[x + 1];
        }
    }
    for (int x = 0; x < width_; ++x) columnBegin_[x + 1] += columnBegin_[x];

    const int count = columnBegin_[width_];
    start_.assign(count, 0);
    end_.assign(count, 0);
    std::vector<int> cursor(columnBegin_.begin(), columnBegin_.end() - 1);
    for (int y = 0; y < height_; ++y) {
        const int* row = grid[y].data();
        const int* above = y > 0 ? grid[y - 1].data() : nullptr;
        const int* below = y + 1 < height_ ? grid[y + 1].data() : nullptr;
        for (int x = 0; x < width_; ++x) {
            if (row[x] != 0) continue;
            if (!above || above[x] != 0) start_[cursor[x]] = y;
            if (!below || below[x] != 0) end_[cursor[x]++] = y;
        }
    }
}

// Direct neighbors, by merging the ordered interval lists of adjacent columns.
KeyIntervalGraph::Neighbors KeyIntervalGraph::findNeighbors() {
    const int count = intervalCount();
    Neighbors n;
    n.leftFirst.assign(count, 0);
    n.leftLast.assign(count, 0);
    n.rightFirst.assign(count, 0);
    n.rightLast.assign(count, 0);

    // for every interval of column x, its range of direct neighbors in the adjacent column `other`
    auto merge = [&](int x, int other, std::vector<int>& first, std::vector<int>& last) {
        const int otherEnd = columnBegin_[other + 1];
        int low = columnBegin_[other];
        for (int i = columnBegin_[x]; i < columnBegin_[x + 1]; ++i) {
            while (low < otherEnd && end_[low] < start_[i]) ++low;
            int high = low;
            while (high < otherEnd && start_[high] <= end_[i]) ++high;
            first[i] = low;
            last[i] = high;
            if (high > low) low = high - 1;
        }
    };
    for (int x = 1; x < width_; ++x) {
        merge(x, x - 1, n.leftFirst, n.leftLast);
        merge(x - 1, x, n.rightFirst, n.rightLast);
    }

    leftNeighbor_.assign(count, -1);
    rightNeighbor_.assign(count, -1);
    for (int i = 0; i < count; ++i) {
        if (n.leftLast[i] - n.leftFirst[i] == 1) leftNeighbor_[i] = n.leftFirst[i];
        if (n.rightLast[i] - n.rightFirst[i] == 1) rightNeighbor_[i] = n.rightFirst[i];
    }
    return n;
}

// Clause (ii): finds the horizontal obstacle sides by comparing the runs of adjacent rows, and selects the interval
// that contains the rightmost traversable cell along each side. The rows queried in a column never decrease, so one
// cursor per column finds it.
std::vector<std::uint8_t> KeyIntervalGraph::findHorizontalGaps(const Grid& grid) const {
    std::vector<std::uint8_t> gaps(static_cast<std::size_t>(intervalCount()), 0);
    std::vector<int> cursor(columnBegin_.begin(), columnBegin_.end() - 1);
    auto select = [&](int x, int y, std::uint8_t side) {
        int& id = cursor[x];
        while (end_[id] < y) ++id;
        gaps[id] |= side;
    };
    std::vector<RowRun> above, current;
    for (int y = 0; y < height_; ++y) {
        extractRowRuns(grid[y], current);
        if (y > 0) {
            forEachGap(above, current, [&](int x) { select(x, y - 1, GAP_BELOW); });
            forEachGap(current, above, [&](int x) { select(x, y, GAP_ABOVE); });
        }
        std::swap(above, current);
    }
    return gaps;
}

void KeyIntervalGraph::selectKeyIntervals(const Neighbors& n, const std::vector<std::uint8_t>& gaps) {
    tag_.assign(static_cast<std::size_t>(intervalCount()), UNASSIGNED);
    for (int x = 0; x < width_; ++x) {
        for (int i = columnBegin_[x]; i < columnBegin_[x + 1]; ++i) {
            const int leftCount = n.leftLast[i] - n.leftFirst[i];
            const int rightCount = n.rightLast[i] - n.rightFirst[i];
            const bool isKey = leftCount >= 2 || rightCount >= 2  // clause (i)
                               || gaps[i] != 0;                   // clause (ii)
            if (!isKey) continue;
            tag_[i] = keyCount();
            keys_.push_back(KeyInterval{x, start_[i], end_[i], n.leftFirst[i], leftCount, n.rightFirst[i], rightCount,
                                        gaps[i], i});
        }
    }
    keys_.shrink_to_fit();
}

// Edges and non-key components, by following from every key interval the unique continuation of the non-key intervals.
// Every non-key interval is visited at most twice, once from each end of its component.
void KeyIntervalGraph::traceChains(const Neighbors& n) {
    edgeBegin_.assign(static_cast<std::size_t>(keyCount()) + 1, 0);
    for (int k = 0; k < keyCount(); ++k) {
        edgeBegin_[k] = edgeCount();
        const int origin = keys_[k].intervalId;
        for (const bool left : {true, false}) {
            const std::vector<int>& first = left ? n.leftFirst : n.rightFirst;
            const std::vector<int>& last = left ? n.leftLast : n.rightLast;
            // `from` as a direct neighbor of the key interval `to`, which the chain enters from the opposite side
            auto entryRef = [&](int from, int to) {
                return makeRef(from - (left ? n.rightFirst[to] : n.leftFirst[to]), !left);
            };
            for (int neighbor = first[origin]; neighbor < last[origin]; ++neighbor) {
                const NeighborRef exit = makeRef(neighbor - first[origin], left);
                if (tag_[neighbor] >= 0) {
                    edges_.push_back(Edge{tag_[neighbor], exit, entryRef(origin, neighbor)});
                    continue;
                }
                const bool isNew = tag_[neighbor] == UNASSIGNED;
                const int c = isNew ? componentCount() : ~tag_[neighbor];
                if (isNew) {
                    components_.push_back(NonKeyComponent{});
                    components_[c].boundary[0] = Boundary{k, exit};
                }
                for (int id = neighbor;;) {
                    if (isNew) tag_[id] = ~c;
                    if (first[id] == last[id]) break;  // the chain ends without reaching a key interval: no edge
                    const int next = first[id];
                    if (tag_[next] >= 0) {
                        const NeighborRef entry = entryRef(id, next);
                        edges_.push_back(Edge{tag_[next], exit, entry});
                        if (isNew) components_[c].boundary[1] = Boundary{tag_[next], entry};
                        break;
                    }
                    id = next;
                }
            }
        }
    }
    edgeBegin_[keyCount()] = edgeCount();

    // Components adjacent to no key interval; the first interval found is the leftmost one of its chain.
    for (int i = 0; i < intervalCount(); ++i) {
        if (tag_[i] != UNASSIGNED) continue;
        const int c = componentCount();
        components_.push_back(NonKeyComponent{});
        for (int id = i;; id = n.rightFirst[id]) {
            tag_[id] = ~c;
            if (n.rightFirst[id] == n.rightLast[id]) break;
        }
    }
    edges_.shrink_to_fit();
    components_.shrink_to_fit();
}

void KeyIntervalGraph::indexComponents() {
    keyComponentBegin_.assign(static_cast<std::size_t>(keyCount()) + 1, 0);
    for (const NonKeyComponent& component : components_) {
        for (const Boundary& boundary : component.boundary) {
            if (boundary.key >= 0) ++keyComponentBegin_[boundary.key + 1];
        }
    }
    for (int k = 0; k < keyCount(); ++k) keyComponentBegin_[k + 1] += keyComponentBegin_[k];

    keyComponents_.assign(static_cast<std::size_t>(keyComponentBegin_[keyCount()]), 0);
    std::vector<int> position(keyComponentBegin_.begin(), keyComponentBegin_.end() - 1);
    for (int c = 0; c < componentCount(); ++c) {
        for (const Boundary& boundary : components_[c].boundary) {
            if (boundary.key >= 0) keyComponents_[position[boundary.key]++] = c;
        }
    }
}

std::size_t KeyIntervalGraph::memoryBytes() const {
    return sizeof(*this) + vectorBytes(columnBegin_) + vectorBytes(start_) + vectorBytes(end_) + vectorBytes(tag_) +
           vectorBytes(leftNeighbor_) + vectorBytes(rightNeighbor_) + vectorBytes(keys_) + vectorBytes(edgeBegin_) +
           vectorBytes(edges_) + vectorBytes(components_) + vectorBytes(keyComponentBegin_) +
           vectorBytes(keyComponents_);
}

}  // namespace kia
