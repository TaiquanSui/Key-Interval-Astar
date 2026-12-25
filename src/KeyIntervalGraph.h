#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "Grid.h"

namespace kia {

/**
 * The key-interval representation of a four-connected grid: all intervals, the key-interval graph and the non-key
 * components. It is built once per map in O(width * height) time and replaces the grid at query time (the intervals
 * encode the map losslessly), so the grid is not retained.
 *
 * Definitions (see the paper, Section "The Key-Interval Representation"):
 *   interval            <x, y_s, y_e>, a maximal run of traversable cells in column x
 *   direct neighbors    intervals of adjacent columns that contain cells of a common row
 *   corner              a point at which exactly one blocked cell and three traversable cells meet
 *   obstacle side       a horizontal or vertical segment that joins two corners, with only blocked cells along one
 *                       flank and only traversable cells along the other
 *   key interval        an interval that contains
 *                         (i)  the traversable cells along a vertical obstacle side, or
 *                         (ii) the rightmost traversable cell along a horizontal obstacle side
 *   chain               a sequence of direct neighbors (I_0, ..., I_m), m >= 0, in strictly increasing or strictly
 *                       decreasing columns whose internal intervals are non-key; it realizes the Manhattan distance
 *                       between any cell of I_0 and any cell of I_m (Lemma "Chain Paths")
 *   edge                a chain with m >= 1 and key endpoints
 *   non-key component   a maximal connected set of non-key intervals: a chain with at most one adjacent key interval
 *                       at each end
 *
 * The construction finds obstacle sides through gaps: a gap is a run of blocked cells between two consecutive runs of
 * traversable cells in a column or row that both touch the same run of the adjacent column or row, and the boundary
 * between the gap and that run is an obstacle side. Clause (i) thus holds iff the interval has at least two direct
 * neighbors on the left or at least two on the right.
 *
 * Numbering: an interval id is the rank of an interval in column-major order (x, then y_s), and a key index is the
 * rank of a key interval in the same order. The direct neighbors of an interval on the left (or right) are therefore a
 * contiguous range of ids, and a neighbor of a key interval is identified by left or right and its position in that
 * range (NeighborRef).
 */
class KeyIntervalGraph {
public:
    // A direct neighbor of a key interval: (position in the left or right range << 1) | (1 if on the left).
    using NeighborRef = std::uint32_t;

    // Which horizontal obstacle sides select a key interval by clause (ii): one at its upper end, below a gap
    // (GAP_ABOVE), or one at its lower end, above a gap (GAP_BELOW).
    enum : std::uint8_t { GAP_ABOVE = 1, GAP_BELOW = 2 };

    struct KeyInterval {
        int x, start, end;           // <x, y_s, y_e>
        int leftFirst, leftCount;    // direct neighbors on the left:  ids [leftFirst, leftFirst + leftCount)
        int rightFirst, rightCount;  // direct neighbors on the right: ids [rightFirst, rightFirst + rightCount)
        std::uint8_t gaps;           // clause (ii): GAP_ABOVE and/or GAP_BELOW, 0 if only clause (i) holds
        int intervalId;
    };

    // Edge (I_0, ..., I_m) leaving I_0.
    struct Edge {
        std::int32_t target;  // key index of I_m
        NeighborRef exit;     // I_1 as a direct neighbor of I_0
        NeighborRef entry;    // I_{m-1} as a direct neighbor of I_m, i.e. the exit of the reversed edge
    };

    // One end of a non-key component.
    struct Boundary {
        std::int32_t key = -1;  // key index of the adjacent key interval, or -1 if there is none at this end
        NeighborRef exit = 0;   // the component's interval next to the key interval, as its direct neighbor
    };
    struct NonKeyComponent {
        Boundary boundary[2];
    };

    // Throws std::invalid_argument if the rows of the grid differ in width.
    explicit KeyIntervalGraph(const Grid& grid);

    int width() const { return width_; }
    int height() const { return height_; }

    // ---- intervals ----
    int intervalCount() const { return static_cast<int>(start_.size()); }
    // id of the interval containing v, or -1 if v is blocked or outside the grid; O(log) in the column's intervals
    int findInterval(const Vertex& v) const;
    int intervalStart(int id) const { return start_[id]; }
    int intervalEnd(int id) const { return end_[id]; }
    // the only direct neighbor of an interval on the left (or right), or -1 if it has none or several there
    int uniqueNeighbor(int id, bool left) const { return left ? leftNeighbor_[id] : rightNeighbor_[id]; }
    // key index of an interval, or -1 if it is non-key
    int keyOf(int id) const { return tag_[id] >= 0 ? tag_[id] : -1; }
    // non-key component of an interval, or -1 if it is key
    int componentOf(int id) const { return tag_[id] < 0 ? ~tag_[id] : -1; }

    // ---- key-interval graph ----
    int keyCount() const { return static_cast<int>(keys_.size()); }
    const KeyInterval& key(int k) const { return keys_[k]; }
    // interval id of a direct neighbor of key interval k
    int neighborId(int k, NeighborRef ref) const {
        const KeyInterval& key = keys_[k];
        return ((ref & 1u) ? key.leftFirst : key.rightFirst) + static_cast<int>(ref >> 1);
    }
    int edgeCount() const { return static_cast<int>(edges_.size()); }
    const Edge* edgesBegin(int k) const { return edges_.data() + edgeBegin_[k]; }
    const Edge* edgesEnd(int k) const { return edges_.data() + edgeBegin_[k + 1]; }

    // ---- non-key components ----
    int componentCount() const { return static_cast<int>(components_.size()); }
    const NonKeyComponent& component(int c) const { return components_[c]; }
    // whether key interval k is adjacent to component c
    bool bounds(int k, int c) const {
        const NonKeyComponent& component = components_[c];
        return component.boundary[0].key == k || component.boundary[1].key == k;
    }
    // the components adjacent to key interval k
    const int* boundedComponentsBegin(int k) const { return keyComponents_.data() + keyComponentBegin_[k]; }
    const int* boundedComponentsEnd(int k) const { return keyComponents_.data() + keyComponentBegin_[k + 1]; }

    // retained memory in bytes
    std::size_t memoryBytes() const;

private:
    int width_ = 0;
    int height_ = 0;

    std::vector<int> columnBegin_;  // per column: id of its first interval (width + 1 entries)
    std::vector<int> start_, end_;  // per interval
    std::vector<int> tag_;          // per interval: key index if >= 0, otherwise ~(component index)
    std::vector<int> leftNeighbor_, rightNeighbor_;

    std::vector<KeyInterval> keys_;
    std::vector<int> edgeBegin_;  // per key interval (keys + 1 entries)
    std::vector<Edge> edges_;
    std::vector<NonKeyComponent> components_;
    std::vector<int> keyComponentBegin_;  // per key interval (keys + 1 entries)
    std::vector<int> keyComponents_;

    // Direct neighbors of every interval: ids [leftFirst, leftLast) and [rightFirst, rightLast). Build time only.
    struct Neighbors {
        std::vector<int> leftFirst, leftLast, rightFirst, rightLast;
    };

    void extractIntervals(const Grid& grid);
    Neighbors findNeighbors();
    std::vector<std::uint8_t> findHorizontalGaps(const Grid& grid) const;
    void selectKeyIntervals(const Neighbors& neighbors, const std::vector<std::uint8_t>& gaps);
    void traceChains(const Neighbors& neighbors);
    void indexComponents();
};

}  // namespace kia
