#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "BucketQueue.h"
#include "Grid.h"
#include "KeyIntervalGraph.h"

namespace kia {

/**
 * Key-Interval A* (KIA*): complete and optimal search on the key-interval graph of a four-connected unit-cost grid
 * (see the paper, Section "Key-Interval A*").
 *
 * A state c consists of a key interval c.K, a representative cell c.v in c.K and the cost g(c) of a path from s to c.v.
 * It represents the arrival-cost profile Phi_c(v) = g(c) + d_M(c.v, v) over the cells v of c.K, and h(c) = d_M(c.v, t).
 *
 * The search is Algorithm 1 of the paper with the two shortcuts of its Section "Search and Path Construction", which do
 * not affect the lengths of the returned paths:
 *   - No successor is generated at the parent's key interval, since the parent's profile dominates it.
 *   - A query is also answered directly if s and t lie in the same key interval, or if their intervals belong or are
 *     adjacent to a common non-key component.
 *
 * The solver keeps a reusable query workspace, so one object must not be used by several threads at once; any number
 * of solvers can share one KeyIntervalGraph.
 */
class KIAStar {
public:
    // Counters of the last search.
    struct Stats {
        long long expanded = 0;   // states expanded, including the one whose path is returned
        long long generated = 0;  // successors generated, not counting initial states
        long long inserted = 0;   // states inserted into the queue, including initial ones
        bool direct = false;      // answered directly, without search
    };

    // The graph must outlive the solver.
    explicit KIAStar(const KeyIntervalGraph& graph);

    // Returns a shortest path from s to t as the sequence of all its cells, including s and t. The result is empty if
    // t is unreachable from s, or if s or t is blocked or outside the grid.
    std::vector<Vertex> search(const Vertex& s, const Vertex& t);

    const Stats& stats() const { return stats_; }

private:
    using NeighborRef = KeyIntervalGraph::NeighborRef;

    static constexpr int NONE = -1;

    // Queue entry.
    struct State {
        int g;
        int key;     // c.K
        int row;     // c.v = (c.K.x, row)
        int record;  // index in records_; identifies the state
        int parentKey;
    };

    // What path construction needs of a state. A record is kept when its state is removed from the retained set.
    struct Record {
        int parent = NONE;    // record of the parent state
        Vertex v;             // representative (t in the last record of a returned path)
        int interval = NONE;  // interval containing v
        int exit = NONE;      // second interval of the chain from the parent's representative to v; NONE if the
                              // chain is a single interval or starts in a non-key interval
    };

    // Profile of a retained state.
    struct Profile {
        int row;
        int g;
        int record;
    };

    // Retained set R(K), none of whose states dominates another. Most sets are tiny, so the first profiles are stored
    // inline.
    class RetainedSet {
    public:
        void clear();
        bool contains(int record) const;
        // Discards the profile and returns false if a retained one dominates it; otherwise adds it and removes the
        // profiles that it dominates.
        bool offer(const Profile& candidate);

    private:
        static constexpr std::size_t INLINE_CAPACITY = 2;
        std::array<Profile, INLINE_CAPACITY> inline_{};
        std::uint32_t inlineCount_ = 0;
        std::vector<Profile> overflow_;
    };

    // The interval of s or t, which is either key or in a non-key component.
    struct Endpoint {
        int interval = NONE;
        int key = NONE;
        int component = NONE;
    };

    Endpoint locate(const Vertex& v) const;
    // A non-key component to which the intervals of both endpoints belong or are adjacent, or NONE.
    int sharedContext(const Endpoint& s, const Endpoint& t) const;
    std::vector<Vertex> directPath(const Vertex& s, const Endpoint& from, const Vertex& t, int component) const;
    std::vector<Vertex> constructPath(const Vertex& s, int startInterval, int length);

    void offerState(int key, const Vertex& from, int g, int parentKey, int parentRecord, int exit, const Vertex& t);

    const KeyIntervalGraph& graph_;
    Stats stats_;

    // query workspace
    BucketQueue<State> queue_;
    std::vector<RetainedSet> retained_;         // per key interval
    std::vector<std::uint32_t> retainedEpoch_;  // per key interval: the query that last used its retained set
    std::uint32_t epoch_ = 0;
    std::vector<Record> records_;
    std::vector<int> recordChain_;
};

}  // namespace kia
