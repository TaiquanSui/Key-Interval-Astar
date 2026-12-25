#include "KIAStar.h"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace kia {

namespace {

inline int clamp(int value, int low, int high) { return std::max(low, std::min(value, high)); }

// Appends the path from `from` to `to` along the chain between their intervals (without `from` itself) to `path`. It is
// the Manhattan-feasible path of Lemma "Chain Paths", which crosses to each next interval at the row nearest to the
// current one. `exit` is the second interval of the chain; if it is -1, it is the unique neighbor towards `to`, as for
// every internal interval of the chain.
void appendConnection(const KeyIntervalGraph& graph, const Vertex& from, int interval, int exit, const Vertex& to,
                      std::vector<Vertex>& path) {
    int x = from.x;
    int row = from.y;
    auto moveVertically = [&](int targetRow) {
        const int step = targetRow > row ? 1 : -1;
        while (row != targetRow) {
            row += step;
            path.emplace_back(x, row);
        }
    };

    const bool left = to.x < x;
    const int step = left ? -1 : 1;
    while (x != to.x) {
        const int next = exit >= 0 ? exit : graph.uniqueNeighbor(interval, left);
        exit = -1;
        if (next < 0) {
            throw std::logic_error("KIA*: broken interval chain");
        }
        // cross at the row of `next` nearest to the current row, which also lies in `interval`
        moveVertically(clamp(row, std::max(graph.intervalStart(interval), graph.intervalStart(next)),
                             std::min(graph.intervalEnd(interval), graph.intervalEnd(next))));
        x += step;
        path.emplace_back(x, row);
        interval = next;
    }
    moveVertically(to.y);
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------
// Retained sets
// ---------------------------------------------------------------------------------------------------------------------

void KIAStar::RetainedSet::clear() {
    inlineCount_ = 0;
    overflow_.clear();
}

bool KIAStar::RetainedSet::contains(int record) const {
    for (std::uint32_t i = 0; i < inlineCount_; ++i) {
        if (inline_[i].record == record) return true;
    }
    for (const Profile& profile : overflow_) {
        if (profile.record == record) return true;
    }
    return false;
}

bool KIAStar::RetainedSet::offer(const Profile& candidate) {
    // a dominates b iff the profile of a at the representative of b is at most g(b)
    auto dominates = [](const Profile& a, const Profile& b) { return a.g + std::abs(a.row - b.row) <= b.g; };

    for (std::uint32_t i = 0; i < inlineCount_; ++i) {
        if (dominates(inline_[i], candidate)) return false;
    }
    for (const Profile& profile : overflow_) {
        if (dominates(profile, candidate)) return false;
    }

    std::uint32_t kept = 0;
    for (std::uint32_t i = 0; i < inlineCount_; ++i) {
        if (!dominates(candidate, inline_[i])) inline_[kept++] = inline_[i];
    }
    inlineCount_ = kept;
    std::size_t keptOverflow = 0;
    for (const Profile& profile : overflow_) {
        if (!dominates(candidate, profile)) overflow_[keptOverflow++] = profile;
    }
    overflow_.resize(keptOverflow);

    if (inlineCount_ < INLINE_CAPACITY) {
        inline_[inlineCount_++] = candidate;
    } else {
        overflow_.push_back(candidate);
    }
    return true;
}

// ---------------------------------------------------------------------------------------------------------------------
// Search
// ---------------------------------------------------------------------------------------------------------------------

KIAStar::KIAStar(const KeyIntervalGraph& graph)
    : graph_(graph),
      retained_(static_cast<std::size_t>(graph.keyCount())),
      retainedEpoch_(static_cast<std::size_t>(graph.keyCount()), 0) {}

KIAStar::Endpoint KIAStar::locate(const Vertex& v) const {
    Endpoint endpoint;
    endpoint.interval = graph_.findInterval(v);
    if (endpoint.interval != NONE) {
        endpoint.key = graph_.keyOf(endpoint.interval);
        endpoint.component = graph_.componentOf(endpoint.interval);
    }
    return endpoint;
}

int KIAStar::sharedContext(const Endpoint& s, const Endpoint& t) const {
    if (s.component != NONE && t.component != NONE) return s.component == t.component ? s.component : NONE;
    if (s.component != NONE) return graph_.bounds(t.key, s.component) ? s.component : NONE;
    if (t.component != NONE) return graph_.bounds(s.key, t.component) ? t.component : NONE;
    // both endpoints lie in key intervals: only a component adjacent to both can be shared
    for (const int* c = graph_.boundedComponentsBegin(s.key); c != graph_.boundedComponentsEnd(s.key); ++c) {
        if (graph_.bounds(t.key, *c)) return *c;
    }
    return NONE;
}

// Creates the state at key interval `key` whose profile extends cost g at `from` along a chain, with representative
// proj_K(from), and offers it: it is inserted into the queue unless a retained state dominates it.
inline void KIAStar::offerState(int key, const Vertex& from, int g, int parentKey, int parentRecord, int exit,
                                const Vertex& t) {
    const KeyIntervalGraph::KeyInterval& interval = graph_.key(key);
    const Vertex v(interval.x, clamp(from.y, interval.start, interval.end));
    const State state{g + manhattan(from, v), key, v.y, static_cast<int>(records_.size()), parentKey};

    if (retainedEpoch_[key] != epoch_) {
        retainedEpoch_[key] = epoch_;
        retained_[key].clear();
    }
    if (!retained_[key].offer(Profile{state.row, state.g, state.record})) return;
    records_.push_back(Record{parentRecord, v, interval.intervalId, exit});
    queue_.push(state.g + manhattan(v, t), state);
    ++stats_.inserted;
}

std::vector<Vertex> KIAStar::search(const Vertex& s, const Vertex& t) {
    stats_ = Stats{};
    const Endpoint start = locate(s);
    const Endpoint target = locate(t);
    if (start.interval == NONE || target.interval == NONE) return {};

    // Direct path: the intervals of s and t are equal, or belong or are adjacent to a common non-key component.
    const int shared = start.interval == target.interval ? NONE : sharedContext(start, target);
    if (start.interval == target.interval || shared != NONE) {
        stats_.direct = true;
        return directPath(s, start, t, shared);
    }

    // Access intervals K_t: the interval of t if it is key, otherwise the key intervals adjacent to its component.
    KeyIntervalGraph::Boundary targetBoundary[2];
    if (target.key != NONE) {
        targetBoundary[0].key = target.key;
    } else {
        targetBoundary[0] = graph_.component(target.component).boundary[0];
        targetBoundary[1] = graph_.component(target.component).boundary[1];
        if (targetBoundary[0].key == NONE && targetBoundary[1].key == NONE) return {};
    }

    if (epoch_ == std::numeric_limits<std::uint32_t>::max()) {
        std::fill(retainedEpoch_.begin(), retainedEpoch_.end(), 0u);
        epoch_ = 0;
    }
    ++epoch_;
    records_.clear();
    queue_.reset(manhattan(s, t));  // f(c) >= d_M(s, t) for every state

    // One initial state per access interval of s. If there are two, each of them plays the role of the parent's key
    // interval for the other (see the edge loop below): a successor that leaves one for the other costs at least
    // d_M(s, v) at every cell v there, which is the other's initial profile.
    if (start.key != NONE) {
        offerState(start.key, s, 0, NONE, NONE, NONE, t);
    } else {
        const auto& boundary = graph_.component(start.component).boundary;
        for (int i = 0; i < 2; ++i) {
            if (boundary[i].key != NONE) offerState(boundary[i].key, s, 0, boundary[1 - i].key, NONE, NONE, t);
        }
    }

    State c{};
    while (queue_.pop(c)) {
        if (!retained_[c.key].contains(c.record)) continue;  // stale: dominated after its insertion
        ++stats_.expanded;
        const Vertex v(graph_.key(c.key).x, c.row);

        // c.K in K_t: the path completed from c along the chain to t has length f(c), which is minimal
        const int side = c.key == targetBoundary[0].key ? 0 : c.key == targetBoundary[1].key ? 1 : NONE;
        if (side != NONE) {
            const int exit = target.key != NONE ? NONE : graph_.neighborId(c.key, targetBoundary[side].exit);
            records_.push_back(Record{c.record, t, target.interval, exit});
            return constructPath(s, start.interval, c.g + manhattan(v, t));
        }

        for (const auto* edge = graph_.edgesBegin(c.key); edge != graph_.edgesEnd(c.key); ++edge) {
            // A successor back at the parent's key interval is always dominated there: its profile exceeds the
            // parent's by at least 2, for leaving the column and returning. Skipping it does not change the search.
            if (edge->target == c.parentKey) continue;
            ++stats_.generated;
            offerState(edge->target, v, c.g, c.key, c.record, graph_.neighborId(c.key, edge->exit), t);
        }
    }
    return {};
}

// ---------------------------------------------------------------------------------------------------------------------
// Path construction
// ---------------------------------------------------------------------------------------------------------------------

// Path between two cells of the same interval (component == NONE), or of two intervals that belong or are adjacent to
// the given non-key component.
std::vector<Vertex> KIAStar::directPath(const Vertex& s, const Endpoint& from, const Vertex& t, int component) const {
    // a key interval is left through the component's interval next to it
    int exit = NONE;
    if (component != NONE && from.key != NONE) {
        const auto& boundary = graph_.component(component).boundary;
        exit = graph_.neighborId(from.key, boundary[boundary[0].key == from.key ? 0 : 1].exit);
    }
    std::vector<Vertex> path;
    path.reserve(static_cast<std::size_t>(manhattan(s, t)) + 1);
    path.push_back(s);
    appendConnection(graph_, s, from.interval, exit, t, path);
    if (path.size() != static_cast<std::size_t>(manhattan(s, t)) + 1) {
        throw std::logic_error("KIA*: a direct path is not Manhattan-feasible");
    }
    return path;
}

// Connects s, the representatives of the returned state and its ancestors, and t, whose record is the last one.
std::vector<Vertex> KIAStar::constructPath(const Vertex& s, int startInterval, int length) {
    recordChain_.clear();
    for (int r = static_cast<int>(records_.size()) - 1; r != NONE; r = records_[r].parent) recordChain_.push_back(r);

    std::vector<Vertex> path;
    path.reserve(static_cast<std::size_t>(length) + 1);
    path.push_back(s);
    Vertex last = s;
    int lastInterval = startInterval;
    for (auto r = recordChain_.rbegin(); r != recordChain_.rend(); ++r) {
        const Record& record = records_[*r];
        appendConnection(graph_, last, lastInterval, record.exit, record.v, path);
        last = record.v;
        lastInterval = record.interval;
    }
    if (path.size() != static_cast<std::size_t>(length) + 1) {
        throw std::logic_error("KIA*: the path length differs from the f-value of the returned state");
    }
    return path;
}

}  // namespace kia
