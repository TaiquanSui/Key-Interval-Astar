#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace kia {

// Minimum-priority queue for integer priorities, last-in-first-out among equal priorities. Its buckets are reused by
// later queries: reset() is O(1), and a bucket left over from an earlier query is cleared when it is first used.
template <class T>
class BucketQueue {
public:
    // Empties the queue. Priorities pushed until the next reset must be at least `base`.
    void reset(int base) {
        if (epoch_ == std::numeric_limits<std::uint32_t>::max()) {
            std::fill(epochs_.begin(), epochs_.end(), 0u);
            epoch_ = 0;
        }
        ++epoch_;
        base_ = base;
        cursor_ = std::numeric_limits<int>::max();
        top_ = -1;
    }

    void push(int priority, const T& item) {
        const int b = priority - base_;
        if (b >= static_cast<int>(buckets_.size())) {
            buckets_.resize(static_cast<std::size_t>(b) + 1);
            epochs_.resize(static_cast<std::size_t>(b) + 1, 0);
        }
        if (epochs_[b] != epoch_) {
            epochs_[b] = epoch_;
            buckets_[b].clear();
        }
        buckets_[b].push_back(item);
        cursor_ = std::min(cursor_, b);
        top_ = std::max(top_, b);
    }

    // Extracts an item of minimum priority; returns false if the queue is empty.
    bool pop(T& item) {
        for (; cursor_ <= top_; ++cursor_) {
            if (epochs_[cursor_] == epoch_ && !buckets_[cursor_].empty()) {
                item = buckets_[cursor_].back();
                buckets_[cursor_].pop_back();
                return true;
            }
        }
        return false;
    }

private:
    std::vector<std::vector<T>> buckets_;
    std::vector<std::uint32_t> epochs_;  // per bucket: the reset after which it was last used
    std::uint32_t epoch_ = 0;
    int base_ = 0;
    int cursor_ = 0;
    int top_ = -1;
};

}  // namespace kia
