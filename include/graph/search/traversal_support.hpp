/*
 * traversal_support.hpp
 *
 * Created on: Dec 2026
 * Description: What the loops of BFS and DFS share: the test that tells a
 *              goal, and the test that tells a search to stop at a limit.
 *              The limit loop of SearchAlgorithm asks the same limit test.
 *              See docs/adr/0013 and docs/adr/0014.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_SEARCH_TRAVERSAL_SUPPORT_HPP
#define XMOTION_GRAPH_SEARCH_TRAVERSAL_SUPPORT_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

#include "graph/search/search_context.hpp"

namespace xmotion {
namespace traversal {

/**
 * @brief The limits of one search, counted from the moment it is made
 *
 * A loop asks Exhausted() before it counts an expansion. The answer is true
 * once the count has reached SearchLimits::max_expansions, or once
 * SearchLimits::timeout_ms has passed. The clock is read only when the count
 * is a multiple of kClockPeriod, to keep its cost low, so a search can run
 * past its timeout by the time kClockPeriod expansions take.
 *
 * The timeout is compared in whole milliseconds, the unit the caller gave
 * it in. It is never turned into a duration of the clock, which cannot hold
 * every number of milliseconds a size_t can.
 *
 * @tparam Clock A clock of std::chrono. The tests pass one they can set.
 */
template <typename Clock = std::chrono::steady_clock>
class SearchBudget {
public:
    /// Number of expansions between two readings of the clock
    enum : std::size_t { kClockPeriod = 100 };

    explicit SearchBudget(const SearchLimits& limits)
        : max_expansions_(limits.max_expansions),
          timeout_ms_(limits.timeout_ms),
          start_(Clock::now()) {}

    /// @param nodes_expanded The expansions the search has counted so far
    /// @return True if the search must stop before it counts another one
    bool Exhausted(std::size_t nodes_expanded) const {
        if (max_expansions_ > 0 && nodes_expanded >= max_expansions_) {
            return true;
        }
        return timeout_ms_ > 0 && nodes_expanded % kClockPeriod == 0 &&
               TimedOut();
    }

private:
    /// A time before the budget was made is not past any timeout.
    bool TimedOut() const {
        const std::chrono::milliseconds::rep elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                Clock::now() - start_)
                .count();
        return elapsed_ms >= 0 &&
               static_cast<std::uintmax_t>(elapsed_ms) >= timeout_ms_;
    }

    std::size_t max_expansions_;
    std::size_t timeout_ms_;  ///< 0 for no timeout
    typename Clock::time_point start_;
};

/// The budget of a search without limits. Its test costs nothing.
struct NoBudget {
    bool Exhausted(std::size_t) const noexcept { return false; }
};

/// Goal test of a search for one vertex. With vertex_end() as the goal no
/// vertex passes, and the search reaches every vertex it can.
template <typename VertexIterator>
struct IsVertex {
    VertexIterator goal;

    bool operator()(const VertexIterator& vertex) const {
        return vertex == goal;
    }
};

/// Goal test of a search for the first of several vertices, given by id
template <typename VertexIterator>
struct IsAnyOf {
    const std::unordered_set<int64_t>& goal_ids;

    bool operator()(const VertexIterator& vertex) const {
        return goal_ids.count(vertex->vertex_id) > 0;
    }
};

} // namespace traversal
} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_TRAVERSAL_SUPPORT_HPP
