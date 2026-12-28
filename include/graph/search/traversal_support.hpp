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

#include "graph/exceptions.hpp"
#include "graph/search/search_context.hpp"

namespace xmotion {
namespace traversal {

/**
 * @brief The limits of one search, counted from the moment it is made
 *
 * A loop asks Exhausted() before it counts an expansion. The answer is
 * false while the count is 0: a search expands its start vertex whatever
 * its limits. After that it is true once the count has reached
 * SearchLimits::max_expansions, or once SearchLimits::timeout_ms has passed.
 * The clock is read at a count of 1 and then once every kClockPeriod
 * expansions, to keep its cost low, so a search can run past its timeout by
 * the time kClockPeriod expansions take. For a timeout of 0 Exhausted()
 * answers without a look at the clock.
 *
 * An expansion looks at every edge of its vertex, and a depth-first search
 * makes steps that expand nothing, so the time of kClockPeriod expansions
 * has no bound of its own. A loop also asks TimedOutBetweenExpansions() at
 * each step that is not an expansion. See docs/adr/0022.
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
        if (nodes_expanded == 0) {
            return false;  // the start is expanded whatever the limits
        }
        // A count never reaches kNoLimit, the largest size_t
        if (nodes_expanded >= max_expansions_) {
            return true;
        }
        if (timeout_ms_ == SearchLimits::kNoLimit) {
            return false;
        }
        return timeout_ms_ == 0 ||
               (nodes_expanded % kClockPeriod == 1 && TimedOut());
    }

    /// For the steps of a loop that are not an expansion. In BFS, Dijkstra
    /// and A* such a step is an edge the search looks at. In a depth-first
    /// search it is an edge to a vertex the search has reached, or a step
    /// back from a vertex to its parent. The loop asks at every such step.
    /// @param steps The steps of that kind the loop has made, this one
    ///        included
    /// @return True if the timeout has passed. The clock is read at every
    ///         kClockPeriod-th step. A maximum of expansions does not count:
    ///         the step expands nothing.
    bool TimedOutBetweenExpansions(std::size_t steps) const {
        return timeout_ms_ != SearchLimits::kNoLimit &&
               steps % kClockPeriod == 0 && TimedOut();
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
    std::size_t timeout_ms_;  ///< SearchLimits::kNoLimit for no timeout
    typename Clock::time_point start_;
};

/// Every search entry point that takes a graph pointer calls this once it
/// has reset its context. "No graph" is an error of the caller's and not
/// "no path".
/// @throws InvalidArgumentError if the pointer is null
template <typename GraphType>
inline void RequireGraph(const GraphType* graph) {
    if (graph == nullptr) {
        throw InvalidArgumentError("Graph pointer cannot be null");
    }
}

/// The budget of a search without limits. Its test costs nothing.
struct NoBudget {
    bool Exhausted(std::size_t) const noexcept { return false; }
    bool TimedOutBetweenExpansions(std::size_t) const noexcept { return false; }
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
