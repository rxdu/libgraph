/*
 * search_algorithm.hpp
 *
 * Created on: Aug 2025
 * Description: Unified template-based search algorithm framework
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - Graph must be read-only during search (const pointer accepted)
 * - Each concurrent search requires its own SearchContext
 * - A search changes nothing in a strategy object, so one can be shared
 *   across threads where its comparator and heuristic are safe to call
 *   from several
 * - See search_context.hpp for detailed thread safety model
 */

#ifndef XMOTION_GRAPH_SEARCH_SEARCH_ALGORITHM_HPP
#define XMOTION_GRAPH_SEARCH_SEARCH_ALGORITHM_HPP

#include <vector>
#include <unordered_set>
#include <cstddef>
#include <cstdint>
#include <string>

#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/search/traversal_support.hpp"
#include "graph/exceptions.hpp"

namespace xmotion {

/**
 * @brief Unified search algorithm template using strategy pattern
 * 
 * This template implements the common search algorithm structure that can be
 * specialized for different search strategies (A*, Dijkstra, or one of
 * the caller's).
 * It eliminates code duplication while maintaining performance and type safety.
 * 
 * @tparam SearchStrategy The concrete search strategy implementation
 * @tparam State The state type used in the graph
 * @tparam Transition The transition/cost type used in edges
 * @tparam StateIndexer The indexer functor for state types
 */
template<typename SearchStrategy, typename State, typename Transition, typename StateIndexer>
class SearchAlgorithm final {
public:
    using GraphType = Graph<State, Transition, StateIndexer>;
    using vertex_iterator = typename GraphType::const_vertex_iterator;
    using SearchContextType = SearchContext<State, Transition, StateIndexer>;
    using SearchInfo = typename SearchContextType::SearchVertexInfo;
    
    /**
     * @brief Perform search using the provided strategy
     *
     * @param graph Const pointer to the graph (read-only access)
     * @param context Reference to search context for this search
     * @param start Starting vertex iterator
     * @param goal Goal vertex iterator. The strategy is given vertex_end()
     *        too: one that reads the goal, as AStarStrategy does, must not
     *        be run with it.
     * @param strategy Search strategy implementation
     * @return The states of the path to the vertex at which IsGoalReached() of
     *         the strategy was true, by default the goal; empty if there was
     *         none
     * @throws InvalidArgumentError if the graph pointer is null, or if the
     *         strategy does not accept the cost of an edge the search looks
     *         at, see SearchStrategy::AcceptsEdgeCost(). What a function of
     *         the strategy throws leaves the search as well.
     * @throws DataCorruptionError if the parents in the context form a
     *         cycle. It takes a function of the strategy that changes the
     *         parent or the checked mark of a vertex to make one.
     */
    static Path<State> Search(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy) {
        // Reset first, so that a search that cannot start leaves nothing of
        // the search before it in the context
        context.Reset();

        traversal::RequireGraph(graph);

        if (start == graph->vertex_end()) {
            return Path<State>();
        }

        // A goal of vertex_end() is passed on to the strategy. Dijkstra's
        // never reads it, so its search expands what it can and returns no
        // path. A strategy that reads the goal, as AStarStrategy does for
        // its heuristic, must not be given vertex_end().
        // The path leads to the vertex at which the strategy stopped. That
        // is the goal, unless the strategy has a stop condition of its own.
        const vertex_iterator reached =
            PerformSearch(graph, context, start, goal, strategy);
        if (reached == graph->vertex_end()) {
            return Path<State>();
        }
        return ReconstructPath(graph, context, reached->vertex_id);
    }

    /**
     * @brief Search with rich result including cost and diagnostics
     *
     * Returns a PathResult containing the path, total cost, and number of
     * nodes expanded. Useful for comparing paths or tuning heuristics.
     * The total cost is the sum of the costs of the path's edges, whichever
     * strategy ran.
     *
     * @param graph Const pointer to the graph
     * @param context Reference to search context
     * @param start Starting vertex iterator
     * @param goal Goal vertex iterator. The strategy is given vertex_end()
     *        too: one that reads the goal, as AStarStrategy does, must not
     *        be run with it.
     * @param strategy Search strategy implementation
     * @return PathResult with path, cost, and diagnostics
     * @throws InvalidArgumentError as Search() does, and if the cost type is
     *         an integer and total_cost leaves its range
     * @throws DataCorruptionError as Search() does, and if a function of the
     *         strategy has given a vertex of the path a parent that no edge
     *         joins to it
     */
    static PathResult<State, Transition> SearchWithResult(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy) {
        context.Reset();  // also when the search cannot start

        PathResult<State, Transition> result;

        traversal::RequireGraph(graph);
        if (start == graph->vertex_end()) {
            return result;
        }

        const vertex_iterator reached =
            PerformSearch(graph, context, start, goal, strategy);
        if (reached != graph->vertex_end()) {
            result.path = ReconstructPath(graph, context,
                                          reached->vertex_id, result.total_cost);
        }
        result.nodes_expanded = context.GetNodesExpanded();
        result.found = !result.path.empty();

        return result;
    }

    /**
     * @brief Search with termination limits for real-time systems
     *
     * Bounds the search by a number of expansions or a timeout. SearchLimits
     * says how much longer than its timeout a call can take. A search
     * that reaches a limit before the goal returns no path, and its result
     * has limit_reached set. With found and limit_reached both false, the
     * search had no vertex left to expand. Under the default stop condition
     * the goal then cannot be reached from the start by the edges the
     * strategy relaxed.
     *
     * @param graph Const pointer to the graph
     * @param context Reference to search context
     * @param start Starting vertex iterator
     * @param goal Goal vertex iterator. The strategy is given vertex_end()
     *        too: one that reads the goal, as AStarStrategy does, must not
     *        be run with it.
     * @param strategy Search strategy implementation
     * @param limits Termination limits (max expansions, timeout)
     * @return PathResult with path, cost, and diagnostics
     * @throws InvalidArgumentError as Search() does, and if the cost type is
     *         an integer and total_cost leaves its range
     * @throws DataCorruptionError as Search() does, and if a function of the
     *         strategy has given a vertex of the path a parent that no edge
     *         joins to it
     */
    static PathResult<State, Transition> SearchWithLimits(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        const SearchLimits& limits) {
        context.Reset();  // also when the search cannot start

        PathResult<State, Transition> result;

        traversal::RequireGraph(graph);
        if (start == graph->vertex_end()) {
            return result;
        }

        if (!limits.HasLimits()) {
            // No limits, use standard search
            return SearchWithResult(graph, context, start, goal, strategy);
        }

        const vertex_iterator reached = PerformSearchWithLimits(
            graph, context, start, goal, strategy, limits, result.limit_reached);
        if (reached != graph->vertex_end()) {
            result.path = ReconstructPath(graph, context,
                                          reached->vertex_id, result.total_cost);
        }
        result.nodes_expanded = context.GetNodesExpanded();
        result.found = !result.path.empty();

        return result;
    }

    /**
     * @brief Search to the nearest of multiple goals
     *
     * Returns the path to the first of the goals that the search takes from
     * its open list. With a strategy that takes the vertices in the order of
     * their path costs, as Dijkstra's does, that is a shortest path to the
     * nearest goal, up to the rounding of a floating-point cost.
     *
     * The strategy is given no goal: its goal_vertex names no vertex. A
     * strategy from MakeAStarStrategy() therefore estimates nothing here
     * and the search runs by cost alone; AStar::SearchMultiGoal makes a
     * strategy that holds the goals. The strategy's IsGoalReached() is not
     * asked: the search stops at the first vertex that is one of the goals.
     *
     * @param graph Const pointer to the graph
     * @param context Reference to search context
     * @param start Starting vertex iterator
     * @param goals Vector of goal vertex iterators
     * @param strategy Search strategy implementation
     * @return MultiGoalResult with path, cost, and reached goal info
     * @throws InvalidArgumentError as Search() does, and if the cost type is
     *         an integer and total_cost leaves its range
     * @throws DataCorruptionError as Search() does, and if a function of the
     *         strategy has given a vertex of the path a parent that no edge
     *         joins to it
     */
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        const std::vector<vertex_iterator>& goals,
        const SearchStrategy& strategy) {
        context.Reset();  // also when the search cannot start

        MultiGoalResult<State, Transition> result;

        traversal::RequireGraph(graph);
        if (start == graph->vertex_end() || goals.empty()) {
            return result;
        }

        // Build goal set for O(1) lookup
        std::unordered_set<int64_t> goal_ids;
        for (size_t i = 0; i < goals.size(); ++i) {
            if (goals[i] != graph->vertex_end()) {
                goal_ids.insert(goals[i]->vertex_id);
            }
        }

        if (goal_ids.empty()) {
            return result;
        }

        // Perform search with multi-goal termination
        auto reached = PerformMultiGoalSearch(graph, context, start, goal_ids, strategy);
        result.nodes_expanded = context.GetNodesExpanded();

        if (reached != graph->vertex_end()) {
            result.found = true;
            result.goal_vertex_id = reached->vertex_id;
            result.path = ReconstructPath(graph, context,
                                          reached->vertex_id, result.total_cost);

            // Find the index in the original goals vector
            for (size_t i = 0; i < goals.size(); ++i) {
                if (goals[i] != graph->vertex_end() &&
                    goals[i]->vertex_id == reached->vertex_id) {
                    result.goal_index = i;
                    break;
                }
            }
        }

        return result;
    }

private:
    /**
     * @brief Open-list entry: a vertex, its priority and its search info
     *
     * The priority is a copy, not a view of the SearchContext. The queue
     * orders entries by the priority they hold, so the order can only change
     * through Push, which restores it.
     *
     * `info` is the vertex's info in the context of this search. A context
     * keeps an info where it is until Clear(), so the pointer holds for the
     * search.
     */
    struct OpenListEntry {
        Transition priority;
        vertex_iterator vertex;
        SearchInfo* info;
    };

    /**
     * @brief Orders OpenListEntry by priority, best first
     *
     * Entries with equal priority are ordered by vertex_id (lower first), so
     * that the expansion order does not depend on hash map iteration order.
     * Which of them comes first is not part of the interface (ADR 0003).
     */
    struct OpenListComparator {
        const SearchStrategy& strategy;

        explicit OpenListComparator(const SearchStrategy& s) noexcept
            : strategy(s) {}

        bool operator()(const OpenListEntry& x, const OpenListEntry& y) const {
            const auto& comp = strategy.GetComparator();

            if (comp(x.priority, y.priority)) {
                return true;
            }
            if (comp(y.priority, x.priority)) {
                return false;
            }
            return x.vertex->vertex_id < y.vertex->vertex_id;
        }
    };

    /// Identifies an open-list entry by its vertex
    struct OpenListIndexer {
        int64_t operator()(const OpenListEntry& entry) const {
            return entry.vertex->vertex_id;
        }
    };

    /**
     * @brief Position store of the open list: the slot number of a vertex
     *        is kept in its search info
     *
     * The search has the info of every vertex it pushes, so the open list
     * needs no map of its own: a push or a pop looks nothing up. The queue
     * itself allocates only when the arrays of the heap grow; a cost adds
     * what it allocates itself. The store cannot be copied: two open lists
     * would write the same numbers. It has no Find(), which only Update() and
     * Contains() of the queue need. See docs/adr/0012.
     */
    struct OpenListPositions {
        OpenListPositions() = default;
        OpenListPositions(const OpenListPositions&) = delete;
        OpenListPositions& operator=(const OpenListPositions&) = delete;
        OpenListPositions(OpenListPositions&&) = default;
        OpenListPositions& operator=(OpenListPositions&&) = default;

        std::size_t* Obtain(const OpenListEntry& entry) {
            return entry.info->OpenListSlot();
        }

        void Release(const OpenListEntry&, std::size_t* position) {
            *position = 0;
        }

        void ReleaseAll(const std::vector<std::size_t*>& positions,
                        std::size_t count) {
            for (std::size_t i = 1; i <= count; ++i) {
                *positions[i] = 0;
            }
        }
    };

    /**
     * @brief Open list: a priority queue with decrease-key
     *
     * Holds at most one entry per vertex. Pushing a vertex that is already in
     * the list replaces its priority and moves the entry to its new position.
     */
    using OpenList = DynamicPriorityQueue<OpenListEntry, OpenListComparator,
                                          OpenListIndexer, OpenListPositions>;

    /// Number of slots the open list starts with. Slot 0 is not used, so the
    /// list holds one entry fewer before it first grows.
    static constexpr std::size_t kOpenListInitialCapacity = 128;

    /// Insert a vertex with its current priority, or update its priority if
    /// the vertex is in the open list already
    static void PushToOpenList(OpenList& openlist, const SearchStrategy& strategy,
                               SearchInfo& info, vertex_iterator vertex) {
        openlist.Push(OpenListEntry{strategy.GetPriority(info), vertex, &info});
        info.SetInOpenList(true);
    }

    /**
     * @brief Main search algorithm implementation
     *
     * @return The vertex at which the strategy's stop condition held, or
     *         vertex_end() if the open list ran empty first. The parent
     *         links in the context lead from that vertex back to the start.
     */
    static vertex_iterator PerformSearch(
        const GraphType* graph,
        SearchContextType& context, 
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy) {
        
        // The context is as Reset() leaves it: every public function of
        // this class resets it before it does anything else.

        // Single-goal search mode
        context.SetMultiGoalSearch(false);

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start->vertex_id);

        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start);
        strategy.InitializeVertex(start_info, start, goal, context);
        start_info.ClearParent();  // whatever the strategy wrote
        PushToOpenList(openlist, strategy, start_info, start);
        
        // Main search loop
        while (!openlist.Empty()) {
            vertex_iterator current = openlist.Pop().vertex;

            auto& current_info = context.GetSearchInfo(current);
            current_info.SetInOpenList(false);
            current_info.SetChecked(true);

            // Track node expansion for diagnostics
            context.IncrementNodesExpanded();

            // Process current vertex (algorithm-specific hook)
            strategy.ProcessVertex(current_info, current);

            // Check termination condition
            if (strategy.IsGoalReached(current, goal)) {
                return current;
            }

            // Expand neighbors
            ExpandNeighbors(graph, context, current, goal, strategy, openlist);
        }
        
        // No path found
        return graph->vertex_end();
    }

    /**
     * @brief Search with termination limits
     *
     * Asks traversal::SearchBudget before each expansion, and for the
     * timeout at each edge it looks at. Stops when a limit is reached, and
     * sets limit_reached if it stopped for that reason. A search that the
     * timeout stops among the edges of a vertex has counted that vertex as
     * expanded.
     *
     * @return The vertex at which the strategy's stop condition held, or
     *         vertex_end() if the open list ran empty or a limit stopped
     *         the search first
     */
    static vertex_iterator PerformSearchWithLimits(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        const SearchLimits& limits,
        bool& limit_reached) {

        limit_reached = false;

        // The context is as Reset() leaves it: every public function of
        // this class resets it before it does anything else.

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start->vertex_id);

        // The timeout counts from here
        const traversal::SearchBudget<> budget(limits);
        std::size_t edges_looked_at = 0;

        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start);
        strategy.InitializeVertex(start_info, start, goal, context);
        start_info.ClearParent();  // whatever the strategy wrote
        PushToOpenList(openlist, strategy, start_info, start);

        // Main search loop with limit checking
        while (!openlist.Empty()) {
            if (budget.Exhausted(context.GetNodesExpanded())) {
                limit_reached = true;
                break;
            }

            vertex_iterator current = openlist.Pop().vertex;

            auto& current_info = context.GetSearchInfo(current);
            current_info.SetInOpenList(false);
            current_info.SetChecked(true);

            // Track node expansion for diagnostics
            context.IncrementNodesExpanded();

            // Process current vertex (algorithm-specific hook)
            strategy.ProcessVertex(current_info, current);

            // Check termination condition
            if (strategy.IsGoalReached(current, goal)) {
                return current;
            }

            // Expand neighbors
            if (!ExpandNeighbors(graph, context, current, goal, strategy,
                                 openlist, budget, edges_looked_at)) {
                limit_reached = true;  // the timeout passed among the edges
                break;
            }
        }

        // The open list ran empty, or a limit stopped the search
        return graph->vertex_end();
    }

    /**
     * @brief Multi-goal search implementation
     *
     * Expands from start until any goal in goal_ids is reached.
     * Returns the iterator to the reached goal, or vertex_end() if none found.
     */
    static vertex_iterator PerformMultiGoalSearch(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        const std::unordered_set<int64_t>& goal_ids,
        const SearchStrategy& strategy) {

        // The context is as Reset() leaves it: every public function of
        // this class resets it before it does anything else.

        // Multi-goal search mode - strategies should not dereference goal_vertex
        context.SetMultiGoalSearch(true);

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start->vertex_id);

        // Use vertex_end() as dummy goal for initialization (no heuristic target)
        vertex_iterator dummy_goal = graph->vertex_end();

        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start);
        strategy.InitializeVertex(start_info, start, dummy_goal, context);
        start_info.ClearParent();  // whatever the strategy wrote
        PushToOpenList(openlist, strategy, start_info, start);

        // Main search loop. A start that is itself a goal is the first
        // vertex taken from the open list, and the search ends there.
        while (!openlist.Empty()) {
            vertex_iterator current = openlist.Pop().vertex;

            auto& current_info = context.GetSearchInfo(current);
            current_info.SetInOpenList(false);
            current_info.SetChecked(true);

            // Track node expansion for diagnostics
            context.IncrementNodesExpanded();

            // Process current vertex (algorithm-specific hook)
            strategy.ProcessVertex(current_info, current);

            // Check if this is any of the goals
            if (goal_ids.count(current->vertex_id) > 0) {
                return current;
            }

            // Expand neighbors (using dummy_goal since we have multiple goals)
            ExpandNeighbors(graph, context, current, dummy_goal, strategy, openlist);
        }

        // No goal found
        return graph->vertex_end();
    }

    /// Expands a vertex in a search without limits
    static void ExpandNeighbors(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator current,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        OpenList& openlist) {
        std::size_t edges_looked_at = 0;
        ExpandNeighbors(graph, context, current, goal, strategy, openlist,
                        traversal::NoBudget(), edges_looked_at);
    }

    /**
     * @brief Expand neighbors of current vertex
     *
     * Pushes every relaxed successor with its new priority. A successor that
     * is in the open list already has its priority changed in place.
     *
     * Asks the budget for the timeout at each edge, so that the time
     * between two readings of the clock does not grow with the number of
     * edges of a vertex. See docs/adr/0022.
     *
     * @param edges_looked_at The edges the search has looked at so far.
     *        The function counts each edge of this vertex into it.
     * @return false if the timeout passed. The edges from that one on are
     *         then not looked at.
     */
    template <typename Budget>
    static bool ExpandNeighbors(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator current,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        OpenList& openlist,
        const Budget& budget,
        std::size_t& edges_looked_at) {

        auto& current_info = context.GetSearchInfo(current);

        for (const auto& edge : current->edges_to) {
            if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {
                return false;
            }

            // Asked before the test below, so that an edge to a vertex the
            // search has finished with is checked too
            if (!strategy.AcceptsEdgeCost(edge.cost)) {
                ThrowEdgeCostNotAccepted(current->vertex_id,
                                         edge.dst->vertex_id);
            }

            // edge.dst is now Vertex* (stable pointer), convert to iterator
            vertex_iterator successor = graph->FindVertex(edge.dst->vertex_id);
            auto& successor_info = context.GetSearchInfo(successor);

            // Skip if already processed
            if (successor_info.GetChecked()) {
                continue;
            }

            // Attempt to relax the vertex
            if (strategy.RelaxVertex(current_info, successor_info,
                                   successor, goal, edge.cost, context)) {
                successor_info.SetParent(current->vertex_id);
                PushToOpenList(openlist, strategy, successor_info, successor);
            }
        }
        return true;
    }

    /// Out of line, so that the loop over the edges holds a test and a call
    [[noreturn]] static void ThrowEdgeCostNotAccepted(int64_t from, int64_t to) {
        throw InvalidArgumentError(
            "the search cannot use the cost of the edge from vertex " +
            std::to_string(from) + " to vertex " + std::to_string(to) +
            ": the strategy of the search does not accept it. Dijkstra and "
            "A* accept no cost that is negative, NaN or infinite");
    }

    /**
     * @brief Reconstruct path from search results
     */
    static Path<State> ReconstructPath(
        const GraphType* graph,
        const SearchContextType& context,
        int64_t goal_id) {
        
        return context.template ReconstructPath<State>(graph, goal_id);
    }

    /**
     * @brief Reconstruct path from search results, with the cost of its edges
     *
     * Stores in `path_cost` the sum of the costs of the edges of the path it
     * returns, read from the graph. The sum does not depend on what the
     * strategy keeps in a vertex's costs. Only the entry points that report
     * a cost call this form, so only they need operator+ of the cost type.
     * See docs/adr/0010.
     */
    static Path<State> ReconstructPath(
        const GraphType* graph,
        const SearchContextType& context,
        int64_t goal_id,
        Transition& path_cost) {

        return context.template ReconstructPath<State>(graph, goal_id,
                                                       path_cost);
    }
};

} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_SEARCH_ALGORITHM_HPP
