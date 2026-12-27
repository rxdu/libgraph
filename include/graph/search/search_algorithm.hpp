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
 * - Strategy objects are stateless and can be shared across threads
 * - See search_context.hpp for detailed thread safety model
 */

#ifndef SEARCH_ALGORITHM_HPP
#define SEARCH_ALGORITHM_HPP

#include <vector>
#include <functional>
#include <stdexcept>
#include <chrono>
#include <unordered_set>

#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/exceptions.hpp"

namespace xmotion {

/**
 * @brief Unified search algorithm template using strategy pattern
 * 
 * This template implements the common search algorithm structure that can be
 * specialized for different search strategies (A*, Dijkstra, BFS, etc.).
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
     * @param goal Goal vertex iterator
     * @param strategy Search strategy implementation
     * @return Vector of states representing the path, empty if no path found
     */
    static Path<State> Search(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy) {

        if (!graph) {
            throw InvalidArgumentError("Graph pointer cannot be null");
        }

        if (start == graph->vertex_end()) {
            return Path<State>();
        }

        // Allow goal to be vertex_end() for complete traversals like DFS::TraverseAll

        if (!PerformSearch(graph, context, start, goal, strategy)) {
            return Path<State>();
        }
        return ReconstructPath(graph, context, start->vertex_id, goal->vertex_id);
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
     * @param goal Goal vertex iterator
     * @param strategy Search strategy implementation
     * @return PathResult with path, cost, and diagnostics
     */
    static PathResult<State, Transition> SearchWithResult(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy) {

        PathResult<State, Transition> result;

        if (!graph || start == graph->vertex_end()) {
            return result;
        }

        if (PerformSearch(graph, context, start, goal, strategy)) {
            result.path = ReconstructPath(graph, context, start->vertex_id,
                                          goal->vertex_id, result.total_cost);
        }
        result.nodes_expanded = context.GetNodesExpanded();
        result.found = !result.path.empty();

        return result;
    }

    /**
     * @brief Search with termination limits for real-time systems
     *
     * Bounds the search by a number of expansions or a timeout. A search
     * that reaches a limit before the goal returns no path, and its result
     * has limit_reached set. With found and limit_reached both false, the
     * goal cannot be reached from the start.
     *
     * @param graph Const pointer to the graph
     * @param context Reference to search context
     * @param start Starting vertex iterator
     * @param goal Goal vertex iterator
     * @param strategy Search strategy implementation
     * @param limits Termination limits (max expansions, timeout)
     * @return PathResult with path, cost, and diagnostics
     */
    static PathResult<State, Transition> SearchWithLimits(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        const SearchLimits& limits) {

        PathResult<State, Transition> result;

        if (!graph || start == graph->vertex_end()) {
            return result;
        }

        if (!limits.HasLimits()) {
            // No limits, use standard search
            return SearchWithResult(graph, context, start, goal, strategy);
        }

        if (PerformSearchWithLimits(graph, context, start, goal, strategy, limits,
                                    result.limit_reached)) {
            result.path = ReconstructPath(graph, context, start->vertex_id,
                                          goal->vertex_id, result.total_cost);
        }
        result.nodes_expanded = context.GetNodesExpanded();
        result.found = !result.path.empty();

        return result;
    }

    /**
     * @brief Search to the nearest of multiple goals
     *
     * Finds the shortest path from start to any of the provided goals.
     * Returns the path to the first goal reached (which is optimal in
     * terms of path cost for algorithms like Dijkstra and A*).
     *
     * @param graph Const pointer to the graph
     * @param context Reference to search context
     * @param start Starting vertex iterator
     * @param goals Vector of goal vertex iterators
     * @param strategy Search strategy implementation
     * @return MultiGoalResult with path, cost, and reached goal info
     */
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        const std::vector<vertex_iterator>& goals,
        const SearchStrategy& strategy) {

        MultiGoalResult<State, Transition> result;

        if (!graph || start == graph->vertex_end() || goals.empty()) {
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
            result.path = ReconstructPath(graph, context, start->vertex_id,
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
     * needs no map of its own, and a push or a pop allocates nothing and
     * looks nothing up. The store cannot be copied: two open lists would
     * write the same numbers. It has no Find(), which only Update() and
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

    /// Number of entries the open list holds before it first grows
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
     * @return True if the search expanded the goal. The parent links in the
     *         context then lead from the goal back to the start.
     */
    static bool PerformSearch(
        const GraphType* graph,
        SearchContextType& context, 
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy) {
        
        // Clear previous search data but preserve allocated memory
        context.Reset();

        // Single-goal search mode
        context.SetMultiGoalSearch(false);

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start->vertex_id);

        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start);
        strategy.InitializeVertex(start_info, start, goal, context);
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
                return true;
            }

            // Expand neighbors
            ExpandNeighbors(graph, context, current, goal, strategy, openlist);
        }
        
        // No path found
        return false;
    }

    /**
     * @brief Search with termination limits
     *
     * Stops search when max_expansions or timeout is reached, and sets
     * limit_reached if it stopped for that reason.
     *
     * @return True if the search expanded the goal
     */
    static bool PerformSearchWithLimits(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        const SearchLimits& limits,
        bool& limit_reached) {

        limit_reached = false;

        // Clear previous search data but preserve allocated memory
        context.Reset();

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start->vertex_id);

        // Set up timing if timeout is specified
        using Clock = std::chrono::steady_clock;
        auto start_time = Clock::now();
        auto timeout_duration = std::chrono::milliseconds(limits.timeout_ms);

        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start);
        strategy.InitializeVertex(start_info, start, goal, context);
        PushToOpenList(openlist, strategy, start_info, start);

        // Main search loop with limit checking
        while (!openlist.Empty()) {
            const bool out_of_expansions =
                limits.max_expansions > 0 &&
                context.GetNodesExpanded() >= limits.max_expansions;
            // The clock is read once every 100 expansions to keep its cost low
            const bool out_of_time =
                !out_of_expansions && limits.timeout_ms > 0 &&
                (context.GetNodesExpanded() % 100 == 0) &&
                (Clock::now() - start_time >= timeout_duration);
            if (out_of_expansions || out_of_time) {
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
                return true;
            }

            // Expand neighbors
            ExpandNeighbors(graph, context, current, goal, strategy, openlist);
        }

        // The open list ran empty, or a limit stopped the search
        return false;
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

        // Clear previous search data but preserve allocated memory
        context.Reset();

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
        PushToOpenList(openlist, strategy, start_info, start);

        // Check if start is already a goal
        if (goal_ids.count(start->vertex_id) > 0) {
            context.IncrementNodesExpanded();
            return start;
        }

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

    /**
     * @brief Expand neighbors of current vertex
     *
     * Pushes every relaxed successor with its new priority. A successor that
     * is in the open list already has its priority lowered in place.
     */
    static void ExpandNeighbors(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator current,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        OpenList& openlist) {

        auto& current_info = context.GetSearchInfo(current);

        for (const auto& edge : current->edges_to) {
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
    }

    /**
     * @brief Reconstruct path from search results
     */
    static Path<State> ReconstructPath(
        const GraphType* graph,
        const SearchContextType& context,
        int64_t /*start_id*/,
        int64_t goal_id) {
        
        try {
            return context.template ReconstructPath<State>(graph, goal_id);
        } catch (const ElementNotFoundError&) {
            // Goal vertex not reached - return empty path
            return Path<State>();
        }
        // Any other error propagates: it reports corrupted search data, and
        // an empty path would report it as "no path".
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
        int64_t /*start_id*/,
        int64_t goal_id,
        Transition& path_cost) {

        try {
            return context.template ReconstructPath<State>(graph, goal_id,
                                                           path_cost);
        } catch (const ElementNotFoundError&) {
            // Goal vertex not reached - return empty path
            return Path<State>();
        }
    }
};

} // namespace xmotion

#endif /* SEARCH_ALGORITHM_HPP */