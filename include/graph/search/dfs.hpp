/*
 * dfs.hpp
 *
 * Created on: Aug 2025
 * Description: Depth-First Search. DFS runs on its own stack; DfsStrategy
 *              runs a depth-first search on the unified search framework.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - DFS keeps all search state in the SearchContext
 * - DfsStrategy is stateless and can be shared across threads
 * - Timestamp counter is stored in SearchContext (not in strategy) for thread-safety
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - Use the overloads that accept SearchContext& for thread-safe operation
 * - Legacy overloads without SearchContext are NOT thread-safe
 */

#ifndef DFS_HPP
#define DFS_HPP

#include <type_traits>
#include <limits>
#include <unordered_set>
#include <utility>
#include <vector>
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/search/traversal_support.hpp"

namespace xmotion {

/**
 * @brief Depth-First Search strategy for SearchAlgorithm
 *
 * Makes the open list of SearchAlgorithm behave like a stack: each vertex
 * gets a negative timestamp as its priority when it is reached, so the vertex
 * reached last is expanded first. A vertex reached again before it is
 * expanded moves to the top of the stack under its new parent. The search
 * therefore takes a vertex's edges last added first. The timestamp is held
 * in the f cost. The g cost holds the cost of the path, as SearchStrategy
 * requires.
 *
 * The cost type must be arithmetic and ordered by the default comparator.
 * With any other cost type or comparator the search still returns a valid
 * path, but the order in which it expands vertices is unspecified.
 *
 * The DFS class does not use this strategy. It needs no priority, so it works
 * with every cost type, and it takes a vertex's edges in the order they were
 * added.
 *
 * @deprecated Nothing in the library uses this strategy. The next major
 * release removes it and MakeDfsStrategy. DFS::SearchWithResult,
 * DFS::SearchWithLimits and DFS::SearchMultiGoal replace the searches it ran
 * through SearchAlgorithm. See docs/adr/0013.
 */
template<typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
class DfsStrategy : public SearchStrategy<DfsStrategy<State, Transition, StateIndexer, TransitionComparator>,
                                         State, Transition, StateIndexer, TransitionComparator> {
public:
    using Base = SearchStrategy<DfsStrategy<State, Transition, StateIndexer, TransitionComparator>,
                               State, Transition, StateIndexer, TransitionComparator>;
    using GraphType = typename Base::GraphType;
    using vertex_iterator = typename Base::vertex_iterator;
    using SearchInfo = typename Base::SearchInfo;

    /// Key for storing the DFS timestamp counter in SearchContext
    static constexpr const char* TIMESTAMP_COUNTER_KEY = "dfs_timestamp_counter";

public:
    DfsStrategy() = default;
    explicit DfsStrategy(const TransitionComparator& comp) : Base(comp) {}
    
    /// The priority of a vertex is its timestamp, which is held in its f cost
    Transition GetPriorityImpl(const SearchInfo& info) const noexcept {
        return info.template GetFCost<Transition>();
    }

    /// Gives the start vertex the first timestamp
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator /*vertex*/,
                             vertex_iterator /*goal_vertex*/,
                             typename Base::SearchContextType& context) const {
        info.SetGCost(Transition{});  // The path to the start costs nothing
        SetTimestamp(info, context);
        info.SetChecked(false);
        info.SetInOpenList(false);
        info.SetParent(-1);
    }

    /**
     * @brief Put a successor on top of the stack
     *
     * SearchAlgorithm calls this only for a successor that has not been
     * expanded. With an arithmetic cost type the successor always takes a new
     * timestamp, also when it is in the open list already: the edge reached
     * last is the one a depth-first search follows. With any other cost type
     * there is no timestamp, and a successor keeps the parent that reached it
     * first. The g cost is the cost of the path through the parent the
     * successor has after this call.
     */
    bool RelaxVertexImpl(SearchInfo& current_info, SearchInfo& successor_info,
                        vertex_iterator /*successor_vertex*/, vertex_iterator /*goal_vertex*/,
                        const Transition& edge_cost,
                        typename Base::SearchContextType& context) const {
        if (!std::is_arithmetic<Transition>::value) {
            if (successor_info.GetInOpenList()) return false;
        }
        successor_info.SetGCost(
            current_info.template GetGCost<Transition>() + edge_cost);
        SetTimestamp(successor_info, context);
        return true;
    }

private:
    /// Stores the next timestamp in the vertex's f cost. Timestamps decrease,
    /// so the open list, which expands the smallest priority first, expands
    /// the vertex reached last. The counter lives in the SearchContext so
    /// that one strategy can serve concurrent searches.
    void SetTimestamp(SearchInfo& info,
                      typename Base::SearchContextType& context) const {
        const Transition timestamp_cost =
            NextTimestamp(context, std::is_arithmetic<Transition>());
        info.SetHCost(Transition{});  // DFS doesn't use heuristic
        info.SetFCost(timestamp_cost);
    }

    // The two forms are chosen by overload, so that the one that converts a
    // number is compiled only for a cost type that can hold one.

    /// Arithmetic cost type: the next timestamp, negated
    Transition NextTimestamp(typename Base::SearchContextType& context,
                             std::true_type) const {
        int64_t timestamp = context.IncrementContextCounter(TIMESTAMP_COUNTER_KEY);
        return static_cast<Transition>(-timestamp);
    }

    /// Any other cost type has no timestamp
    Transition NextTimestamp(typename Base::SearchContextType&,
                             std::false_type) const {
        return Transition{};
    }

public:

    // Use default implementations for optional methods
    using Base::ProcessVertexImpl;
    using Base::IsGoalReachedImpl;
};

/**
 * @brief Helper function to create DFS strategy with automatic type deduction
 */
template<typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
DfsStrategy<State, Transition, StateIndexer, TransitionComparator> 
MakeDfsStrategy(const TransitionComparator& comp = TransitionComparator{}) {
    return DfsStrategy<State, Transition, StateIndexer, TransitionComparator>(comp);
}

/**
 * @brief Depth-First Search algorithm
 *
 * Follows each branch to its end before it tries the next one. A vertex's
 * edges are taken in the order they were added to the graph, so the search
 * visits vertices in the order a recursive depth-first search does. The path
 * it returns is the first one found in that order, which is not the shortest
 * in general.
 *
 * The search runs on its own stack and never reads an edge cost, so it works
 * with every cost type. Time is O(V + E); the stack holds one entry per
 * vertex on the current branch.
 */
class DFS final {
private:
    /**
     * @brief Depth-first search from start_it on an explicit stack
     *
     * Marks every vertex it reaches as checked and records the vertex it was
     * first reached from as its parent. Counts each vertex it reaches as
     * expanded. Stops as soon as it reaches a vertex that passes is_goal.
     *
     * Asks the budget before it counts an expansion, except for the start.
     * A search the budget stops sets limit_reached. It leaves the vertex it
     * was about to count neither checked nor counted.
     *
     * @return The goal reached, or vertex_end() if the search reached none
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename GoalTest, typename Budget>
    static typename Graph<State, Transition, StateIndexer>::const_vertex_iterator
    Run(const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        typename Graph<State, Transition, StateIndexer>::const_vertex_iterator start_it,
        const GoalTest& is_goal,
        const Budget& budget,
        bool& limit_reached) {

        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;
        using edge_iterator = decltype(start_it->edges_to.begin());

        limit_reached = false;

        // Reset context for fresh search
        context.Reset();

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start_it->vertex_id);

        auto& start_info = context.GetSearchInfo(start_it);
        start_info.SetChecked(true);
        start_info.SetParent(-1);
        context.IncrementNodesExpanded();
        if (is_goal(start_it)) return start_it;

        // One frame per vertex on the current branch: the vertex, and the
        // next of its edges to try
        std::vector<std::pair<vertex_iterator, edge_iterator>> stack;
        stack.emplace_back(start_it, start_it->edges_to.begin());

        while (!stack.empty()) {
            auto& frame = stack.back();
            if (frame.second == frame.first->edges_to.end()) {
                stack.pop_back();  // branch exhausted, back to the parent
                continue;
            }
            const auto& edge = *frame.second;
            ++frame.second;

            vertex_iterator next = graph->FindVertex(edge.dst->vertex_id);
            auto& next_info = context.GetSearchInfo(next);
            if (next_info.GetChecked()) continue;

            if (budget.Exhausted(context.GetNodesExpanded())) {
                limit_reached = true;
                break;
            }

            next_info.SetChecked(true);
            next_info.SetParent(frame.first->vertex_id);
            context.IncrementNodesExpanded();
            if (is_goal(next)) return next;

            // Invalidates `frame`, which is not used again in this iteration
            stack.emplace_back(next, next->edges_to.begin());
        }
        return graph->vertex_end();
    }

public:
    /**
     * @brief Thread-safe DFS search with external search context
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal) {
        
        if (!graph) return Path<State>();
        
        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);
        
        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return Path<State>();
        }
        
        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;

        bool limit_reached = false;
        const auto reached = Run(graph, context, start_it,
                                 traversal::IsVertex<vertex_iterator>{goal_it},
                                 traversal::NoBudget(), limit_reached);
        if (reached == graph->vertex_end()) return Path<State>();
        return context.template ReconstructPath<State>(graph, reached->vertex_id);
    }
    
    /**
     * @brief Convenience overload with shared_ptr graph
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static Path<State> Search(
        std::shared_ptr<Graph<State, Transition, StateIndexer>> graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal) {
        
        return Search(graph.get(), context, start, goal);
    }
    
    /**
     * @brief Legacy-compatible search that manages its own context (non-thread-safe)
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>* graph,
        VertexIdentifier start,
        VertexIdentifier goal) {
        
        SearchContext<State, Transition, StateIndexer> context;
        return Search(graph, context, start, goal);
    }
    
    /**
     * @brief Legacy-compatible search with shared_ptr (non-thread-safe)
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static Path<State> Search(
        std::shared_ptr<Graph<State, Transition, StateIndexer>> graph,
        VertexIdentifier start,
        VertexIdentifier goal) {
        
        SearchContext<State, Transition, StateIndexer> context;
        return Search(graph.get(), context, start, goal);
    }
    
    /**
     * @brief DFS traversal from start to all reachable vertices
     * 
     * Reaches every vertex that can be reached from the start. Afterwards each
     * of them is checked in the context and has the vertex it was first
     * reached from as its parent.
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool TraverseAll(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start) {
        
        if (!graph) return false;
        
        auto start_it = graph->FindVertex(start);
        if (start_it == graph->vertex_end()) return false;
        
        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;

        bool limit_reached = false;
        Run(graph, context, start_it,
            traversal::IsVertex<vertex_iterator>{graph->vertex_end()},
            traversal::NoBudget(), limit_reached);

        return true;
    }
    
    /**
     * @brief Check if there's a path from start to goal using DFS
     * 
     * Returns true if goal is reachable from start, false otherwise.
     * More efficient than full path reconstruction when you only need connectivity.
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool IsReachable(
        const Graph<State, Transition, StateIndexer>* graph,
        VertexIdentifier start,
        VertexIdentifier goal) {
        
        SearchContext<State, Transition, StateIndexer> context;
        auto path = Search(graph, context, start, goal);
        return !path.empty();
    }

    /**
     * @brief Search that also returns the cost of the path and the number
     *        of vertices expanded
     *
     * The path is the one Search returns. total_cost is the sum of the costs
     * of its edges, so the cost type needs operator+, which Search does not.
     *
     * @return A result with found false if the graph is null, either vertex
     *         is not in the graph, or the goal cannot be reached
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal) {

        return SearchWithLimits(graph, context, start, goal,
                                SearchLimits::Unlimited());
    }

    /**
     * @brief SearchWithResult, stopped at a number of expansions or a timeout
     *
     * A search that a limit stops returns no path, and its result has
     * limit_reached set. With found and limit_reached both false, the goal
     * cannot be reached from the start. nodes_expanded never exceeds
     * SearchLimits::max_expansions.
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits) {

        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;

        PathResult<State, Transition> result;

        if (!graph) return result;

        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);

        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return result;
        }

        const auto reached = Run(graph, context, start_it,
                                 traversal::IsVertex<vertex_iterator>{goal_it},
                                 traversal::SearchBudget<>(limits),
                                 result.limit_reached);
        result.nodes_expanded = context.GetNodesExpanded();
        if (reached != graph->vertex_end()) {
            result.path = context.template ReconstructPath<State>(
                graph, reached->vertex_id, result.total_cost);
            result.found = true;
        }

        return result;
    }

    /**
     * @brief Search to the first of several goals the search reaches
     *
     * Stops at the first of the goals it reaches in depth-first order, which
     * is not the nearest in general. Identifiers that name no vertex of the
     * graph are skipped. goal_index is the position in `goals` of the first
     * identifier that names the goal reached.
     *
     * @return A result with found false if the graph is null, the start is
     *         not in the graph, or no goal can be reached
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals) {

        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;

        MultiGoalResult<State, Transition> result;

        if (!graph) return result;

        auto start_it = graph->FindVertex(start);
        if (start_it == graph->vertex_end()) return result;

        std::unordered_set<int64_t> goal_ids;
        for (const auto& goal : goals) {
            auto goal_it = graph->FindVertex(goal);
            if (goal_it != graph->vertex_end()) {
                goal_ids.insert(goal_it->vertex_id);
            }
        }
        if (goal_ids.empty()) return result;

        bool limit_reached = false;
        const auto reached = Run(graph, context, start_it,
                                 traversal::IsAnyOf<vertex_iterator>{goal_ids},
                                 traversal::NoBudget(), limit_reached);
        result.nodes_expanded = context.GetNodesExpanded();
        if (reached == graph->vertex_end()) return result;

        result.found = true;
        result.goal_vertex_id = reached->vertex_id;
        result.path = context.template ReconstructPath<State>(
            graph, reached->vertex_id, result.total_cost);
        for (std::size_t i = 0; i < goals.size(); ++i) {
            if (graph->FindVertex(goals[i]) == reached) {
                result.goal_index = i;
                break;
            }
        }

        return result;
    }

    // ------------------------------------------------------------------
    // The entry points above, with the graph passed by reference. A
    // reference cannot be null. Each forwards to the pointer form.
    // ------------------------------------------------------------------
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal) {
        return Search(&graph, context, start, goal);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>& graph,
        VertexIdentifier start,
        VertexIdentifier goal) {
        return Search(&graph, start, goal);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool TraverseAll(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start) {
        return TraverseAll(&graph, context, start);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool IsReachable(
        const Graph<State, Transition, StateIndexer>& graph,
        VertexIdentifier start,
        VertexIdentifier goal) {
        return IsReachable(&graph, start, goal);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal) {
        return SearchWithResult(&graph, context, start, goal);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits) {
        return SearchWithLimits(&graph, context, start, goal, limits);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals) {
        return SearchMultiGoal(&graph, context, start, goals);
    }
};

// Compatibility typedefs for existing code
using DepthFirstSearch = DFS;

} // namespace xmotion

#endif /* DFS_HPP */