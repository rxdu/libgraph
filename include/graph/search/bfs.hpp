/*
 * bfs.hpp
 *
 * Created on: Aug 2025
 * Description: Breadth-First Search algorithm using unified search framework
 *              Combined strategy implementation and public API
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - BfsStrategy is stateless and can be shared across threads
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - Use the overloads that accept SearchContext& for thread-safe operation
 * - Legacy overloads without SearchContext are NOT thread-safe
 */

#ifndef BFS_HPP
#define BFS_HPP

#include <type_traits>
#include <limits>
#include <queue>
#include <unordered_set>
#include <vector>
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/search/traversal_support.hpp"

namespace xmotion {

/**
 * @brief Breadth-First Search strategy implementation
 * 
 * Orders the open list by depth, the number of edges from the start, so the
 * search finds a path with the fewest edges. The depth is held in the f cost.
 * The g cost holds the cost of the path, as SearchStrategy requires.
 *
 * The cost type must be arithmetic for the order to be breadth-first. With
 * any other cost type the open list is ordered by path cost.
 *
 * The BFS class does not use this strategy; it runs on its own queue.
 *
 * @deprecated Nothing in the library uses this strategy. The next major
 * release removes it and MakeBfsStrategy. BFS::SearchWithResult,
 * BFS::SearchWithLimits and BFS::SearchMultiGoal replace the searches it ran
 * through SearchAlgorithm. See docs/adr/0013.
 */
template<typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
class BfsStrategy : public SearchStrategy<BfsStrategy<State, Transition, StateIndexer, TransitionComparator>,
                                         State, Transition, StateIndexer, TransitionComparator> {
public:
    using Base = SearchStrategy<BfsStrategy<State, Transition, StateIndexer, TransitionComparator>,
                               State, Transition, StateIndexer, TransitionComparator>;
    using GraphType = typename Base::GraphType;
    using vertex_iterator = typename Base::vertex_iterator;
    using SearchInfo = typename Base::SearchInfo;
    
    BfsStrategy() = default;
    explicit BfsStrategy(const TransitionComparator& comp) : Base(comp) {}

    /// The priority of a vertex is its depth, which is held in its f cost
    Transition GetPriorityImpl(const SearchInfo& info) const noexcept {
        return info.template GetFCost<Transition>();
    }

    void InitializeVertexImpl(SearchInfo& info, vertex_iterator /*vertex*/,
                             vertex_iterator /*goal_vertex*/,
                             typename Base::SearchContextType& /*context*/) const {
        info.SetGCost(Transition{});  // The path to the start costs nothing
        info.SetHCost(Transition{});  // BFS doesn't use heuristic
        info.SetFCost(Transition{});  // Start at depth 0
        info.SetChecked(false);
        info.SetInOpenList(false);
        info.SetParent(-1);
    }

    /**
     * @brief Reach a successor for the first time
     *
     * SearchAlgorithm calls this only for a successor that has not been
     * expanded. One that waits in the open list keeps the parent that reached
     * it first, which is a parent of the smallest depth.
     */
    bool RelaxVertexImpl(SearchInfo& current_info, SearchInfo& successor_info,
                        vertex_iterator /*successor_vertex*/, vertex_iterator /*goal_vertex*/,
                        const Transition& edge_cost,
                        typename Base::SearchContextType& /*context*/) const {
        if (successor_info.GetInOpenList()) return false;

        const Transition path_cost =
            current_info.template GetGCost<Transition>() + edge_cost;
        const Transition order =
            OrderOf(current_info, path_cost, std::is_arithmetic<Transition>());
        successor_info.SetGCost(path_cost);
        successor_info.SetHCost(Transition{});  // No heuristic in BFS
        successor_info.SetFCost(order);
        return true;
    }

private:
    // The two forms are chosen by overload, so that the one that counts
    // edges is compiled only for a cost type that can.

    /// Arithmetic cost type: one edge deeper than the vertex that reached it
    Transition OrderOf(const SearchInfo& current_info, const Transition&,
                       std::true_type) const {
        return current_info.template GetFCost<Transition>() + Transition{1};
    }

    /// Any other cost type: ordered by path cost
    Transition OrderOf(const SearchInfo&, const Transition& path_cost,
                       std::false_type) const {
        return path_cost;
    }

public:
    
    // Use default implementations for optional methods
    using Base::ProcessVertexImpl;
    using Base::IsGoalReachedImpl;
};

/**
 * @brief Helper function to create BFS strategy with automatic type deduction
 */
template<typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
BfsStrategy<State, Transition, StateIndexer, TransitionComparator> 
MakeBfsStrategy(const TransitionComparator& comp = TransitionComparator{}) {
    return BfsStrategy<State, Transition, StateIndexer, TransitionComparator>(comp);
}

/**
 * @brief Breadth-First Search algorithm - unified implementation
 *
 * This class provides the public API for BFS searches.
 * BFS finds the shortest path in terms of number of edges (unweighted shortest path).
 *
 * Implementation uses std::queue for true O(1) FIFO operations, avoiding the
 * O(log n) overhead of priority_queue-based approaches.
 */
class BFS final {
private:
    /**
     * @brief Breadth-first search from start_it on a queue
     *
     * Uses std::queue for O(1) enqueue/dequeue operations. The search never
     * reads an edge cost and leaves no costs in the context, so it works
     * with every cost type.
     *
     * Marks every vertex it reaches as checked and records the vertex it was
     * first reached from as its parent. Counts as expanded each vertex it
     * takes from the queue, and the goal when it reaches it. Stops as soon as
     * it reaches a vertex that passes is_goal.
     *
     * Asks the budget before it counts an expansion, except for the start.
     * A search the budget stops sets limit_reached. It leaves a goal it was
     * about to count neither checked nor counted.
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

        limit_reached = false;

        // Reset context for fresh search
        context.Reset();

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start_it->vertex_id);

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start_it);
        start_info.SetChecked(true);
        start_info.SetParent(-1);

        // Check if the start is a goal
        if (is_goal(start_it)) {
            context.IncrementNodesExpanded();
            return start_it;
        }

        // BFS queue - O(1) operations
        std::queue<vertex_iterator> queue;

        queue.push(start_it);

        // BFS main loop
        while (!queue.empty()) {
            if (budget.Exhausted(context.GetNodesExpanded())) {
                limit_reached = true;
                break;
            }

            vertex_iterator current = queue.front();
            queue.pop();
            context.IncrementNodesExpanded();

            // Explore neighbors
            for (const auto& edge : current->edges_to) {
                // edge.dst is now Vertex* (stable pointer), convert to iterator
                vertex_iterator neighbor = graph->FindVertex(edge.dst->vertex_id);
                auto& neighbor_info = context.GetSearchInfo(neighbor);

                // Skip if already visited
                if (neighbor_info.GetChecked()) {
                    continue;
                }

                const bool goal_reached = is_goal(neighbor);
                if (goal_reached &&
                    budget.Exhausted(context.GetNodesExpanded())) {
                    limit_reached = true;
                    return graph->vertex_end();
                }

                // Mark as visited and set parent
                neighbor_info.SetChecked(true);
                neighbor_info.SetParent(current->vertex_id);

                if (goal_reached) {
                    context.IncrementNodesExpanded();
                    return neighbor;
                }

                queue.push(neighbor);
            }
        }

        // No goal reached
        return graph->vertex_end();
    }

public:
    /**
     * @brief Thread-safe BFS search with external search context
     *
     * Uses queue-based BFS for O(V+E) time complexity with O(1) per-operation cost.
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
     * @brief BFS traversal of all reachable vertices from start
     * 
     * Performs breadth-first traversal starting from the given vertex,
     * visiting all vertices reachable from the start vertex. Afterwards each
     * of them is checked in the context and has the vertex it was first
     * reached from as its parent. Results of an earlier search in the same
     * context are cleared first.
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
     * @brief Convenience overload for TraverseAll with shared_ptr
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool TraverseAll(
        std::shared_ptr<Graph<State, Transition, StateIndexer>> graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start) {
        
        return TraverseAll(graph.get(), context, start);
    }
    
    /**
     * @brief Check if target vertex is reachable from start vertex
     * 
     * Uses BFS to determine if there exists a path from start to target.
     * This is more efficient than a full search when only reachability
     * information is needed.
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool IsReachable(
        const Graph<State, Transition, StateIndexer>* graph,
        VertexIdentifier start,
        VertexIdentifier target) {
        
        if (!graph) return false;
        
        auto start_it = graph->FindVertex(start);
        auto target_it = graph->FindVertex(target);
        
        if (start_it == graph->vertex_end() || target_it == graph->vertex_end()) {
            return false;
        }
        
        // Same vertex is always reachable
        if (start_it == target_it) {
            return true;
        }
        
        SearchContext<State, Transition, StateIndexer> context;
        auto path = Search(graph, context, start, target);
        
        return !path.empty();
    }
    
    /**
     * @brief Convenience overload for IsReachable with shared_ptr
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool IsReachable(
        std::shared_ptr<Graph<State, Transition, StateIndexer>> graph,
        VertexIdentifier start,
        VertexIdentifier target) {
        
        return IsReachable(graph.get(), start, target);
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
     * SearchLimits::max_expansions: the goal counts as an expansion, so a
     * search that reaches the goal with none left reports the limit.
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
     * @brief Search to the goal with the fewest edges from the start
     *
     * Stops at the first of the goals it reaches. No goal has fewer edges
     * from the start; of several that have as few, it is the one the search
     * reaches first. Identifiers that name no vertex of the graph are
     * skipped. goal_index is the position in `goals` of the first identifier
     * that names the goal reached.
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
        VertexIdentifier target) {
        return IsReachable(&graph, start, target);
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
using BreadthFirstSearch = BFS;

} // namespace xmotion

#endif /* BFS_HPP */