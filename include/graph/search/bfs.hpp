/*
 * bfs.hpp
 *
 * Created on: Aug 2025
 * Description: Breadth-First Search. BFS runs on its own queue.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - BFS keeps the state of each vertex in the SearchContext, and its queue
 *   in the call
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - An overload without a SearchContext makes one for the call, so it may
 *   run concurrently too. A caller that searches repeatedly passes its own
 *   context, which keeps its memory between searches
 */

#ifndef XMOTION_GRAPH_SEARCH_BFS_HPP
#define XMOTION_GRAPH_SEARCH_BFS_HPP

#include <cstddef>
#include <cstdint>
#include <queue>
#include <unordered_set>
#include <vector>
#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/traversal_support.hpp"

namespace xmotion {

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
     * reads an edge cost and leaves no costs in the context, so it asks of
     * the cost type only what SearchContext asks: a default constructor and
     * a copy assignment.
     *
     * Marks every vertex it reaches as checked and records the vertex it was
     * first reached from as its parent; the start has none. Counts as
     * expanded each vertex it takes from the queue, and the goal when it
     * reaches it. Stops as soon as it reaches a vertex that passes is_goal.
     *
     * Asks the budget before it counts an expansion. A start that is a goal
     * is counted without a question, and before the start is taken from the
     * queue the count is 0, where no budget stops a search.
     * Asks the budget for the timeout at each edge it looks at, so that the
     * time between two readings of the clock does not grow with the number
     * of edges of a vertex. See docs/adr/0022.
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

        // The context is as Reset() leaves it: every public search of this
        // class resets it before it does anything else.

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start_it->vertex_id);

        // Initialize start vertex
        auto& start_info = context.GetSearchInfo(start_it);
        start_info.SetChecked(true);
        start_info.ClearParent();

        // Check if the start is a goal
        if (is_goal(start_it)) {
            context.IncrementNodesExpanded();
            return start_it;
        }

        // BFS queue - O(1) operations
        std::queue<vertex_iterator> queue;

        queue.push(start_it);
        std::size_t edges_looked_at = 0;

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
                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {
                    limit_reached = true;
                    return graph->vertex_end();
                }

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
        // Reset first, so that a search that cannot start leaves nothing of
        // the search before it in the context
        context.Reset();

        traversal::RequireGraph(graph);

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
     * @brief Search with a SearchContext made for this call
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
     * @brief BFS traversal of all reachable vertices from start
     * 
     * Performs breadth-first traversal starting from the given vertex,
     * visiting all vertices reachable from the start vertex. Afterwards each
     * of them is checked in the context and, but for the start, has the
     * vertex it was first reached from as its parent. Results of an earlier
     * search in the same context are cleared first.
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool TraverseAll(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start) {
        context.Reset();  // also when the search cannot start
        
        traversal::RequireGraph(graph);
        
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
     * @brief Check if target vertex is reachable from start vertex
     * 
     * Reports whether a path leads from start to target. It returns without
     * a search if the two are one vertex, or if either is not in the graph.
     * Otherwise it does the work of Search().
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static bool IsReachable(
        const Graph<State, Transition, StateIndexer>* graph,
        VertexIdentifier start,
        VertexIdentifier target) {
        
        traversal::RequireGraph(graph);
        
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
     * @brief Search that also returns the cost of the path and the number
     *        of vertices expanded
     *
     * The path is the one Search returns. total_cost is the sum of the costs
     * of its edges, so the cost type needs operator+, which Search does not.
     *
     * @return A result with found false if either vertex is not in the
     *         graph, or the goal cannot be reached
     * @throws InvalidArgumentError if the graph pointer is null, or if the
     *         cost type is an integer and the sum leaves its range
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
     * SearchLimits says how much longer than its timeout a call can take.
     *
     * A search that a limit stops returns no path, and its result has
     * limit_reached set. With found and limit_reached both false, the goal
     * cannot be reached from the start. With both in the graph, the start
     * is expanded whatever the limits, so nodes_expanded is 1 for a limit
     * of 0; otherwise it never exceeds SearchLimits::max_expansions. The
     * goal counts as an expansion, so a search that reaches the goal with
     * none left reports the limit.
     *
     * @throws InvalidArgumentError as SearchWithResult() does
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits) {
        context.Reset();  // also when the search cannot start

        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;

        PathResult<State, Transition> result;

        traversal::RequireGraph(graph);

        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);

        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return result;
        }

        const traversal::IsVertex<vertex_iterator> is_goal{goal_it};
        // A search without limits makes no budget, so it reads no clock
        // and counts no step
        const auto reached =
            limits.HasLimits()
                ? Run(graph, context, start_it, is_goal,
                      traversal::SearchBudget<>(limits), result.limit_reached)
                : Run(graph, context, start_it, is_goal, traversal::NoBudget(),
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
     * @return A result with found false if the start is not in the graph,
     *         or no goal can be reached
     * @throws InvalidArgumentError if the graph pointer is null, or if the
     *         cost type is an integer and the sum of the path's edge costs
     *         leaves its range
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals) {
        context.Reset();  // also when the search cannot start

        using vertex_iterator = typename Graph<State, Transition, StateIndexer>::const_vertex_iterator;

        MultiGoalResult<State, Transition> result;

        traversal::RequireGraph(graph);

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
        context.SetMultiGoalSearch(true);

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

} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_BFS_HPP
