/*
 * dfs.hpp
 *
 * Created on: Aug 2025
 * Description: Depth-First Search. DFS runs on its own stack.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - DFS keeps the state of each vertex in the SearchContext, and its stack
 *   in the call
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - An overload without a SearchContext makes one for the call, so it may
 *   run concurrently too. A caller that searches repeatedly passes its own
 *   context, which keeps its memory between searches
 */

#ifndef XMOTION_GRAPH_SEARCH_DFS_HPP
#define XMOTION_GRAPH_SEARCH_DFS_HPP

#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <utility>
#include <vector>
#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/traversal_support.hpp"

namespace xmotion {

/**
 * @brief Depth-First Search algorithm
 *
 * Follows each branch to its end before it tries the next one. A vertex's
 * edges are taken in the order they were added to the graph, so the search
 * visits vertices in the order a recursive depth-first search does. The path
 * it returns is the first one found in that order, which is not the shortest
 * in general.
 *
 * The search runs on its own stack and finds a path without reading an edge
 * cost, so Search(), TraverseAll() and IsReachable() ask of the cost type only
 * what SearchContext asks: a default constructor and a copy assignment. The
 * entry points that return a cost add up the edges of the path, and need
 * operator+ too. Time is O(V + E); the stack holds one entry per vertex on the
 * current branch.
 */
class DFS final {
private:
    /**
     * @brief Depth-first search from start_it on an explicit stack
     *
     * Marks every vertex it reaches as checked and records the vertex it was
     * first reached from as its parent; the start has none. Counts each
     * vertex it reaches as expanded. Stops as soon as it reaches a vertex
     * that passes is_goal.
     *
     * Asks the budget before it counts an expansion, except for the start.
     * A search the budget stops sets limit_reached. It leaves the vertex it
     * was about to count neither checked nor counted.
     *
     * Asks the budget for the timeout at each step that expands nothing:
     * an edge it passes over, which is an edge to a vertex it has reached,
     * and a step back to the parent. The way back from a branch can hold any
     * number of them and no expansion. The last step back is not asked: it
     * ends the search.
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

        // The context is as Reset() leaves it: every public search of this
        // class resets it before it does anything else.

        // Track start vertex for reliable path reconstruction
        context.SetStartVertexId(start_it->vertex_id);

        auto& start_info = context.GetSearchInfo(start_it);
        start_info.SetChecked(true);
        start_info.ClearParent();
        context.IncrementNodesExpanded();
        if (is_goal(start_it)) return start_it;

        // One frame per vertex on the current branch: the vertex, and the
        // next of its edges to try
        std::vector<std::pair<vertex_iterator, edge_iterator>> stack;
        stack.emplace_back(start_it, start_it->edges_to.begin());
        std::size_t steps_between_expansions = 0;

        while (!stack.empty()) {
            auto& frame = stack.back();
            if (frame.second == frame.first->edges_to.end()) {
                stack.pop_back();  // branch exhausted, back to the parent
                if (!stack.empty() &&
                    budget.TimedOutBetweenExpansions(++steps_between_expansions)) {
                    limit_reached = true;
                    break;
                }
                continue;
            }
            const auto& edge = *frame.second;
            ++frame.second;

            vertex_iterator next = graph->FindVertex(edge.dst->vertex_id);
            auto& next_info = context.GetSearchInfo(next);
            if (next_info.GetChecked()) {
                if (budget.TimedOutBetweenExpansions(++steps_between_expansions)) {
                    limit_reached = true;
                    break;
                }
                continue;
            }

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
     * @brief DFS traversal from start to all reachable vertices
     * 
     * Reaches every vertex that can be reached from the start. Afterwards each
     * of them is checked in the context and, but for the start, has the
     * vertex it was first reached from as its parent.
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
     * @brief Check if there's a path from start to goal using DFS
     * 
     * Returns true if goal is reachable from start, false otherwise. It
     * does the work of Search().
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
     * of 0; otherwise it never exceeds SearchLimits::max_expansions.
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
     * @brief Search to the first of several goals the search reaches
     *
     * Stops at the first of the goals it reaches in depth-first order, which
     * is not the nearest in general. Identifiers that name no vertex of the
     * graph are skipped. goal_index is the position in `goals` of the first
     * identifier that names the goal reached.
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

} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_DFS_HPP
