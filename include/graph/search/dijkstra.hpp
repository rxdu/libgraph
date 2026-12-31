/*
 * dijkstra.hpp
 *
 * Created on: Nov 30, 2017 14:22
 * Description: Dijkstra's search: its strategy for SearchAlgorithm and the
 *              Dijkstra class of entry points
 *
 * Copyright (c) 2017-2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - A search changes nothing in a DijkstraStrategy, so one can be shared
 *   across threads where its comparator is safe to call from several
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - An overload without a SearchContext makes one for the call, so it may
 *   run concurrently too. A caller that searches repeatedly passes its own
 *   context, which keeps its memory between searches
 */

#ifndef XMOTION_GRAPH_SEARCH_DIJKSTRA_HPP
#define XMOTION_GRAPH_SEARCH_DIJKSTRA_HPP

#include <functional>
#include <type_traits>
#include <vector>
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/impl/cost_checks.hpp"

namespace xmotion {

/**
 * @brief Dijkstra search strategy implementation
 * 
 * Implements Dijkstra's shortest path algorithm using only g(n) cost
 * (actual distance from start). This finds an optimal path, up to rounding,
 * in graphs with non-negative edge weights. For an arithmetic cost type,
 * the strategy accepts no edge cost that is negative, NaN or infinite.
 */
template<typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
class DijkstraStrategy : public SearchStrategy<DijkstraStrategy<State, Transition, StateIndexer, TransitionComparator>,
                                              State, Transition, StateIndexer, TransitionComparator> {
public:
    using Base = SearchStrategy<DijkstraStrategy<State, Transition, StateIndexer, TransitionComparator>,
                               State, Transition, StateIndexer, TransitionComparator>;
    using GraphType = typename Base::GraphType;
    using vertex_iterator = typename Base::vertex_iterator;
    using SearchInfo = typename Base::SearchInfo;
    
    DijkstraStrategy() = default;
    explicit DijkstraStrategy(const TransitionComparator& comp) : Base(comp) {}
    
    Transition GetPriorityImpl(const SearchInfo& info) const {
        // Return the g_cost directly - priority queue will use custom comparator
        return info.template GetGCost<Transition>();
    }
    
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator /*vertex*/,
                             vertex_iterator /*goal_vertex*/,
                             typename Base::SearchContextType& /*context*/) const {
        // Once for each search: this function initialises its start
        this->RequireInfinityComesLast();

        // Initialize with zero cost (works for both double and custom cost types)
        info.SetGCost(Transition{});
        info.SetHCost(Transition{});  // Dijkstra doesn't use heuristic
        info.SetFCost(Transition{});  // Same as g_cost for Dijkstra
        info.SetChecked(false);
        info.SetInOpenList(false);
        info.ClearParent();
    }

    bool RelaxVertexImpl(SearchInfo& current_info, SearchInfo& successor_info,
                        vertex_iterator successor_vertex, vertex_iterator /*goal_vertex*/,
                        const Transition& edge_cost,
                        typename Base::SearchContextType& /*context*/) const {

        Transition current_g_cost = current_info.template GetGCost<Transition>();
        Transition new_cost = Base::ExtendedPathCost(
            current_g_cost, edge_cost, successor_vertex->vertex_id);

        Transition successor_g_cost = successor_info.template GetGCost<Transition>();

        if (this->cost_comparator_(new_cost, successor_g_cost)) {
            successor_info.SetGCost(new_cost);
            successor_info.SetHCost(Transition{});  // No heuristic in Dijkstra
            successor_info.SetFCost(new_cost);  // f = g for Dijkstra
            return true;
        }
        
        return false;
    }
    
    /// A cost of an arithmetic type that is negative, NaN or infinite is not
    /// accepted; cost_checks::IsUsableEdgeCost() says why.
    bool AcceptsEdgeCostImpl(const Transition& edge_cost) const noexcept {
        return cost_checks::IsUsableEdgeCost(edge_cost);
    }

    // Use default implementations for optional methods
    using Base::ProcessVertexImpl;
    using Base::IsGoalReachedImpl;
};

/**
 * @brief Helper function to create Dijkstra strategy with automatic type deduction
 */
template<typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
DijkstraStrategy<State, Transition, StateIndexer,
                 typename std::decay<TransitionComparator>::type>
MakeDijkstraStrategy(const TransitionComparator& comp = TransitionComparator{}) {
    // std::decay, so that a comparator passed as the name of a function is
    // kept as a pointer to it
    return DijkstraStrategy<State, Transition, StateIndexer,
                            typename std::decay<TransitionComparator>::type>(comp);
}

/**
 * @brief Dijkstra's shortest-path search
 *
 * The entry points run SearchAlgorithm with DijkstraStrategy and keep the
 * state of each vertex in a SearchContext. The returned path is a shortest
 * path when no edge cost is negative, NaN or infinite. With a floating-point
 * cost, sums are rounded, and the path can cost more than a shortest one.
 * The roundings add up along a path, so the difference can grow with the
 * number of its edges.
 *
 * For an arithmetic cost type, a search throws InvalidArgumentError for such
 * a cost on an edge it looks at. It looks at the edges out of each vertex it
 * expands, but at none out of the goal it ends at, and a limit can stop it
 * earlier. So it does not see every edge: Graph::ValidateAllEdgeWeights()
 * checks them all. Neither checks a cost of any other type. CostTraits says
 * which types count as arithmetic.
 *
 * A build with -ffinite-math-only, which -ffast-math includes, can take
 * the tests for NaN and infinity away: see docs/guides/advanced_features.md,
 * "Edge Costs a Search Refuses".
 *
 * For an arithmetic cost type, a search also throws InvalidArgumentError
 * when it relaxes an edge that would bring a path cost to
 * CostTraits<Transition>::infinity() or past it. That value stands for a
 * vertex not reached.
 *
 * Every entry point takes, as its last argument, an optional comparator of
 * costs. SearchStrategy says what a comparator must satisfy. A search that
 * starts throws InvalidArgumentError for one that orders
 * CostTraits<Transition>::infinity() before the cost of an empty path. A
 * search that cannot start returns its empty result without a look at the
 * comparator: its start or its goal is not in the graph, or none of its
 * goals is.
 */
class Dijkstra final {
public:
    /**
     * @brief Thread-safe Dijkstra search with external search context
     *
     * @return The path, or an empty path if the start or the goal is not in
     *         the graph, or the goal cannot be reached
     * @throws InvalidArgumentError if the graph pointer is null, and in the
     *         cases the comment of the class names
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{}) {
        // Reset first, so that a search that cannot start leaves nothing of
        // the search before it in the context
        context.Reset();

        traversal::RequireGraph(graph);

        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);

        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return Path<State>();
        }

        auto strategy = xmotion::MakeDijkstraStrategy<State, Transition, StateIndexer,
                                             TransitionComparator>(comp);
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::Search(graph, context, start_it, goal_it, strategy);
    }

    /**
     * @brief Search with a SearchContext made for this call
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>* graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{}) {

        SearchContext<State, Transition, StateIndexer> context;
        return Search(graph, context, start, goal, comp);
    }

    /**
     * @brief Search that also returns the cost of the path and the number
     *        of vertices expanded
     *
     * The path is the one Search returns. total_cost is the sum of the costs
     * of its edges.
     *
     * @return A result with found false if either vertex is not in the
     *         graph, or the goal cannot be reached
     * @throws InvalidArgumentError if the graph pointer is null, and in the
     *         cases the comment of the class names
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{}) {

        return SearchWithLimits(graph, context, start, goal,
                                SearchLimits::Unlimited(), comp);
    }

    /**
     * @brief SearchWithResult, stopped at a number of expansions or a timeout
     *
     * SearchLimits says how much longer than its timeout a call can take.
     *
     * A search that a limit stops returns no path, and its result has
     * limit_reached set. With found and limit_reached both false, the goal
     * cannot be reached from the start. SearchLimits says what a limit of
     * zero does.
     *
     * @throws InvalidArgumentError as SearchWithResult() does
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits,
        const TransitionComparator& comp = TransitionComparator{}) {
        context.Reset();  // also when the search cannot start

        traversal::RequireGraph(graph);

        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);

        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return PathResult<State, Transition>();
        }

        auto strategy = xmotion::MakeDijkstraStrategy<State, Transition, StateIndexer,
                                             TransitionComparator>(comp);
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::SearchWithLimits(graph, context, start_it, goal_it, strategy,
                               limits);
    }

    /**
     * @brief Single-source shortest paths from start to all reachable vertices
     *
     * @return false if the start is not in the graph
     * @throws InvalidArgumentError if the graph pointer is null, and in the
     *         cases the comment of the class names
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static bool SearchAll(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const TransitionComparator& comp = TransitionComparator{}) {
        context.Reset();  // also when the search cannot start

        traversal::RequireGraph(graph);

        auto start_it = graph->FindVertex(start);
        if (start_it == graph->vertex_end()) return false;

        auto strategy = xmotion::MakeDijkstraStrategy<State, Transition, StateIndexer,
                                             TransitionComparator>(comp);
        auto dummy_goal = graph->vertex_end();

        SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::Search(graph, context, start_it, dummy_goal, strategy);

        return true;
    }

    /**
     * @brief Search to the nearest of multiple goals
     *
     * Finds the shortest path from start to the nearest goal in the goals vector.
     * Useful for robotics scenarios like finding the nearest charging station.
     *
     * @tparam VertexIdentifier Type used to identify vertices (state or ID)
     * @param graph Pointer to the graph
     * @param context Search context (will be reset)
     * @param start Starting vertex identifier
     * @param goals Vector of goal vertex identifiers
     * @param comp Comparator of costs
     * @return MultiGoalResult with path to nearest goal
     * @throws InvalidArgumentError if the graph pointer is null, and in the
     *         cases the comment of the class names
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals,
        const TransitionComparator& comp = TransitionComparator{}) {
        context.Reset();  // also when the search cannot start

        using GraphType = Graph<State, Transition, StateIndexer>;
        using vertex_iterator = typename GraphType::const_vertex_iterator;

        MultiGoalResult<State, Transition> result;

        traversal::RequireGraph(graph);
        if (goals.empty()) return result;

        auto start_it = graph->FindVertex(start);
        if (start_it == graph->vertex_end()) return result;

        // One iterator per identifier, in the caller's order. An identifier
        // that names no vertex gives vertex_end(), which the search skips,
        // so goal_index is a place in the caller's list.
        std::vector<vertex_iterator> goal_iters;
        goal_iters.reserve(goals.size());
        for (const auto& g : goals) {
            goal_iters.push_back(graph->FindVertex(g));
        }

        auto strategy = xmotion::MakeDijkstraStrategy<State, Transition, StateIndexer,
                                             TransitionComparator>(comp);
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::SearchMultiGoal(graph, context, start_it, goal_iters, strategy);
    }

    // ------------------------------------------------------------------
    // The entry points above, with the graph passed by reference. A
    // reference cannot be null. Each forwards to the pointer form.
    // ------------------------------------------------------------------
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{}) {
        return Search(&graph, context, start, goal, comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>& graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{}) {
        return Search(&graph, start, goal, comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchWithResult(&graph, context, start, goal, comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchWithLimits(&graph, context, start, goal, limits, comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static bool SearchAll(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchAll(&graph, context, start, comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier,
             typename TransitionComparator = std::less<Transition>>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchMultiGoal(&graph, context, start, goals, comp);
    }
};

} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_DIJKSTRA_HPP
