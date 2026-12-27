/*
 * astar.hpp
 *
 * Created on: Nov 20, 2017 15:25
 * Description: A* search algorithm using unified search framework
 *              Combined strategy implementation and public API
 *
 * Copyright (c) 2017-2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - AStarStrategy is stateless (heuristic function is const) and can be shared
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - Use the overloads that accept SearchContext& for thread-safe operation
 * - Legacy overloads without SearchContext are NOT thread-safe
 */

#ifndef ASTAR_HPP
#define ASTAR_HPP

#include <functional>
#include <limits>
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/impl/debug_checks.hpp"

namespace xmotion {

/**
 * @brief A* search strategy implementation
 * 
 * Implements the A* algorithm using f(n) = g(n) + h(n) where:
 * - g(n) is the actual cost from start to node n
 * - h(n) is the heuristic estimate from node n to goal
 * - f(n) is the estimated total cost through node n
 */
template<typename State, typename Transition, typename StateIndexer, typename HeuristicFunc,
         typename TransitionComparator = std::less<Transition>>
class AStarStrategy : public SearchStrategy<AStarStrategy<State, Transition, StateIndexer, HeuristicFunc, TransitionComparator>,
                                           State, Transition, StateIndexer, TransitionComparator> {
private:
    HeuristicFunc heuristic_;
    
public:
    using Base = SearchStrategy<AStarStrategy<State, Transition, StateIndexer, HeuristicFunc, TransitionComparator>,
                               State, Transition, StateIndexer, TransitionComparator>;
    using GraphType = typename Base::GraphType;
    using vertex_iterator = typename Base::vertex_iterator;
    using SearchInfo = typename Base::SearchInfo;
    
    explicit AStarStrategy(HeuristicFunc heuristic) noexcept
        : heuristic_(std::move(heuristic)) {}
    
    AStarStrategy(HeuristicFunc heuristic, const TransitionComparator& comp) noexcept
        : Base(comp), heuristic_(std::move(heuristic)) {}
    
    Transition GetPriorityImpl(const SearchInfo& info) const noexcept {
        return info.template GetFCost<Transition>();
    }
    
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator vertex,
                             vertex_iterator goal_vertex,
                             typename Base::SearchContextType& context) const {
        info.SetGCost(Transition{});

        // In multi-goal mode, goal_vertex is vertex_end() (invalid), skip heuristic
        Transition h_cost{};
        if (!context.IsMultiGoalSearch()) {
            h_cost = heuristic_(vertex->state, goal_vertex->state);
        }

        info.SetHCost(h_cost);
        info.SetFCost(Transition{} + h_cost);
        info.SetChecked(false);
        info.SetInOpenList(false);
        info.SetParent(-1);
    }

    bool RelaxVertexImpl(SearchInfo& current_info, SearchInfo& successor_info,
                        vertex_iterator successor_vertex, vertex_iterator goal_vertex,
                        const Transition& edge_cost,
                        typename Base::SearchContextType& context) const {

        // Debug assertions for cost validity
        debug::AssertValidEdgeCost(edge_cost, "A* RelaxVertex: edge cost");

        Transition current_g_cost = current_info.template GetGCost<Transition>();
        Transition new_g_cost = current_g_cost + edge_cost;

        debug::AssertValidGCost(new_g_cost, "A* RelaxVertex: new g-cost");
        debug::AssertCostNotOverflowed(new_g_cost, "A* RelaxVertex: g-cost overflow check");

        Transition successor_g_cost = successor_info.template GetGCost<Transition>();

        if (this->cost_comparator_(new_g_cost, successor_g_cost)) {
            successor_info.SetGCost(new_g_cost);

            // In multi-goal mode, goal_vertex is vertex_end() (invalid), skip heuristic
            Transition h_cost{};
            if (!context.IsMultiGoalSearch()) {
                h_cost = heuristic_(successor_vertex->state, goal_vertex->state);
                debug::AssertValidHeuristic(h_cost, "A* RelaxVertex: heuristic value");
            }

            successor_info.SetHCost(h_cost);
            successor_info.SetFCost(new_g_cost + h_cost);
            return true;
        }

        return false;
    }
    
    // Use default implementations for optional methods
    using Base::ProcessVertexImpl;
    using Base::IsGoalReachedImpl;
};

/**
 * @brief Helper function to create A* strategy with automatic type deduction
 */
template<typename State, typename Transition, typename StateIndexer, typename HeuristicFunc,
         typename TransitionComparator = std::less<Transition>>
AStarStrategy<State, Transition, StateIndexer, typename std::decay<HeuristicFunc>::type, TransitionComparator>
MakeAStarStrategy(const HeuristicFunc& heuristic, const TransitionComparator& comp = TransitionComparator{}) {
    return AStarStrategy<State, Transition, StateIndexer, typename std::decay<HeuristicFunc>::type, TransitionComparator>(
        heuristic, comp);
}

/**
 * @brief A* search algorithm - unified implementation
 * 
 * This implementation uses the template-based search framework with strategy pattern,
 * eliminating code duplication and providing thread-safety through SearchContext.
 * It maintains backward compatibility with the original AStar API.
 *
 * The returned path is a shortest path when the heuristic h is consistent:
 * h(a) <= cost(a, b) + h(b) for every edge from a to b, and h(goal) == 0.
 * The heuristic is not checked. See docs/adr/0002.
 */
class AStar final {
public:
    /**
     * @brief Thread-safe A* search with external search context
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc, 
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        
        if (!graph) return Path<State>();
        
        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);
        
        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return Path<State>();
        }
        
        auto strategy = MakeAStarStrategy<State, Transition, StateIndexer, HeuristicFunc, TransitionComparator>(
            std::move(heuristic), comp);
        
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::Search(graph, context, start_it, goal_it, strategy);
    }
    
    /**
     * @brief Convenience overload with shared_ptr graph
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc, 
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        std::shared_ptr<Graph<State, Transition, StateIndexer>> graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        
        return Search(graph.get(), context, start, goal, std::move(heuristic), comp);
    }
    
    /**
     * @brief Legacy-compatible search that manages its own context (non-thread-safe)
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc, 
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>* graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        
        SearchContext<State, Transition, StateIndexer> context;
        return Search(graph, context, start, goal, std::move(heuristic), comp);
    }
    
    /**
     * @brief Legacy-compatible search with shared_ptr (non-thread-safe)
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc, 
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        std::shared_ptr<Graph<State, Transition, StateIndexer>> graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        
        SearchContext<State, Transition, StateIndexer> context;
        return Search(graph.get(), context, start, goal, std::move(heuristic), comp);
    }

    /**
     * @brief Search to the nearest of multiple goals using A* with min-heuristic
     *
     * Finds the shortest path from start to the nearest goal. The heuristic
     * function should return the minimum estimated cost to any goal for
     * optimal behavior. If a simple single-goal heuristic is provided,
     * consider using Dijkstra::SearchMultiGoal instead.
     *
     * @tparam VertexIdentifier Type used to identify vertices
     * @tparam HeuristicFunc Heuristic function type (should handle multi-goal)
     * @param graph Pointer to the graph
     * @param context Search context (will be reset)
     * @param start Starting vertex identifier
     * @param goals Vector of goal vertex identifiers
     * @param heuristic Function estimating cost to nearest goal
     * @return MultiGoalResult with path to nearest goal
     */
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {

        using GraphType = Graph<State, Transition, StateIndexer>;
        using vertex_iterator = typename GraphType::const_vertex_iterator;

        MultiGoalResult<State, Transition> result;

        if (!graph || goals.empty()) return result;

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

        auto strategy = MakeAStarStrategy<State, Transition, StateIndexer,
                                          HeuristicFunc, TransitionComparator>(
            std::move(heuristic), comp);
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::SearchMultiGoal(graph, context, start_it, goal_iters, strategy);
    }

    // ------------------------------------------------------------------
    // The entry points above, with the graph passed by reference. A
    // reference cannot be null. Each forwards to the pointer form.
    // ------------------------------------------------------------------
    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        return Search(&graph, context, start, goal, std::move(heuristic), comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static Path<State> Search(
        const Graph<State, Transition, StateIndexer>& graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        return Search(&graph, start, goal, std::move(heuristic), comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchMultiGoal(&graph, context, start, goals, std::move(heuristic), comp);
    }
};

} // namespace xmotion

#endif /* ASTAR_HPP */