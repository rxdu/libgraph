/*
 * astar.hpp
 *
 * Created on: Nov 20, 2017 15:25
 * Description: A* search: its strategy for SearchAlgorithm and the AStar
 *              class of entry points
 *
 * Copyright (c) 2017-2025 Ruixiang Du (rdu)
 *
 * THREAD SAFETY:
 * - A search changes nothing in an AStarStrategy, so one can be shared
 *   where its heuristic and comparator are safe to call from several threads
 * - For concurrent searches, each thread must use its own SearchContext
 * - Graph must be read-only during all concurrent searches
 * - An overload without a SearchContext makes one for the call, so it may
 *   run concurrently too. A caller that searches repeatedly passes its own
 *   context, which keeps its memory between searches
 */

#ifndef XMOTION_GRAPH_SEARCH_ASTAR_HPP
#define XMOTION_GRAPH_SEARCH_ASTAR_HPP

#include <cstdint>
#include <functional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/exceptions.hpp"
#include "graph/impl/cost_checks.hpp"

namespace xmotion {

/**
 * @brief A* search strategy implementation
 * 
 * Implements the A* algorithm using f(n) = g(n) + h(n) where:
 * - g(n) is the actual cost from start to node n
 * - h(n) is the heuristic estimate from node n to goal
 * - f(n) is the estimated total cost through node n
 *
 * For an arithmetic cost type, g(n) must stay below
 * CostTraits<Transition>::infinity(): the strategy throws
 * InvalidArgumentError for a sum that would reach it. f(n) is an estimate.
 * For an arithmetic type it stops at the largest finite value, and no sum
 * past that value is formed.
 *
 * For an arithmetic cost type a heuristic value must not be negative, NaN
 * or infinite, and the cost type must be able to hold it: the strategy
 * throws InvalidArgumentError for another. Estimate() says which values it
 * asks for, HeuristicValue() how each is checked, and AStar which build
 * takes a part of the check away.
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
    
    explicit AStarStrategy(HeuristicFunc heuristic)
        : heuristic_(std::move(heuristic)) {}
    
    AStarStrategy(HeuristicFunc heuristic, const TransitionComparator& comp)
        : Base(comp), heuristic_(std::move(heuristic)) {}

    /// A strategy for a search to the nearest of `goals`, which estimates a
    /// vertex by the smallest heuristic value over the goals. An entry of
    /// `goals` equal to `no_vertex` names no vertex and is passed over.
    /// `goals` must outlive the strategy. AStar::SearchMultiGoal makes its
    /// strategy with this constructor.
    AStarStrategy(HeuristicFunc heuristic, const TransitionComparator& comp,
                  const std::vector<vertex_iterator>* goals,
                  vertex_iterator no_vertex)
        : Base(comp), heuristic_(std::move(heuristic)), goals_(goals),
          no_vertex_(no_vertex) {}
    
    Transition GetPriorityImpl(const SearchInfo& info) const {
        return info.template GetFCost<Transition>();
    }
    
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator vertex,
                             vertex_iterator goal_vertex,
                             typename Base::SearchContextType& context) const {
        // Once for each search: this function initialises its start
        this->RequireInfinityComesLast();

        // Before anything is written: the estimate may throw
        const Transition h_cost = Estimate(vertex, goal_vertex, context);

        info.SetGCost(Transition{});

        // For a cost type narrower than int the sum is an int. It is
        // brought back to Transition here, where the conversion shows.
        const Transition f_cost = Transition{} + h_cost;
        info.SetHCost(h_cost);
        info.SetFCost(f_cost);
        info.SetChecked(false);
        info.SetInOpenList(false);
        info.ClearParent();
    }

    bool RelaxVertexImpl(SearchInfo& current_info, SearchInfo& successor_info,
                        vertex_iterator successor_vertex, vertex_iterator goal_vertex,
                        const Transition& edge_cost,
                        typename Base::SearchContextType& context) const {

        Transition current_g_cost = current_info.template GetGCost<Transition>();
        Transition new_g_cost = Base::ExtendedPathCost(
            current_g_cost, edge_cost, successor_vertex->vertex_id);

        Transition successor_g_cost = successor_info.template GetGCost<Transition>();

        if (this->cost_comparator_(new_g_cost, successor_g_cost)) {
            // Before anything is written: the estimate may throw, and the
            // successor then keeps the costs it had
            const Transition h_cost =
                Estimate(successor_vertex, goal_vertex, context);

            successor_info.SetGCost(new_g_cost);

            // An estimate, so a sum too large for an arithmetic cost type
            // stops at the largest finite value of the type
            const Transition f_cost =
                cost_checks::SaturatingSum(new_g_cost, h_cost);
            successor_info.SetHCost(h_cost);
            successor_info.SetFCost(f_cost);
            return true;
        }

        return false;
    }
    
    /// A cost of an arithmetic type that is negative, NaN or infinite is not
    /// accepted; cost_checks::IsUsableEdgeCost() says why.
    bool AcceptsEdgeCostImpl(const Transition& edge_cost) const noexcept {
        return cost_checks::IsUsableEdgeCost(edge_cost);
    }

private:
    /// The estimate of the cost from `vertex` to the goal of the search. In
    /// a search to the nearest of several goals that is the smallest
    /// heuristic value over the goals: the smallest of several consistent
    /// heuristics is consistent. `goal_vertex` names no vertex in such a
    /// search. A strategy made without goals estimates Transition{} there.
    ///
    /// A search asks for the estimate of its start, and of a vertex each
    /// time it finds a shorter way to it. For an arithmetic cost type every
    /// heuristic value asked for is checked, towards each goal in turn
    /// before the smallest is taken.
    /// @throws InvalidArgumentError for a heuristic value the search cannot
    ///         use, see HeuristicValue()
    Transition Estimate(vertex_iterator vertex, vertex_iterator goal_vertex,
                        const typename Base::SearchContextType& context) const {
        if (!context.IsMultiGoalSearch()) {
            return HeuristicValue(vertex, goal_vertex);
        }
        if (goals_ == nullptr) return Transition{};
        return Filled(
            [this, &vertex](Transition& smallest) {
                bool first = true;
                for (const vertex_iterator& goal : *goals_) {
                    if (goal == no_vertex_) continue;
                    // Neither cost is const: a comparator may take both as
                    // one deduced type
                    Transition estimate = HeuristicValue(vertex, goal);
                    if (first || this->cost_comparator_(estimate, smallest)) {
                        smallest = estimate;
                        first = false;
                    }
                }
            },
            typename std::is_move_constructible<Transition>::type());
    }

    /// A cost made as `Transition{}` and then given its value by `fill`,
    /// as the value a function returns. `return variable;` asks for the
    /// move constructor, also where the compiler then makes the cost in
    /// place. A cost type may be one that can be copied and has a deleted
    /// move constructor: such a cost is copied, as 3.x copied it. The two
    /// are templates so that only the one for the cost type is compiled.
    template <typename Fill>
    static Transition Filled(Fill fill, std::true_type /*can be moved*/) {
        Transition cost{};
        fill(cost);
        return cost;
    }
    template <typename Fill>
    static Transition Filled(Fill fill, std::false_type /*can be moved*/) {
        Transition cost{};
        fill(cost);
        const Transition& copied = cost;
        return copied;
    }

    /// How the value a heuristic returns becomes a cost. Each is the type
    /// of an argument that picks one HeuristicValue() below.
    struct CheckedAsReturned {};
    struct CheckedAsCost {};
    struct ReturnedAsItIs {};
    struct Assigned {};

    /// The one of the four for a heuristic that returns a `Value`
    template <typename Value>
    struct ValueKind
        : std::conditional<
              cost_checks::IsCheckedNumber<Transition>::value,
              typename std::conditional<
                  cost_checks::IsCheckedNumber<Value>::value,
                  CheckedAsReturned, CheckedAsCost>::type,
              typename std::conditional<std::is_same<Value, Transition>::value,
                                        ReturnedAsItIs, Assigned>::type> {};

    /// What the heuristic returns from `vertex` to `goal`, as a cost.
    ///
    /// For an arithmetic cost type the rule for the value is that of an
    /// edge cost, cost_checks::IsUsableEdgeCost(): with a NaN or a large
    /// negative estimate the open list loses its order, and the path
    /// returned need not be a shortest one. A vertex that cannot reach the
    /// goal gets a large finite value, not infinity. For a cost type that
    /// is not arithmetic nothing is checked, as for its edge costs.
    ///
    /// The functions that do the work are templates, so that only the one
    /// this strategy uses is compiled: the others do not compile for its
    /// types.
    /// @throws InvalidArgumentError for an arithmetic cost type, if the
    ///         value is negative, NaN or infinite, or is of another
    ///         arithmetic type and outside the range of the cost type
    Transition HeuristicValue(vertex_iterator vertex,
                              vertex_iterator goal) const {
        using Value = typename std::decay<decltype(
            heuristic_(vertex->state, goal->state))>::type;
        return HeuristicValue<Value>(vertex, goal,
                                     typename ValueKind<Value>::type());
    }

    /// A value of an arithmetic type for an arithmetic cost type. A
    /// heuristic may return another type than the cost type, such as a
    /// straight-line distance over integer costs. The value is checked as
    /// it is returned, before the conversion, and must be in the range of
    /// the cost type: outside it the conversion gives another value or has
    /// no defined result. It is tested as stored, see
    /// cost_checks::AsStored().
    template <typename Value>
    Transition HeuristicValue(vertex_iterator vertex, vertex_iterator goal,
                              CheckedAsReturned) const {
        // Named with the namespace, as in cost_checks.hpp
        const Value value =
            cost_checks::AsStored(heuristic_(vertex->state, goal->state));
        if (!cost_checks::IsUsableEdgeCost(value) ||
            !cost_checks::FitsType<Transition>(value)) {
            ThrowEstimateNotAccepted(vertex->vertex_id, goal->vertex_id);
        }
        return static_cast<Transition>(value);
    }

    /// A value of another type for an arithmetic cost type: a class that
    /// converts to the cost type, an enumeration, or a type of the
    /// compiler's own that cost_checks::IsCheckedNumber does not take. It is
    /// assigned to a cost, as 3.x did, and checked once it is one. Its range
    /// is not checked: the conversion is the caller's or the compiler's.
    template <typename Value>
    Transition HeuristicValue(vertex_iterator vertex, vertex_iterator goal,
                              CheckedAsCost) const {
        Transition assigned{};
        assigned = heuristic_(vertex->state, goal->state);
        const Transition cost = cost_checks::AsStored(assigned);
        if (!cost_checks::IsUsableEdgeCost(cost)) {
            ThrowEstimateNotAccepted(vertex->vertex_id, goal->vertex_id);
        }
        return cost;
    }

    /// A cost type that is not arithmetic, and a heuristic that returns it:
    /// nothing is checked, and the value is returned without a copy the
    /// search did not make before
    template <typename Value>
    Transition HeuristicValue(vertex_iterator vertex, vertex_iterator goal,
                              ReturnedAsItIs) const {
        return heuristic_(vertex->state, goal->state);
    }

    /// A cost type that is not arithmetic, and a heuristic that returns
    /// another type: nothing is checked. The value is assigned to a cost,
    /// as 3.x did. A class may be made from one type and assigned another,
    /// and may take the same number differently in the two.
    template <typename Value>
    Transition HeuristicValue(vertex_iterator vertex, vertex_iterator goal,
                              Assigned) const {
        return Filled(
            [this, &vertex, &goal](Transition& cost) {
                cost = heuristic_(vertex->state, goal->state);
            },
            typename std::is_move_constructible<Transition>::type());
    }

    [[noreturn]] static void ThrowEstimateNotAccepted(int64_t vertex_id,
                                                      int64_t goal_id) {
        throw InvalidArgumentError(
            "the search cannot use the value of the heuristic from vertex " +
            std::to_string(vertex_id) + " to the goal vertex " +
            std::to_string(goal_id) +
            ": A* accepts no estimate that is negative, NaN or infinite, or "
            "that the cost type cannot hold. Give a vertex that cannot reach "
            "the goal a large finite value of the cost type");
    }

public:
    // Use default implementations for optional methods
    using Base::ProcessVertexImpl;
    using Base::IsGoalReachedImpl;

private:
    /// The goals of a search to the nearest of several goals, or null
    const std::vector<vertex_iterator>* goals_ = nullptr;
    /// The entry of `goals_` that names no vertex
    vertex_iterator no_vertex_{};
};

/**
 * @brief Helper function to create A* strategy with automatic type deduction
 */
template<typename State, typename Transition, typename StateIndexer, typename HeuristicFunc,
         typename TransitionComparator = std::less<Transition>>
AStarStrategy<State, Transition, StateIndexer, typename std::decay<HeuristicFunc>::type,
              typename std::decay<TransitionComparator>::type>
MakeAStarStrategy(const HeuristicFunc& heuristic, const TransitionComparator& comp = TransitionComparator{}) {
    // std::decay, so that a heuristic or a comparator passed as the name of
    // a function is kept as a pointer to it
    return AStarStrategy<State, Transition, StateIndexer, typename std::decay<HeuristicFunc>::type,
                         typename std::decay<TransitionComparator>::type>(
        heuristic, comp);
}

/**
 * @brief A* search
 *
 * The entry points run SearchAlgorithm with AStarStrategy and keep the
 * state of each vertex in a SearchContext.
 *
 * The returned path is a shortest path when the heuristic h is consistent:
 * h(a) <= cost(a, b) + h(b) for every edge from a to b, and h(goal) == 0.
 * Consistency is not checked. See docs/adr/0002. With a floating-point
 * cost, sums and estimates are rounded, and the path can cost more than a
 * shortest one. The roundings add up along a path, so the difference can
 * grow with the number of its edges.
 *
 * For an arithmetic cost type no heuristic value may be negative, NaN or
 * infinite. A search throws InvalidArgumentError for such a value, with and
 * without NDEBUG. It checks each value it asks for: that of the start, and
 * that of a vertex each time it finds a shorter way to it. With one goal
 * the estimate of a vertex is its heuristic value. In SearchMultiGoal it is
 * the smallest heuristic value over the goals, and the value towards each
 * goal is checked. A vertex that cannot reach the goal gets a large finite
 * value.
 *
 * A heuristic may return another type than the cost type. A value of an
 * arithmetic type is checked as it is returned, and a search throws as well
 * for one outside the range of the cost type. A value of another type, such
 * as a class that converts to the cost type, is assigned to a cost and
 * checked there. For a cost type that is not arithmetic no value is
 * checked, as none of its edge costs is; a value of another type than the
 * cost type is assigned to a cost. CostTraits says which types count as
 * arithmetic. See docs/adr/0023.
 *
 * No edge cost may be negative, NaN or infinite. For an arithmetic cost
 * type, a search throws InvalidArgumentError for such a cost on an edge it
 * looks at. It looks at the edges out of each vertex it expands, but at none
 * out of the goal it ends at, and a limit can stop it earlier. So it does
 * not see every edge: Graph::ValidateAllEdgeWeights() checks them all.
 *
 * A build with -ffinite-math-only, which -ffast-math includes, can take
 * the tests for NaN and infinity away: see docs/guides/advanced_features.md,
 * "Edge Costs a Search Refuses".
 * An infinite heuristic value can then give a path that is not the shortest,
 * and no error.
 *
 * For an arithmetic cost type, a search also throws InvalidArgumentError
 * when it relaxes an edge that would bring a path cost to
 * CostTraits<Transition>::infinity() or past it. That value stands for a
 * vertex not reached.
 * For an arithmetic type the sum of a path cost and a heuristic value stops
 * at the largest finite value.
 *
 * Every entry point takes, as its last argument, an optional comparator of
 * costs. SearchStrategy says what a comparator must satisfy. A search that
 * starts throws InvalidArgumentError for one that orders
 * CostTraits<Transition>::infinity() before the cost of an empty path. A
 * search that cannot start returns its empty result without a look at the
 * comparator: its start or its goal is not in the graph, or none of its
 * goals is.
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
        // Reset first, so that a search that cannot start leaves nothing of
        // the search before it in the context
        context.Reset();
        
        traversal::RequireGraph(graph);
        
        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);
        
        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return Path<State>();
        }
        
        auto strategy = xmotion::MakeAStarStrategy<State, Transition, StateIndexer, HeuristicFunc, TransitionComparator>(
            std::move(heuristic), comp);
        
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::Search(graph, context, start_it, goal_it, strategy);
    }
    
    /**
     * @brief Search with a SearchContext made for this call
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
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {

        return SearchWithLimits(graph, context, start, goal,
                                std::move(heuristic),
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
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>* graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const SearchLimits& limits,
        const TransitionComparator& comp = TransitionComparator{}) {
        context.Reset();  // also when the search cannot start

        traversal::RequireGraph(graph);

        auto start_it = graph->FindVertex(start);
        auto goal_it = graph->FindVertex(goal);

        if (start_it == graph->vertex_end() || goal_it == graph->vertex_end()) {
            return PathResult<State, Transition>();
        }

        auto strategy = xmotion::MakeAStarStrategy<State, Transition, StateIndexer,
                                          HeuristicFunc, TransitionComparator>(
            std::move(heuristic), comp);
        return SearchAlgorithm<decltype(strategy), State, Transition, StateIndexer>
            ::SearchWithLimits(graph, context, start_it, goal_it, strategy,
                               limits);
    }

    /**
     * @brief Search to the nearest of multiple goals using A* with min-heuristic
     *
     * Finds the shortest path from start to the nearest goal. The estimate
     * of a vertex is the smallest of heuristic(vertex, goal) over the goals
     * that are in the graph, so the heuristic is called once for each entry
     * of the goal list that names a vertex, at each vertex the search
     * estimates. A goal listed twice is estimated twice. The smallest of several
     * consistent heuristics is consistent, which is what the search needs
     * for a shortest path. With many goals the calls may cost more than the
     * expansions they save: Dijkstra::SearchMultiGoal calls no heuristic.
     *
     * @tparam VertexIdentifier Type used to identify vertices
     * @tparam HeuristicFunc Heuristic function type
     * @param graph Pointer to the graph
     * @param context Search context (will be reset)
     * @param start Starting vertex identifier
     * @param goals Vector of goal vertex identifiers
     * @param heuristic Function estimating the cost from a state to one goal
     * @param comp Comparator of costs
     * @return MultiGoalResult with path to nearest goal
     * @throws InvalidArgumentError if the graph pointer is null, and in the
     *         cases the comment of the class names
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

        // The strategy estimates from the goals, so it is given them
        AStarStrategy<State, Transition, StateIndexer, HeuristicFunc,
                      typename std::decay<TransitionComparator>::type>
            strategy(std::move(heuristic), comp, &goal_iters,
                     graph->vertex_end());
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
    static PathResult<State, Transition> SearchWithResult(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchWithResult(&graph, context, start, goal,
                                std::move(heuristic), comp);
    }

    template<typename State, typename Transition, typename StateIndexer,
             typename VertexIdentifier, typename HeuristicFunc,
             typename TransitionComparator = std::less<Transition>>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<State, Transition, StateIndexer>& graph,
        SearchContext<State, Transition, StateIndexer>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const SearchLimits& limits,
        const TransitionComparator& comp = TransitionComparator{}) {
        return SearchWithLimits(&graph, context, start, goal,
                                std::move(heuristic), limits, comp);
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

#endif  // XMOTION_GRAPH_SEARCH_ASTAR_HPP
