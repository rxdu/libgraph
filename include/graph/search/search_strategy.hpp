/*
 * search_strategy.hpp
 *
 * Created on: Aug 2025
 * Description: Template-based search strategy interface for unified algorithm framework
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_SEARCH_SEARCH_STRATEGY_HPP
#define XMOTION_GRAPH_SEARCH_SEARCH_STRATEGY_HPP

#include <cstdint>
#include <functional>
#include <string>
#include <type_traits>

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/impl/cost_checks.hpp"
#include "graph/search/search_context.hpp"

namespace xmotion {

/**
 * @brief Abstract strategy interface for search algorithms
 * 
 * This class defines the interface that concrete search strategies must implement
 * to work with the unified SearchAlgorithm template. It uses CRTP (Curiously 
 * Recurring Template Pattern) to avoid virtual function overhead.
 *
 * A strategy keeps in a vertex's g cost the cost of the path from the start
 * to that vertex through the vertex's current parent: zero for the start,
 * and the parent's g cost plus the edge cost when RelaxVertex returns true.
 * A strategy that orders the open list by something other than path cost
 * keeps that key elsewhere, such as the f cost, and returns it from
 * GetPriority. See docs/adr/0009.
 *
 * The total cost SearchAlgorithm reports does not come from the g cost: it
 * is summed from the edges of the returned path. See docs/adr/0010.
 *
 * A strategy decides which edges a search relaxes, by the result of
 * RelaxVertex(), and where a search for one goal ends, by IsGoalReached().
 * A search with a strategy that decides otherwise than those of Dijkstra and
 * A* can end at a vertex that is not the goal, and can miss a goal that a
 * path leads to.
 *
 * The functions of a strategy write the costs of a vertex, and attributes of
 * a vertex or of the context under names of their own. The parent, the
 * checked mark, the open-list mark and OpenListSlot() of a vertex are the
 * search's own, and so are the start, the kind and the count of expansions
 * in the context. A function of a strategy may read them. InitializeVertex()
 * may set the marks of the start to false and clear its parent, as those of
 * Dijkstra and A* do: the start has these values already. What
 * SearchAlgorithm, its results and the docs say of a path, of an expansion
 * and of a goal holds for a strategy that changes nothing else of these.
 * With one that does, a search may expand a vertex again, also without an
 * end, return a path that does not begin at the start, or throw
 * DataCorruptionError.
 *
 * @tparam Derived The concrete strategy implementation
 * @tparam State The state type used in the graph
 * @tparam Transition The transition/cost type used in edges
 * @tparam StateIndexer The indexer functor for state types
 * @tparam TransitionComparator Comparator for transition/cost types (defaults to std::less<Transition>)
 */
template<typename Derived, typename State, typename Transition, typename StateIndexer,
         typename TransitionComparator = std::less<Transition>>
class SearchStrategy {
public:
    using GraphType = Graph<State, Transition, StateIndexer>;
    using vertex_iterator = typename GraphType::const_vertex_iterator;
    using SearchContextType = SearchContext<State, Transition, StateIndexer>;
    using SearchInfo = typename SearchContextType::SearchVertexInfo;
    using CostComparator = TransitionComparator;

protected:
    /// Says which of two costs is the smaller. A search needs it to be a
    /// strict weak ordering under which the cost of every path is smaller
    /// than CostTraits<Transition>::infinity(), under which adding an edge
    /// cost never gives a smaller cost, and under which addition keeps the
    /// order: if a is not larger than b, a + c is not larger than b + c.
    /// Without the last two a search can return a path that is not the
    /// cheapest. docs/guides/advanced_features.md, "Custom Comparators",
    /// has examples, and what A* needs beside them.
    ///
    /// A path whose cost is infinity() itself reads as "not reached", so
    /// the search does not find it; for an arithmetic cost type Dijkstra
    /// and A* throw before a path cost gets there, see ExtendedPathCost().
    /// With a comparator that reverses the order, such as std::greater, no
    /// vertex could be reached: Dijkstra and A* refuse it, see
    /// RequireInfinityComesLast().
    TransitionComparator cost_comparator_;

public:
    // Constructor to initialize the comparator
    SearchStrategy() : cost_comparator_() {}
    explicit SearchStrategy(const TransitionComparator& comp) : cost_comparator_(comp) {}
    
    // Access to the cost comparator
    const TransitionComparator& GetComparator() const noexcept { return cost_comparator_; }
    
    /**
     * @brief Calculate priority for vertex in open list
     * @param info Search information for the vertex
     * @return Priority value (lower values have higher priority in min-heap)
     *
     * Not noexcept: it returns a Transition by value, and the copy of a
     * caller's cost type may throw.
     */
    inline Transition GetPriority(const SearchInfo& info) const {
        return static_cast<const Derived*>(this)->GetPriorityImpl(info);
    }
    
    /**
     * @brief Set the costs of the start vertex. The search calls it once,
     * for the start; the other vertices get their costs from RelaxVertex().
     * @param info Search information to initialize
     * @param vertex The start vertex
     * @param goal_vertex The goal vertex (for heuristic calculation). It is
     *        vertex_end(), which must not be dereferenced, in a search of
     *        SearchMultiGoal() and where the caller of the search gave
     *        vertex_end() as the goal.
     * @param context The search context (for accessing context-level attributes)
     */
    inline void InitializeVertex(SearchInfo& info, vertex_iterator vertex,
                                vertex_iterator goal_vertex,
                                SearchContextType& context) const {
        static_cast<const Derived*>(this)->InitializeVertexImpl(info, vertex, goal_vertex, context);
    }
    
    /**
     * @brief Process vertex when it's expanded from open list (optional
     *        hook). Called for the vertex the search ends at too.
     * @param info Search information for current vertex, already marked as
     *        checked
     * @param vertex The vertex being processed
     */
    inline void ProcessVertex(SearchInfo& info, vertex_iterator vertex) const {
        static_cast<const Derived*>(this)->ProcessVertexImpl(info, vertex);
    }
    
    /**
     * @brief Check if search should terminate at this vertex
     * @param current Current vertex being examined
     * @param goal Goal vertex. It is vertex_end(), which must not be
     *        dereferenced, where the caller of the search gave that as the
     *        goal. SearchMultiGoal() does not call this function.
     * @return True if goal is reached
     */
    inline bool IsGoalReached(vertex_iterator current, vertex_iterator goal) const {
        return static_cast<const Derived*>(this)->IsGoalReachedImpl(current, goal);
    }
    
    /**
     * @brief Update vertex costs during edge relaxation
     * @param current_info Search info for current vertex
     * @param successor_info Search info for successor vertex
     * @param successor_vertex The successor vertex iterator
     * @param goal_vertex The goal vertex (for heuristic calculation). It is
     *        vertex_end(), which must not be dereferenced, in a search of
     *        SearchMultiGoal() and where the caller of the search gave
     *        vertex_end() as the goal.
     * @param edge_cost Cost of the edge from current to successor
     * @param context The search context (for accessing context-level attributes)
     * @return True if successor was relaxed (costs improved)
     */
    inline bool RelaxVertex(SearchInfo& current_info, SearchInfo& successor_info,
                           vertex_iterator successor_vertex, vertex_iterator goal_vertex,
                           const Transition& edge_cost,
                           SearchContextType& context) const {
        return static_cast<const Derived*>(this)->RelaxVertexImpl(
            current_info, successor_info, successor_vertex, goal_vertex, edge_cost, context);
    }

    /**
     * @brief Whether the strategy can search over an edge of this cost
     *        (optional hook)
     *
     * SearchAlgorithm asks for every edge it looks at, and throws
     * InvalidArgumentError for an edge the strategy does not accept. It
     * looks at the edges out of each vertex it expands, also at an edge to a
     * vertex it has finished with. It looks at none out of the vertex it
     * ends at, and at none that it has not come to when a timeout stops it.
     * The default accepts every cost.
     */
    inline bool AcceptsEdgeCost(const Transition& edge_cost) const {
        return static_cast<const Derived*>(this)->AcceptsEdgeCostImpl(edge_cost);
    }

protected:
    // Default implementations for optional methods
    void ProcessVertexImpl(SearchInfo& /*info*/, vertex_iterator /*vertex*/) const {
        // Default: no special processing
    }
    
    bool IsGoalReachedImpl(vertex_iterator current, vertex_iterator goal) const noexcept {
        return current == goal;
    }

    bool AcceptsEdgeCostImpl(const Transition& /*edge_cost*/) const noexcept {
        return true;
    }

    /// The cost of a path that `edge_cost` extends to the vertex
    /// `successor_id`: `path_cost + edge_cost`. `path_cost` must not be
    /// negative. Dijkstra and A* form every path cost here.
    /// @throws InvalidArgumentError for an arithmetic cost type, if the sum
    ///         would reach or pass CostTraits<Transition>::infinity(). That
    ///         value stands for a vertex not reached, so no path may cost as
    ///         much. A floating-point sum past the largest finite value of
    ///         the type is refused as well. A cost type that is not
    ///         arithmetic is not checked.
    ///
    /// `path_cost` is not const, so that an operator+ that is a member
    /// function without const can add to it.
    static Transition ExtendedPathCost(Transition& path_cost,
                                       const Transition& edge_cost,
                                       int64_t successor_id) {
        if (ReachesInfinity(path_cost, edge_cost,
                            typename cost_checks::IsCheckedNumber<
                                Transition>::type())) {
            throw InvalidArgumentError(
                "the cost of a path to vertex " + std::to_string(successor_id) +
                " does not fit the cost type: the sum of its edge costs "
                "would reach or pass CostTraits<Cost>::infinity(), which "
                "stands for a vertex not reached");
        }
        return path_cost + edge_cost;
    }

private:
    /// A template, so that an explicit instantiation of this class for a
    /// cost type that is not arithmetic does not compile it.
    template <typename Cost>
    static bool ReachesInfinity(const Cost& path_cost, const Cost& edge_cost,
                                std::true_type /*arithmetic*/) {
        // The type is named, since infinity() may return another number
        return cost_checks::SumReaches<Cost>(path_cost, edge_cost,
                                             CostTraits<Cost>::infinity());
    }

    /// infinity() of a cost type that is not arithmetic is not asked for:
    /// to make one may cost as much as to copy a cost.
    static bool ReachesInfinity(const Transition& /*path_cost*/,
                                const Transition& /*edge_cost*/,
                                std::false_type /*arithmetic*/) noexcept {
        return false;
    }

protected:

    /// For a strategy to call when it initialises the start of a search.
    /// An unreached vertex holds CostTraits<Transition>::infinity(), and a
    /// vertex is reached by a cost the comparator calls smaller. If the
    /// comparator calls infinity() smaller than the cost of the empty path,
    /// it has the order reversed and the search would report "no path".
    /// @throws InvalidArgumentError for such a comparator
    void RequireInfinityComesLast() const {
        // Both have names, as the costs of every other comparison have: a
        // comparator may take its costs by a deduced reference. infinity is
        // a copy and not a reference: infinity() may return an object that
        // converts to a reference into itself, and that object is gone at
        // the end of the statement.
        const Transition infinity = CostTraits<Transition>::infinity();
        const Transition no_cost{};
        if (cost_comparator_(infinity, no_cost)) {
            throw InvalidArgumentError(
                "the comparator of costs orders CostTraits<Cost>::infinity() "
                "before the cost of an empty path, so no vertex could be "
                "reached; a search needs a comparator under which every path "
                "cost is smaller than infinity()");
        }
    }
};

} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_SEARCH_STRATEGY_HPP
