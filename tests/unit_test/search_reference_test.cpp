/*
 * search_reference_test.cpp
 *
 * Checks every search entry point against reference results on families of
 * generated graphs. The reference (tests/support/reference_graph.hpp) shares
 * no code with the library.
 *
 * Per graph, from vertex 0 to every vertex:
 * - Dijkstra and A*: the path is a walk over existing edges whose cost to
 *   each vertex on it equals the reference shortest distance
 * - A* under three heuristics: zero, half the remaining distance, and the
 *   exact remaining distance (the largest admissible heuristic)
 * - Dijkstra::SearchMultiGoal and AStar::SearchMultiGoal: the path costs what
 *   the nearest goal costs in the reference, and goal_index is the position
 *   of the goal reached in the list the caller gave, with and without an id
 *   in that list that names no vertex
 * - BFS: the path has the reference hop count, and the search expands the
 *   reference number of vertices
 * - DFS: the path is the one a recursive depth-first search returns when it
 *   takes a vertex's edges in the order they were added
 * - SearchAlgorithm with DijkstraStrategy and with AStarStrategy, through
 *   SearchWithResult, SearchWithLimits and SearchMultiGoal: total_cost is the
 *   cost of the path returned, each vertex on the path holds the cost of the
 *   path to it, and a result without a path reports a cost of zero. A* runs
 *   here with a heuristic that is not consistent, so the path it returns
 *   need not be the cheapest one
 * - the same three entry points with a strategy that keeps no path cost in
 *   the g cost: total_cost is still the cost of the path returned
 * - BFS and DFS: no cost is left on a vertex of the path, and
 *   SearchContext::ReconstructPath gives the cost of the path
 * - BFS and DFS through SearchWithResult, SearchWithLimits and
 *   SearchMultiGoal: the path, its cost and the number of expansions are
 *   those of the reference traversal. A limit one below, at and one above
 *   the expansions the search needs stops it exactly when it is below. Of
 *   several goals the search reaches the one the reference reaches first,
 *   and reports its position in the list the caller gave
 * - BFS::IsReachable and DFS::IsReachable: whether the reference distance is
 *   finite
 * - the same searches again through one SearchContext that is never replaced
 * - Dijkstra::SearchAll: the distance it leaves for every vertex
 * - DFS::TraverseAll: the parent it leaves for every vertex
 * - BFS::TraverseAll, through a context another search has used: the vertices
 *   it marks, and a parent one hop nearer the start for each
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <map>
#include <ostream>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"

#include "support/reference_graph.hpp"
#include "support/test_seed.hpp"

using namespace xmotion;
using xmotion::test_support::ReferenceGraph;

namespace {

struct RefNode {
    int64_t id;
};

using Indexer = DefaultIndexer<RefNode>;
using GraphType = Graph<RefNode, double, Indexer>;
using ContextType = SearchContext<RefNode, double, Indexer>;
using DijkstraStrategyType = DijkstraStrategy<RefNode, double, Indexer>;
using DijkstraAlgorithm =
    SearchAlgorithm<DijkstraStrategyType, RefNode, double, Indexer>;

std::vector<int64_t> Ids(const Path<RefNode>& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node.id);
    return ids;
}

double ZeroHeuristic(RefNode, RefNode) { return 0.0; }

// Neither admissible nor consistent, and not zero at the goal: A* may return
// a path that is not the cheapest, and the goal's f cost is not its g cost.
double UnevenHeuristic(RefNode from, RefNode) {
    return 40.0 * static_cast<double>((from.id * 7919) % 13);
}

// A strategy that keeps no path cost: a vertex's g cost is the number of
// edges from the start, and the search expands the vertex with the fewest. With `break_parent` set, it
// also replaces the parent of vertex 2 by vertex 3 when it expands vertex 2.
class DepthStrategy
    : public SearchStrategy<DepthStrategy, RefNode, double, Indexer> {
public:
    using Base = SearchStrategy<DepthStrategy, RefNode, double, Indexer>;
    using SearchInfo = Base::SearchInfo;
    using vertex_iterator = Base::vertex_iterator;

    explicit DepthStrategy(bool break_parent = false)
        : break_parent_(break_parent) {}

    double GetPriorityImpl(const SearchInfo& info) const noexcept {
        return info.GetGCost<double>();
    }

    void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                              vertex_iterator, Base::SearchContextType&) const {
        info.SetGCost(0.0);
        info.ClearParent();
    }

    bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                         vertex_iterator, vertex_iterator, const double&,
                         Base::SearchContextType&) const {
        if (successor.GetInOpenList()) return false;
        successor.SetGCost(current.GetGCost<double>() + 1.0);
        return true;
    }

    void ProcessVertexImpl(SearchInfo& info, vertex_iterator vertex) const {
        if (break_parent_ && vertex->vertex_id == 2) info.SetParent(3);
    }

    using Base::IsGoalReachedImpl;

private:
    bool break_parent_;
};

// Collects mismatches so that one broken search does not print thousands of
// lines; the test reports a count per kind and the first of each kind.
class Mismatches {
public:
    void Add(const std::string& kind, int graph_index, int64_t goal, double got,
             double want) {
        ++total_;
        if (++counts_[kind] > 1) return;
        std::ostringstream first;
        first << "graph " << graph_index << ", goal " << goal << ": got " << got
              << ", want " << want;
        first_[kind] = first.str();
    }
    int total() const { return total_; }
    std::string Summary() const {
        std::ostringstream out;
        for (const auto& entry : counts_) {
            out << "\n  " << entry.first << ": " << entry.second
                << " (first: " << first_.at(entry.first) << ")";
        }
        return out.str();
    }

private:
    int total_ = 0;
    std::map<std::string, int> counts_;
    std::map<std::string, std::string> first_;
};

// One generated graph: the plain data, and the library graph built from it.
struct Case {
    int index = 0;
    ReferenceGraph reference;
    std::map<std::pair<int64_t, int64_t>, double> costs;
    GraphType graph;

    void Build() {
        costs = reference.CostMap();
        for (int i = 0; i < reference.vertex_count; ++i) {
            graph.AddVertex(RefNode{i});
        }
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(RefNode{arc.src}, RefNode{arc.dst}, arc.cost);
        }
    }
};

// Checks the searches from vertex 0 to `goal` against the reference.
class GoalChecker {
public:
    GoalChecker(const Case& c, Mismatches& mismatches, int& searches)
        : case_(c),
          mismatches_(mismatches),
          searches_(searches),
          shortest_(test_support::ShortestDistances(c.reference, kStart)),
          hops_(test_support::ShortestDistances(c.reference.WithUnitCosts(),
                                                kStart)),
          depth_first_(test_support::DepthFirstTreeFrom(c.reference, kStart)),
          breadth_first_order_(
              test_support::BreadthFirstOrder(c.reference, kStart)),
          breadth_first_position_(Positions(breadth_first_order_)),
          depth_first_position_(Positions(depth_first_.order)) {}

    void Check(int64_t goal, ContextType& reused) {
        goal_ = goal;
        const bool reachable = shortest_[goal] != test_support::Unreachable();
        const auto to_goal =
            test_support::ShortestDistances(case_.reference, goal, true);

        // Dijkstra
        {
            ContextType context;
            ExpectShortest("Dijkstra::Search",
                           Dijkstra::Search(&case_.graph, context, kStart, goal));
            ExpectExpansionsWithinVertexCount("Dijkstra::Search", context);
            ExpectNoOpenListSlots("Dijkstra::Search", context);
        }

        // A* with no heuristic
        {
            ContextType context;
            ExpectShortest("AStar::Search, zero heuristic",
                           AStar::Search(&case_.graph, context, kStart, goal,
                                         ZeroHeuristic));
            ExpectNoOpenListSlots("AStar::Search, zero heuristic", context);
        }

        // A* with consistent heuristics. A vertex that cannot reach the goal
        // has an infinite remaining distance, so these run only when every
        // vertex the search can meet has a finite one.
        if (reachable && AllFinite(to_goal)) {
            auto half = [&to_goal](RefNode from, RefNode) {
                return 0.5 * to_goal[from.id];
            };
            auto exact = [&to_goal](RefNode from, RefNode) {
                return to_goal[from.id];
            };
            {
                ContextType context;
                ExpectShortest("AStar::Search, half the remaining distance",
                               AStar::Search(&case_.graph, context, kStart, goal,
                                             half));
                ExpectExpansionsWithinVertexCount("AStar::Search, half", context);
            }
            {
                ContextType context;
                ExpectShortest("AStar::Search, exact remaining distance",
                               AStar::Search(&case_.graph, context, kStart, goal,
                                             exact));
                ExpectExpansionsWithinVertexCount("AStar::Search, exact", context);
            }
        }

        // SearchWithLimits with a limit that never binds
        {
            ContextType context;
            DijkstraStrategyType strategy;
            auto result = DijkstraAlgorithm::SearchWithLimits(
                &case_.graph, context, case_.graph.FindVertex(kStart),
                case_.graph.FindVertex(goal), strategy,
                SearchLimits::MaxExpansions(1000000));
            ExpectShortest("SearchWithLimits", result.path);
            if (result.found != reachable) {
                Add("SearchWithLimits found flag", result.found, reachable);
            }
            if (reachable && result.total_cost != shortest_[goal]) {
                Add("SearchWithLimits total_cost", result.total_cost,
                    shortest_[goal]);
            }
            if (result.nodes_expanded >
                static_cast<size_t>(case_.reference.vertex_count)) {
                Add("SearchWithLimits expansions above the vertex count",
                    static_cast<double>(result.nodes_expanded),
                    case_.reference.vertex_count);
            }
        }

        // The result and limit searches of Dijkstra and AStar, by pointer
        // and by reference. Each must return what SearchAlgorithm returns
        // for the same strategy and limits.
        {
            DijkstraStrategyType dijkstra;
            const auto astar =
                MakeAStarStrategy<RefNode, double, Indexer>(ZeroHeuristic);
            using AStarAlgorithm =
                SearchAlgorithm<decltype(astar), RefNode, double, Indexer>;
            const auto start_it = case_.graph.FindVertex(kStart);
            const auto goal_it = case_.graph.FindVertex(goal);
            ContextType context;
            ContextType other;

            ExpectSameResult(
                "Dijkstra::SearchWithResult",
                Dijkstra::SearchWithResult(&case_.graph, context, kStart, goal),
                DijkstraAlgorithm::SearchWithResult(&case_.graph, other,
                                                    start_it, goal_it, dijkstra),
                reachable);
            ExpectSameResult(
                "Dijkstra::SearchWithResult, by reference",
                Dijkstra::SearchWithResult(case_.graph, context, kStart, goal),
                DijkstraAlgorithm::SearchWithResult(&case_.graph, other,
                                                    start_it, goal_it, dijkstra),
                reachable);
            ExpectSameResult(
                "AStar::SearchWithResult",
                AStar::SearchWithResult(&case_.graph, context, kStart, goal,
                                        ZeroHeuristic),
                AStarAlgorithm::SearchWithResult(&case_.graph, other, start_it,
                                                 goal_it, astar),
                reachable);
            ExpectSameResult(
                "AStar::SearchWithResult, by reference",
                AStar::SearchWithResult(case_.graph, context, kStart, goal,
                                        ZeroHeuristic),
                AStarAlgorithm::SearchWithResult(&case_.graph, other, start_it,
                                                 goal_it, astar),
                reachable);

            // A limit that stops most searches, and one that stops none
            for (std::size_t expansions : {std::size_t{2}, std::size_t{1000000}}) {
                const SearchLimits limits = SearchLimits::MaxExpansions(expansions);
                const bool binds = expansions == 2;
                ExpectSameResult(
                    "Dijkstra::SearchWithLimits",
                    Dijkstra::SearchWithLimits(&case_.graph, context, kStart,
                                               goal, limits),
                    DijkstraAlgorithm::SearchWithLimits(
                        &case_.graph, other, start_it, goal_it, dijkstra, limits),
                    reachable, binds);
                ExpectSameResult(
                    "Dijkstra::SearchWithLimits, by reference",
                    Dijkstra::SearchWithLimits(case_.graph, context, kStart,
                                               goal, limits),
                    DijkstraAlgorithm::SearchWithLimits(
                        &case_.graph, other, start_it, goal_it, dijkstra, limits),
                    reachable, binds);
                ExpectSameResult(
                    "AStar::SearchWithLimits",
                    AStar::SearchWithLimits(&case_.graph, context, kStart, goal,
                                            ZeroHeuristic, limits),
                    AStarAlgorithm::SearchWithLimits(
                        &case_.graph, other, start_it, goal_it, astar, limits),
                    reachable, binds);
                ExpectSameResult(
                    "AStar::SearchWithLimits, by reference",
                    AStar::SearchWithLimits(case_.graph, context, kStart, goal,
                                            ZeroHeuristic, limits),
                    AStarAlgorithm::SearchWithLimits(
                        &case_.graph, other, start_it, goal_it, astar, limits),
                    reachable, binds);
            }
        }

        // Multi-goal: the nearest of three goals, none of them the start
        ExpectNearestGoalReached(ThreeGoals());
        // An id outside the graph first, then one goal named twice
        {
            const std::vector<int64_t> goals = ThreeGoals();
            ExpectNearestGoalReached({case_.reference.vertex_count + 5, goals[0],
                                      goals[1], goals[1], goals[2]});
        }

        // Whether there is a path at all
        if (BFS::IsReachable(&case_.graph, kStart, goal) != reachable) {
            Add("BFS::IsReachable", !reachable, reachable);
        }
        if (DFS::IsReachable(&case_.graph, kStart, goal) != reachable) {
            Add("DFS::IsReachable", !reachable, reachable);
        }

        // BFS and DFS
        {
            ContextType context;
            const auto path = BFS::Search(&case_.graph, context, kStart, goal);
            ExpectFewestHops("BFS::Search", path);
            ExpectNoCostsLeft("BFS::Search", context, path, goal);
            const std::size_t want = test_support::BreadthFirstExpansions(
                case_.reference, kStart, goal);
            if (context.GetNodesExpanded() != want) {
                Add("BFS::Search: vertices expanded",
                    static_cast<double>(context.GetNodesExpanded()),
                    static_cast<double>(want));
            }
        }
        {
            ContextType context;
            const auto path = DFS::Search(&case_.graph, context, kStart, goal);
            ExpectDepthFirstPath("DFS::Search", depth_first_, path);
            ExpectNoCostsLeft("DFS::Search", context, path, goal);
        }
        ExpectCostOfReturnedPath("DijkstraStrategy", DijkstraStrategyType());
        ExpectCostOfReturnedPath(
            "AStarStrategy, uneven heuristic",
            MakeAStarStrategy<RefNode, double, Indexer>(UnevenHeuristic));
        ExpectCostOfReturnedPath("a strategy that keeps no path cost",
                                 DepthStrategy(), kNoPathCostInGCost);
        ExpectResultSearches<BFS>("BFS", Order::kBreadthFirst, reused);
        ExpectResultSearches<DFS>("DFS", Order::kDepthFirst, reused);

        // The same context for every algorithm and every goal of this graph
        ExpectShortest("Dijkstra::Search, reused context",
                       Dijkstra::Search(&case_.graph, reused, kStart, goal));
        ExpectNoOpenListSlots("Dijkstra::Search, reused context", reused);
        ExpectFewestHops("BFS::Search, reused context",
                         BFS::Search(&case_.graph, reused, kStart, goal));
        ExpectShortest("AStar::Search, reused context",
                       AStar::Search(&case_.graph, reused, kStart, goal,
                                     ZeroHeuristic));
        ExpectNoOpenListSlots("AStar::Search, reused context", reused);
        ExpectDepthFirstPath("DFS::Search, reused context", depth_first_,
                             DFS::Search(&case_.graph, reused, kStart, goal));
    }

private:
    static const int64_t kStart = 0;

    static bool AllFinite(const std::vector<double>& values) {
        for (double v : values) {
            if (v == test_support::Unreachable()) return false;
        }
        return true;
    }

    void Add(const std::string& kind, double got, double want) {
        mismatches_.Add(kind, case_.index, goal_, got, want);
    }

    // Three goals derived from the current one, none of them the start.
    std::vector<int64_t> ThreeGoals() const {
        const int n = case_.reference.vertex_count;
        return {1 + goal_ % (n - 1), 1 + (goal_ * 7 + 3) % (n - 1),
                1 + (goal_ * 13 + 5) % (n - 1)};
    }

    // A search's open list keeps a vertex's slot number in its search info.
    // A search that has returned has no open list, so no vertex has one:
    // neither a vertex the search expanded, nor one that was still waiting
    // when the search stopped at its goal or at a limit.
    void ExpectNoOpenListSlots(const std::string& entry,
                               const ContextType& context) {
        for (int64_t id = 0; id < case_.reference.vertex_count; ++id) {
            if (!context.HasSearchInfo(id)) continue;
            const std::size_t slot = *context.GetSearchInfo(id).OpenListSlot();
            if (slot != 0) {
                Add(entry + ": a vertex keeps an open-list slot number",
                    static_cast<double>(slot), 0);
                return;
            }
        }
    }

    // BFS and DFS read no edge cost. They leave no cost on a vertex of the
    // path they return, and SearchContext::ReconstructPath gives the cost of
    // that path.
    void ExpectNoCostsLeft(const std::string& entry, const ContextType& context,
                           const Path<RefNode>& path, int64_t reached) {
        const auto ids = Ids(path);
        if (ids.empty()) return;
        const double unset = CostTraits<double>::infinity();
        for (int64_t id : ids) {
            const auto& info = context.GetSearchInfo(id);
            if (info.GetGCost<double>() != unset ||
                info.GetHCost<double>() != unset ||
                info.GetFCost<double>() != unset) {
                Add(entry + ": a cost is left on a vertex of the path",
                    info.GetGCost<double>(), unset);
                return;
            }
        }
        double cost = -1.0;
        const auto again =
            Ids(context.ReconstructPath<RefNode>(&case_.graph, reached, cost));
        if (again != ids) {
            Add(entry + ": ReconstructPath with a cost returns another path",
                static_cast<double>(again.size()),
                static_cast<double>(ids.size()));
            return;
        }
        const double walked =
            test_support::WalkedCost(ids, case_.costs, kStart, reached);
        if (cost != walked) {
            Add(entry + ": cost of the path from ReconstructPath", cost, walked);
        }
    }

    // Whether the strategy under test keeps the path cost in the g cost
    static const bool kPathCostInGCost = true;
    static const bool kNoPathCostInGCost = false;

    // A result that carries a path reports the cost of that path, summed
    // here from the reference's arc costs. With `g_cost_is_path_cost`, the
    // context also holds for each vertex on the path the cost of the path to
    // it. A result without a path reports a cost of zero.
    template <typename Result>
    void ExpectCostOfPath(const std::string& entry, const Result& result,
                          const ContextType& context, bool expect_found,
                          int64_t reached, bool g_cost_is_path_cost) {
        ++searches_;
        ExpectNoOpenListSlots(entry, context);
        if (result.found != expect_found) {
            Add(entry + ": found flag", result.found, expect_found);
            return;
        }
        if (!result.found) {
            if (result.total_cost != 0.0) {
                Add(entry + ": a result without a path reports a cost",
                    result.total_cost, 0);
            }
            return;
        }
        const auto ids = Ids(result.path);
        const double cost =
            test_support::WalkedCost(ids, case_.costs, kStart, reached);
        if (cost < 0.0) {
            Add(entry + ": not a walk from start to goal", cost, 0);
            return;
        }
        if (result.total_cost != cost) {
            Add(entry + ": total_cost is not the cost of the path returned",
                result.total_cost, cost);
        }
        if (!g_cost_is_path_cost) return;
        double so_far = 0.0;
        for (std::size_t i = 0; i < ids.size(); ++i) {
            if (i > 0) {
                so_far += case_.costs.at(std::make_pair(ids[i - 1], ids[i]));
            }
            const double held =
                context.GetSearchInfo(ids[i]).template GetGCost<double>();
            if (held != so_far) {
                Add(entry + ": g cost of a vertex on the path", held, so_far);
                return;
            }
        }
    }

    // Every entry point of SearchAlgorithm that reports a cost, run with
    // `strategy`.
    template <typename Strategy>
    void ExpectCostOfReturnedPath(const std::string& name,
                                  const Strategy& strategy,
                                  bool g_cost_is_path_cost = kPathCostInGCost) {
        using Algorithm = SearchAlgorithm<Strategy, RefNode, double, Indexer>;
        const auto start = case_.graph.FindVertex(kStart);
        const auto goal = case_.graph.FindVertex(goal_);
        const bool reachable = shortest_[goal_] != test_support::Unreachable();
        {
            ContextType context;
            const auto result = Algorithm::SearchWithResult(
                &case_.graph, context, start, goal, strategy);
            ExpectCostOfPath(name + ", SearchWithResult", result, context,
                             reachable, goal_,
                             g_cost_is_path_cost);
        }
        {
            ContextType context;
            const auto result = Algorithm::SearchWithLimits(
                &case_.graph, context, start, goal, strategy,
                SearchLimits::MaxExpansions(1000000));
            ExpectCostOfPath(name + ", SearchWithLimits", result, context,
                             reachable, goal_,
                             g_cost_is_path_cost);
        }
        {
            // One expansion: the search stops after it has expanded the
            // start, when it may have reached the goal but not expanded it.
            ContextType context;
            const auto result = Algorithm::SearchWithLimits(
                &case_.graph, context, start, goal, strategy,
                SearchLimits::MaxExpansions(1));
            ExpectCostOfPath(name + ", SearchWithLimits, one expansion", result,
                             context, goal_ == kStart, goal_,
                             g_cost_is_path_cost);
        }
        {
            bool any_reachable = false;
            std::vector<GraphType::const_vertex_iterator> goals;
            for (int64_t candidate : ThreeGoals()) {
                goals.push_back(case_.graph.FindVertex(candidate));
                if (shortest_[candidate] != test_support::Unreachable()) {
                    any_reachable = true;
                }
            }
            ContextType context;
            const auto result = Algorithm::SearchMultiGoal(
                &case_.graph, context, start, goals, strategy);
            ExpectCostOfPath(name + ", SearchMultiGoal", result, context,
                             any_reachable, result.goal_vertex_id,
                             g_cost_is_path_cost);
        }
    }

    // SearchMultiGoal of Dijkstra and of A*: the path costs what the nearest
    // of `goals` costs in the reference, and goal_index is the first place
    // in `goals` that names the goal reached. Ids outside the graph name no
    // vertex and keep their place in the list.
    void ExpectNearestGoalReached(const std::vector<int64_t>& goals) {
        double nearest = test_support::Unreachable();
        for (int64_t candidate : goals) {
            if (candidate >= case_.reference.vertex_count) continue;
            if (shortest_[candidate] < nearest) nearest = shortest_[candidate];
        }
        {
            ContextType context;
            ExpectNearestGoal(
                "Dijkstra::SearchMultiGoal", goals, nearest,
                Dijkstra::SearchMultiGoal(&case_.graph, context, kStart, goals));
        }
        {
            ContextType context;
            ExpectNearestGoal("AStar::SearchMultiGoal", goals, nearest,
                              AStar::SearchMultiGoal(&case_.graph, context,
                                                     kStart, goals,
                                                     ZeroHeuristic));
        }
    }

    void ExpectNearestGoal(const std::string& entry,
                           const std::vector<int64_t>& goals, double nearest,
                           const MultiGoalResult<RefNode, double>& result) {
        ++searches_;
        const bool expect_found = nearest != test_support::Unreachable();
        if (result.found != expect_found) {
            Add(entry + ": found flag", result.found, expect_found);
            return;
        }
        if (!result.found) return;
        const double cost = test_support::WalkedCost(
            Ids(result.path), case_.costs, kStart, result.goal_vertex_id);
        if (cost != nearest || result.total_cost != nearest) {
            Add(entry + ": path cost", result.total_cost, nearest);
        }
        std::size_t index = 0;
        while (index < goals.size() && goals[index] != result.goal_vertex_id) {
            ++index;
        }
        if (result.goal_index != index) {
            Add(entry + ": goal_index", static_cast<double>(result.goal_index),
                static_cast<double>(index));
        }
    }

    // The order in which a traversal reaches vertices
    enum class Order { kBreadthFirst, kDepthFirst };

    // position[v] is the place of v in `order`, or -1 if v is not in it
    std::vector<int64_t> Positions(const std::vector<int64_t>& order) const {
        std::vector<int64_t> position(case_.reference.vertex_count, -1);
        for (std::size_t i = 0; i < order.size(); ++i) {
            position[order[i]] = static_cast<int64_t>(i);
        }
        return position;
    }

    // The expansions a traversal counts on its way to `goal`, or in all if
    // it cannot reach `goal`. BFS counts the vertices it takes from its
    // queue and the goal; DFS counts the vertices it reaches.
    std::size_t ExpansionsTo(Order order, int64_t goal) const {
        if (order == Order::kBreadthFirst) {
            return test_support::BreadthFirstExpansions(case_.reference, kStart,
                                                        goal);
        }
        const int64_t position = depth_first_position_[goal];
        return position < 0 ? depth_first_.order.size()
                            : static_cast<std::size_t>(position) + 1;
    }

    // The path of a traversal that stopped at `reached`: for DFS the tree
    // path of the reference, for BFS a walk with the fewest edges.
    void ExpectTraversalPath(const std::string& entry, Order order,
                             const Path<RefNode>& path, int64_t reached) {
        const auto ids = Ids(path);
        if (order == Order::kDepthFirst) {
            const auto want = depth_first_.PathTo(reached);
            if (ids != want) {
                Add(entry + ": not the depth-first path (vertices on the path)",
                    static_cast<double>(ids.size()),
                    static_cast<double>(want.size()));
            }
            return;
        }
        if (test_support::WalkedCost(ids, case_.costs, kStart, reached) < 0.0) {
            Add(entry + ": not a walk from start to goal", -1, hops_[reached]);
            return;
        }
        const double hops = static_cast<double>(ids.size()) - 1.0;
        if (hops != hops_[reached]) {
            Add(entry + ": hop count", hops, hops_[reached]);
        }
    }

    // A result of BFS or DFS: whether it found a path, the expansions it
    // reports, and for a path its vertices, its cost and that the search
    // left no cost on them.
    template <typename Result>
    void ExpectTraversalResult(const std::string& entry, Order order,
                               const Result& result, const ContextType& context,
                               bool expect_found, std::size_t expect_expanded,
                               int64_t reached) {
        ExpectCostOfPath(entry, result, context, expect_found, reached,
                         kNoPathCostInGCost);
        if (result.nodes_expanded != expect_expanded) {
            Add(entry + ": nodes_expanded",
                static_cast<double>(result.nodes_expanded),
                static_cast<double>(expect_expanded));
        }
        if (result.nodes_expanded != context.GetNodesExpanded()) {
            Add(entry + ": nodes_expanded is not the count of the context",
                static_cast<double>(result.nodes_expanded),
                static_cast<double>(context.GetNodesExpanded()));
        }
        if (result.found != expect_found || !result.found) return;
        ExpectTraversalPath(entry, order, result.path, reached);
        ExpectNoCostsLeft(entry, context, result.path, reached);
    }

    // SearchMultiGoal of BFS or DFS: the goal reached is the one of `goals`
    // the reference traversal reaches first, and goal_index is the first
    // place in `goals` that names it. Ids outside the graph name no vertex.
    template <typename Traversal>
    void ExpectFirstGoalReached(const std::string& entry, Order order,
                                const std::vector<int64_t>& goals) {
        const std::vector<int64_t>& position =
            order == Order::kBreadthFirst ? breadth_first_position_
                                          : depth_first_position_;
        int64_t reached = -1;
        std::size_t index = 0;
        for (std::size_t i = 0; i < goals.size(); ++i) {
            if (goals[i] >= case_.reference.vertex_count) continue;
            if (position[goals[i]] < 0) continue;
            if (reached < 0 || position[goals[i]] < position[reached]) {
                reached = goals[i];
                index = i;
            }
        }
        // With no goal in reach the search reaches every vertex it can
        const std::size_t expanded =
            reached < 0 ? (order == Order::kBreadthFirst
                               ? breadth_first_order_.size()
                               : depth_first_.order.size())
                        : ExpansionsTo(order, reached);

        ContextType context;
        const auto result =
            Traversal::SearchMultiGoal(&case_.graph, context, kStart, goals);
        ExpectTraversalResult(entry, order, result, context, reached >= 0,
                              expanded, reached);
        if (!result.found || reached < 0) return;
        if (result.goal_vertex_id != reached) {
            Add(entry + ": goal_vertex_id",
                static_cast<double>(result.goal_vertex_id),
                static_cast<double>(reached));
        }
        if (result.goal_index != index) {
            Add(entry + ": goal_index", static_cast<double>(result.goal_index),
                static_cast<double>(index));
        }
    }

    // The three entry points of BFS or DFS that return a result
    template <typename Traversal>
    void ExpectResultSearches(const std::string& name, Order order,
                              ContextType& reused) {
        const bool reachable = hops_[goal_] != test_support::Unreachable();
        const std::size_t need = ExpansionsTo(order, goal_);
        {
            ContextType context;
            const auto result = Traversal::SearchWithResult(&case_.graph, context,
                                                            kStart, goal_);
            ExpectTraversalResult(name + "::SearchWithResult", order, result,
                                  context, reachable, need, goal_);
            if (result.limit_reached) {
                Add(name + "::SearchWithResult: limit_reached", 1, 0);
            }
        }

        // A limit stops the search exactly when it is below the expansions
        // the search needs. A limit of 0 is not tried here: the search still
        // expands its start, which search_limits_test.cpp covers.
        struct Limit {
            std::size_t expansions;
            const char* label;
        };
        const Limit limits[] = {{need - 1, "one below the expansions needed"},
                                {need, "the expansions needed"},
                                {need + 1, "one above the expansions needed"},
                                {1, "one expansion"}};
        for (const Limit& limit : limits) {
            if (limit.expansions == 0) continue;
            const bool stopped = limit.expansions < need;
            const std::string entry =
                name + "::SearchWithLimits, " + limit.label;
            ContextType context;
            const auto result = Traversal::SearchWithLimits(
                &case_.graph, context, kStart, goal_,
                SearchLimits::MaxExpansions(limit.expansions));
            ExpectTraversalResult(entry, order, result, context,
                                  reachable && !stopped,
                                  std::min(limit.expansions, need), goal_);
            if (result.limit_reached != stopped) {
                Add(entry + ": limit_reached", result.limit_reached, stopped);
            }
        }

        const std::vector<int64_t> goals = ThreeGoals();
        ExpectFirstGoalReached<Traversal>(name + "::SearchMultiGoal", order,
                                          goals);
        // An id outside the graph first, then one goal named twice
        ExpectFirstGoalReached<Traversal>(
            name + "::SearchMultiGoal, an id outside the graph", order,
            {case_.reference.vertex_count + 5, goals[0], goals[0]});

        {
            const auto result = Traversal::SearchWithResult(&case_.graph, reused,
                                                            kStart, goal_);
            ExpectTraversalResult(name + "::SearchWithResult, reused context",
                                  order, result, reused, reachable, need, goal_);
        }
    }

    // The path is empty for an unreachable goal. Otherwise it is a walk from
    // the start to the goal, and its cost up to each vertex on it is that
    // vertex's shortest distance.
    // `got` comes from an entry point of Dijkstra or AStar and `want` from
    // SearchAlgorithm with the same strategy and limits. Unless a limit may
    // have stopped the search, the result is also that of a shortest path.
    void ExpectSameResult(const std::string& entry,
                          const PathResult<RefNode, double>& got,
                          const PathResult<RefNode, double>& want,
                          bool reachable, bool limit_may_bind = false) {
        if (Ids(got.path) != Ids(want.path)) {
            Add(entry + ": another path than SearchAlgorithm returns",
                static_cast<double>(got.path.size()),
                static_cast<double>(want.path.size()));
        }
        if (got.found != want.found) Add(entry + ": found", got.found, want.found);
        if (got.limit_reached != want.limit_reached) {
            Add(entry + ": limit_reached", got.limit_reached, want.limit_reached);
        }
        if (got.total_cost != want.total_cost) {
            Add(entry + ": total_cost", got.total_cost, want.total_cost);
        }
        if (got.nodes_expanded != want.nodes_expanded) {
            Add(entry + ": nodes_expanded",
                static_cast<double>(got.nodes_expanded),
                static_cast<double>(want.nodes_expanded));
        }
        if (limit_may_bind) {
            ++searches_;
            return;
        }
        ExpectShortest(entry, got.path);
        if (got.found != reachable) Add(entry + ": found flag", got.found, reachable);
        if (got.limit_reached) Add(entry + ": limit_reached without a limit", 1, 0);
        if (reachable && got.total_cost != shortest_[goal_]) {
            Add(entry + ": total_cost of a shortest path", got.total_cost,
                shortest_[goal_]);
        }
    }

    void ExpectShortest(const std::string& entry, const Path<RefNode>& path) {
        ++searches_;
        const auto ids = Ids(path);
        if (shortest_[goal_] == test_support::Unreachable()) {
            if (!ids.empty()) Add(entry + ": path to an unreachable goal", 0, 0);
            return;
        }
        const double cost =
            test_support::WalkedCost(ids, case_.costs, kStart, goal_);
        if (cost != shortest_[goal_]) {
            Add(entry + ": path cost", cost, shortest_[goal_]);
            return;
        }
        double so_far = 0.0;
        for (std::size_t i = 0; i + 1 < ids.size(); ++i) {
            so_far += case_.costs.at(std::make_pair(ids[i], ids[i + 1]));
            if (so_far != shortest_[ids[i + 1]]) {
                Add(entry + ": cost to a vertex on the path", so_far,
                    shortest_[ids[i + 1]]);
                return;
            }
        }
    }

    void ExpectFewestHops(const std::string& entry, const Path<RefNode>& path) {
        ++searches_;
        const auto ids = Ids(path);
        if (hops_[goal_] == test_support::Unreachable()) {
            if (!ids.empty()) Add(entry + ": path to an unreachable goal", 0, 0);
            return;
        }
        if (test_support::WalkedCost(ids, case_.costs, kStart, goal_) < 0.0) {
            Add(entry + ": not a walk from start to goal", -1, hops_[goal_]);
            return;
        }
        const double hops = static_cast<double>(ids.size()) - 1.0;
        if (hops != hops_[goal_]) Add(entry + ": hop count", hops, hops_[goal_]);
    }

    // The path is the tree path of the reference depth-first search, which
    // is empty for a goal that cannot be reached.
    void ExpectDepthFirstPath(const std::string& entry,
                              const test_support::DepthFirstTree& tree,
                              const Path<RefNode>& path) {
        ++searches_;
        const auto ids = Ids(path);
        const auto want = tree.PathTo(goal_);
        if (ids != want) {
            Add(entry + ": not the depth-first path (vertices on the path)",
                static_cast<double>(ids.size()),
                static_cast<double>(want.size()));
        }
    }

    void ExpectExpansionsWithinVertexCount(const std::string& entry,
                                           const ContextType& context) {
        if (context.GetNodesExpanded() >
            static_cast<size_t>(case_.reference.vertex_count)) {
            Add(entry + ": expansions above the vertex count",
                static_cast<double>(context.GetNodesExpanded()),
                case_.reference.vertex_count);
        }
    }

    const Case& case_;
    Mismatches& mismatches_;
    int& searches_;
    const std::vector<double> shortest_;
    const std::vector<double> hops_;
    const test_support::DepthFirstTree depth_first_;
    const std::vector<int64_t> breadth_first_order_;
    const std::vector<int64_t> breadth_first_position_;
    const std::vector<int64_t> depth_first_position_;
    int64_t goal_ = 0;
};

const int64_t GoalChecker::kStart;

// A family of generated graphs. With `drawn` set, each graph draws its own
// kind, size and costs, and the fields from `grid` to `max_cost` are unused.
struct Family {
    const char* name;
    unsigned seed;
    int graph_count;
    bool grid;      // grid: rows x cols; otherwise vertex_count and arc_count
    int size_a;     // vertex_count, or rows
    int size_b;     // arc_count, or cols
    int min_cost;
    int max_cost;
    bool drawn = false;
};

std::ostream& operator<<(std::ostream& out, const Family& family) {
    return out << family.name;
}

// A grid or a random digraph of 2 to 60 vertices, and up to 200 for one in
// eight. A digraph has from too few arcs to connect it to all there can be;
// one of more than 60 vertices has at most 8 for each vertex, which keeps
// the reference fast.
ReferenceGraph DrawnDigraph(std::mt19937& rng) {
    struct Costs {
        int min;
        int max;
    };
    const Costs ranges[] = {{1, 1}, {0, 3}, {1, 9}, {1, 1000}, {1, 1000000}};
    const Costs costs = ranges[rng() % 5];
    const bool large = rng() % 8 == 0;
    if (rng() % 4 == 0) {
        const int longest = large ? 14 : 7;
        const int rows = 1 + static_cast<int>(rng() % longest);
        const int cols = 2 + static_cast<int>(rng() % (longest - 1));
        return test_support::GridDigraph(rng, rows, cols, costs.min, costs.max);
    }
    const int vertices = large ? 61 + static_cast<int>(rng() % 140)
                               : 2 + static_cast<int>(rng() % 59);
    const int all = vertices * (vertices - 1);
    const int per_vertex[] = {1, 2, 4, 8, vertices};
    const int most = vertices * per_vertex[rng() % (large ? 4 : 5)];
    return test_support::RandomDigraph(rng, vertices, std::min(most, all),
                                       costs.min, costs.max);
}

ReferenceGraph GraphOf(const Family& family, std::mt19937& rng) {
    if (family.drawn) return DrawnDigraph(rng);
    if (family.grid) {
        return test_support::GridDigraph(rng, family.size_a, family.size_b,
                                         family.min_cost, family.max_cost);
    }
    return test_support::RandomDigraph(rng, family.size_a, family.size_b,
                                       family.min_cost, family.max_cost);
}

class SearchReferenceTest : public ::testing::TestWithParam<Family> {};

TEST_P(SearchReferenceTest, EveryEntryPointMatchesReference) {
    const Family family = GetParam();
    // consumed by the generators only
    std::mt19937 rng(test_support::TestSeed(family.seed));
    Mismatches mismatches;
    int searches = 0;

    for (int i = 0; i < family.graph_count; ++i) {
        Case c;
        c.index = i;
        c.reference = GraphOf(family, rng);
        c.Build();

        // SearchAll leaves the shortest distance to every reachable vertex
        // in the context, and expands no vertex it cannot reach.
        {
            ContextType context;
            EXPECT_TRUE(Dijkstra::SearchAll(&c.graph, context, int64_t{0}));
            ++searches;
            const auto shortest = test_support::ShortestDistances(c.reference, 0);
            for (int64_t v = 0; v < c.reference.vertex_count; ++v) {
                const bool known = context.HasSearchInfo(v);
                if (shortest[v] == test_support::Unreachable()) {
                    if (known && context.GetSearchInfo(v).GetChecked()) {
                        mismatches.Add("SearchAll expanded an unreachable vertex",
                                       i, v, 0, 0);
                    }
                    continue;
                }
                const double got =
                    known ? context.GetSearchInfo(v).GetGCost<double>() : -1.0;
                if (got != shortest[v]) {
                    mismatches.Add("SearchAll distance", i, v, got, shortest[v]);
                }
            }
        }

        // TraverseAll leaves the depth-first tree in the context: every
        // vertex it can reach is checked and has the parent it was first
        // reached from.
        {
            ContextType context;
            EXPECT_TRUE(DFS::TraverseAll(&c.graph, context, int64_t{0}));
            ++searches;
            const auto tree = test_support::DepthFirstTreeFrom(c.reference, 0);
            if (context.GetNodesExpanded() != tree.order.size()) {
                mismatches.Add("DFS::TraverseAll expansions", i, 0,
                               static_cast<double>(context.GetNodesExpanded()),
                               static_cast<double>(tree.order.size()));
            }
            for (int64_t v = 0; v < c.reference.vertex_count; ++v) {
                const bool reached = context.HasSearchInfo(v) &&
                                     context.GetSearchInfo(v).GetChecked();
                if (reached != tree.reached[v]) {
                    mismatches.Add("DFS::TraverseAll reached", i, v, reached,
                                   tree.reached[v]);
                } else if (reached && context.GetSearchInfo(v).GetParent() !=
                                          tree.parent[v]) {
                    mismatches.Add(
                        "DFS::TraverseAll parent", i, v,
                        static_cast<double>(context.GetSearchInfo(v).GetParent()),
                        static_cast<double>(tree.parent[v]));
                }
            }
        }

        // BFS::TraverseAll through a context that holds another search's
        // results: it marks exactly the vertices it can reach, counts them,
        // and gives each a parent that is one hop nearer the start.
        {
            ContextType context;
            Dijkstra::SearchAll(&c.graph, context,
                                int64_t{c.reference.vertex_count - 1});
            EXPECT_TRUE(BFS::TraverseAll(&c.graph, context, int64_t{0}));
            ++searches;
            const auto hops = test_support::ShortestDistances(
                c.reference.WithUnitCosts(), 0);
            std::size_t reachable = 0;
            for (int64_t v = 0; v < c.reference.vertex_count; ++v) {
                const bool want = hops[v] != test_support::Unreachable();
                if (want) ++reachable;
                const bool marked = context.HasSearchInfo(v) &&
                                    context.GetSearchInfo(v).GetChecked();
                if (marked != want) {
                    mismatches.Add("BFS::TraverseAll reached", i, v, marked, want);
                    continue;
                }
                if (!marked || v == 0) continue;
                const int64_t parent = context.GetSearchInfo(v).GetParent();
                const bool one_hop_nearer =
                    parent >= 0 && parent < c.reference.vertex_count &&
                    c.costs.count(std::make_pair(parent, v)) == 1 &&
                    hops[parent] + 1.0 == hops[v];
                if (!one_hop_nearer) {
                    mismatches.Add("BFS::TraverseAll parent", i, v,
                                   static_cast<double>(parent), hops[v] - 1.0);
                }
            }
            if (context.GetNodesExpanded() != reachable) {
                mismatches.Add("BFS::TraverseAll expansions", i, 0,
                               static_cast<double>(context.GetNodesExpanded()),
                               static_cast<double>(reachable));
            }
        }

        GoalChecker checker(c, mismatches, searches);
        ContextType reused;
        for (int64_t goal = 0; goal < c.reference.vertex_count; ++goal) {
            checker.Check(goal, reused);
        }
    }

    EXPECT_EQ(mismatches.total(), 0)
        << "mismatches over " << searches << " searches:" << mismatches.Summary();
}

INSTANTIATE_TEST_SUITE_P(
    Families, SearchReferenceTest,
    ::testing::Values(
        // Complete digraphs relax almost every vertex many times while it
        // waits in the open list. With this seed the v3.1.0 open list (issue
        // #25) returns a longer path from every entry point checked here.
        Family{"Complete", 8u, 6, false, 30, 30 * 29, 1, 1000},
        // Sparse digraphs leave some goals unreachable.
        Family{"Sparse", 8u, 12, false, 40, 240, 1, 100},
        // Very sparse: most goals unreachable, many dead ends.
        Family{"MostlyUnreachable", 5u, 12, false, 40, 50, 1, 100},
        // Costs 0 to 3: zero-cost edges, and many paths of equal cost.
        Family{"ZeroAndEqualCosts", 5u, 12, false, 40, 240, 0, 3},
        // Every edge costs 1: every comparison between paths of equal length
        // is a tie.
        Family{"UnitCosts", 5u, 8, false, 40, 240, 1, 1},
        // 4-connected grids, every vertex reaches every other.
        Family{"Grid", 5u, 4, true, 8, 8, 1, 9},
        // Sizes, densities and costs that no family above has. With this
        // seed the family alone notices a queue that never moves a lowered
        // priority up, which is planted bug q3.
        Family{"DrawnShapes", 1u, 24, false, 0, 0, 0, 0, true}),
    [](const ::testing::TestParamInfo<Family>& info) {
        return std::string(info.param.name);
    });

}  // namespace

// Cost types that lack an operation an arithmetic type has. Each test below
// names the operation its search must not need.

namespace search_reference_test {

// A cost type that can be ordered, but not added and not made from a number.
// A search that returns a path without a cost must compile for it.
class Rank {
public:
    Rank() = default;
    static Rank Of(int v) {
        Rank rank;
        rank.value_ = v;
        return rank;
    }
    friend bool operator<(Rank a, Rank b) { return a.value_ < b.value_; }
    friend bool operator==(Rank a, Rank b) { return a.value_ == b.value_; }

private:
    int value_ = 0;
};

// A cost type that can be added and ordered, but not made from a number.
class PairCost {
public:
    PairCost() = default;
    PairCost(int major, int minor) : major_(major), minor_(minor) {}
    friend PairCost operator+(PairCost a, PairCost b) {
        return PairCost(a.major_ + b.major_, a.minor_ + b.minor_);
    }
    friend bool operator<(PairCost a, PairCost b) {
        return a.major_ < b.major_ ||
               (a.major_ == b.major_ && a.minor_ < b.minor_);
    }
    friend bool operator==(PairCost a, PairCost b) {
        return a.major_ == b.major_ && a.minor_ == b.minor_;
    }

private:
    int major_ = 0;
    int minor_ = 0;
};

}  // namespace search_reference_test

namespace xmotion {
template <>
struct CostTraits<search_reference_test::Rank> {
    static search_reference_test::Rank infinity() {
        return search_reference_test::Rank::Of(std::numeric_limits<int>::max());
    }
};
template <>
struct CostTraits<search_reference_test::PairCost> {
    static search_reference_test::PairCost infinity() {
        return search_reference_test::PairCost(std::numeric_limits<int>::max(),
                                            std::numeric_limits<int>::max());
    }
};
}  // namespace xmotion

namespace {

// Expands next the vertex whose incoming edge ranks lowest, and adds no
// costs.
class LowestEdgeStrategy
    : public SearchStrategy<LowestEdgeStrategy, RefNode, search_reference_test::Rank,
                            Indexer> {
public:
    using Rank = search_reference_test::Rank;
    using Base = SearchStrategy<LowestEdgeStrategy, RefNode, Rank, Indexer>;
    using SearchInfo = Base::SearchInfo;
    using vertex_iterator = Base::vertex_iterator;

    Rank GetPriorityImpl(const SearchInfo& info) const noexcept {
        return info.GetFCost<Rank>();
    }

    void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                              vertex_iterator, Base::SearchContextType&) const {
        info.SetFCost(Rank());
        info.ClearParent();
    }

    bool RelaxVertexImpl(SearchInfo&, SearchInfo& successor, vertex_iterator,
                         vertex_iterator, const Rank& edge,
                         Base::SearchContextType&) const {
        if (successor.GetInOpenList()) return false;
        successor.SetFCost(edge);
        return true;
    }

    using Base::IsGoalReachedImpl;
    using Base::ProcessVertexImpl;
};

// Only an entry point that reports a cost adds costs. BFS::Search,
// DFS::Search and SearchAlgorithm::Search return a path alone, and compile
// and run for a cost type that has no operator+ and no constructor from a
// number.
TEST(TotalCostTest, ASearchThatReportsNoCostNeedsNoAddition) {
    using Rank = search_reference_test::Rank;
    Graph<RefNode, Rank, Indexer> graph;
    graph.AddEdge(RefNode{0}, RefNode{1}, Rank::Of(3));
    graph.AddEdge(RefNode{1}, RefNode{2}, Rank::Of(1));

    {
        SearchContext<RefNode, Rank, Indexer> context;
        EXPECT_EQ(Ids(BFS::Search(&graph, context, int64_t{0}, int64_t{2})),
                  (std::vector<int64_t>{0, 1, 2}));
    }
    {
        SearchContext<RefNode, Rank, Indexer> context;
        EXPECT_EQ(Ids(DFS::Search(&graph, context, int64_t{0}, int64_t{2})),
                  (std::vector<int64_t>{0, 1, 2}));
    }
    {
        SearchContext<RefNode, Rank, Indexer> context;
        using Algorithm =
            SearchAlgorithm<LowestEdgeStrategy, RefNode, Rank, Indexer>;
        EXPECT_EQ(Ids(Algorithm::Search(&graph, context, graph.FindVertex(0),
                                        graph.FindVertex(2),
                                        LowestEdgeStrategy())),
                  (std::vector<int64_t>{0, 1, 2}));
    }
}

// A search from a vertex to itself reaches that vertex: the context holds
// it, checked, and rebuilds the path of one vertex.
TEST(TotalCostTest, ASearchFromAVertexToItselfRecordsTheVertex) {
    GraphType graph;
    graph.AddEdge(RefNode{0}, RefNode{1}, 5.0);

    {
        ContextType context;
        EXPECT_EQ(Ids(BFS::Search(&graph, context, int64_t{0}, int64_t{0})),
                  (std::vector<int64_t>{0}));
        ASSERT_TRUE(context.HasSearchInfo(0));
        EXPECT_TRUE(context.GetSearchInfo(0).GetChecked());
        double cost = -1.0;
        EXPECT_EQ(Ids(context.ReconstructPath<RefNode>(&graph, 0, cost)),
                  (std::vector<int64_t>{0}));
        EXPECT_EQ(cost, 0.0);
    }
    {
        ContextType context;
        EXPECT_EQ(Ids(DFS::Search(&graph, context, int64_t{0}, int64_t{0})),
                  (std::vector<int64_t>{0}));
        ASSERT_TRUE(context.HasSearchInfo(0));
        EXPECT_TRUE(context.GetSearchInfo(0).GetChecked());
        double cost = -1.0;
        EXPECT_EQ(Ids(context.ReconstructPath<RefNode>(&graph, 0, cost)),
                  (std::vector<int64_t>{0}));
        EXPECT_EQ(cost, 0.0);
    }
}

// A search that reports a cost adds costs and compares them. It makes none
// from a number, so it compiles and runs for a cost type that has no such
// constructor.
TEST(TotalCostTest, ASearchThatReportsACostNeedsNoConstructorFromANumber) {
    using search_reference_test::PairCost;
    using Strategy = DijkstraStrategy<RefNode, PairCost, Indexer>;
    Graph<RefNode, PairCost, Indexer> graph;
    graph.AddEdge(RefNode{0}, RefNode{1}, PairCost(1, 2));
    graph.AddEdge(RefNode{1}, RefNode{2}, PairCost(3, 4));
    graph.AddEdge(RefNode{0}, RefNode{2}, PairCost(4, 7));

    SearchContext<RefNode, PairCost, Indexer> context;
    const auto result =
        SearchAlgorithm<Strategy, RefNode, PairCost, Indexer>::SearchWithResult(
            &graph, context, graph.FindVertex(0), graph.FindVertex(2),
            Strategy());
    EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2}));
    EXPECT_TRUE(result.total_cost == PairCost(4, 6));
}

// total_cost is summed over the edges of the path. A path whose consecutive
// vertices no edge joins has no cost to report: the search data is corrupt,
// here because the strategy replaced a parent.
TEST(TotalCostTest, ThrowsWhenNoEdgeJoinsTwoVerticesOfThePath) {
    using Algorithm = SearchAlgorithm<DepthStrategy, RefNode, double, Indexer>;
    GraphType graph;
    graph.AddEdge(RefNode{0}, RefNode{1}, 1.0);
    graph.AddEdge(RefNode{1}, RefNode{2}, 1.0);
    graph.AddEdge(RefNode{0}, RefNode{3}, 1.0);
    const auto start = graph.FindVertex(0);
    const auto goal = graph.FindVertex(2);

    {
        ContextType context;
        const auto result = Algorithm::SearchWithResult(
            &graph, context, start, goal, DepthStrategy());
        ASSERT_TRUE(result.found);
        EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2}));
        EXPECT_EQ(result.total_cost, 2.0);
    }

    const DepthStrategy broken(true);
    ContextType context;
    EXPECT_EQ(Ids(Algorithm::Search(&graph, context, start, goal, broken)),
              (std::vector<int64_t>{0, 3, 2}));
    EXPECT_THROW(
        Algorithm::SearchWithResult(&graph, context, start, goal, broken),
        DataCorruptionError);
    EXPECT_THROW(Algorithm::SearchWithLimits(&graph, context, start, goal, broken,
                                             SearchLimits::MaxExpansions(100)),
                 DataCorruptionError);
    EXPECT_THROW(
        Algorithm::SearchMultiGoal(
            &graph, context, start,
            std::vector<GraphType::const_vertex_iterator>{goal}, broken),
        DataCorruptionError);
}

}  // namespace
