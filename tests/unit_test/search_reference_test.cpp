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
 * - BFS: the path has the reference hop count, and the search expands the
 *   reference number of vertices
 * - DFS: the path is the one a recursive depth-first search returns when it
 *   takes a vertex's edges in the order they were added
 * - SearchAlgorithm with DfsStrategy: the same, with a vertex's edges taken
 *   last added first
 * - the same searches again through one SearchContext that is never replaced
 * - Dijkstra::SearchAll: the distance it leaves for every vertex
 * - DFS::TraverseAll: the parent it leaves for every vertex
 * - BFS::TraverseAll, through a context another search has used: the vertices
 *   it marks, and a parent one hop nearer the start for each
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cstdint>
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
using DfsStrategyType = DfsStrategy<RefNode, double, Indexer>;
using DfsAlgorithm = SearchAlgorithm<DfsStrategyType, RefNode, double, Indexer>;

std::vector<int64_t> Ids(const Path<RefNode>& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node.id);
    return ids;
}

double ZeroHeuristic(RefNode, RefNode) { return 0.0; }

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
          depth_first_last_arc_first_(
              test_support::DepthFirstTreeFrom(c.reference, kStart, true)) {}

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
        }

        // A* with no heuristic
        {
            ContextType context;
            ExpectShortest("AStar::Search, zero heuristic",
                           AStar::Search(&case_.graph, context, kStart, goal,
                                         ZeroHeuristic));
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

        // Multi-goal: the nearest of three goals, none of them the start
        {
            const int n = case_.reference.vertex_count;
            std::vector<int64_t> goals{1 + goal % (n - 1),
                                       1 + (goal * 7 + 3) % (n - 1),
                                       1 + (goal * 13 + 5) % (n - 1)};
            double nearest = test_support::Unreachable();
            for (int64_t candidate : goals) {
                if (shortest_[candidate] < nearest) nearest = shortest_[candidate];
            }
            ContextType context;
            auto result =
                Dijkstra::SearchMultiGoal(&case_.graph, context, kStart, goals);
            ++searches_;
            const bool expect_found = nearest != test_support::Unreachable();
            if (result.found != expect_found) {
                Add("SearchMultiGoal found flag", result.found, expect_found);
            } else if (result.found) {
                const double cost = test_support::WalkedCost(
                    Ids(result.path), case_.costs, kStart, result.goal_vertex_id);
                if (cost != nearest || result.total_cost != nearest) {
                    Add("SearchMultiGoal path cost", result.total_cost, nearest);
                }
            }
        }

        // BFS and DFS
        {
            ContextType context;
            ExpectFewestHops("BFS::Search",
                             BFS::Search(&case_.graph, context, kStart, goal));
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
            ExpectDepthFirstPath(
                "DFS::Search", depth_first_,
                DFS::Search(&case_.graph, context, kStart, goal));
        }
        {
            ContextType context;
            ExpectDepthFirstPath(
                "SearchAlgorithm with DfsStrategy", depth_first_last_arc_first_,
                DfsAlgorithm::Search(&case_.graph, context,
                                     case_.graph.FindVertex(kStart),
                                     case_.graph.FindVertex(goal),
                                     DfsStrategyType()));
        }

        // The same context for every algorithm and every goal of this graph
        ExpectShortest("Dijkstra::Search, reused context",
                       Dijkstra::Search(&case_.graph, reused, kStart, goal));
        ExpectFewestHops("BFS::Search, reused context",
                         BFS::Search(&case_.graph, reused, kStart, goal));
        ExpectShortest("AStar::Search, reused context",
                       AStar::Search(&case_.graph, reused, kStart, goal,
                                     ZeroHeuristic));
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

    // The path is empty for an unreachable goal. Otherwise it is a walk from
    // the start to the goal, and its cost up to each vertex on it is that
    // vertex's shortest distance.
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
    const test_support::DepthFirstTree depth_first_last_arc_first_;
    int64_t goal_ = 0;
};

const int64_t GoalChecker::kStart;

// A family of generated graphs.
struct Family {
    const char* name;
    unsigned seed;
    int graph_count;
    bool grid;      // grid: rows x cols; otherwise vertex_count and arc_count
    int size_a;     // vertex_count, or rows
    int size_b;     // arc_count, or cols
    int min_cost;
    int max_cost;
};

std::ostream& operator<<(std::ostream& out, const Family& family) {
    return out << family.name;
}

class SearchReferenceTest : public ::testing::TestWithParam<Family> {};

TEST_P(SearchReferenceTest, EveryEntryPointMatchesReference) {
    const Family family = GetParam();
    std::mt19937 rng(family.seed);  // consumed by the generators only
    Mismatches mismatches;
    int searches = 0;

    for (int i = 0; i < family.graph_count; ++i) {
        Case c;
        c.index = i;
        c.reference = family.grid
                          ? test_support::GridDigraph(rng, family.size_a,
                                                      family.size_b,
                                                      family.min_cost,
                                                      family.max_cost)
                          : test_support::RandomDigraph(rng, family.size_a,
                                                        family.size_b,
                                                        family.min_cost,
                                                        family.max_cost);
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
        Family{"Grid", 5u, 4, true, 8, 8, 1, 9}),
    [](const ::testing::TestParamInfo<Family>& info) {
        return std::string(info.param.name);
    });

}  // namespace
