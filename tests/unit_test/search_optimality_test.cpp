/*
 * search_optimality_test.cpp
 *
 * Tests that Dijkstra and A* return shortest paths:
 * - a fixed graph where a vertex's cost is lowered while it is in the open list
 * - random graphs checked against a Bellman-Ford reference that shares no code
 *   with the library
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"

using namespace xmotion;

namespace {

struct OptNode {
    int64_t id;
};

// Lexicographic cost: compare level first, then weight.
struct OptLexCost {
    int level;
    double weight;

    OptLexCost(int l = 0, double w = 0.0) : level(l), weight(w) {}

    bool operator<(const OptLexCost& other) const {
        if (level != other.level) return level < other.level;
        return weight < other.weight;
    }
    bool operator==(const OptLexCost& other) const {
        return level == other.level && weight == other.weight;
    }
    OptLexCost operator+(const OptLexCost& other) const {
        return OptLexCost(level + other.level, weight + other.weight);
    }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<OptLexCost> {
    static OptLexCost infinity() {
        return OptLexCost(std::numeric_limits<int>::max(),
                          std::numeric_limits<double>::max());
    }
};
}  // namespace xmotion

namespace {

using Indexer = DefaultIndexer<OptNode>;
using GraphType = Graph<OptNode, double, Indexer>;
using ContextType = SearchContext<OptNode, double, Indexer>;
using DijkstraStrategyType = DijkstraStrategy<OptNode, double, Indexer>;
using DijkstraAlgorithm =
    SearchAlgorithm<DijkstraStrategyType, OptNode, double, Indexer>;

struct EdgeSpec {
    int64_t src;
    int64_t dst;
    double cost;
};

const double kInf = std::numeric_limits<double>::infinity();

std::vector<int64_t> Ids(const Path<OptNode>& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node.id);
    return ids;
}

double ZeroHeuristic(OptNode, OptNode) { return 0.0; }

// Shortest distances from `source` by Bellman-Ford. With `reversed`, the
// distances are to `source` instead. Unreachable vertices get infinity.
std::vector<double> ReferenceDistances(int vertex_count,
                                       const std::vector<EdgeSpec>& edges,
                                       int64_t source, bool reversed = false) {
    std::vector<double> dist(vertex_count, kInf);
    dist[source] = 0.0;
    for (int round = 0; round < vertex_count; ++round) {
        bool changed = false;
        for (const auto& e : edges) {
            const int64_t from = reversed ? e.dst : e.src;
            const int64_t to = reversed ? e.src : e.dst;
            if (dist[from] + e.cost < dist[to]) {
                dist[to] = dist[from] + e.cost;
                changed = true;
            }
        }
        if (!changed) break;
    }
    return dist;
}

// Sum of the edge costs along `path`, or -1 if the path does not run from
// `start` to `goal` over edges that exist.
double WalkedCost(const Path<OptNode>& path,
                  const std::map<std::pair<int64_t, int64_t>, double>& costs,
                  int64_t start, int64_t goal) {
    if (path.empty() || path.front().id != start || path.back().id != goal) {
        return -1.0;
    }
    double total = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        auto it = costs.find(std::make_pair(path[i].id, path[i + 1].id));
        if (it == costs.end()) return -1.0;
        total += it->second;
    }
    return total;
}

// The graph of issue #25. Edge order matters: it lays the open list out so
// that v's entry is the heap parent of the slot v is pushed to again.
//
//   s -> w (5), s -> v (10), s -> x (20), s -> u (1), u -> v (1), v -> w (1)
//
// Shortest s -> w is s, u, v, w with cost 3. The direct edge costs 5.
const int64_t kS = 0, kU = 1, kV = 2, kW = 3, kX = 4;

template <typename Cost, typename MakeCost>
void BuildDecreaseKeyGraph(Graph<OptNode, Cost, Indexer>& graph, MakeCost make) {
    graph.AddEdge(OptNode{kS}, OptNode{kW}, make(5));
    graph.AddEdge(OptNode{kS}, OptNode{kV}, make(10));
    graph.AddEdge(OptNode{kS}, OptNode{kX}, make(20));
    graph.AddEdge(OptNode{kS}, OptNode{kU}, make(1));
    graph.AddEdge(OptNode{kU}, OptNode{kV}, make(1));
    graph.AddEdge(OptNode{kV}, OptNode{kW}, make(1));
}

double AsDouble(int cost) { return static_cast<double>(cost); }

class SearchOptimalityTest : public ::testing::Test {
protected:
    void SetUp() override { BuildDecreaseKeyGraph(graph_, AsDouble); }

    GraphType graph_;
    const std::vector<int64_t> shortest_s_to_w_{kS, kU, kV, kW};
};

TEST_F(SearchOptimalityTest, DijkstraFindsShortestPathAfterDecreaseKey) {
    ContextType context;
    auto path = Dijkstra::Search(&graph_, context, kS, kW);

    EXPECT_EQ(Ids(path), shortest_s_to_w_);
    EXPECT_DOUBLE_EQ(context.GetSearchInfo(kW).GetGCost<double>(), 3.0);
}

TEST_F(SearchOptimalityTest, AStarFindsShortestPathAfterDecreaseKey) {
    ContextType context;
    auto path = AStar::Search(&graph_, context, kS, kW, ZeroHeuristic);

    EXPECT_EQ(Ids(path), shortest_s_to_w_);
    EXPECT_DOUBLE_EQ(context.GetSearchInfo(kW).GetGCost<double>(), 3.0);
}

TEST_F(SearchOptimalityTest, SearchWithLimitsFindsShortestPathAfterDecreaseKey) {
    ContextType context;
    DijkstraStrategyType strategy;

    auto result = DijkstraAlgorithm::SearchWithLimits(
        &graph_, context, graph_.FindVertex(kS), graph_.FindVertex(kW),
        strategy, SearchLimits::MaxExpansions(100));

    ASSERT_TRUE(result.found);
    EXPECT_EQ(Ids(result.path), shortest_s_to_w_);
    EXPECT_DOUBLE_EQ(result.total_cost, 3.0);
}

TEST_F(SearchOptimalityTest, MultiGoalSearchFindsShortestPathAfterDecreaseKey) {
    ContextType dijkstra_context;
    auto dijkstra_result = Dijkstra::SearchMultiGoal(
        &graph_, dijkstra_context, kS, std::vector<int64_t>{kW});

    ASSERT_TRUE(dijkstra_result.found);
    EXPECT_EQ(Ids(dijkstra_result.path), shortest_s_to_w_);
    EXPECT_DOUBLE_EQ(dijkstra_result.total_cost, 3.0);

    ContextType astar_context;
    auto astar_result = AStar::SearchMultiGoal(
        &graph_, astar_context, kS, std::vector<int64_t>{kW}, ZeroHeuristic);

    ASSERT_TRUE(astar_result.found);
    EXPECT_EQ(Ids(astar_result.path), shortest_s_to_w_);
    EXPECT_DOUBLE_EQ(astar_result.total_cost, 3.0);
}

TEST_F(SearchOptimalityTest, CustomCostTypeFindsShortestPathAfterDecreaseKey) {
    Graph<OptNode, OptLexCost, Indexer> graph;
    BuildDecreaseKeyGraph(graph, [](int cost) {
        return OptLexCost(0, static_cast<double>(cost));
    });

    SearchContext<OptNode, OptLexCost, Indexer> context;
    auto path = Dijkstra::Search(&graph, context, kS, kW);

    EXPECT_EQ(Ids(path), shortest_s_to_w_);
    EXPECT_EQ(context.GetSearchInfo(kW).GetGCost<OptLexCost>(),
              OptLexCost(0, 3.0));
}

// v enters the open list twice (cost 10, then 2). Its second entry must not
// be expanded: the search to x expands s, u, v, w, x and nothing else.
TEST_F(SearchOptimalityTest, VertexPushedTwiceIsExpandedOnce) {
    ContextType context;
    DijkstraStrategyType strategy;

    auto result = DijkstraAlgorithm::SearchWithResult(
        &graph_, context, graph_.FindVertex(kS), graph_.FindVertex(kX), strategy);

    ASSERT_TRUE(result.found);
    EXPECT_DOUBLE_EQ(result.total_cost, 20.0);
    EXPECT_EQ(result.nodes_expanded, 5u);
}

// The expansion limit counts vertices, not open-list entries: x is the fifth
// vertex expanded, so a limit of 5 reaches it and a limit of 4 does not.
TEST_F(SearchOptimalityTest, ExpansionLimitCountsEachVertexOnce) {
    DijkstraStrategyType strategy;

    ContextType context_at_limit;
    auto at_limit = DijkstraAlgorithm::SearchWithLimits(
        &graph_, context_at_limit, graph_.FindVertex(kS), graph_.FindVertex(kX),
        strategy, SearchLimits::MaxExpansions(5));
    EXPECT_TRUE(at_limit.found);
    EXPECT_EQ(at_limit.nodes_expanded, 5u);

    ContextType context_below_limit;
    auto below_limit = DijkstraAlgorithm::SearchWithLimits(
        &graph_, context_below_limit, graph_.FindVertex(kS),
        graph_.FindVertex(kX), strategy, SearchLimits::MaxExpansions(4));
    EXPECT_FALSE(below_limit.found);
    EXPECT_EQ(below_limit.nodes_expanded, 4u);
}

// ---------------------------------------------------------------------------
// Random graphs against the Bellman-Ford reference.
//
// Graphs come from std::mt19937 raw output only, so every platform builds the
// same graphs from the same seed. Edge costs are integers held in doubles, so
// path sums are exact and compare with ==.
// ---------------------------------------------------------------------------

struct RandomGraph {
    int vertex_count;
    std::vector<EdgeSpec> edges;  // in insertion order
    std::map<std::pair<int64_t, int64_t>, double> costs;
    GraphType graph;
};

// Fills `out` with `edge_count` distinct directed edges, costs in [1, max_cost],
// added in a random order. edge_count == n * (n - 1) gives a complete digraph.
void MakeRandomGraph(std::mt19937& rng, int vertex_count, int edge_count,
                     int max_cost, RandomGraph& out) {
    out.vertex_count = vertex_count;
    std::set<std::pair<int64_t, int64_t>> chosen;
    if (edge_count == vertex_count * (vertex_count - 1)) {
        for (int a = 0; a < vertex_count; ++a) {
            for (int b = 0; b < vertex_count; ++b) {
                if (a != b) chosen.insert(std::make_pair(a, b));
            }
        }
    } else {
        while (static_cast<int>(chosen.size()) < edge_count) {
            const int64_t a = rng() % vertex_count;
            const int64_t b = rng() % vertex_count;
            if (a != b) chosen.insert(std::make_pair(a, b));
        }
    }
    for (const auto& pair : chosen) {
        out.edges.push_back(
            EdgeSpec{pair.first, pair.second,
                     static_cast<double>(1 + rng() % max_cost)});
    }
    // Fisher-Yates: the open list's layout depends on edge insertion order.
    for (size_t i = out.edges.size() - 1; i > 0; --i) {
        std::swap(out.edges[i], out.edges[rng() % (i + 1)]);
    }
    for (int i = 0; i < vertex_count; ++i) out.graph.AddVertex(OptNode{i});
    for (const auto& e : out.edges) {
        out.graph.AddEdge(OptNode{e.src}, OptNode{e.dst}, e.cost);
        out.costs[std::make_pair(e.src, e.dst)] = e.cost;
    }
}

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

// Runs every single-goal entry point from vertex 0 to every other vertex and
// compares each result with the reference.
void CheckAllGoals(const RandomGraph& g, int graph_index, bool use_heuristic,
                   Mismatches& mismatches, int& searches) {
    const int64_t start = 0;
    const auto shortest = ReferenceDistances(g.vertex_count, g.edges, start);
    DijkstraStrategyType strategy;

    for (int64_t goal = 1; goal < g.vertex_count; ++goal) {
        const bool reachable = shortest[goal] != kInf;

        // Dijkstra::Search
        {
            ContextType context;
            auto path = Dijkstra::Search(&g.graph, context, start, goal);
            ++searches;
            if (!reachable) {
                if (!path.empty()) {
                    mismatches.Add("Dijkstra path to an unreachable goal",
                                   graph_index, goal, 0, kInf);
                }
            } else {
                const double cost = WalkedCost(path, g.costs, start, goal);
                if (cost != shortest[goal]) {
                    mismatches.Add("Dijkstra::Search path cost", graph_index,
                                   goal, cost, shortest[goal]);
                }
            }
        }
        if (!reachable) continue;

        // AStar::Search. Half the true remaining distance is a consistent
        // heuristic when every vertex reaches the goal: h(a) <= cost(a, b) + h(b).
        {
            std::vector<double> to_goal;
            if (use_heuristic) {
                to_goal = ReferenceDistances(g.vertex_count, g.edges, goal, true);
            }
            auto heuristic = [&to_goal, use_heuristic](OptNode from, OptNode) {
                return use_heuristic ? 0.5 * to_goal[from.id] : 0.0;
            };
            ContextType context;
            auto path = AStar::Search(&g.graph, context, start, goal, heuristic);
            ++searches;
            const double cost = WalkedCost(path, g.costs, start, goal);
            if (cost != shortest[goal]) {
                mismatches.Add("AStar::Search path cost", graph_index, goal,
                               cost, shortest[goal]);
            }
        }

        // SearchWithLimits with a limit that never binds. The reported cost
        // must match the path, and no vertex may be expanded twice.
        {
            ContextType context;
            auto result = DijkstraAlgorithm::SearchWithLimits(
                &g.graph, context, g.graph.FindVertex(start),
                g.graph.FindVertex(goal), strategy,
                SearchLimits::MaxExpansions(1000000));
            ++searches;
            const double cost = WalkedCost(result.path, g.costs, start, goal);
            if (!result.found || cost != shortest[goal] ||
                result.total_cost != shortest[goal]) {
                mismatches.Add("SearchWithLimits path cost", graph_index, goal,
                               result.total_cost, shortest[goal]);
            }
            if (result.nodes_expanded > static_cast<size_t>(g.vertex_count)) {
                mismatches.Add("expansions above the vertex count", graph_index,
                               goal, static_cast<double>(result.nodes_expanded),
                               g.vertex_count);
            }
        }

        // Multi-goal: the nearest of three goals.
        {
            const int n = g.vertex_count;
            std::vector<int64_t> goals{goal, 1 + (goal * 7 + 3) % (n - 1),
                                       1 + (goal * 13 + 5) % (n - 1)};
            double nearest = kInf;
            for (int64_t candidate : goals) {
                if (shortest[candidate] < nearest) nearest = shortest[candidate];
            }
            ContextType context;
            auto result = Dijkstra::SearchMultiGoal(&g.graph, context, start, goals);
            ++searches;
            const double cost = result.found
                                    ? WalkedCost(result.path, g.costs, start,
                                                 result.goal_vertex_id)
                                    : -1.0;
            if (cost != nearest || result.total_cost != nearest) {
                mismatches.Add("SearchMultiGoal path cost", graph_index, goal,
                               result.total_cost, nearest);
            }
        }
    }
}

// Complete digraphs relax almost every vertex many times while it waits in
// the open list. With this seed the v3.1.0 open list (issue #25) returns a
// longer path from every entry point checked here.
TEST(SearchOptimalityRandomTest, CompleteDigraphsMatchReference) {
    std::mt19937 rng(8u);
    Mismatches mismatches;
    int searches = 0;
    for (int i = 0; i < 6; ++i) {
        RandomGraph g;
        MakeRandomGraph(rng, 30, 30 * 29, 1000, g);
        CheckAllGoals(g, i, true, mismatches, searches);
    }
    EXPECT_EQ(mismatches.total(), 0)
        << "mismatches over " << searches << " searches:" << mismatches.Summary();
}

// Sparse digraphs leave some goals unreachable.
TEST(SearchOptimalityRandomTest, SparseDigraphsMatchReference) {
    std::mt19937 rng(8u);
    Mismatches mismatches;
    int searches = 0;
    for (int i = 0; i < 12; ++i) {
        RandomGraph g;
        MakeRandomGraph(rng, 40, 240, 100, g);
        CheckAllGoals(g, i, false, mismatches, searches);
    }
    EXPECT_EQ(mismatches.total(), 0)
        << "mismatches over " << searches << " searches:" << mismatches.Summary();
}

}  // namespace
