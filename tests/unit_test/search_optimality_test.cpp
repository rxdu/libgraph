/*
 * search_optimality_test.cpp
 *
 * Tests that Dijkstra and A* return the shortest path on the graph of issue
 * #25, where a vertex's cost is lowered while it is in the open list.
 * search_reference_test.cpp checks generated graphs against a reference.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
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

std::vector<int64_t> Ids(const Path<OptNode>& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node.id);
    return ids;
}

double ZeroHeuristic(OptNode, OptNode) { return 0.0; }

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

TEST_F(SearchOptimalityTest, SearchWithLimitsFromAnAbsentStartFindsNothing) {
    ContextType context;
    DijkstraStrategyType strategy;

    auto result = DijkstraAlgorithm::SearchWithLimits(
        &graph_, context, graph_.vertex_end(), graph_.FindVertex(kW),
        strategy, SearchLimits::MaxExpansions(100));

    EXPECT_FALSE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_TRUE(result.path.empty());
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

}  // namespace
