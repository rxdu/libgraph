/*
 * search_variants_test.cpp
 *
 * Reference checks for the ways a caller can vary a search, each on generated
 * graphs: integer costs, a lexicographic cost type, a cost type ordered only
 * by a caller's comparator, pointer and shared_ptr states, undirected edges,
 * a graph edited between searches, and depth-first search over cost types
 * that cannot hold a counter. search_reference_test.cpp covers the
 * entry points themselves, with double costs.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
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

struct VarNode {
    int64_t id;
};

// Lexicographic cost: level decides, weight breaks ties.
struct LexCost {
    long level;
    double weight;

    LexCost(long l = 0, double w = 0.0) : level(l), weight(w) {}

    bool operator<(const LexCost& other) const {
        if (level != other.level) return level < other.level;
        return weight < other.weight;
    }
    bool operator==(const LexCost& other) const {
        return level == other.level && weight == other.weight;
    }
    LexCost operator+(const LexCost& other) const {
        return LexCost(level + other.level, weight + other.weight);
    }
};

// A cost with no operator<: only the caller's comparator can order it.
struct OpaqueCost {
    double value;

    OpaqueCost(double v = 0.0) : value(v) {}

    OpaqueCost operator+(const OpaqueCost& other) const {
        return OpaqueCost(value + other.value);
    }
};

struct OpaqueCostLess {
    bool operator()(const OpaqueCost& a, const OpaqueCost& b) const {
        return a.value < b.value;
    }
};

// A cost whose copy fails: the copy that brings the countdown to zero
// throws. A countdown of zero never throws.
struct FragileCost {
    static long countdown;
    double value;

    FragileCost(double v = 0.0) : value(v) {}
    FragileCost(const FragileCost& other) : value(other.value) { Count(); }
    FragileCost& operator=(const FragileCost& other) {
        Count();
        value = other.value;
        return *this;
    }

    FragileCost operator+(const FragileCost& other) const {
        return FragileCost(value + other.value);
    }
    bool operator<(const FragileCost& other) const { return value < other.value; }

   private:
    static void Count() {
        if (countdown > 0 && --countdown == 0) {
            throw std::runtime_error("copy of a cost failed");
        }
    }
};
long FragileCost::countdown = 0;

}  // namespace

namespace xmotion {
template <>
struct CostTraits<LexCost> {
    static LexCost infinity() {
        return LexCost(std::numeric_limits<long>::max(),
                       std::numeric_limits<double>::max());
    }
};
template <>
struct CostTraits<OpaqueCost> {
    static OpaqueCost infinity() {
        return OpaqueCost(std::numeric_limits<double>::max());
    }
};
template <>
struct CostTraits<FragileCost> {
    static FragileCost infinity() {
        return FragileCost(std::numeric_limits<double>::max());
    }
};
}  // namespace xmotion

namespace {

const int64_t kStart = 0;

// Four complete digraphs, which lower many open-list entries, and three
// sparse ones, which leave some goals unreachable. Each test's seed is one
// with which the v3.1.0 open list (issue #25) fails that test.
std::vector<ReferenceGraph> GeneratedGraphs(unsigned seed) {
    std::mt19937 rng(test_support::TestSeed(seed));
    std::vector<ReferenceGraph> graphs;
    for (int i = 0; i < 4; ++i) {
        graphs.push_back(test_support::RandomDigraph(rng, 30, 30 * 29, 1, 1000));
    }
    for (int i = 0; i < 3; ++i) {
        graphs.push_back(test_support::RandomDigraph(rng, 40, 240, 1, 100));
    }
    return graphs;
}

// Calls `search(goal)` for every goal. The ids it returns must be a walk from
// the start whose cost is the reference shortest distance, or empty when the
// goal cannot be reached. Returns a description of the mismatches, empty if
// there are none.
template <typename SearchToGoal>
std::string CompareWithReference(const ReferenceGraph& reference,
                                 SearchToGoal search) {
    const auto costs = reference.CostMap();
    const auto shortest = test_support::ShortestDistances(reference, kStart);
    int mismatches = 0;
    std::ostringstream first;
    for (int64_t goal = 0; goal < reference.vertex_count; ++goal) {
        const std::vector<int64_t> ids = search(goal);
        const bool reachable = shortest[goal] != test_support::Unreachable();
        const double got =
            ids.empty() ? test_support::Unreachable()
                        : test_support::WalkedCost(ids, costs, kStart, goal);
        const double want = reachable ? shortest[goal] : test_support::Unreachable();
        if (got != want && ++mismatches == 1) {
            first << "goal " << goal << ": got " << got << ", want " << want;
        }
    }
    if (mismatches == 0) return "";
    std::ostringstream out;
    out << mismatches << " mismatches, first: " << first.str();
    return out.str();
}

template <typename PathType>
std::vector<int64_t> IdsOfValues(const PathType& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node.id);
    return ids;
}

template <typename PathType>
std::vector<int64_t> IdsOfPointers(const PathType& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node->id);
    return ids;
}

TEST(SearchVariantsTest, IntegerCosts) {
    using GraphType = Graph<VarNode, int>;
    using ContextType = SearchContext<VarNode, int, DefaultIndexer<VarNode>>;
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        GraphType graph;
        for (int i = 0; i < reference.vertex_count; ++i) graph.AddVertex(VarNode{i});
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst},
                          static_cast<int>(arc.cost));
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfValues(Dijkstra::Search(&graph, context, kStart, goal));
        }), "") << "Dijkstra, graph " << index;
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfValues(AStar::Search(&graph, context, kStart, goal,
                                             [](VarNode, VarNode) { return 0; }));
        }), "") << "A*, graph " << index;
        ++index;
    }
}

// A cost type narrower than int: the sum of two such costs is an int, which
// a search must bring back to the cost type before it stores it. Stored as
// an int, the f cost of A* was kept under another name and every priority
// read as infinity().
template <typename Cost>
void ExpectShortestPathsWithCostType(const char* name) {
    using GraphType = Graph<VarNode, Cost>;
    using ContextType = SearchContext<VarNode, Cost, DefaultIndexer<VarNode>>;
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        GraphType graph;
        for (int i = 0; i < reference.vertex_count; ++i) graph.AddVertex(VarNode{i});
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst},
                          static_cast<Cost>(arc.cost));
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfValues(Dijkstra::Search(&graph, context, kStart, goal));
        }), "") << "Dijkstra, " << name << ", graph " << index;
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfValues(AStar::Search(
                &graph, context, kStart, goal,
                [](VarNode, VarNode) { return Cost{0}; }));
        }), "") << "A*, " << name << ", graph " << index;
        ++index;
    }
}

TEST(SearchVariantsTest, CostTypesNarrowerThanInt) {
    // A path of the generated graphs costs at most 29 edges of 1000
    ExpectShortestPathsWithCostType<short>("short");
    ExpectShortestPathsWithCostType<std::uint16_t>("uint16_t");
}

// The same for the two one-byte types, on a graph small enough for them:
// the direct edge costs 10 and the way round costs 2. The heuristic is 1
// away from the goal, so the f cost of the start is 1 and differs from the
// value of a cost that was never set.
template <typename Cost>
void ExpectTheCheaperOfTwoRoutes(const char* name) {
    Graph<VarNode, Cost> graph;
    graph.AddEdge(VarNode{0}, VarNode{1}, Cost{10});
    graph.AddEdge(VarNode{0}, VarNode{2}, Cost{1});
    graph.AddEdge(VarNode{2}, VarNode{1}, Cost{1});
    SearchContext<VarNode, Cost, DefaultIndexer<VarNode>> context;
    const auto path = AStar::Search(
        &graph, context, int64_t{0}, int64_t{1}, [](VarNode from, VarNode to) {
            return from.id == to.id ? Cost{0} : Cost{1};
        });
    EXPECT_EQ(IdsOfValues(path), (std::vector<int64_t>{0, 2, 1})) << name;
    const auto& info = context.GetSearchInfo(1);
    EXPECT_EQ(info.template GetFCost<Cost>(), Cost{2})
        << name << ": the f cost is not stored as the cost type";
    const auto& start_info = context.GetSearchInfo(0);
    EXPECT_EQ(start_info.template GetFCost<Cost>(), Cost{1})
        << name << ": the f cost of the start is not stored as the cost type";
}

TEST(SearchVariantsTest, OneByteCostTypes) {
    ExpectTheCheaperOfTwoRoutes<std::uint8_t>("uint8_t");
    ExpectTheCheaperOfTwoRoutes<std::int8_t>("int8_t");
}

// The largest cost a path may have is one below CostTraits<T>::infinity(),
// which is the value of a vertex no path has reached. A path of exactly
// that largest cost is found, by an edge sum and by a single edge.
TEST(SearchVariantsTest, APathOneBelowInfinityIsFound) {
    using Cost = std::uint8_t;
    using GraphType = Graph<VarNode, Cost>;
    using ContextType = SearchContext<VarNode, Cost, DefaultIndexer<VarNode>>;
    ASSERT_EQ(CostTraits<Cost>::infinity(), 255);

    GraphType graph;
    graph.AddEdge(VarNode{0}, VarNode{1}, Cost{200});
    graph.AddEdge(VarNode{1}, VarNode{2}, Cost{54});
    graph.AddEdge(VarNode{0}, VarNode{3}, Cost{254});

    for (int64_t goal : {int64_t{2}, int64_t{3}}) {
        ContextType context;
        auto dijkstra = Dijkstra::Search(&graph, context, int64_t{0}, goal);
        EXPECT_EQ(dijkstra.size(), goal == 2 ? 3u : 2u) << "Dijkstra, goal " << goal;
        EXPECT_EQ(context.GetSearchInfo(goal).GetGCost<Cost>(), 254);

        ContextType astar_context;
        auto astar = AStar::Search(&graph, astar_context, int64_t{0}, goal,
                                   [](VarNode, VarNode) { return Cost{0}; });
        EXPECT_EQ(astar.size(), goal == 2 ? 3u : 2u) << "A*, goal " << goal;
    }
}

// A* adds a heuristic value to a path cost, and that sum has to fit the
// cost type too. A sum that is exactly the largest value is in order: vertex
// 3 has a path cost of 55 and a heuristic value of 200, and the search still
// returns the path through vertex 1.
TEST(SearchVariantsTest, AnFCostOfTheLargestValueIsInOrder) {
    using Cost = std::uint8_t;
    Graph<VarNode, Cost> graph;
    graph.AddEdge(VarNode{0}, VarNode{1}, Cost{100});
    graph.AddEdge(VarNode{1}, VarNode{2}, Cost{100});
    graph.AddEdge(VarNode{0}, VarNode{3}, Cost{55});
    SearchContext<VarNode, Cost, DefaultIndexer<VarNode>> context;
    const auto path = AStar::Search(
        &graph, context, int64_t{0}, int64_t{2}, [](VarNode from, VarNode) {
            static const Cost to_goal[] = {200, 100, 0, 200};
            return to_goal[from.id];
        });
    EXPECT_EQ(IdsOfValues(path), (std::vector<int64_t>{0, 1, 2}));
    EXPECT_EQ(context.GetSearchInfo(3).template GetFCost<Cost>(), Cost{255});
    EXPECT_EQ(context.GetSearchInfo(2).template GetGCost<Cost>(), Cost{200});
}

// A strategy of the caller's with its own stop condition: it accepts the
// vertex one before the goal it is given. Its costs are Dijkstra's.
template <typename State, typename Cost, typename Indexer>
class StopOneBeforeGoal
    : public SearchStrategy<StopOneBeforeGoal<State, Cost, Indexer>, State,
                            Cost, Indexer> {
public:
    using Base = SearchStrategy<StopOneBeforeGoal<State, Cost, Indexer>,
                                State, Cost, Indexer>;
    using vertex_iterator = typename Base::vertex_iterator;
    using SearchInfo = typename Base::SearchInfo;

    Cost GetPriorityImpl(const SearchInfo& info) const {
        return info.template GetGCost<Cost>();
    }
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                              vertex_iterator,
                              typename Base::SearchContextType&) const {
        info.SetGCost(Cost{});
        info.ClearParent();
    }
    bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                         vertex_iterator, vertex_iterator, const Cost& cost,
                         typename Base::SearchContextType&) const {
        const Cost through = current.template GetGCost<Cost>() + cost;
        if (through < successor.template GetGCost<Cost>()) {
            successor.SetGCost(through);
            return true;
        }
        return false;
    }
    bool IsGoalReachedImpl(vertex_iterator current,
                           vertex_iterator goal) const {
        return current->vertex_id == goal->vertex_id - 1;
    }
    // The strategy's own rule for an edge cost: none of 1000 or more
    bool AcceptsEdgeCostImpl(const Cost& edge_cost) const {
        return edge_cost < Cost{1000};
    }
};

// IsGoalReachedImpl is the stop condition of a strategy. A search that stops
// at a vertex returns the path to that vertex, whichever vertex the caller
// named as the goal: here 0 1 2 3 on the chain 0 to 4, also when a costly
// edge leads from 0 to 4.
TEST(SearchStrategyTest, AStopConditionGivesThePathToTheVertexItAccepted) {
    using Indexer = DefaultIndexer<VarNode>;
    using Strategy = StopOneBeforeGoal<VarNode, double, Indexer>;
    using Algorithm = SearchAlgorithm<Strategy, VarNode, double, Indexer>;
    const std::vector<int64_t> expected{0, 1, 2, 3};

    for (bool shortcut : {false, true}) {
        Graph<VarNode> graph;
        for (int64_t i = 0; i < 4; ++i) {
            graph.AddEdge(VarNode{i}, VarNode{i + 1}, 1.0);
        }
        if (shortcut) graph.AddEdge(VarNode{0}, VarNode{4}, 100.0);
        const auto start = graph.FindVertex(int64_t{0});
        const auto goal = graph.FindVertex(int64_t{4});
        const Strategy strategy;
        SearchContext<VarNode, double, Indexer> context;

        const auto path =
            Algorithm::Search(&graph, context, start, goal, strategy);
        EXPECT_EQ(IdsOfValues(path), expected) << "Search, " << shortcut;

        const auto result = Algorithm::SearchWithResult(&graph, context, start,
                                                        goal, strategy);
        EXPECT_TRUE(result.found) << "SearchWithResult, " << shortcut;
        EXPECT_EQ(IdsOfValues(result.path), expected)
            << "SearchWithResult, " << shortcut;
        EXPECT_DOUBLE_EQ(result.total_cost, 3.0);

        const auto limited = Algorithm::SearchWithLimits(
            &graph, context, start, goal, strategy,
            SearchLimits::MaxExpansions(100));
        EXPECT_TRUE(limited.found) << "SearchWithLimits, " << shortcut;
        EXPECT_EQ(IdsOfValues(limited.path), expected)
            << "SearchWithLimits, " << shortcut;
        EXPECT_FALSE(limited.limit_reached);
    }
}

namespace {
// Stops a search for one goal at vertex 2, whatever the goal is
struct StopAtVertexTwo
    : SearchStrategy<StopAtVertexTwo, VarNode, double,
                     DefaultIndexer<VarNode>> {
    using Base = SearchStrategy<StopAtVertexTwo, VarNode, double,
                                DefaultIndexer<VarNode>>;
    using vertex_iterator = Base::vertex_iterator;
    using SearchInfo = Base::SearchInfo;

    double GetPriorityImpl(const SearchInfo& info) const {
        return info.GetGCost();
    }
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                              vertex_iterator, SearchContextType&) const {
        info.SetGCost(0.0);
    }
    bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                         vertex_iterator, vertex_iterator, const double& cost,
                         SearchContextType&) const {
        const double through = current.GetGCost() + cost;
        if (!(through < successor.GetGCost())) return false;
        successor.SetGCost(through);
        return true;
    }
    bool IsGoalReachedImpl(vertex_iterator current, vertex_iterator) const {
        return current->vertex_id == 2;
    }
};
}  // namespace

// A search for several goals stops at a goal, and does not ask the stop
// condition of the strategy, which a search for one goal does
TEST(SearchStrategyTest, AMultiGoalSearchDoesNotAskTheStopCondition) {
    using Indexer = DefaultIndexer<VarNode>;
    using Algorithm = SearchAlgorithm<StopAtVertexTwo, VarNode, double, Indexer>;
    Graph<VarNode> graph;
    for (int64_t i = 1; i < 4; ++i) {
        graph.AddEdge(VarNode{i}, VarNode{i + 1}, 1.0);
    }
    const Graph<VarNode>& view = graph;
    const StopAtVertexTwo strategy;
    SearchContext<VarNode, double, Indexer> context;
    const auto one = Algorithm::Search(&graph, context, view.FindVertex(1),
                                       view.FindVertex(4), strategy);
    EXPECT_EQ(IdsOfValues(one), (std::vector<int64_t>{1, 2}));

    // The stop condition is asked for the start as well
    const auto start = view.FindVertex(2);
    const auto goal = view.FindVertex(4);
    EXPECT_EQ(IdsOfValues(Algorithm::Search(&graph, context, start, goal,
                                            strategy)),
              (std::vector<int64_t>{2}));
    EXPECT_EQ(IdsOfValues(Algorithm::SearchWithResult(&graph, context, start,
                                                      goal, strategy)
                              .path),
              (std::vector<int64_t>{2}));
    EXPECT_EQ(IdsOfValues(Algorithm::SearchWithLimits(
                              &graph, context, start, goal, strategy,
                              SearchLimits::MaxExpansions(100))
                              .path),
              (std::vector<int64_t>{2}));

    const auto many = Algorithm::SearchMultiGoal(
        &graph, context, view.FindVertex(1), {view.FindVertex(4)}, strategy);
    EXPECT_TRUE(many.found);
    EXPECT_EQ(many.goal_vertex_id, 4);
}

// AcceptsEdgeCostImpl is the strategy's rule for an edge cost. A search that
// expands a vertex with an edge the strategy refuses throws, and the error
// names the edge and says that the strategy refused it: the caller may not
// be using Dijkstra or A*.
TEST(SearchStrategyTest, AnEdgeCostTheStrategyRefusesThrowsAndNamesTheEdge) {
    using Indexer = DefaultIndexer<VarNode>;
    using Strategy = StopOneBeforeGoal<VarNode, double, Indexer>;
    using Algorithm = SearchAlgorithm<Strategy, VarNode, double, Indexer>;

    Graph<VarNode> graph;
    graph.AddEdge(VarNode{0}, VarNode{1}, 999.0);
    graph.AddEdge(VarNode{1}, VarNode{2}, 1000.0);
    graph.AddEdge(VarNode{2}, VarNode{4}, 1.0);
    const auto start = graph.FindVertex(int64_t{0});
    const auto goal = graph.FindVertex(int64_t{4});
    const Strategy strategy;
    SearchContext<VarNode, double, Indexer> context;

    try {
        Algorithm::Search(&graph, context, start, goal, strategy);
        FAIL() << "expected InvalidArgumentError";
    } catch (const InvalidArgumentError& error) {
        const std::string what = error.what();
        EXPECT_NE(what.find("from vertex 1 to vertex 2"), std::string::npos)
            << what;
        EXPECT_NE(what.find("the strategy of the search does not accept it"),
                  std::string::npos)
            << what;
    }
}

// A cost the library does not know as a number
struct Toll {
    int amount;
    explicit Toll(int a = 0) : amount(a) {}
    Toll operator+(const Toll& other) const {
        return Toll(amount + other.amount);
    }
    bool operator<(const Toll& other) const { return amount < other.amount; }
};
}  // namespace

namespace xmotion {
template <>
struct CostTraits<Toll> {
    static Toll infinity() { return Toll(1000000); }
};
}  // namespace xmotion

namespace {

// The library checks no cost of a class type. A strategy that has a rule for
// one is asked, as for a number.
TEST(SearchStrategyTest, AStrategyIsAskedAboutACostOfAClassType) {
    using Indexer = DefaultIndexer<VarNode>;
    using Strategy = StopOneBeforeGoal<VarNode, Toll, Indexer>;
    using Algorithm = SearchAlgorithm<Strategy, VarNode, Toll, Indexer>;
    Graph<VarNode, Toll> graph;
    graph.AddEdge(VarNode{0}, VarNode{1}, Toll(999));
    graph.AddEdge(VarNode{1}, VarNode{3}, Toll(1000));
    graph.AddEdge(VarNode{3}, VarNode{4}, Toll(1));
    const Graph<VarNode, Toll>& view = graph;
    SearchContext<VarNode, Toll, Indexer> context;
    EXPECT_THROW(Algorithm::Search(&graph, context, view.FindVertex(0),
                                   view.FindVertex(4), Strategy()),
                 InvalidArgumentError);
    graph.AddEdge(VarNode{1}, VarNode{3}, Toll(998));
    EXPECT_EQ(IdsOfValues(Algorithm::Search(&graph, context, view.FindVertex(0),
                                            view.FindVertex(4), Strategy())),
              (std::vector<int64_t>{0, 1, 3}));
}

namespace {
// Writes down the vertices it is told of, and the goals it is given
struct KeepsARecord
    : SearchStrategy<KeepsARecord, VarNode, double, DefaultIndexer<VarNode>> {
    using Base =
        SearchStrategy<KeepsARecord, VarNode, double, DefaultIndexer<VarNode>>;
    using vertex_iterator = Base::vertex_iterator;
    using SearchInfo = Base::SearchInfo;
    std::vector<int64_t>* expanded;
    std::vector<vertex_iterator>* goals;
    KeepsARecord(std::vector<int64_t>* e, std::vector<vertex_iterator>* g)
        : expanded(e), goals(g) {}

    double GetPriorityImpl(const SearchInfo& info) const {
        return info.GetGCost();
    }
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                              vertex_iterator goal, SearchContextType&) const {
        goals->push_back(goal);
        info.SetGCost(0.0);
    }
    bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                         vertex_iterator, vertex_iterator goal,
                         const double& cost, SearchContextType&) const {
        goals->push_back(goal);
        const double through = current.GetGCost() + cost;
        if (!(through < successor.GetGCost())) return false;
        successor.SetGCost(through);
        return true;
    }
    void ProcessVertexImpl(SearchInfo&, vertex_iterator vertex) const {
        expanded->push_back(vertex->vertex_id);
    }
};
}  // namespace

// ProcessVertex() runs for the vertex the search ends at too, also where
// that is the start. The goal is vertex_end() in a search for several goals,
// and where the caller gave it.
TEST(SearchStrategyTest, WhichVerticesAndGoalsAStrategyIsTold) {
    using Algorithm = SearchAlgorithm<KeepsARecord, VarNode, double,
                                      DefaultIndexer<VarNode>>;
    using Ids = std::vector<int64_t>;
    Graph<VarNode> graph;
    graph.AddEdge(VarNode{1}, VarNode{2}, 1.0);
    graph.AddEdge(VarNode{2}, VarNode{3}, 1.0);
    const Graph<VarNode>& view = graph;
    const auto one = view.FindVertex(1);
    const auto two = view.FindVertex(2);
    const auto end = view.vertex_end();
    SearchContext<VarNode> context;
    Ids expanded;
    std::vector<KeepsARecord::vertex_iterator> goals;
    const KeepsARecord strategy(&expanded, &goals);
    const auto all_goals_are = [&goals](KeepsARecord::vertex_iterator goal) {
        for (const auto& each : goals) {
            if (each != goal) return false;
        }
        return !goals.empty();
    };
    const auto forget = [&]() {
        expanded.clear();
        goals.clear();
    };

    Algorithm::Search(&graph, context, one, two, strategy);
    EXPECT_EQ(expanded, (Ids{1, 2}));
    EXPECT_TRUE(all_goals_are(two));

    forget();
    Algorithm::SearchWithLimits(&graph, context, one, one, strategy,
                                SearchLimits::MaxExpansions(10));
    EXPECT_EQ(expanded, (Ids{1}));

    forget();
    Algorithm::SearchMultiGoal(&graph, context, one, {two, one}, strategy);
    EXPECT_EQ(expanded, (Ids{1}));
    EXPECT_TRUE(all_goals_are(end));

    forget();
    Algorithm::SearchMultiGoal(&graph, context, one, {two}, strategy);
    EXPECT_EQ(expanded, (Ids{1, 2}));
    EXPECT_TRUE(all_goals_are(end));

    forget();
    EXPECT_TRUE(Algorithm::Search(&graph, context, one, end, strategy).empty());
    EXPECT_EQ(expanded, (Ids{1, 2, 3}));
    EXPECT_TRUE(all_goals_are(end));
}

namespace {
// Gives vertex 1 itself as its parent, once the search has reached it
struct GivesAParentCycle : SearchStrategy<GivesAParentCycle, VarNode, double,
                                          DefaultIndexer<VarNode>> {
    using Base = SearchStrategy<GivesAParentCycle, VarNode, double,
                                DefaultIndexer<VarNode>>;
    using vertex_iterator = Base::vertex_iterator;
    using SearchInfo = Base::SearchInfo;
    double GetPriorityImpl(const SearchInfo& info) const {
        return info.GetGCost();
    }
    void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                              vertex_iterator, SearchContextType&) const {
        info.SetGCost(0.0);
    }
    bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                         vertex_iterator, vertex_iterator, const double& cost,
                         SearchContextType&) const {
        const double through = current.GetGCost() + cost;
        if (!(through < successor.GetGCost())) return false;
        successor.SetGCost(through);
        return true;
    }
    void ProcessVertexImpl(SearchInfo& info, vertex_iterator vertex) const {
        if (vertex->vertex_id == 1) info.SetParent(1);
    }
};
}  // namespace

// A cycle of parents is an error in every form, not a goal without a path
TEST(SearchStrategyTest, ACycleOfParentsThrows) {
    using Algorithm = SearchAlgorithm<GivesAParentCycle, VarNode, double,
                                      DefaultIndexer<VarNode>>;
    Graph<VarNode> graph;
    graph.AddEdge(VarNode{0}, VarNode{1}, 1.0);
    graph.AddEdge(VarNode{1}, VarNode{2}, 1.0);
    const Graph<VarNode>& view = graph;
    const auto start = view.FindVertex(0);
    const auto goal = view.FindVertex(2);
    const GivesAParentCycle strategy;
    SearchContext<VarNode> context;
    EXPECT_THROW(Algorithm::Search(&graph, context, start, goal, strategy),
                 DataCorruptionError);
    EXPECT_THROW(
        Algorithm::SearchWithResult(&graph, context, start, goal, strategy),
        DataCorruptionError);
    EXPECT_THROW(
        Algorithm::SearchWithLimits(&graph, context, start, goal, strategy,
                                    SearchLimits::MaxExpansions(100)),
        DataCorruptionError);
    EXPECT_THROW(
        Algorithm::SearchMultiGoal(&graph, context, start, {goal}, strategy),
        DataCorruptionError);
}

// The level of an arc is its cost modulo 3, so the path with the lowest level
// sum is rarely the path with the lowest weight sum.
TEST(SearchVariantsTest, LexicographicCosts) {
    using GraphType = Graph<VarNode, LexCost>;
    using ContextType = SearchContext<VarNode, LexCost, DefaultIndexer<VarNode>>;
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        auto lex = [](double cost) {
            return LexCost(static_cast<long>(cost) % 3, cost);
        };
        GraphType graph;
        for (int i = 0; i < reference.vertex_count; ++i) graph.AddVertex(VarNode{i});
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst}, lex(arc.cost));
        }

        // Bellman-Ford over LexCost. Addition keeps the order, so it applies.
        const int n = reference.vertex_count;
        std::vector<bool> reached(n, false);
        std::vector<LexCost> best(n);
        reached[kStart] = true;
        for (int round = 0; round < n; ++round) {
            for (const auto& arc : reference.arcs) {
                if (!reached[arc.src]) continue;
                const LexCost candidate = best[arc.src] + lex(arc.cost);
                if (!reached[arc.dst] || candidate < best[arc.dst]) {
                    reached[arc.dst] = true;
                    best[arc.dst] = candidate;
                }
            }
        }

        const auto costs = reference.CostMap();
        int mismatches = 0;
        for (int64_t goal = 0; goal < n; ++goal) {
            for (int algorithm = 0; algorithm < 2; ++algorithm) {
                ContextType context;
                const auto path =
                    algorithm == 0
                        ? Dijkstra::Search(&graph, context, kStart, goal)
                        : AStar::Search(&graph, context, kStart, goal,
                                        [](VarNode, VarNode) { return LexCost(); });
                const auto ids = IdsOfValues(path);
                if (!reached[goal]) {
                    if (!ids.empty()) ++mismatches;
                    continue;
                }
                if (test_support::WalkedCost(ids, costs, kStart, goal) < 0.0) {
                    ++mismatches;
                    continue;
                }
                LexCost walked;
                for (std::size_t i = 0; i + 1 < ids.size(); ++i) {
                    walked = walked +
                             lex(costs.at(std::make_pair(ids[i], ids[i + 1])));
                }
                if (!(walked == best[goal])) ++mismatches;
            }
        }
        EXPECT_EQ(mismatches, 0) << "graph " << index;
        ++index;
    }
}

TEST(SearchVariantsTest, CostOrderedOnlyByACallersComparator) {
    using Indexer = DefaultIndexer<VarNode>;
    using GraphType = Graph<VarNode, OpaqueCost, Indexer>;
    using ContextType = SearchContext<VarNode, OpaqueCost, Indexer>;
    using StrategyType =
        DijkstraStrategy<VarNode, OpaqueCost, Indexer, OpaqueCostLess>;
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        GraphType graph;
        for (int i = 0; i < reference.vertex_count; ++i) graph.AddVertex(VarNode{i});
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst}, OpaqueCost(arc.cost));
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            StrategyType strategy{OpaqueCostLess()};
            return IdsOfValues(
                SearchAlgorithm<StrategyType, VarNode, OpaqueCost, Indexer>::Search(
                    &graph, context, graph.FindVertex(kStart),
                    graph.FindVertex(goal), strategy));
        }), "") << "Dijkstra strategy, graph " << index;
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfValues(AStar::Search(
                &graph, context, kStart, goal,
                [](VarNode, VarNode) { return OpaqueCost(); }, OpaqueCostLess()));
        }), "") << "A*, graph " << index;
        ++index;
    }
}

// Orders OpaqueCost, and throws at the comparison that brings the countdown
// to zero. A countdown of zero never throws.
struct ThrowingLess {
    long* countdown;

    bool operator()(const OpaqueCost& a, const OpaqueCost& b) const {
        if (*countdown > 0 && --*countdown == 0) {
            throw std::runtime_error("comparison failed");
        }
        return a.value < b.value;
    }
};

// An exception from a caller's comparator ends a search wherever it is,
// also while the open list moves a vertex, whose slot number then stays in
// its search info. The context is then used again: the next search on it
// returns a shortest path, as on a new context.
TEST(SearchVariantsTest, AContextIsUsableAfterAComparatorThrew) {
    using Indexer = DefaultIndexer<VarNode>;
    using GraphType = Graph<VarNode, OpaqueCost, Indexer>;
    using ContextType = SearchContext<VarNode, OpaqueCost, Indexer>;
    using StrategyType =
        DijkstraStrategy<VarNode, OpaqueCost, Indexer, ThrowingLess>;
    using Algorithm = SearchAlgorithm<StrategyType, VarNode, OpaqueCost, Indexer>;

    const ReferenceGraph reference = GeneratedGraphs(8u).front();
    const auto costs = reference.CostMap();
    const auto shortest = test_support::ShortestDistances(reference, kStart);
    GraphType graph;
    for (int i = 0; i < reference.vertex_count; ++i) graph.AddVertex(VarNode{i});
    for (const auto& arc : reference.arcs) {
        graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst}, OpaqueCost(arc.cost));
    }

    long countdown = 0;
    const StrategyType strategy{ThrowingLess{&countdown}};
    ContextType context;
    int thrown = 0;
    int wrong = 0;
    for (long comparisons = 1; comparisons <= 1500; ++comparisons) {
        const int64_t goal = 1 + comparisons % (reference.vertex_count - 1);
        countdown = comparisons;
        try {
            Algorithm::Search(&graph, context, graph.FindVertex(kStart),
                              graph.FindVertex(goal), strategy);
        } catch (const std::runtime_error&) {
            ++thrown;
        }
        countdown = 0;
        const auto ids = IdsOfValues(Algorithm::Search(
            &graph, context, graph.FindVertex(kStart), graph.FindVertex(goal),
            strategy));
        if (test_support::WalkedCost(ids, costs, kStart, goal) != shortest[goal]) {
            ++wrong;
        }
    }
    EXPECT_GT(thrown, 100);
    EXPECT_EQ(wrong, 0);
}

// An exception from the copy of a caller's cost type leaves a search as that
// exception, at whichever copy it happens: when a cost is read from an edge,
// kept for a vertex, or handed to the open list as a priority. The context
// is then used again and gives a shortest path.
TEST(SearchVariantsTest, AContextIsUsableAfterACostCopyThrew) {
    using Indexer = DefaultIndexer<VarNode>;
    using GraphType = Graph<VarNode, FragileCost, Indexer>;
    using ContextType = SearchContext<VarNode, FragileCost, Indexer>;

    const ReferenceGraph reference = GeneratedGraphs(8u).front();
    const auto costs = reference.CostMap();
    const auto shortest = test_support::ShortestDistances(reference, kStart);
    GraphType graph;
    for (int i = 0; i < reference.vertex_count; ++i) graph.AddVertex(VarNode{i});
    for (const auto& arc : reference.arcs) {
        graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst}, FragileCost(arc.cost));
    }

    ContextType context;
    int thrown = 0;
    int wrong = 0;
    for (long copies = 1; copies <= 1500; ++copies) {
        const int64_t goal = 1 + copies % (reference.vertex_count - 1);
        FragileCost::countdown = copies;
        try {
            if (copies % 2 == 0) {
                Dijkstra::Search(&graph, context, kStart, goal);
            } else {
                AStar::Search(&graph, context, kStart, goal,
                              [](VarNode, VarNode) { return FragileCost(); });
            }
        } catch (const std::runtime_error&) {
            ++thrown;
        }
        FragileCost::countdown = 0;
        const auto ids =
            IdsOfValues(Dijkstra::Search(&graph, context, kStart, goal));
        if (test_support::WalkedCost(ids, costs, kStart, goal) != shortest[goal]) {
            ++wrong;
        }
    }
    EXPECT_GT(thrown, 100);
    EXPECT_EQ(wrong, 0);
}

TEST(SearchVariantsTest, PointerStates) {
    using GraphType = Graph<VarNode*, double>;
    using ContextType = SearchContext<VarNode*, double, DefaultIndexer<VarNode*>>;
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        std::vector<std::unique_ptr<VarNode>> nodes;
        for (int i = 0; i < reference.vertex_count; ++i) {
            nodes.emplace_back(new VarNode{i});
        }
        GraphType graph;
        for (const auto& node : nodes) graph.AddVertex(node.get());
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(nodes[arc.src].get(), nodes[arc.dst].get(), arc.cost);
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfPointers(Dijkstra::Search(&graph, context, kStart, goal));
        }), "") << "Dijkstra, graph " << index;
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfPointers(
                AStar::Search(&graph, context, kStart, goal,
                              [](VarNode*, VarNode*) { return 0.0; }));
        }), "") << "A*, graph " << index;
        ++index;
    }
}

TEST(SearchVariantsTest, SharedPointerStates) {
    using StateType = std::shared_ptr<VarNode>;
    using GraphType = Graph<StateType, double>;
    using ContextType = SearchContext<StateType, double, DefaultIndexer<StateType>>;
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        std::vector<StateType> nodes;
        for (int i = 0; i < reference.vertex_count; ++i) {
            nodes.push_back(std::make_shared<VarNode>(VarNode{i}));
        }
        GraphType graph;
        for (const auto& node : nodes) graph.AddVertex(node);
        for (const auto& arc : reference.arcs) {
            graph.AddEdge(nodes[arc.src], nodes[arc.dst], arc.cost);
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfPointers(Dijkstra::Search(&graph, context, kStart, goal));
        }), "") << "Dijkstra, graph " << index;
        ++index;
    }
}

// AddUndirectedEdge stores both directions. Adding a pair again, in either
// direction, replaces the cost of both.
TEST(SearchVariantsTest, UndirectedEdges) {
    using GraphType = Graph<VarNode, double>;
    using ContextType = SearchContext<VarNode, double, DefaultIndexer<VarNode>>;
    int index = 0;
    for (const auto& drawn : GeneratedGraphs(8u)) {
        GraphType graph;
        std::map<std::pair<int64_t, int64_t>, double> costs;
        for (int i = 0; i < drawn.vertex_count; ++i) graph.AddVertex(VarNode{i});
        for (const auto& arc : drawn.arcs) {
            graph.AddUndirectedEdge(VarNode{arc.src}, VarNode{arc.dst}, arc.cost);
            costs[std::make_pair(arc.src, arc.dst)] = arc.cost;
            costs[std::make_pair(arc.dst, arc.src)] = arc.cost;
        }
        ReferenceGraph reference;
        reference.vertex_count = drawn.vertex_count;
        for (const auto& entry : costs) {
            reference.arcs.push_back(
                test_support::Arc{entry.first.first, entry.first.second, entry.second});
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            ContextType context;
            return IdsOfValues(Dijkstra::Search(&graph, context, kStart, goal));
        }), "") << "Dijkstra, graph " << index;
        ++index;
    }
}

// A depth-first search does not look at costs, so it returns the same path
// whatever the cost type is: here an unsigned integer and a cost that is not
// a number. The path is the one the recursive reference search returns.
TEST(SearchVariantsTest, DepthFirstSearchIgnoresTheCostType) {
    int index = 0;
    for (const auto& reference : GeneratedGraphs(8u)) {
        Graph<VarNode, unsigned> unsigned_graph;
        Graph<VarNode, LexCost> lex_graph;
        for (int i = 0; i < reference.vertex_count; ++i) {
            unsigned_graph.AddVertex(VarNode{i});
            lex_graph.AddVertex(VarNode{i});
        }
        for (const auto& arc : reference.arcs) {
            unsigned_graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst},
                                   static_cast<unsigned>(arc.cost));
            lex_graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst},
                              LexCost(static_cast<long>(arc.cost) % 3, arc.cost));
        }
        const auto tree = test_support::DepthFirstTreeFrom(reference, kStart);
        int unsigned_mismatches = 0;
        int lex_mismatches = 0;
        for (int64_t goal = 0; goal < reference.vertex_count; ++goal) {
            const auto want = tree.PathTo(goal);
            if (IdsOfValues(DFS::Search(&unsigned_graph, kStart, goal)) != want) {
                ++unsigned_mismatches;
            }
            if (IdsOfValues(DFS::Search(&lex_graph, kStart, goal)) != want) {
                ++lex_mismatches;
            }
        }
        EXPECT_EQ(unsigned_mismatches, 0) << "unsigned costs, graph " << index;
        EXPECT_EQ(lex_mismatches, 0) << "lexicographic costs, graph " << index;
        ++index;
    }
}

// Edges are removed, re-costed and added, and a vertex is removed, between
// rounds of searches that all share one SearchContext.
TEST(SearchVariantsTest, GraphEditedBetweenSearches) {
    using GraphType = Graph<VarNode, double>;
    using ContextType = SearchContext<VarNode, double, DefaultIndexer<VarNode>>;
    // v3.1.0 fails this test with this seed
    std::mt19937 rng(test_support::TestSeed(10u));
    const int n = 30;
    ReferenceGraph drawn = test_support::RandomDigraph(rng, n, 600, 1, 1000);

    GraphType graph;
    std::map<std::pair<int64_t, int64_t>, double> costs = drawn.CostMap();
    for (int i = 0; i < n; ++i) graph.AddVertex(VarNode{i});
    for (const auto& arc : drawn.arcs) {
        graph.AddEdge(VarNode{arc.src}, VarNode{arc.dst}, arc.cost);
    }

    ContextType reused;
    for (int round = 0; round < 8; ++round) {
        for (int edit = 0; edit < 20; ++edit) {
            const int64_t a = rng() % n;
            const int64_t b = rng() % n;
            const double cost = static_cast<double>(1 + rng() % 1000);
            const unsigned choice = rng() % 10;
            if (choice < 4 && !costs.empty()) {
                auto it = costs.begin();
                std::advance(it, rng() % costs.size());
                EXPECT_TRUE(graph.RemoveEdge(VarNode{it->first.first},
                                             VarNode{it->first.second}));
                costs.erase(it);
            } else if (choice < 9) {
                if (a == b) continue;
                // adds the edge, or replaces its cost; brings back a removed vertex
                graph.AddEdge(VarNode{a}, VarNode{b}, cost);
                costs[std::make_pair(a, b)] = cost;
            } else if (a != kStart) {
                graph.RemoveVertex(a);
                for (auto it = costs.begin(); it != costs.end();) {
                    if (it->first.first == a || it->first.second == a) {
                        it = costs.erase(it);
                    } else {
                        ++it;
                    }
                }
            }
        }

        // A removed vertex has no arcs here, so the reference calls it
        // unreachable, and the library returns no path to a missing vertex.
        ReferenceGraph reference;
        reference.vertex_count = n;
        for (const auto& entry : costs) {
            reference.arcs.push_back(
                test_support::Arc{entry.first.first, entry.first.second, entry.second});
        }
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            return IdsOfValues(Dijkstra::Search(&graph, reused, kStart, goal));
        }), "") << "Dijkstra, round " << round;
        EXPECT_EQ(CompareWithReference(reference, [&](int64_t goal) {
            return IdsOfValues(AStar::Search(&graph, reused, kStart, goal,
                                             [](VarNode, VarNode) { return 0.0; }));
        }), "") << "A*, round " << round;
    }
}

// A search that cannot start still resets its context: the vertex it was
// asked for is not in the graph, the graph is null, or there is no goal.
// A context that kept the search before it would answer for this one.
struct StaleContext {
    using GraphType = Graph<VarNode, double>;
    using ContextType = SearchContext<VarNode, double, DefaultIndexer<VarNode>>;

    GraphType graph;
    ContextType context;

    StaleContext() {
        graph.AddEdge(VarNode{0}, VarNode{1}, 1.0);
        graph.AddEdge(VarNode{1}, VarNode{2}, 1.0);
    }

    // Fills the context with a search, runs `call`, and says what the
    // context still holds of the search before; empty if nothing.
    template <typename Call>
    std::string LeftAfter(Call call) {
        context.Reset();
        const auto path = Dijkstra::Search(&graph, context, int64_t{0}, int64_t{2});
        if (path.size() != 3u || context.GetNodesExpanded() == 0u) {
            return "the search that fills the context did not run";
        }
        call(context);
        std::ostringstream left;
        if (context.GetNodesExpanded() != 0u) left << "expanded count; ";
        if (context.HasStartVertex()) left << "start vertex; ";
        if (context.IsMultiGoalSearch()) left << "multi-goal flag; ";
        if (context.GetSearchInfo(2).GetGCost<double>() !=
            CostTraits<double>::infinity()) {
            left << "g cost of vertex 2; ";
        }
        if (context.GetSearchInfo(2).GetParent() != -1) left << "parent of vertex 2; ";
        return left.str();
    }
};

TEST(SearchEntryPointTest, ASearchThatCannotStartResetsTheContext) {
    using GraphType = StaleContext::GraphType;
    using ContextType = StaleContext::ContextType;
    using Strategy = DijkstraStrategy<VarNode, double, DefaultIndexer<VarNode>>;
    using Algorithm = SearchAlgorithm<Strategy, VarNode, double, DefaultIndexer<VarNode>>;
    using VertexIt = GraphType::const_vertex_iterator;
    StaleContext stale;
    const GraphType* graph = &stale.graph;
    const GraphType* none = nullptr;
    const int64_t missing = 99;
    const int64_t here = 0;
    const auto zero = [](VarNode, VarNode) { return 0.0; };
    const std::vector<int64_t> no_goals;
    const std::vector<int64_t> goals{2};

#define EXPECT_RESET(what, expression)                                  \
    EXPECT_EQ(stale.LeftAfter([&](ContextType& context) {               \
        (void)(expression);                                             \
    }), "") << what

    // A start that is not in the graph
    EXPECT_RESET("Dijkstra::Search", Dijkstra::Search(graph, context, missing, here));
    EXPECT_RESET("Dijkstra::SearchAll", Dijkstra::SearchAll(graph, context, missing));
    EXPECT_RESET("Dijkstra::SearchMultiGoal",
                 Dijkstra::SearchMultiGoal(graph, context, missing, goals));
    EXPECT_RESET("Dijkstra::SearchWithResult",
                 Dijkstra::SearchWithResult(graph, context, missing, here));
    EXPECT_RESET("Dijkstra::SearchWithLimits",
                 Dijkstra::SearchWithLimits(graph, context, missing, here,
                                            SearchLimits::MaxExpansions(1)));
    EXPECT_RESET("AStar::Search", AStar::Search(graph, context, missing, here, zero));
    EXPECT_RESET("AStar::SearchMultiGoal",
                 AStar::SearchMultiGoal(graph, context, missing, goals, zero));
    EXPECT_RESET("AStar::SearchWithResult",
                 AStar::SearchWithResult(graph, context, missing, here, zero));
    EXPECT_RESET("AStar::SearchWithLimits",
                 AStar::SearchWithLimits(graph, context, missing, here, zero,
                                         SearchLimits::MaxExpansions(1)));
    EXPECT_RESET("BFS::Search", BFS::Search(graph, context, missing, here));
    EXPECT_RESET("BFS::TraverseAll", BFS::TraverseAll(graph, context, missing));
    EXPECT_RESET("BFS::SearchWithResult",
                 BFS::SearchWithResult(graph, context, missing, here));
    EXPECT_RESET("BFS::SearchMultiGoal",
                 BFS::SearchMultiGoal(graph, context, missing, goals));
    EXPECT_RESET("DFS::Search", DFS::Search(graph, context, missing, here));
    EXPECT_RESET("DFS::TraverseAll", DFS::TraverseAll(graph, context, missing));
    EXPECT_RESET("DFS::SearchWithResult",
                 DFS::SearchWithResult(graph, context, missing, here));
    EXPECT_RESET("DFS::SearchMultiGoal",
                 DFS::SearchMultiGoal(graph, context, missing, goals));

    // A goal that is not in the graph
    EXPECT_RESET("Dijkstra::Search, goal", Dijkstra::Search(graph, context, here, missing));
    EXPECT_RESET("Dijkstra::SearchWithResult, goal",
                 Dijkstra::SearchWithResult(graph, context, here, missing));
    EXPECT_RESET("AStar::SearchWithResult, goal",
                 AStar::SearchWithResult(graph, context, here, missing, zero));
    EXPECT_RESET("AStar::Search, goal", AStar::Search(graph, context, here, missing, zero));
    EXPECT_RESET("BFS::Search, goal", BFS::Search(graph, context, here, missing));
    EXPECT_RESET("DFS::Search, goal", DFS::Search(graph, context, here, missing));
    EXPECT_RESET("BFS::SearchWithLimits, goal",
                 BFS::SearchWithLimits(graph, context, here, missing,
                                       SearchLimits::Unlimited()));
    EXPECT_RESET("DFS::SearchWithLimits, goal",
                 DFS::SearchWithLimits(graph, context, here, missing,
                                       SearchLimits::Unlimited()));

    // No goal
    EXPECT_RESET("Dijkstra::SearchMultiGoal, no goal",
                 Dijkstra::SearchMultiGoal(graph, context, here, no_goals));
    EXPECT_RESET("AStar::SearchMultiGoal, no goal",
                 AStar::SearchMultiGoal(graph, context, here, no_goals, zero));
    EXPECT_RESET("BFS::SearchMultiGoal, no goal",
                 BFS::SearchMultiGoal(graph, context, here, no_goals));
    EXPECT_RESET("DFS::SearchMultiGoal, no goal",
                 DFS::SearchMultiGoal(graph, context, here, no_goals));

    // A null graph: the search throws, and has reset the context before
#define EXPECT_RESET_AND_THROW(what, expression)                        \
    EXPECT_EQ(stale.LeftAfter([&](ContextType& context) {               \
        EXPECT_THROW((void)(expression), InvalidArgumentError) << what; \
    }), "") << what

    EXPECT_RESET_AND_THROW("Dijkstra::Search, null",
                           Dijkstra::Search(none, context, here, here));
    EXPECT_RESET_AND_THROW("Dijkstra::SearchAll, null",
                           Dijkstra::SearchAll(none, context, here));
    EXPECT_RESET_AND_THROW("Dijkstra::SearchMultiGoal, null",
                           Dijkstra::SearchMultiGoal(none, context, here, goals));
    EXPECT_RESET_AND_THROW("Dijkstra::SearchWithResult, null",
                           Dijkstra::SearchWithResult(none, context, here, here));
    EXPECT_RESET_AND_THROW("Dijkstra::SearchWithLimits, null",
                           Dijkstra::SearchWithLimits(
                               none, context, here, here,
                               SearchLimits::MaxExpansions(1)));
    EXPECT_RESET_AND_THROW("AStar::Search, null",
                           AStar::Search(none, context, here, here, zero));
    EXPECT_RESET_AND_THROW("AStar::SearchWithResult, null",
                           AStar::SearchWithResult(none, context, here, here, zero));
    EXPECT_RESET_AND_THROW("AStar::SearchWithLimits, null",
                           AStar::SearchWithLimits(
                               none, context, here, here, zero,
                               SearchLimits::MaxExpansions(1)));
    EXPECT_RESET_AND_THROW("AStar::SearchMultiGoal, null",
                           AStar::SearchMultiGoal(none, context, here, goals, zero));
    EXPECT_RESET_AND_THROW("BFS::Search, null",
                           BFS::Search(none, context, here, here));
    EXPECT_RESET_AND_THROW("DFS::Search, null",
                           DFS::Search(none, context, here, here));
    EXPECT_RESET_AND_THROW("BFS::TraverseAll, null",
                           BFS::TraverseAll(none, context, here));
    EXPECT_RESET_AND_THROW("DFS::TraverseAll, null",
                           DFS::TraverseAll(none, context, here));
    EXPECT_RESET_AND_THROW("BFS::SearchWithResult, null",
                           BFS::SearchWithResult(none, context, here, here));
    EXPECT_RESET_AND_THROW("DFS::SearchWithResult, null",
                           DFS::SearchWithResult(none, context, here, here));
    EXPECT_RESET_AND_THROW("BFS::SearchWithLimits, null",
                           BFS::SearchWithLimits(none, context, here, here,
                                                 SearchLimits::MaxExpansions(1)));
    EXPECT_RESET_AND_THROW("DFS::SearchWithLimits, null",
                           DFS::SearchWithLimits(none, context, here, here,
                                                 SearchLimits::MaxExpansions(1)));
    EXPECT_RESET_AND_THROW("BFS::SearchMultiGoal, null",
                           BFS::SearchMultiGoal(none, context, here, goals));
    EXPECT_RESET_AND_THROW("DFS::SearchMultiGoal, null",
                           DFS::SearchMultiGoal(none, context, here, goals));
    // A null graph with no goal is still a null graph
    EXPECT_RESET_AND_THROW("Dijkstra::SearchMultiGoal, null, no goal",
                           Dijkstra::SearchMultiGoal(none, context, here, no_goals));
    EXPECT_RESET_AND_THROW("AStar::SearchMultiGoal, null, no goal",
                           AStar::SearchMultiGoal(none, context, here, no_goals, zero));
    EXPECT_RESET_AND_THROW("BFS::SearchMultiGoal, null, no goal",
                           BFS::SearchMultiGoal(none, context, here, no_goals));
    EXPECT_RESET_AND_THROW("DFS::SearchMultiGoal, null, no goal",
                           DFS::SearchMultiGoal(none, context, here, no_goals));

    // SearchAlgorithm, which the classes above run on, called by itself
    const Strategy strategy;
    const VertexIt end = graph->vertex_end();
    const VertexIt first = graph->FindVertex(here);
    EXPECT_RESET("SearchAlgorithm::Search",
                 Algorithm::Search(graph, context, end, first, strategy));
    EXPECT_RESET("SearchAlgorithm::SearchWithResult",
                 Algorithm::SearchWithResult(graph, context, end, first, strategy));
    EXPECT_RESET("SearchAlgorithm::SearchWithLimits",
                 Algorithm::SearchWithLimits(graph, context, end, first, strategy,
                                             SearchLimits::Unlimited()));
    EXPECT_RESET("SearchAlgorithm::SearchMultiGoal",
                 Algorithm::SearchMultiGoal(graph, context, end,
                                            std::vector<VertexIt>{first}, strategy));
    EXPECT_RESET("SearchAlgorithm::SearchMultiGoal, no goal",
                 Algorithm::SearchMultiGoal(graph, context, first,
                                            std::vector<VertexIt>(), strategy));
    EXPECT_RESET_AND_THROW(
        "SearchAlgorithm::Search, null",
        Algorithm::Search(none, context, first, first, strategy));
    EXPECT_RESET_AND_THROW(
        "SearchAlgorithm::SearchWithResult, null",
        Algorithm::SearchWithResult(none, context, first, first, strategy));
    EXPECT_RESET_AND_THROW(
        "SearchAlgorithm::SearchWithLimits, null",
        Algorithm::SearchWithLimits(none, context, first, first, strategy,
                                    SearchLimits::MaxExpansions(1)));
    EXPECT_RESET_AND_THROW(
        "SearchAlgorithm::SearchMultiGoal, null",
        Algorithm::SearchMultiGoal(none, context, first,
                                   std::vector<VertexIt>{first}, strategy));
    EXPECT_RESET_AND_THROW(
        "SearchAlgorithm::SearchMultiGoal, null, no goal",
        Algorithm::SearchMultiGoal(none, context, first,
                                   std::vector<VertexIt>(), strategy));
#undef EXPECT_RESET_AND_THROW
#undef EXPECT_RESET
}

}  // namespace
