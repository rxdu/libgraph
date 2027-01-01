/*
 * traversal_search_test.cpp
 *
 * BFS and DFS through SearchWithResult, SearchWithLimits and SearchMultiGoal,
 * at the places a generated graph does not put a search: no graph, a vertex
 * that is not in it, a start that is the goal, a goal list with nothing to
 * find, and the moment a limit stops a search. search_reference_test.cpp
 * compares the same entry points with a reference on generated graphs.
 *
 * SearchBudget, which decides when a limit stops a search, runs here on a
 * clock the test sets, so the timeout is tested without waiting.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <thread>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/traversal_support.hpp"

using namespace xmotion;

namespace traversal_search_test {

// A cost type that is not arithmetic and cannot be made from a number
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

}  // namespace traversal_search_test

namespace xmotion {
template <>
struct CostTraits<traversal_search_test::PairCost> {
    static traversal_search_test::PairCost infinity() {
        return traversal_search_test::PairCost(std::numeric_limits<int>::max(),
                                               std::numeric_limits<int>::max());
    }
};
}  // namespace xmotion

namespace {

using traversal_search_test::PairCost;

struct Node {
    int64_t id;
};

using Indexer = DefaultIndexer<Node>;
using GraphType = Graph<Node, double, Indexer>;
using ContextType = SearchContext<Node, double, Indexer>;

std::vector<int64_t> Ids(const Path<Node>& path) {
    std::vector<int64_t> ids;
    for (const auto& node : path) ids.push_back(node.id);
    return ids;
}

// 0 -> 1 -> 2 -> 3 with edge costs 10, 20 and 30, and vertex 9 with no edge.
// BFS and DFS both count four expansions on the way from 0 to 3: BFS takes
// 0, 1 and 2 from its queue and counts 3 when it reaches it; DFS counts each
// of the four as it reaches it.
GraphType MakeChain() {
    GraphType graph;
    graph.AddEdge(Node{0}, Node{1}, 10.0);
    graph.AddEdge(Node{1}, Node{2}, 20.0);
    graph.AddEdge(Node{2}, Node{3}, 30.0);
    graph.AddVertex(Node{9});
    return graph;
}

bool Reached(const ContextType& context, int64_t id) {
    return context.HasSearchInfo(id) && context.GetSearchInfo(id).GetChecked();
}

template <typename Traversal>
class TraversalSearchTest : public ::testing::Test {};

using Traversals = ::testing::Types<BFS, DFS>;
TYPED_TEST_SUITE(TraversalSearchTest, Traversals);

TYPED_TEST(TraversalSearchTest, ResultCarriesThePathItsCostAndTheExpansions) {
    const GraphType graph = MakeChain();
    ContextType context;
    const auto result =
        TypeParam::SearchWithResult(&graph, context, int64_t{0}, int64_t{3});
    EXPECT_TRUE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2, 3}));
    EXPECT_EQ(result.total_cost, 60.0);
    EXPECT_EQ(result.nodes_expanded, 4u);
}

// docs/adr/0004: each vertex reached is checked, the goal included
TYPED_TEST(TraversalSearchTest, TheGoalIsCheckedAfterTheSearch) {
    const GraphType graph = MakeChain();
    ContextType context;
    TypeParam::Search(graph, context, Node{0}, Node{3});
    EXPECT_TRUE(Reached(context, 3));
}

// BFS leaves each vertex it reached checked, the goal included
TEST(BfsContextTest, EveryVertexReachedIsChecked) {
    const GraphType graph = MakeChain();
    ContextType context;
    ASSERT_TRUE(
        BFS::SearchWithResult(&graph, context, int64_t{0}, int64_t{3}).found);
    for (int64_t id = 0; id <= 3; ++id) {
        EXPECT_TRUE(Reached(context, id)) << "vertex " << id;
    }
}

// No graph is an error of the caller's, not "no path"
TYPED_TEST(TraversalSearchTest, NoGraphThrows) {
    const GraphType* none = nullptr;
    ContextType context;
    const std::vector<int64_t> goals{3};

    EXPECT_THROW(TypeParam::Search(none, context, int64_t{0}, int64_t{3}),
                 InvalidArgumentError);
    EXPECT_THROW(TypeParam::Search(none, int64_t{0}, int64_t{3}),
                 InvalidArgumentError);
    EXPECT_THROW(
        TypeParam::SearchWithResult(none, context, int64_t{0}, int64_t{3}),
        InvalidArgumentError);
    EXPECT_THROW(TypeParam::SearchWithLimits(none, context, int64_t{0},
                                             int64_t{3},
                                             SearchLimits::MaxExpansions(1)),
                 InvalidArgumentError);
    EXPECT_THROW(TypeParam::SearchMultiGoal(none, context, int64_t{0}, goals),
                 InvalidArgumentError);
    EXPECT_THROW(TypeParam::TraverseAll(none, context, int64_t{0}),
                 InvalidArgumentError);
    EXPECT_THROW(TypeParam::IsReachable(none, int64_t{0}, int64_t{3}),
                 InvalidArgumentError);
}

TYPED_TEST(TraversalSearchTest, AVertexOutsideTheGraphGivesAnEmptyResult) {
    const GraphType graph = MakeChain();
    ContextType context;

    EXPECT_FALSE(TypeParam::IsReachable(&graph, int64_t{7}, int64_t{3}));
    EXPECT_FALSE(TypeParam::IsReachable(&graph, int64_t{0}, int64_t{7}));
    EXPECT_FALSE(TypeParam::IsReachable(&graph, int64_t{7}, int64_t{8}));
    EXPECT_FALSE(TypeParam::IsReachable(&graph, int64_t{7}, int64_t{7}));

    const auto no_start =
        TypeParam::SearchWithResult(&graph, context, int64_t{7}, int64_t{3});
    EXPECT_FALSE(no_start.found);
    EXPECT_EQ(no_start.nodes_expanded, 0u);

    const auto no_goal = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{7}, SearchLimits::MaxExpansions(2));
    EXPECT_FALSE(no_goal.found);
    EXPECT_FALSE(no_goal.limit_reached);
    EXPECT_EQ(no_goal.nodes_expanded, 0u);

    const std::vector<int64_t> goals{3};
    const auto multi =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{7}, goals);
    EXPECT_FALSE(multi.found);
    EXPECT_EQ(multi.nodes_expanded, 0u);
}

// The start is always expanded, so a limit of one expansion finds a goal
// that is the start.
TYPED_TEST(TraversalSearchTest, AStartThatIsTheGoalIsFoundWithOneExpansion) {
    const GraphType graph = MakeChain();
    for (const SearchLimits& limits :
         {SearchLimits::Unlimited(), SearchLimits::MaxExpansions(1)}) {
        ContextType context;
        const auto result = TypeParam::SearchWithLimits(
            &graph, context, int64_t{2}, int64_t{2}, limits);
        EXPECT_TRUE(result.found);
        EXPECT_FALSE(result.limit_reached);
        EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{2}));
        EXPECT_EQ(result.total_cost, 0.0);
        EXPECT_EQ(result.nodes_expanded, 1u);
        EXPECT_TRUE(Reached(context, 2));
    }
}

TYPED_TEST(TraversalSearchTest, AGoalOutOfReachIsNotALimitStop) {
    const GraphType graph = MakeChain();
    ContextType context;
    // Four vertices can be reached from 0. A limit of four lets the search
    // reach all of them, so it ends because nothing is left, not at the limit.
    const auto result = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{9}, SearchLimits::MaxExpansions(4));
    EXPECT_FALSE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_TRUE(result.path.empty());
    EXPECT_EQ(result.total_cost, 0.0);
    EXPECT_EQ(result.nodes_expanded, 4u);
}

TYPED_TEST(TraversalSearchTest, AGoalOutOfReachBeyondTheLimitIsALimitStop) {
    const GraphType graph = MakeChain();
    ContextType context;
    const auto result = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{9}, SearchLimits::MaxExpansions(3));
    EXPECT_FALSE(result.found);
    EXPECT_TRUE(result.limit_reached);
    EXPECT_EQ(result.nodes_expanded, 3u);
}

// The search needs four expansions. With four it finds the goal.
TYPED_TEST(TraversalSearchTest, ALimitOfTheExpansionsNeededFindsTheGoal) {
    const GraphType graph = MakeChain();
    ContextType context;
    const auto result = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{3}, SearchLimits::MaxExpansions(4));
    EXPECT_TRUE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_EQ(result.nodes_expanded, 4u);
    EXPECT_EQ(result.total_cost, 60.0);
}

// With three, the search stops when the goal is the next vertex to count.
// It reports the limit, counts no more than the limit, and leaves the goal
// unreached in the context.
TYPED_TEST(TraversalSearchTest, ALimitOneBelowStopsBeforeTheGoalIsCounted) {
    const GraphType graph = MakeChain();
    ContextType context;
    const auto result = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{3}, SearchLimits::MaxExpansions(3));
    EXPECT_FALSE(result.found);
    EXPECT_TRUE(result.limit_reached);
    EXPECT_TRUE(result.path.empty());
    EXPECT_EQ(result.total_cost, 0.0);
    EXPECT_EQ(result.nodes_expanded, 3u);
    EXPECT_TRUE(Reached(context, 2));
    EXPECT_FALSE(Reached(context, 3));
}

TYPED_TEST(TraversalSearchTest, AnUnlimitedSearchWithLimitsIsSearchWithResult) {
    const GraphType graph = MakeChain();
    ContextType context;
    const auto result = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{3}, SearchLimits::Unlimited());
    EXPECT_TRUE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_EQ(result.nodes_expanded, 4u);
}

// Whether a 1 ms timeout stops this search depends on the machine, so the
// test asserts only what holds either way: the goal can be reached, so the
// search either finds it or reports that the limit stopped it.
TYPED_TEST(TraversalSearchTest, ATimeoutEitherFindsTheGoalOrReportsTheLimit) {
    const int length = 20000;
    GraphType graph;
    for (int i = 0; i + 1 < length; ++i) {
        graph.AddEdge(Node{i}, Node{i + 1}, 1.0);
    }
    ContextType context;
    const auto result = TypeParam::SearchWithLimits(
        &graph, context, int64_t{0}, int64_t{length - 1},
        SearchLimits::Timeout(1));
    EXPECT_NE(result.found, result.limit_reached);
    if (result.found) {
        EXPECT_EQ(result.path.size(), static_cast<std::size_t>(length));
    } else {
        EXPECT_TRUE(result.path.empty());
        EXPECT_LT(result.nodes_expanded, static_cast<std::size_t>(length));
    }
}

TYPED_TEST(TraversalSearchTest, MultiGoalReportsThePlaceOfTheGoalInTheList) {
    const GraphType graph = MakeChain();
    ContextType context;
    // 7 is not in the graph, 9 cannot be reached, and 2 is named twice
    const std::vector<int64_t> goals{7, 9, 2, 3, 2};
    const auto result =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{0}, goals);
    EXPECT_TRUE(result.found);
    EXPECT_EQ(result.goal_vertex_id, 2);
    EXPECT_EQ(result.goal_index, 2u);
    EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2}));
    EXPECT_EQ(result.total_cost, 30.0);
    EXPECT_EQ(result.nodes_expanded, 3u);
}

TYPED_TEST(TraversalSearchTest, MultiGoalFindsAStartThatIsAGoal) {
    const GraphType graph = MakeChain();
    ContextType context;
    const std::vector<int64_t> goals{3, 0};
    const auto result =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{0}, goals);
    EXPECT_TRUE(result.found);
    EXPECT_EQ(result.goal_vertex_id, 0);
    EXPECT_EQ(result.goal_index, 1u);
    EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0}));
    EXPECT_EQ(result.total_cost, 0.0);
    EXPECT_EQ(result.nodes_expanded, 1u);
}

TYPED_TEST(TraversalSearchTest, MultiGoalWithNothingToFindGivesAnEmptyResult) {
    const GraphType graph = MakeChain();
    ContextType context;

    const std::vector<int64_t> none;
    const auto no_goals =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{0}, none);
    EXPECT_FALSE(no_goals.found);
    EXPECT_EQ(no_goals.nodes_expanded, 0u);

    const std::vector<int64_t> outside{7, 8};
    const auto no_vertex =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{0}, outside);
    EXPECT_FALSE(no_vertex.found);
    EXPECT_EQ(no_vertex.nodes_expanded, 0u);

    const std::vector<int64_t> out_of_reach{9};
    const auto unreachable =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{0}, out_of_reach);
    EXPECT_FALSE(unreachable.found);
    EXPECT_EQ(unreachable.goal_vertex_id, -1);
    EXPECT_TRUE(unreachable.path.empty());
    EXPECT_EQ(unreachable.total_cost, 0.0);
    EXPECT_EQ(unreachable.nodes_expanded, 4u);
}

TYPED_TEST(TraversalSearchTest, TheReferenceFormsGiveTheResultsOfThePointerForms) {
    const GraphType graph = MakeChain();
    const std::vector<int64_t> goals{9, 3};
    ContextType by_pointer;
    ContextType by_reference;

    const auto result = TypeParam::SearchWithResult(graph, by_reference,
                                                    int64_t{0}, int64_t{3});
    const auto want = TypeParam::SearchWithResult(&graph, by_pointer,
                                                  int64_t{0}, int64_t{3});
    EXPECT_EQ(Ids(result.path), Ids(want.path));
    EXPECT_EQ(result.total_cost, want.total_cost);
    EXPECT_EQ(result.nodes_expanded, want.nodes_expanded);
    EXPECT_TRUE(result.found);

    const auto limited = TypeParam::SearchWithLimits(
        graph, by_reference, int64_t{0}, int64_t{3},
        SearchLimits::MaxExpansions(2));
    EXPECT_FALSE(limited.found);
    EXPECT_TRUE(limited.limit_reached);
    EXPECT_EQ(limited.nodes_expanded, 2u);

    const auto multi =
        TypeParam::SearchMultiGoal(graph, by_reference, int64_t{0}, goals);
    EXPECT_TRUE(multi.found);
    EXPECT_EQ(multi.goal_vertex_id, 3);
    EXPECT_EQ(multi.goal_index, 1u);
    EXPECT_EQ(multi.total_cost, 60.0);
}

// total_cost is a sum of edge costs, so it needs only operator+ of the cost
// type: no number is converted to a cost.
TYPED_TEST(TraversalSearchTest, TheCostOfThePathIsSummedForACostThatIsNoNumber) {
    Graph<Node, PairCost, Indexer> graph;
    graph.AddEdge(Node{0}, Node{1}, PairCost(1, 10));
    graph.AddEdge(Node{1}, Node{2}, PairCost(2, 20));
    SearchContext<Node, PairCost, Indexer> context;

    const auto result =
        TypeParam::SearchWithResult(&graph, context, int64_t{0}, int64_t{2});
    EXPECT_TRUE(result.found);
    EXPECT_TRUE(result.total_cost == PairCost(3, 30));

    const std::vector<int64_t> goals{2};
    const auto multi =
        TypeParam::SearchMultiGoal(&graph, context, int64_t{0}, goals);
    EXPECT_TRUE(multi.found);
    EXPECT_TRUE(multi.total_cost == PairCost(3, 30));
}

// BFS stops at a goal with the fewest edges from the start; DFS stops at the
// first goal on the branch it follows first.
//
//   0 -> 1 -> 2 -> 3      edges of 0 in this order: to 1, then to 4
//   0 -> 4
TEST(TraversalMultiGoalTest, BfsStopsAtTheNearestGoalAndDfsAtTheFirstOnItsBranch) {
    GraphType graph;
    graph.AddEdge(Node{0}, Node{1}, 1.0);
    graph.AddEdge(Node{0}, Node{4}, 1.0);
    graph.AddEdge(Node{1}, Node{2}, 1.0);
    graph.AddEdge(Node{2}, Node{3}, 1.0);
    const std::vector<int64_t> goals{3, 4};

    ContextType context;
    const auto breadth = BFS::SearchMultiGoal(&graph, context, int64_t{0}, goals);
    EXPECT_EQ(breadth.goal_vertex_id, 4);
    EXPECT_EQ(breadth.goal_index, 1u);
    EXPECT_EQ(Ids(breadth.path), (std::vector<int64_t>{0, 4}));

    const auto depth = DFS::SearchMultiGoal(&graph, context, int64_t{0}, goals);
    EXPECT_EQ(depth.goal_vertex_id, 3);
    EXPECT_EQ(depth.goal_index, 0u);
    EXPECT_EQ(Ids(depth.path), (std::vector<int64_t>{0, 1, 2, 3}));
}

// A clock the test sets. It counts how often it is read.
struct SetClock {
    using duration = std::chrono::milliseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = std::chrono::time_point<SetClock>;
    static const bool is_steady = true;

    static time_point now() {
        ++reads;
        return time_point(duration(now_ms));
    }

    static void Set(rep ms) {
        now_ms = ms;
        reads = 0;
    }

    static rep now_ms;
    static int reads;
};

SetClock::rep SetClock::now_ms = 0;
int SetClock::reads = 0;

using Budget = traversal::SearchBudget<SetClock>;

TEST(SearchBudgetTest, WithoutLimitsItIsNeverExhausted) {
    SetClock::Set(0);
    const Budget budget(SearchLimits::Unlimited());
    SetClock::Set(1000000);
    for (std::size_t count : {0u, 1u, 100u, 1000000u}) {
        EXPECT_FALSE(budget.Exhausted(count)) << count;
    }
    EXPECT_EQ(SetClock::reads, 0);
    EXPECT_FALSE(traversal::NoBudget().Exhausted(1000000));
}

TEST(SearchBudgetTest, ItIsExhaustedWhenTheCountReachesTheMaximum) {
    SetClock::Set(0);
    const Budget budget(SearchLimits::MaxExpansions(5));
    SetClock::reads = 0;
    EXPECT_FALSE(budget.Exhausted(0));
    EXPECT_FALSE(budget.Exhausted(4));
    EXPECT_TRUE(budget.Exhausted(5));
    EXPECT_TRUE(budget.Exhausted(6));
    EXPECT_EQ(SetClock::reads, 0);
}

TEST(SearchBudgetTest, ItIsExhaustedWhenTheTimeoutHasPassed) {
    SetClock::Set(500);
    const Budget budget(SearchLimits::Timeout(10));
    SetClock::Set(509);
    EXPECT_FALSE(budget.Exhausted(1));
    SetClock::Set(510);
    EXPECT_TRUE(budget.Exhausted(1));
    EXPECT_TRUE(budget.Exhausted(101));
}

// A search expands its start whatever its limits: at a count of 0 no budget
// is exhausted, and the clock is not read.
TEST(SearchBudgetTest, ItIsNotExhaustedBeforeTheStartIsExpanded) {
    SetClock::Set(0);
    SearchLimits both;
    both.max_expansions = 0;
    both.timeout_ms = 0;
    for (const SearchLimits& limits :
         {SearchLimits::MaxExpansions(0), SearchLimits::Timeout(0),
          SearchLimits::Timeout(10), both}) {
        const Budget budget(limits);
        SetClock::Set(1000);  // long past the timeout
        SetClock::reads = 0;
        EXPECT_FALSE(budget.Exhausted(0));
        EXPECT_EQ(SetClock::reads, 0);
        SetClock::Set(0);
    }
}

// Zero is a limit: no expansion, or no time, is left after the start. A
// timeout of 0 has passed at every count and needs no look at the clock.
TEST(SearchBudgetTest, ALimitOfZeroIsExhaustedAfterTheStart) {
    SetClock::Set(0);
    const Budget no_expansions(SearchLimits::MaxExpansions(0));
    const Budget no_time(SearchLimits::Timeout(0));
    SetClock::reads = 0;
    for (std::size_t count : {1u, 2u, 100u, 101u, 102u}) {
        EXPECT_TRUE(no_expansions.Exhausted(count)) << count;
        EXPECT_TRUE(no_time.Exhausted(count)) << count;
    }
    EXPECT_EQ(SetClock::reads, 0);
}

TEST(SearchBudgetTest, TheClockIsReadOnlyEveryHundredthExpansion) {
    SetClock::Set(0);
    const Budget budget(SearchLimits::Timeout(10));
    SetClock::Set(1000);  // long past the timeout
    // Every count from the second to the hundredth, so that no shorter
    // period passes: a period that divides 100 reads the clock inside it
    for (std::size_t count = 2; count <= 100; ++count) {
        EXPECT_FALSE(budget.Exhausted(count)) << count;
    }
    EXPECT_EQ(SetClock::reads, 0);
    EXPECT_TRUE(budget.Exhausted(101));
    EXPECT_EQ(SetClock::reads, 1);
    for (std::size_t count = 102; count <= 200; ++count) {
        EXPECT_FALSE(budget.Exhausted(count)) << count;
    }
    EXPECT_EQ(SetClock::reads, 1);
    EXPECT_TRUE(budget.Exhausted(201));
    EXPECT_EQ(SetClock::reads, 2);
}

TEST(SearchBudgetTest, EitherLimitExhaustsIt) {
    SetClock::Set(0);
    SearchLimits limits;
    limits.max_expansions = 150;
    limits.timeout_ms = 10;
    const Budget budget(limits);
    EXPECT_FALSE(budget.Exhausted(1));
    EXPECT_TRUE(budget.Exhausted(150));
    SetClock::Set(10);
    EXPECT_TRUE(budget.Exhausted(1));
    EXPECT_FALSE(budget.Exhausted(2));
}

// The time is before the moment the budget was made: no timeout has passed.
TEST(SearchBudgetTest, ATimeBeforeTheBudgetWasMadeIsNotPastTheTimeout) {
    SetClock::Set(500);
    const Budget budget(SearchLimits::Timeout(10));
    SetClock::Set(400);
    EXPECT_FALSE(budget.Exhausted(1));
}

// SearchLimits::timeout_ms is a size_t, which holds more milliseconds than
// the clock counts. Such a timeout has passed at no time the clock can show.
// One the clock can just count passes at that tick and not one before. The
// largest size_t is kNoLimit, for which the clock is not read at all.
TEST(SearchBudgetTest, ATimeoutOfAnySizeIsComparedWithoutOverflow) {
    const SetClock::rep latest = std::numeric_limits<SetClock::rep>::max();
    const std::size_t largest = std::numeric_limits<std::size_t>::max();
    for (std::size_t timeout :
         {largest, largest - 1, largest / 2 + 1, largest / 2}) {
        SetClock::Set(0);
        const Budget budget(SearchLimits::Timeout(timeout));
        EXPECT_FALSE(budget.Exhausted(1)) << timeout;
        SetClock::Set(latest - 1);
        EXPECT_EQ(budget.Exhausted(1),
                  static_cast<std::uintmax_t>(latest - 1) >= timeout)
            << timeout;
        SetClock::Set(latest);
        EXPECT_EQ(budget.Exhausted(1),
                  static_cast<std::uintmax_t>(latest) >= timeout)
            << timeout;
    }
}

// A depth-first search passes over the edges to vertices it has reached, and
// there can be any number of them between two expansions. It asks the budget
// at each, with its count of them.
TEST(SearchBudgetTest, BetweenExpansionsTheClockIsReadEveryHundredthStep) {
    SetClock::Set(0);
    const Budget budget(SearchLimits::Timeout(10));
    SetClock::Set(1000);  // long past the timeout
    // Every step of two full periods, so that no shorter period passes
    for (std::size_t step = 1; step <= 99; ++step) {
        EXPECT_FALSE(budget.TimedOutBetweenExpansions(step)) << step;
    }
    EXPECT_EQ(SetClock::reads, 0);
    EXPECT_TRUE(budget.TimedOutBetweenExpansions(100));
    EXPECT_EQ(SetClock::reads, 1);
    for (std::size_t step = 101; step <= 199; ++step) {
        EXPECT_FALSE(budget.TimedOutBetweenExpansions(step)) << step;
    }
    EXPECT_EQ(SetClock::reads, 1);
    EXPECT_TRUE(budget.TimedOutBetweenExpansions(200));
    EXPECT_EQ(SetClock::reads, 2);
}

TEST(SearchBudgetTest, BetweenExpansionsATimeoutThatHasNotPassedStopsNothing) {
    SetClock::Set(500);
    const Budget budget(SearchLimits::Timeout(10));
    SetClock::Set(509);
    EXPECT_FALSE(budget.TimedOutBetweenExpansions(100));
    EXPECT_EQ(SetClock::reads, 1);
    SetClock::Set(510);
    EXPECT_TRUE(budget.TimedOutBetweenExpansions(100));
}

// The clock is read as often late in a search as at its start
TEST(SearchBudgetTest, TheClockIsReadHoweverLongTheSearch) {
    SetClock::Set(0);
    const Budget budget(SearchLimits::Timeout(10));
    SetClock::Set(1000);
    for (std::size_t count = 100; count <= 10000000; count += 100) {
        ASSERT_TRUE(budget.Exhausted(count + 1)) << count;
        ASSERT_TRUE(budget.TimedOutBetweenExpansions(count)) << count;
    }
    EXPECT_EQ(SetClock::reads, 200000);
}

// Without a timeout the clock is never read, and a maximum of expansions
// says nothing about a step that expands nothing.
TEST(SearchBudgetTest, BetweenExpansionsOnlyATimeoutCounts) {
    SetClock::Set(0);
    const Budget unlimited(SearchLimits::Unlimited());
    const Budget few(SearchLimits::MaxExpansions(1));
    SetClock::Set(1000000);
    for (std::size_t step = 1; step <= 300; ++step) {
        EXPECT_FALSE(unlimited.TimedOutBetweenExpansions(step)) << step;
        EXPECT_FALSE(few.TimedOutBetweenExpansions(step)) << step;
    }
    EXPECT_EQ(SetClock::reads, 0);
    EXPECT_FALSE(traversal::NoBudget().TimedOutBetweenExpansions(100));
}

// A cost whose default constructor waits once, when the test says so. A
// depth-first search reads no cost; it makes one when it first meets a
// vertex, which is the only code of the caller it runs.
struct WaitingCost {
    static int made;
    static int wait_at;  // the number of the construction that waits
    static std::chrono::milliseconds wait;
    static bool waited;

    WaitingCost() {
        if (++made == wait_at) {
            std::this_thread::sleep_for(wait);
            waited = true;
        }
    }
    explicit WaitingCost(double) {}
    // The result of a search sums the costs of its path
    WaitingCost operator+(const WaitingCost&) const { return WaitingCost(0.0); }
};
int WaitingCost::made = 0;
int WaitingCost::wait_at = 0;
std::chrono::milliseconds WaitingCost::wait(0);
bool WaitingCost::waited = false;

// What a depth-first search with a timeout of 20 ms reports when the timeout
// passes while it still expands, after its one reading of the clock for
// fewer than 101 expansions, and nothing is left but the way back.
//
// The graph is a chain of `last` + 1 vertices, whose first edges lead on,
// and `edges_back` further edges that lead back to vertices the search has
// reached. The goal is a vertex no edge leads to.
//
// A cost type of the test waits 30 ms on the clock the search reads, so the
// timeout has passed on a machine of any speed. A machine that stalls for
// 20 ms before the search first reads the clock stops the search before the
// wait; the search is then run again, three times at most.
struct WayBack {
    bool waited;
    bool found;
    bool limit_reached;
    std::size_t nodes_expanded;
};

template <typename Search, typename AddEdgesBack>
WayBack SearchWithATimeoutThatPassesBeforeTheWayBack(int64_t last,
                                                    AddEdgesBack add_edges_back) {
    Graph<Node, WaitingCost, Indexer> graph;
    for (int64_t i = 0; i < last; ++i) {
        graph.AddEdge(Node{i}, Node{i + 1}, WaitingCost(1.0));
    }
    add_edges_back(graph);
    graph.AddVertex(Node{1000});

    WayBack way_back{};
    for (int attempt = 0; attempt < 3 && !way_back.waited; ++attempt) {
        SearchContext<Node, WaitingCost, Indexer> context;
        WaitingCost::made = 0;
        WaitingCost::waited = false;
        WaitingCost::wait = std::chrono::milliseconds(30);
        // After the search has met its second vertex and asked the clock,
        // and before it has met its last
        WaitingCost::wait_at = 40;
        const auto result = Search::SearchWithLimits(
            &graph, context, int64_t{0}, int64_t{1000},
            SearchLimits::Timeout(20));
        WaitingCost::wait_at = 0;
        way_back = WayBack{WaitingCost::waited, result.found,
                           result.limit_reached, result.nodes_expanded};
    }
    return way_back;
}

// The way back holds thousands of edges to vertices the search has reached.
// The search stops there and reports the limit. It ran to its end and
// reported "cannot be reached", however long the way back took.
TEST(DfsTimeoutTest, TheTimeoutIsAskedAtTheEdgesTheSearchPassesOver) {
    const int64_t last = 80;  // fewer than SearchBudget::kClockPeriod
    const WayBack way_back = SearchWithATimeoutThatPassesBeforeTheWayBack<DFS>(
        last, [last](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t i = 2; i <= last; ++i) {
                for (int64_t back = 0; back + 1 < i; ++back) {
                    graph.AddEdge(Node{i}, Node{back}, WaitingCost(1.0));
                }
            }
        });
    ASSERT_TRUE(way_back.waited);
    EXPECT_FALSE(way_back.found);
    EXPECT_TRUE(way_back.limit_reached);
}

// A step back to the parent is a step that expands nothing, as an edge
// passed over is, and the timeout is asked at it. The last step back ends
// the search, which then reports what it found and no limit.
//
// The chain has 81 vertices, so 80 steps back come before the last. With 19
// edges passed over the search makes 99 steps before its end and reads no
// clock; with 20 it reads the clock at its hundredth step.
TEST(DfsTimeoutTest, TheTimeoutIsAskedAtTheStepsBackExceptTheLast) {
    const int64_t last = 80;
    const auto edges_back = [last](int64_t count) {
        return [last, count](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t back = 0; back < count; ++back) {
                graph.AddEdge(Node{last}, Node{back}, WaitingCost(1.0));
            }
        };
    };

    const WayBack ends = SearchWithATimeoutThatPassesBeforeTheWayBack<DFS>(
        last, edges_back(19));
    ASSERT_TRUE(ends.waited);
    EXPECT_FALSE(ends.found);
    EXPECT_FALSE(ends.limit_reached);
    EXPECT_EQ(ends.nodes_expanded, 81u);

    const WayBack stops = SearchWithATimeoutThatPassesBeforeTheWayBack<DFS>(
        last, edges_back(20));
    ASSERT_TRUE(stops.waited);
    EXPECT_FALSE(stops.found);
    EXPECT_TRUE(stops.limit_reached);
    EXPECT_EQ(stops.nodes_expanded, 81u);

    // One more edge passed over: the hundredth step is still met, which it
    // would not be if a step back counted twice
    const WayBack odd = SearchWithATimeoutThatPassesBeforeTheWayBack<DFS>(
        last, edges_back(21));
    ASSERT_TRUE(odd.waited);
    EXPECT_TRUE(odd.limit_reached);
}

// The steps are counted over the whole search, and not from one expansion to
// the next. Here each vertex passes over two edges before it leads on: more
// than 100 before the last expansion, and only 82 steps after it.
TEST(DfsTimeoutTest, TheStepsAreCountedOverAllExpansions) {
    const int64_t last = 80;
    const WayBack way_back = SearchWithATimeoutThatPassesBeforeTheWayBack<DFS>(
        last, [last](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t i = 2; i <= last; ++i) {
                // The edge that leads on comes last
                if (i < last) graph.RemoveEdge(Node{i}, Node{i + 1});
                graph.AddEdge(Node{i}, Node{i - 1}, WaitingCost(1.0));
                graph.AddEdge(Node{i}, Node{i - 2}, WaitingCost(1.0));
                if (i < last) {
                    graph.AddEdge(Node{i}, Node{i + 1}, WaitingCost(1.0));
                }
            }
        });
    ASSERT_TRUE(way_back.waited);
    EXPECT_FALSE(way_back.found);
    EXPECT_TRUE(way_back.limit_reached);
    EXPECT_LT(way_back.nodes_expanded, 81u);
}

// The edges of the start count as those of any other vertex: 80 steps back
// to the start, and the hundredth step is an edge of the start.
TEST(DfsTimeoutTest, TheEdgesOfTheStartAreCounted) {
    const WayBack way_back = SearchWithATimeoutThatPassesBeforeTheWayBack<DFS>(
        80, [](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t to = 2; to < 22; ++to) {
                graph.AddEdge(Node{0}, Node{to}, WaitingCost(1.0));
            }
        });
    ASSERT_TRUE(way_back.waited);
    EXPECT_FALSE(way_back.found);
    EXPECT_TRUE(way_back.limit_reached);
    EXPECT_EQ(way_back.nodes_expanded, 81u);
}

// A breadth-first search reads the clock once in 100 expansions, and an
// expansion looks at every edge of its vertex. It also counts the edges it
// looks at and reads the clock at every hundredth, so that the time between
// two readings does not grow with the number of edges of a vertex
// (docs/adr/0022).
//
// The graph and the wait are those of the depth-first tests above. The
// search expands 81 vertices, fewer than it takes to read the clock a second
// time by its count of expansions.
TEST(BfsTimeoutTest, TheTimeoutIsAskedAtTheEdgesTheSearchLooksAt) {
    const int64_t last = 80;
    const WayBack many = SearchWithATimeoutThatPassesBeforeTheWayBack<BFS>(
        last, [last](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t i = 2; i <= last; ++i) {
                for (int64_t back = 0; back + 1 < i; ++back) {
                    graph.AddEdge(Node{i}, Node{back}, WaitingCost(1.0));
                }
            }
        });
    ASSERT_TRUE(many.waited);
    EXPECT_FALSE(many.found);
    EXPECT_TRUE(many.limit_reached);
}

// The chain has 80 edges. With 19 more the search looks at 99 edges and
// reads no clock for them: it ends and reports no limit. With 20 more it
// reads the clock at its hundredth edge, the last one, and reports the limit.
TEST(BfsTimeoutTest, TheClockIsReadAtTheHundredthEdge) {
    const int64_t last = 80;
    const auto edges_back = [last](int64_t count) {
        return [last, count](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t back = 0; back < count; ++back) {
                graph.AddEdge(Node{last}, Node{back}, WaitingCost(1.0));
            }
        };
    };

    const WayBack ends = SearchWithATimeoutThatPassesBeforeTheWayBack<BFS>(
        last, edges_back(19));
    ASSERT_TRUE(ends.waited);
    EXPECT_FALSE(ends.found);
    EXPECT_FALSE(ends.limit_reached);
    EXPECT_EQ(ends.nodes_expanded, 81u);

    const WayBack stops = SearchWithATimeoutThatPassesBeforeTheWayBack<BFS>(
        last, edges_back(20));
    ASSERT_TRUE(stops.waited);
    EXPECT_FALSE(stops.found);
    EXPECT_TRUE(stops.limit_reached);
    EXPECT_EQ(stops.nodes_expanded, 81u);
}

// A search that the timeout stops at an edge goes no further. Vertex 50 has
// its edge along the chain and 60 edges back, so the hundredth edge of the
// search is one of them: the search stops there, with vertex 50 as the
// last of its 51 expansions.
TEST(BfsTimeoutTest, TheSearchStopsAtTheEdgeWhereItFindsTheTimeoutPassed) {
    const WayBack stops = SearchWithATimeoutThatPassesBeforeTheWayBack<BFS>(
        80, [](Graph<Node, WaitingCost, Indexer>& graph) {
            for (int64_t back = 0; back < 60; ++back) {
                graph.AddEdge(Node{50}, Node{back}, WaitingCost(1.0));
            }
        });
    ASSERT_TRUE(stops.waited);
    EXPECT_FALSE(stops.found);
    EXPECT_TRUE(stops.limit_reached);
    EXPECT_EQ(stops.nodes_expanded, 51u);
}

// The same for Dijkstra and A*, which share the loop of SearchAlgorithm.
// Their graph has costs of 1.0, so the path cost of vertex i on the chain is
// i. The comparator of costs waits 30 ms when it first compares a cost of
// 40: the search has then read the clock for its second expansion, and has
// not finished.
struct WaitsAtFortyLess {
    static bool waited;
    bool operator()(double a, double b) const {
        if (!waited && (a == 40.0 || b == 40.0)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            waited = true;
        }
        return a < b;
    }
};
bool WaitsAtFortyLess::waited = false;

struct DijkstraWithLimits {
    static PathResult<Node, double> Run(const GraphType& graph,
                                        ContextType& context) {
        return Dijkstra::SearchWithLimits(&graph, context, int64_t{0},
                                          int64_t{1000},
                                          SearchLimits::Timeout(20),
                                          WaitsAtFortyLess());
    }
};

struct AStarWithLimits {
    static PathResult<Node, double> Run(const GraphType& graph,
                                        ContextType& context) {
        return AStar::SearchWithLimits(
            &graph, context, int64_t{0}, int64_t{1000},
            [](const Node&, const Node&) { return 0.0; },
            SearchLimits::Timeout(20), WaitsAtFortyLess());
    }
};

// The chain of 81 vertices with `edges_back` edges from the vertex `from` to
// the first ones of the chain, and a goal no edge leads to. Run again, three
// times at most, if a stalled machine stopped the search before the wait.
template <typename Search>
WayBack ShortestPathSearchWithATimeoutThatPasses(int64_t edges_back,
                                                int64_t from = 80) {
    const int64_t last = 80;
    GraphType graph;
    for (int64_t i = 0; i < last; ++i) {
        graph.AddEdge(Node{i}, Node{i + 1}, 1.0);
    }
    for (int64_t back = 0; back < edges_back; ++back) {
        graph.AddEdge(Node{from}, Node{back}, 1.0);
    }
    graph.AddVertex(Node{1000});

    WayBack way_back{};
    for (int attempt = 0; attempt < 3 && !way_back.waited; ++attempt) {
        ContextType context;
        WaitsAtFortyLess::waited = false;
        const auto result = Search::Run(graph, context);
        way_back = WayBack{WaitsAtFortyLess::waited, result.found,
                           result.limit_reached, result.nodes_expanded};
    }
    return way_back;
}

// A timeout of 0 has passed at every reading of the clock, so the tests of
// this suite need no wait. The start has 150 edges, each to a vertex of its
// own. The search looks at 99 of them and reads the clock at the hundredth:
// the start is its one expansion, the first 99 vertices have a parent, and
// the edges from the hundredth on are not looked at.
struct BfsFromAHub {
    static PathResult<Node, double> Run(const GraphType& graph,
                                        ContextType& context, int64_t goal) {
        return BFS::SearchWithLimits(&graph, context, int64_t{0}, goal,
                                     SearchLimits::Timeout(0));
    }
};

struct DijkstraFromAHub {
    static PathResult<Node, double> Run(const GraphType& graph,
                                        ContextType& context, int64_t goal) {
        return Dijkstra::SearchWithLimits(&graph, context, int64_t{0}, goal,
                                          SearchLimits::Timeout(0));
    }
};

struct AStarFromAHub {
    static PathResult<Node, double> Run(const GraphType& graph,
                                        ContextType& context, int64_t goal) {
        return AStar::SearchWithLimits(
            &graph, context, int64_t{0}, goal,
            [](const Node&, const Node&) { return 0.0; },
            SearchLimits::Timeout(0));
    }
};

GraphType MakeHub() {
    GraphType graph;
    for (int64_t leaf = 1; leaf <= 150; ++leaf) {
        graph.AddEdge(Node{0}, Node{leaf}, 1.0);
    }
    graph.AddVertex(Node{1000});
    return graph;
}

template <typename Search>
class TimeoutAtTheStartTest : public ::testing::Test {};

using SearchesThatCountEveryEdge =
    ::testing::Types<BfsFromAHub, DijkstraFromAHub, AStarFromAHub>;
TYPED_TEST_SUITE(TimeoutAtTheStartTest, SearchesThatCountEveryEdge);

TYPED_TEST(TimeoutAtTheStartTest, TheSearchStopsAmongTheEdgesOfTheStart) {
    const GraphType graph = MakeHub();
    ContextType context;

    const auto result = TypeParam::Run(graph, context, 1000);

    EXPECT_FALSE(result.found);
    EXPECT_TRUE(result.limit_reached);
    EXPECT_EQ(result.nodes_expanded, 1u);
    int reached = 0;
    for (int64_t leaf = 1; leaf <= 150; ++leaf) {
        if (context.HasParent(leaf)) ++reached;
    }
    EXPECT_EQ(reached, 99);
    EXPECT_TRUE(context.HasParent(99));
    EXPECT_FALSE(context.HasParent(100));
}

// The start is found as its own goal before any of its edges is looked at.
TYPED_TEST(TimeoutAtTheStartTest, AStartThatIsTheGoalIsFound) {
    const GraphType graph = MakeHub();
    ContextType context;

    const auto result = TypeParam::Run(graph, context, 0);

    EXPECT_TRUE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0}));
}

template <typename Search>
class ShortestPathTimeoutTest : public ::testing::Test {};
using SearchesWithAnOpenList =
    ::testing::Types<DijkstraWithLimits, AStarWithLimits>;
TYPED_TEST_SUITE(ShortestPathTimeoutTest, SearchesWithAnOpenList);

TYPED_TEST(ShortestPathTimeoutTest, TheClockIsReadAtTheHundredthEdge) {
    const WayBack ends =
        ShortestPathSearchWithATimeoutThatPasses<TypeParam>(19);
    ASSERT_TRUE(ends.waited);
    EXPECT_FALSE(ends.found);
    EXPECT_FALSE(ends.limit_reached);
    EXPECT_EQ(ends.nodes_expanded, 81u);

    const WayBack stops =
        ShortestPathSearchWithATimeoutThatPasses<TypeParam>(20);
    ASSERT_TRUE(stops.waited);
    EXPECT_FALSE(stops.found);
    EXPECT_TRUE(stops.limit_reached);
    EXPECT_EQ(stops.nodes_expanded, 81u);
}

// A search that the timeout stops at an edge goes no further: with 60 edges
// back from vertex 50, the hundredth edge is one of them, and vertex 50 is
// the last of 51 expansions.
TYPED_TEST(ShortestPathTimeoutTest,
           TheSearchStopsAtTheEdgeWhereItFindsTheTimeoutPassed) {
    const WayBack stops =
        ShortestPathSearchWithATimeoutThatPasses<TypeParam>(60, 50);
    ASSERT_TRUE(stops.waited);
    EXPECT_FALSE(stops.found);
    EXPECT_TRUE(stops.limit_reached);
    EXPECT_EQ(stops.nodes_expanded, 51u);
}

// The same through the entry points, on the clock they read. The first
// timeout is one millisecond more than that clock's duration can hold. The
// path is longer than SearchBudget::kClockPeriod, so each search reads the
// clock: DFS first asks its budget at its second expansion.
TEST(SearchBudgetTest, ASearchRunsWithATimeoutLongerThanItsClockCanCount) {
    const std::size_t beyond_the_clock =
        static_cast<std::size_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::duration::max())
                .count()) +
        1;
    const std::size_t largest = std::numeric_limits<std::size_t>::max();
    const int64_t last = 2 * traversal::SearchBudget<>::kClockPeriod;
    GraphType graph;
    for (int64_t i = 0; i < last; ++i) {
        graph.AddEdge(Node{i}, Node{i + 1}, 1.0);
    }
    const DijkstraStrategy<Node, double, Indexer> strategy;

    for (std::size_t timeout : {beyond_the_clock, largest / 2, largest}) {
        const SearchLimits limits = SearchLimits::Timeout(timeout);
        {
            ContextType context;
            const auto result = BFS::SearchWithLimits(
                &graph, context, int64_t{0}, last, limits);
            EXPECT_TRUE(result.found) << "BFS, " << timeout;
            EXPECT_FALSE(result.limit_reached) << "BFS, " << timeout;
        }
        {
            ContextType context;
            const auto result = DFS::SearchWithLimits(
                &graph, context, int64_t{0}, last, limits);
            EXPECT_TRUE(result.found) << "DFS, " << timeout;
            EXPECT_FALSE(result.limit_reached) << "DFS, " << timeout;
        }
        {
            ContextType context;
            const auto result =
                SearchAlgorithm<DijkstraStrategy<Node, double, Indexer>, Node,
                                double, Indexer>::SearchWithLimits(
                    &graph, context, graph.FindVertex(0), graph.FindVertex(last),
                    strategy, limits);
            EXPECT_TRUE(result.found) << "SearchAlgorithm, " << timeout;
            EXPECT_FALSE(result.limit_reached)
                << "SearchAlgorithm, " << timeout;
        }
    }
}

TEST(LargeTraversalTest, AGoalAtTheLastOfManyEdgesIsFound) {
    Graph<Node> graph;
    for (int64_t id = 1; id <= 1000; ++id) {
        graph.AddEdge(Node{0}, Node{id}, 1.0);
    }
    EXPECT_EQ(BFS::Search(graph, Node{0}, Node{1000}).size(), 2u);
    EXPECT_EQ(DFS::Search(graph, Node{0}, Node{1000}).size(), 2u);
}

TEST(LargeTraversalTest, APathOfManyEdgesIsFound) {
    const int64_t count = 100000;
    Graph<Node> graph;
    for (int64_t id = 0; id + 1 < count; ++id) {
        graph.AddEdge(Node{id}, Node{id + 1}, 1.0);
    }
    EXPECT_EQ(BFS::Search(graph, Node{0}, Node{count - 1}).size(),
              static_cast<std::size_t>(count));
    EXPECT_EQ(DFS::Search(graph, Node{0}, Node{count - 1}).size(),
              static_cast<std::size_t>(count));
}

}  // namespace
