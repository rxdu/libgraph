/*
 * small_functions_test.cpp
 *
 * Public functions that are one line long and easy to pass over: the
 * post-increment and swap of an iterator, an equality operator, the form of
 * a query that takes a state, an accessor of an exception or of a result,
 * and the bookkeeping a search leaves in its context.
 *
 * Each test fails when the function it names returns a constant or does
 * nothing; tests/mutation/mutation_check.py plants those bugs.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <vector>

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"
#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct Place {
  int64_t id;
};

using PlaceGraph = Graph<Place, double>;
using PlaceTree = Tree<Place, double>;
using PlaceContext = SearchContext<Place, double>;

PlaceGraph TwoPlaces() {
  PlaceGraph graph;
  graph.AddVertex(Place{1});
  graph.AddVertex(Place{2});
  return graph;
}

// ---------------------------------------------------------------------
// The iterators of Graph
// ---------------------------------------------------------------------

TEST(VertexIteratorTest, PostIncrementReturnsTheIteratorAsItWas) {
  PlaceGraph graph = TwoPlaces();
  PlaceGraph::vertex_iterator it = graph.vertex_begin();
  const PlaceGraph::vertex_iterator first = it;
  const PlaceGraph::vertex_iterator returned = it++;
  EXPECT_TRUE(returned == first);
  EXPECT_TRUE(it != first);

  const PlaceGraph& fixed = graph;
  PlaceGraph::const_vertex_iterator const_it = fixed.vertex_begin();
  const PlaceGraph::const_vertex_iterator const_first = const_it;
  const PlaceGraph::const_vertex_iterator const_returned = const_it++;
  EXPECT_TRUE(const_returned == const_first);
  EXPECT_TRUE(const_it != const_first);
}

TEST(VertexIteratorTest, SwapExchangesTwoIterators) {
  PlaceGraph graph = TwoPlaces();
  PlaceGraph::vertex_iterator one = graph.FindVertex(1);
  PlaceGraph::vertex_iterator two = graph.FindVertex(2);
  one.swap(two);
  EXPECT_EQ(one->vertex_id, 2);
  EXPECT_EQ(two->vertex_id, 1);

  const PlaceGraph& fixed = graph;
  PlaceGraph::const_vertex_iterator const_one = fixed.FindVertex(1);
  PlaceGraph::const_vertex_iterator const_two = fixed.FindVertex(2);
  const_one.swap(const_two);
  EXPECT_EQ(const_one->vertex_id, 2);
  EXPECT_EQ(const_two->vertex_id, 1);
}

// Hash and Equal make an unordered container of iterators: two iterators to
// one vertex are one key.
TEST(VertexIteratorTest, HashAndEqualGoByTheVertex) {
  using Iterator = PlaceGraph::vertex_iterator;
  PlaceGraph graph = TwoPlaces();
  const Iterator one = graph.FindVertex(1);
  const Iterator one_again = graph.FindVertex(1);
  const Iterator two = graph.FindVertex(2);

  const Iterator::Equal equal{};
  const Iterator::Hash hash{};
  EXPECT_TRUE(equal(one, one_again));
  EXPECT_FALSE(equal(one, two));
  EXPECT_EQ(hash(one), hash(one_again));

  std::unordered_set<Iterator, Iterator::Hash, Iterator::Equal> seen;
  seen.insert(one);
  seen.insert(one_again);
  seen.insert(two);
  EXPECT_EQ(seen.size(), 2u);
  EXPECT_EQ(seen.count(graph.FindVertex(2)), 1u);
}

// ---------------------------------------------------------------------
// Graph::GetVertex by state, and the equality of vertices and edges
// ---------------------------------------------------------------------

TEST(GraphGetVertexTest, ByStateGivesTheVertexOfTheState) {
  PlaceGraph graph = TwoPlaces();
  ASSERT_NE(graph.GetVertex(Place{2}), nullptr);
  EXPECT_EQ(graph.GetVertex(Place{2})->vertex_id, 2);
  EXPECT_EQ(graph.GetVertex(Place{2}), graph.GetVertex(int64_t{2}));
  EXPECT_EQ(graph.GetVertex(Place{7}), nullptr);

  const PlaceGraph& fixed = graph;
  ASSERT_NE(fixed.GetVertex(Place{2}), nullptr);
  EXPECT_EQ(fixed.GetVertex(Place{2})->vertex_id, 2);
  EXPECT_EQ(fixed.GetVertex(Place{7}), nullptr);
}

TEST(VertexEqualityTest, VerticesAreEqualWhenTheirIdsAre) {
  PlaceGraph graph = TwoPlaces();
  PlaceGraph other;
  other.AddVertex(Place{1});
  EXPECT_TRUE(*graph.FindVertex(1) == *graph.FindVertex(1));
  EXPECT_FALSE(*graph.FindVertex(1) == *graph.FindVertex(2));
  // The id decides, also between the vertices of two graphs
  EXPECT_TRUE(*graph.FindVertex(1) == *other.FindVertex(1));
}

TEST(EdgeEqualityTest, EdgesAreEqualWhenSourceDestinationAndCostAre) {
  PlaceGraph graph;
  graph.AddEdge(Place{1}, Place{3}, 2.0);
  graph.AddEdge(Place{2}, Place{3}, 2.0);
  graph.AddEdge(Place{1}, Place{4}, 2.0);
  graph.AddEdge(Place{2}, Place{4}, 5.0);
  const auto& from_1_to_3 = *graph.FindVertex(1)->FindEdge(int64_t{3});
  const auto& from_2_to_3 = *graph.FindVertex(2)->FindEdge(int64_t{3});
  const auto& from_1_to_4 = *graph.FindVertex(1)->FindEdge(int64_t{4});
  const auto& from_2_to_4 = *graph.FindVertex(2)->FindEdge(int64_t{4});

  EXPECT_TRUE(from_1_to_3 == from_1_to_3);
  EXPECT_FALSE(from_1_to_3 == from_2_to_3);  // another source
  EXPECT_FALSE(from_1_to_3 == from_1_to_4);  // another destination
  EXPECT_FALSE(from_2_to_3 == from_2_to_4);  // another destination and cost
}

// ---------------------------------------------------------------------
// Tree
// ---------------------------------------------------------------------

TEST(TreeSmallFunctionsTest, AddEdgeWithResultRefusesAVertexThatIsMissing) {
  PlaceTree tree;
  tree.AddRoot(Place{1});
  EXPECT_FALSE(tree.AddEdgeWithResult(Place{1}, Place{2}, 1.0));
  EXPECT_FALSE(tree.AddEdgeWithResult(Place{3}, Place{1}, 1.0));
  EXPECT_FALSE(tree.AddEdgeWithResult(Place{4}, Place{5}, 1.0));
  EXPECT_EQ(tree.GetVertexCount(), 1u);
  EXPECT_EQ(tree.GetEdgeCount(), 0u);

  // Between two vertices of the tree it adds the edge AddEdge() accepts
  tree.AddEdge(Place{1}, Place{2}, 1.0);
  tree.AddEdge(Place{1}, Place{3}, 1.0);
  ASSERT_TRUE(tree.RemoveEdge(Place{1}, Place{3}));
  EXPECT_TRUE(tree.AddEdgeWithResult(Place{2}, Place{3}, 4.0));
  EXPECT_EQ(tree.GetParentVertex(3)->vertex_id, 2);
  // ... and reports the one AddEdge() refuses
  EXPECT_FALSE(tree.AddEdgeWithResult(Place{3}, Place{1}, 1.0));
}

TEST(TreeSmallFunctionsTest, TheFormsThatTakeAStateAnswerAsTheFormsThatTakeAnId) {
  PlaceTree tree;
  tree.AddRoot(Place{1});
  tree.AddEdge(Place{1}, Place{2}, 1.0);
  tree.AddEdge(Place{1}, Place{3}, 1.0);
  tree.AddEdge(Place{2}, Place{4}, 1.0);

  const auto children = tree.GetChildren(Place{1});
  ASSERT_EQ(children.size(), 2u);
  EXPECT_EQ(children.size(), tree.GetChildren(int64_t{1}).size());
  EXPECT_EQ(tree.GetChildren(Place{4}).size(), 0u);

  EXPECT_EQ(tree.GetSubtreeSize(Place{1}), 4u);
  EXPECT_EQ(tree.GetSubtreeSize(Place{2}), 2u);
  EXPECT_EQ(tree.GetSubtreeSize(Place{2}), tree.GetSubtreeSize(int64_t{2}));
}

// The tree hands out its vertices, and the parent list of a vertex is a
// public member. IsValidTree() reports a list no function of the tree leaves.
TEST(TreeSmallFunctionsTest, AParentListChangedByHandIsNotAValidTree) {
  {
    PlaceTree tree;
    tree.AddRoot(Place{1});
    tree.AddEdge(Place{1}, Place{2}, 1.0);
    tree.AddEdge(Place{1}, Place{3}, 1.0);
    ASSERT_TRUE(tree.IsValidTree());
    // A second parent for 3, with no edge to go with it
    tree.FindVertex(3)->vertices_from.push_back(&(*tree.FindVertex(2)));
    EXPECT_FALSE(tree.IsValidTree());
  }
  {
    PlaceTree tree;
    tree.AddRoot(Place{1});
    tree.AddEdge(Place{1}, Place{2}, 1.0);
    ASSERT_TRUE(tree.IsValidTree());
    // A parent for the root
    tree.FindVertex(1)->vertices_from.push_back(&(*tree.FindVertex(2)));
    EXPECT_FALSE(tree.IsValidTree());
  }
}

// ---------------------------------------------------------------------
// The accessors of the exceptions and of the results
// ---------------------------------------------------------------------

TEST(ExceptionAccessorTest, ADataCorruptionErrorNamesItsKind) {
  const DataCorruptionError plain("parent cycle");
  EXPECT_EQ(plain.GetCorruptionType(), "parent cycle");
  const DataCorruptionError detailed("path without an edge", "from 1 to 2");
  EXPECT_EQ(detailed.GetCorruptionType(), "path without an edge");
}

TEST(ExceptionAccessorTest, AnElementNotFoundErrorMadeWithAMessageHasNoId) {
  const ElementNotFoundError with_id("Vertex", int64_t{42});
  EXPECT_EQ(with_id.GetElementId(), 42);
  EXPECT_EQ(with_id.GetElementType(), "Vertex");

  const ElementNotFoundError with_message("Edge", std::string("no such edge"));
  EXPECT_EQ(with_message.GetElementId(), -1);
  EXPECT_EQ(with_message.GetElementType(), "Edge");
}

TEST(ResultAccessorTest, EmptyAndSizeAreThoseOfThePath) {
  PathResult<Place, double> single;
  EXPECT_TRUE(single.empty());
  EXPECT_EQ(single.size(), 0u);
  single.path = {Place{1}, Place{2}, Place{3}};
  EXPECT_FALSE(single.empty());
  EXPECT_EQ(single.size(), 3u);
  // `found` says whether there is a path, not the list of states
  EXPECT_FALSE(static_cast<bool>(single));
  single.found = true;
  EXPECT_TRUE(static_cast<bool>(single));

  MultiGoalResult<Place, double> multi;
  EXPECT_TRUE(multi.empty());
  EXPECT_EQ(multi.size(), 0u);
  multi.path = {Place{1}, Place{2}};
  EXPECT_FALSE(multi.empty());
  EXPECT_EQ(multi.size(), 2u);
}

// ---------------------------------------------------------------------
// SearchContext and SearchVertexInfo
// ---------------------------------------------------------------------

TEST(VertexInfoCopyTest, ACopyFromAnInfoWithoutAttributesLeavesNone) {
  PlaceContext::SearchVertexInfo target;
  target.SetAttribute("mine", 7);
  PlaceContext::SearchVertexInfo source;
  source.SetGCost(3.0);

  target = source;
  EXPECT_FALSE(target.HasAttribute("mine"));
  EXPECT_EQ(target.GetGCost(), 3.0);
}

PlaceContext UsedContext() {
  PlaceContext context;
  context.GetSearchInfo(int64_t{1}).SetGCost(1.5);
  context.SetContextAttribute("run", 5);
  context.SetMultiGoalSearch(true);
  context.IncrementNodesExpanded();
  context.IncrementNodesExpanded();
  return context;
}

TEST(ContextFlagTest, TheMultiGoalFlagIsSetAndCleared) {
  PlaceContext context;
  context.SetMultiGoalSearch(true);
  EXPECT_TRUE(context.IsMultiGoalSearch());
  context.SetMultiGoalSearch(false);
  EXPECT_FALSE(context.IsMultiGoalSearch());
}

TEST(ContextMoveTest, AMoveConstructedContextHoldsEverythingOfItsSource) {
  PlaceContext source = UsedContext();
  PlaceContext moved(std::move(source));

  EXPECT_EQ(moved.GetSearchInfo(int64_t{1}).GetGCost(), 1.5);
  ASSERT_TRUE(moved.HasContextAttribute("run"));
  EXPECT_EQ(moved.GetContextAttribute<int>("run"), 5);
  EXPECT_TRUE(moved.IsMultiGoalSearch());
  EXPECT_EQ(moved.GetNodesExpanded(), 2u);

  // The moved-from context is empty
  EXPECT_EQ(source.Size(), 0u);
  EXPECT_FALSE(source.HasContextAttribute("run"));
  EXPECT_FALSE(source.IsMultiGoalSearch());
  EXPECT_EQ(source.GetNodesExpanded(), 0u);
}

TEST(ContextMoveTest, AMoveAssignedContextHoldsEverythingOfItsSource) {
  PlaceContext source = UsedContext();
  PlaceContext moved;
  moved.SetContextAttribute("old", 1);
  moved = std::move(source);

  EXPECT_EQ(moved.GetSearchInfo(int64_t{1}).GetGCost(), 1.5);
  ASSERT_TRUE(moved.HasContextAttribute("run"));
  EXPECT_EQ(moved.GetContextAttribute<int>("run"), 5);
  EXPECT_FALSE(moved.HasContextAttribute("old"));
  EXPECT_TRUE(moved.IsMultiGoalSearch());
  EXPECT_EQ(moved.GetNodesExpanded(), 2u);

  EXPECT_EQ(source.Size(), 0u);
  EXPECT_FALSE(source.HasContextAttribute("run"));
  EXPECT_FALSE(source.IsMultiGoalSearch());
  EXPECT_EQ(source.GetNodesExpanded(), 0u);
}

TEST(ContextLookupTest, AConstContextGivesTheInfoOfTheVertexAnIteratorPointsTo) {
  PlaceGraph graph = TwoPlaces();
  PlaceContext context;
  context.GetSearchInfo(int64_t{1}).SetGCost(1.5);
  context.GetSearchInfo(int64_t{2}).SetGCost(2.5);

  const PlaceContext& fixed = context;
  const PlaceGraph& fixed_graph = graph;
  const PlaceGraph::vertex_iterator one = graph.FindVertex(1);
  const PlaceGraph::const_vertex_iterator const_one = fixed_graph.FindVertex(1);
  EXPECT_EQ(fixed.GetSearchInfo(one).GetGCost(), 1.5);
  EXPECT_EQ(fixed.GetSearchInfo(const_one).GetGCost(), 1.5);
}

// A graph that lost a vertex of the path after the search. The interface
// asks the caller not to do this and promises no result (ADR 0021, Q27).
// This holds what the code does, so that it never gives a part of a path
// and never reads a vertex that is gone.
TEST(ReconstructPathTest, APathThroughAVertexTheGraphNoLongerHasIsEmpty) {
  PlaceGraph graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{2}, Place{3}, 1.0);
  PlaceContext context;
  ASSERT_EQ(Dijkstra::Search(graph, context, Place{1}, Place{3}).size(), 3u);

  graph.RemoveVertex(2);
  EXPECT_TRUE(context.ReconstructPath(&graph, 3).empty());
  double cost = 99.0;
  EXPECT_TRUE(context.ReconstructPath(&graph, 3, cost).empty());
  EXPECT_EQ(cost, 0.0);
}

// ---------------------------------------------------------------------
// What Dijkstra and A* leave in the context
// ---------------------------------------------------------------------

// 1 -> 2 -> 4 is the path; 3 is pushed and never taken from the open list
PlaceGraph GraphWithAVertexLeftInTheOpenList() {
  PlaceGraph graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{1}, Place{3}, 5.0);
  graph.AddEdge(Place{2}, Place{4}, 1.0);
  return graph;
}

double IdDistance(Place from, Place to) {
  return 0.5 * std::fabs(static_cast<double>(to.id - from.id));
}

void ExpectTheOpenListFlags(const PlaceContext& context) {
  for (int64_t expanded : {1, 2, 4}) {
    EXPECT_FALSE(context.GetSearchInfo(expanded).GetInOpenList()) << expanded;
    EXPECT_TRUE(context.GetSearchInfo(expanded).GetChecked()) << expanded;
  }
  EXPECT_TRUE(context.GetSearchInfo(int64_t{3}).GetInOpenList());
  EXPECT_FALSE(context.GetSearchInfo(int64_t{3}).GetChecked());
}

TEST(SearchBookkeepingTest, TheStartOfADijkstraSearchCostsNothing) {
  const PlaceGraph graph = GraphWithAVertexLeftInTheOpenList();
  PlaceContext context;
  ASSERT_EQ(Dijkstra::Search(graph, context, Place{1}, Place{4}).size(), 3u);
  const PlaceContext& fixed = context;
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{1}).GetGCost(), 0.0);
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{1}).GetHCost(), 0.0);
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{1}).GetFCost(), 0.0);
}

TEST(SearchBookkeepingTest, TheStartOfAnAStarSearchHoldsItsEstimate) {
  const PlaceGraph graph = GraphWithAVertexLeftInTheOpenList();
  PlaceContext context;
  ASSERT_EQ(AStar::Search(graph, context, Place{1}, Place{4}, IdDistance).size(),
            3u);
  const PlaceContext& fixed = context;
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{1}).GetGCost(), 0.0);
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{1}).GetHCost(), 1.5);
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{1}).GetFCost(), 1.5);
  // and a vertex on the path its cost and its estimate
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{2}).GetGCost(), 1.0);
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{2}).GetHCost(), 1.0);
  EXPECT_EQ(fixed.GetSearchInfo(int64_t{2}).GetFCost(), 2.0);
}

TEST(SearchBookkeepingTest, OnlyAVertexStillInTheOpenListIsFlaggedAsInIt) {
  const PlaceGraph graph = GraphWithAVertexLeftInTheOpenList();
  {
    PlaceContext context;
    ASSERT_EQ(Dijkstra::Search(graph, context, Place{1}, Place{4}).size(), 3u);
    ExpectTheOpenListFlags(context);
  }
  {
    PlaceContext context;
    ASSERT_TRUE(Dijkstra::SearchWithLimits(graph, context, Place{1}, Place{4},
                                           SearchLimits::MaxExpansions(100))
                    .found);
    ExpectTheOpenListFlags(context);
  }
}

// The path from a start to itself holds one state and costs nothing
TEST(PathResultTest, APathOfOneStateIsNotEmpty) {
  struct State {
    int64_t id;
  };
  Graph<State> graph;
  graph.AddVertex(State{1});
  SearchContext<State> context;
  const auto single =
      Dijkstra::SearchWithResult(graph, context, State{1}, State{1});
  EXPECT_TRUE(single.found);
  EXPECT_EQ(single.size(), 1u);
  EXPECT_FALSE(single.empty());
  const auto multi = Dijkstra::SearchMultiGoal(graph, context, State{1},
                                               std::vector<State>{State{1}});
  EXPECT_TRUE(multi.found);
  EXPECT_EQ(multi.size(), 1u);
  EXPECT_FALSE(multi.empty());
}

// ---------------------------------------------------------------------
// DynamicPriorityQueue with an indexer that carries state
// ---------------------------------------------------------------------

struct Job {
  int64_t key;
  double priority;
};

struct JobLess {
  bool operator()(const Job& a, const Job& b) const {
    return a.priority < b.priority;
  }
};

// Counts its calls in a counter the test owns; made by default it has none
struct CountingIndexer {
  int* calls = nullptr;
  int64_t operator()(const Job& job) const {
    if (calls != nullptr) ++*calls;
    return job.key;
  }
};

TEST(QueueIndexerTest, TheQueueUsesTheIndexerItIsGiven) {
  int calls = 0;
  CountingIndexer indexer;
  indexer.calls = &calls;
  DynamicPriorityQueue<Job, JobLess, CountingIndexer> queue(8, JobLess(),
                                                            indexer);
  queue.Push(Job{1, 2.0});
  queue.Push(Job{2, 1.0});
  EXPECT_GT(calls, 0);
  EXPECT_TRUE(queue.Contains(Job{1, 0.0}));
  EXPECT_EQ(queue.Pop().key, 2);
}

// What a class derived from Graph may call
struct DerivedGraph : PlaceGraph {
  using PlaceGraph::ObtainVertexFromVertexMap;
};

TEST(DerivedGraphTest, ObtainVertexAddsAVertexThatIsNotThere) {
  DerivedGraph graph;
  const auto added = graph.ObtainVertexFromVertexMap(Place{7});
  ASSERT_NE(added, graph.vertex_end());
  EXPECT_EQ(added->state.id, 7);
  EXPECT_EQ(graph.GetVertexCount(), 1u);
  EXPECT_EQ(graph.ObtainVertexFromVertexMap(Place{7}), added);
  EXPECT_EQ(graph.GetVertexCount(), 1u);
}

}  // namespace
