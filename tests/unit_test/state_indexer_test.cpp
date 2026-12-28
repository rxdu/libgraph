/*
 * state_indexer_test.cpp
 *
 * Created on: Mar 13, 2018 12:26
 * Description: DefaultIndexer for a state with id, id_ or GetId() and for an
 * integer state, the order in which it looks for the three, and indexers
 * of the caller's.
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#include <stdio.h>
#include <vector>
#include <memory>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/impl/default_indexer.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct TestStateId {
  TestStateId(uint64_t id) : id(id){};

  int64_t id;

  bool operator==(const TestStateId &other) {
    if (id == other.id) return true;
    return false;
  }
};

struct TestStateIdu {
  TestStateIdu(uint64_t id) : id_(id){};

  int64_t id_;

  bool operator==(const TestStateIdu &other) {
    if (id_ == other.id_) return true;
    return false;
  }
};

class TestStateIdf {
 public:
  TestStateIdf(uint64_t id) : id_(id){};

  bool operator==(const TestStateIdf &other) {
    if (id_ == other.id_) return true;
    return false;
  }

  int64_t GetId() const { return id_; }

 private:
  int64_t id_;
};

//////////////////////////////////////////////////

struct IndexerTest : testing::Test {
  TestStateId node{1};
  TestStateId *node_ptr;
  std::shared_ptr<TestStateId> node_shared_ptr;

  TestStateIdu nodeu{1};
  TestStateIdu *nodeu_ptr;
  std::shared_ptr<TestStateIdu> nodeu_shared_ptr;

  TestStateIdf nodef{1};
  TestStateIdf *nodef_ptr;
  std::shared_ptr<TestStateIdf> nodef_shared_ptr;

  IndexerTest() {
    node_ptr = new TestStateId(2);
    node_shared_ptr = std::make_shared<TestStateId>(3);

    nodeu_ptr = new TestStateIdu(2);
    nodeu_shared_ptr = std::make_shared<TestStateIdu>(3);

    nodef_ptr = new TestStateIdf(2);
    nodef_shared_ptr = std::make_shared<TestStateIdf>(3);
  }

  virtual ~IndexerTest() {
    delete node_ptr;
    delete nodeu_ptr;
    delete nodef_ptr;
  }
};

TEST_F(IndexerTest, HasId) {
  {
    DefaultIndexer<TestStateId> indexer;
    ASSERT_EQ(indexer(node), 1)
        << "Failed to index state of value-type with id";
  }

  {
    DefaultIndexer<TestStateId *> indexer;
    ASSERT_EQ(indexer(node_ptr), 2)
        << "Failed to index state of pointer-type with id";
  }

  {
    DefaultIndexer<std::shared_ptr<TestStateId>> indexer;
    ASSERT_EQ(indexer(node_shared_ptr), 3)
        << "Failed to index state of shared_ptr-type with id";
  }
}

TEST_F(IndexerTest, HasIdUnderscore) {
  {
    DefaultIndexer<TestStateIdu> indexer;
    ASSERT_EQ(indexer(nodeu), 1)
        << "Failed to index state of value-type with id_";
  }

  {
    DefaultIndexer<TestStateIdu *> indexer;
    ASSERT_EQ(indexer(nodeu_ptr), 2)
        << "Failed to index state of pointer-type with id_";
  }

  {
    DefaultIndexer<std::shared_ptr<TestStateIdu>> indexer;
    ASSERT_EQ(indexer(nodeu_shared_ptr), 3)
        << "Failed to index state of shared_ptr-type with id_";
  }
}

TEST_F(IndexerTest, HasGetId) {
  {
    DefaultIndexer<TestStateIdf> indexer;
    ASSERT_EQ(indexer(nodef), 1)
        << "Failed to index state of value-type with id_";
  }

  {
    DefaultIndexer<TestStateIdf *> indexer;
    ASSERT_EQ(indexer(nodef_ptr), 2)
        << "Failed to index state of pointer-type with id_";
  }

  {
    DefaultIndexer<std::shared_ptr<TestStateIdf>> indexer;
    ASSERT_EQ(indexer(nodef_shared_ptr), 3)
        << "Failed to index state of shared_ptr-type with id_";
  }
}

// A state with more than one of the three members: GetId() comes first, then
// id, then id_.
struct StateWithIdAndId_ {
  int64_t id;
  int64_t id_;
};
struct StateWithAllThree {
  int64_t id;
  int64_t id_;
  int64_t GetId() const { return 30; }
};

TEST(StateIndexerPrecedenceTest, GetIdComesBeforeIdAndIdBeforeId_) {
  EXPECT_EQ(DefaultIndexer<StateWithIdAndId_>()(StateWithIdAndId_{10, 20}), 10);
  EXPECT_EQ(DefaultIndexer<StateWithAllThree>()(StateWithAllThree{10, 20}), 30);

  StateWithIdAndId_ held{11, 21};
  EXPECT_EQ(DefaultIndexer<StateWithIdAndId_*>()(&held), 11);
  EXPECT_EQ(DefaultIndexer<std::shared_ptr<StateWithIdAndId_>>()(
                std::make_shared<StateWithIdAndId_>(held)),
            11);

  Graph<StateWithIdAndId_> graph;
  graph.AddEdge(StateWithIdAndId_{1, 100}, StateWithIdAndId_{2, 100}, 1.0);
  EXPECT_EQ(graph.GetVertexCount(), 2u);
  EXPECT_TRUE(graph.HasVertex(1));
}

// An integer state is its own vertex id under the default indexer.
TEST(IntegerStateTest, AnIntegerIsItsOwnIdUnderTheDefaultIndexer) {
  EXPECT_EQ(DefaultIndexer<int>()(7), 7);
  EXPECT_EQ(DefaultIndexer<int64_t>()(int64_t{-3}), -3);
  EXPECT_EQ(DefaultIndexer<unsigned char>()(static_cast<unsigned char>(200)),
            200);

  Graph<int> graph;
  graph.AddVertex(1);
  graph.AddEdge(1, 2, 5.0);
  graph.AddEdge(2, 3, 1.0);
  graph.AddEdge(1, 3, 9.0);

  EXPECT_EQ(graph.GetVertexCount(), 3u);
  EXPECT_TRUE(graph.HasVertex(2));
  EXPECT_TRUE(graph.HasEdge(1, 2));
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(1, 2), 5.0);
  EXPECT_EQ(graph.GetNeighbors(1).size(), 2u);
  EXPECT_EQ(Dijkstra::Search(graph, 1, 3), (std::vector<int>{1, 2, 3}));
}

// A state of the type of a vertex id: the functions that take a state and
// those that take a vertex id are then one signature. A state of an integer
// type takes the default indexer only; tests/compile_fail holds the case
// that must not compile.
TEST(IntegerStateTest, AStateOfTheTypeOfAVertexIdCompiles) {
  Graph<int64_t> graph;
  graph.AddEdge(10, 20, 1.5);
  graph.AddEdge(10, 30, 2.5);

  EXPECT_EQ(graph.GetVertexCount(), 3u);
  EXPECT_EQ(graph.GetOutDegree(10), 2u);
  const std::vector<int64_t> neighbors = graph.GetNeighbors(10);
  ASSERT_EQ(neighbors.size(), 2u);
  EXPECT_EQ(neighbors[0], 20);
  EXPECT_EQ(neighbors[1], 30);
  EXPECT_TRUE(graph.GetNeighbors(99).empty());
}

// A state whose unary operator& does not give its address, as a handle type
// may define it. The indexer reads the id of the state it is given, not of
// the object that operator& names.
struct StateWithItsOwnAddressOf {
  int64_t id;

  StateWithItsOwnAddressOf* operator&() {
    static StateWithItsOwnAddressOf decoy{999};
    return std::addressof(decoy);
  }
  const StateWithItsOwnAddressOf* operator&() const {
    static const StateWithItsOwnAddressOf decoy{999};
    return std::addressof(decoy);
  }
};

TEST(DefaultIndexerTest, AStateThatOverloadsAddressOfKeepsItsOwnId) {
  StateWithItsOwnAddressOf state{7};
  const StateWithItsOwnAddressOf const_state{8};
  const DefaultIndexer<StateWithItsOwnAddressOf> indexer;
  EXPECT_EQ(indexer(state), 7);
  EXPECT_EQ(indexer(const_state), 8);

  Graph<StateWithItsOwnAddressOf> graph;
  graph.AddEdge(StateWithItsOwnAddressOf{1}, StateWithItsOwnAddressOf{2}, 1.0);
  graph.AddEdge(StateWithItsOwnAddressOf{2}, StateWithItsOwnAddressOf{3}, 1.0);
  EXPECT_EQ(graph.GetVertexCount(), 3u);
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_EQ(Dijkstra::Search(graph, StateWithItsOwnAddressOf{1},
                             StateWithItsOwnAddressOf{3})
                .size(),
            3u);
}

}  // namespace

namespace {

struct ScaledState {
  int64_t value;
};

// A class that holds a graph and declares the graph's indexer as a nested
// class with a member that has an initial value. Inside the class the
// compiler cannot yet say whether such an indexer has a default constructor,
// so a graph that asked would not compile here.
struct PlannerWithItsOwnIndexer {
  struct Indexer {
    int scale = 3;
    int64_t operator()(const ScaledState& state) const {
      return state.value * scale;
    }
  };

  Graph<ScaledState, double, Indexer> graph;
};

}  // namespace

TEST(StateIndexerTest, AnIndexerNestedInTheClassThatHoldsTheGraph) {
  PlannerWithItsOwnIndexer planner;
  planner.graph.AddEdge(ScaledState{1}, ScaledState{2}, 1.0);

  EXPECT_EQ(planner.graph.GetVertexCount(), 2u);
  EXPECT_TRUE(planner.graph.HasVertex(3));
  EXPECT_TRUE(planner.graph.HasVertex(6));
  EXPECT_FALSE(planner.graph.HasVertex(1));
}
