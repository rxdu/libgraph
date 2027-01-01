/*
 * memory_management_test.cpp
 *
 * Created on: 2025
 * Description: Tests for memory management, leak detection, and exception safety
 *
 * Copyright (c) 2021 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>
#include <exception>

#include "gtest/gtest.h"

#include "graph/attributes.hpp"
#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/tree.hpp"

using namespace xmotion;

namespace {

// Custom state class to track construction/destruction
class MemoryTrackingState {
public:
  static int construction_count;
  static int destruction_count;
  static int copy_count;
  static int move_count;
  
  static void ResetCounters() {
    construction_count = 0;
    destruction_count = 0;
    copy_count = 0;
    move_count = 0;
  }

  // Objects that exist now
  static int LiveCount() { return construction_count - destruction_count; }

  MemoryTrackingState(int64_t id) : id_(id) {
    construction_count++;
  }
  
  ~MemoryTrackingState() {
    destruction_count++;
  }
  
  MemoryTrackingState(const MemoryTrackingState& other) : id_(other.id_) {
    copy_count++;
    construction_count++;
  }
  
  MemoryTrackingState(MemoryTrackingState&& other) noexcept : id_(other.id_) {
    move_count++;
    construction_count++;
  }
  
  MemoryTrackingState& operator=(const MemoryTrackingState& other) {
    if (this != &other) {
      id_ = other.id_;
      copy_count++;
    }
    return *this;
  }
  
  MemoryTrackingState& operator=(MemoryTrackingState&& other) noexcept {
    if (this != &other) {
      id_ = other.id_;
      move_count++;
    }
    return *this;
  }
  
  int64_t id_;
};

int MemoryTrackingState::construction_count = 0;
int MemoryTrackingState::destruction_count = 0;
int MemoryTrackingState::copy_count = 0;
int MemoryTrackingState::move_count = 0;

// Test fixture for memory management tests
class MemoryManagementTest : public testing::Test {
protected:
  void SetUp() override {
    MemoryTrackingState::ResetCounters();
  }
  
  void TearDown() override {
    // Verify no memory leaks in each test
    EXPECT_EQ(MemoryTrackingState::construction_count, 
              MemoryTrackingState::destruction_count) 
      << "Memory leak detected: " 
      << MemoryTrackingState::construction_count << " constructions vs "
      << MemoryTrackingState::destruction_count << " destructions";
  }
};

// ===== BASIC MEMORY MANAGEMENT TESTS =====

TEST_F(MemoryManagementTest, GraphDestructorCleansUpMemory) {
  {
    Graph<MemoryTrackingState> graph;
    
    // Add vertices
    for (int i = 0; i < 10; ++i) {
      graph.AddVertex(MemoryTrackingState(i));
    }
    
    // Add edges to create a more complex structure
    for (int i = 0; i < 9; ++i) {
      graph.AddEdge(MemoryTrackingState(i), MemoryTrackingState(i + 1), 1.0);
    }
    
    // Graph goes out of scope here, should clean up all memory
  }
  
  // TearDown will verify all objects were destroyed
}

TEST_F(MemoryManagementTest, ClearAllCleansUpMemory) {
  Graph<MemoryTrackingState> graph;
  
  // Add vertices
  for (int i = 0; i < 5; ++i) {
    graph.AddVertex(MemoryTrackingState(i));
  }
  
  // Add edges
  for (int i = 0; i < 4; ++i) {
    graph.AddEdge(MemoryTrackingState(i), MemoryTrackingState(i + 1), 1.0);
  }
  
  EXPECT_EQ(MemoryTrackingState::LiveCount(), 5);
  
  // Clear all vertices
  graph.ClearAll();
  
  // The graph holds no state any more
  EXPECT_EQ(MemoryTrackingState::LiveCount(), 0);
  
  // Add new vertices to ensure graph is still functional
  graph.AddVertex(MemoryTrackingState(100));
  EXPECT_TRUE(graph.FindVertex(MemoryTrackingState(100)) != graph.vertex_end());
}

TEST_F(MemoryManagementTest, RemoveVertexCleansUpMemory) {
  Graph<MemoryTrackingState> graph;
  
  // Add vertices
  for (int i = 0; i < 5; ++i) {
    graph.AddVertex(MemoryTrackingState(i));
  }
  
  // Add edges
  graph.AddEdge(MemoryTrackingState(0), MemoryTrackingState(1), 1.0);
  graph.AddEdge(MemoryTrackingState(1), MemoryTrackingState(2), 1.0);
  graph.AddEdge(MemoryTrackingState(2), MemoryTrackingState(3), 1.0);
  
  EXPECT_EQ(MemoryTrackingState::LiveCount(), 5);
  
  // Remove a vertex
  graph.RemoveVertex(MemoryTrackingState(1));
  
  // The state of the vertex is gone, and no other
  EXPECT_EQ(MemoryTrackingState::LiveCount(), 4);
  
  // Verify vertex is removed
  EXPECT_EQ(graph.FindVertex(MemoryTrackingState(1)), graph.vertex_end());
}

// ===== COPY AND MOVE SEMANTICS TESTS =====

TEST_F(MemoryManagementTest, CopyConstructorCreatesDeepCopy) {
  Graph<MemoryTrackingState> graph1;
  
  // Add vertices and edges to first graph
  for (int i = 0; i < 3; ++i) {
    graph1.AddVertex(MemoryTrackingState(i));
  }
  graph1.AddEdge(MemoryTrackingState(0), MemoryTrackingState(1), 1.0);
  graph1.AddEdge(MemoryTrackingState(1), MemoryTrackingState(2), 2.0);
  
  int construction_before_copy = MemoryTrackingState::construction_count;
  
  {
    // Copy construct
    Graph<MemoryTrackingState> graph2(graph1);
    
    // Should have created new objects
    EXPECT_GT(MemoryTrackingState::construction_count, construction_before_copy);
    
    // Verify both graphs have same structure
    EXPECT_EQ(graph2.GetVertexCount(), graph1.GetVertexCount());
    EXPECT_EQ(graph2.GetEdgeCount(), graph1.GetEdgeCount());
    
    // Modify graph2 shouldn't affect graph1
    graph2.RemoveVertex(MemoryTrackingState(0));
    EXPECT_NE(graph1.FindVertex(MemoryTrackingState(0)), graph1.vertex_end());
  }
  
  // graph2 destroyed, original graph1 should still be valid
  EXPECT_EQ(graph1.GetVertexCount(), 3u);
}

TEST_F(MemoryManagementTest, AssignmentOperatorHandlesMemoryCorrectly) {
  Graph<MemoryTrackingState> graph1;
  Graph<MemoryTrackingState> graph2;
  
  // Add vertices to both graphs
  for (int i = 0; i < 3; ++i) {
    graph1.AddVertex(MemoryTrackingState(i));
    graph2.AddVertex(MemoryTrackingState(i + 10));
  }
  
  int destruction_before_assign = MemoryTrackingState::destruction_count;
  
  // Assignment should clean up graph2's old data
  graph2 = graph1;
  
  // Should have destroyed old graph2 vertices
  EXPECT_GT(MemoryTrackingState::destruction_count, destruction_before_assign);
  
  // Verify graph2 now has graph1's structure
  EXPECT_NE(graph2.FindVertex(MemoryTrackingState(0)), graph2.vertex_end());
  EXPECT_EQ(graph2.FindVertex(MemoryTrackingState(10)), graph2.vertex_end());
}

TEST_F(MemoryManagementTest, MoveConstructorTransfersOwnership) {
  Graph<MemoryTrackingState> graph1;
  
  // Add vertices
  for (int i = 0; i < 5; ++i) {
    graph1.AddVertex(MemoryTrackingState(i));
  }
  
  int construction_before_move = MemoryTrackingState::construction_count;
  
  // Move construct
  Graph<MemoryTrackingState> graph2(std::move(graph1));
  
  // Should not create new vertex objects (ownership transferred)
  EXPECT_EQ(MemoryTrackingState::construction_count, construction_before_move);
  
  // graph2 should have the vertices
  EXPECT_EQ(graph2.GetVertexCount(), 5u);
  
  // graph1 should be empty after move
  EXPECT_EQ(graph1.GetVertexCount(), 0u);
}

// ===== EXCEPTION SAFETY TESTS =====

// A cost whose copy assignment throws. An edge that exists takes a new cost by
// assignment, and a new edge is made with a copy.
struct CostThatCannotBeAssigned {
  double value;
  explicit CostThatCannotBeAssigned(double v = 0.0) : value(v) {}
  CostThatCannotBeAssigned(const CostThatCannotBeAssigned&) = default;
  CostThatCannotBeAssigned& operator=(const CostThatCannotBeAssigned&) {
    throw std::runtime_error("assignment");
  }
};

struct PlainState {
  int64_t id;
};

using GraphOfSuchCosts = Graph<PlainState, CostThatCannotBeAssigned>;

// The direction that was missing is added first and taken out again when the
// other direction cannot take its new cost.
TEST(FailedUndirectedEdgeTest, TheDirectionThatWasAddedIsTakenOutAgain) {
  for (const bool other_way : {false, true}) {
    GraphOfSuchCosts graph;
    graph.AddEdge(PlainState{2}, PlainState{1}, CostThatCannotBeAssigned(7.0));
    const PlainState first{other_way ? 2 : 1};
    const PlainState second{other_way ? 1 : 2};
    EXPECT_THROW(
        graph.AddUndirectedEdge(first, second, CostThatCannotBeAssigned(9.0)),
        std::runtime_error);
    EXPECT_EQ(graph.GetEdgeCount(), 1u) << other_way;
    EXPECT_FALSE(graph.HasEdge(PlainState{1}, PlainState{2})) << other_way;
    EXPECT_EQ(graph.GetEdgeWeight(PlainState{2}, PlainState{1}).value, 7.0);
    EXPECT_NO_THROW(graph.ValidateStructure());
  }
}

// An undirected edge from a vertex to itself is one edge, made once. Its cost
// is never assigned, which this cost type would refuse.
TEST(FailedUndirectedEdgeTest, AnEdgeToItsOwnVertexIsMadeOnce) {
  for (const bool vertex_is_there : {false, true}) {
    GraphOfSuchCosts graph;
    if (vertex_is_there) graph.AddVertex(PlainState{1});
    EXPECT_NO_THROW(graph.AddUndirectedEdge(PlainState{1}, PlainState{1},
                                            CostThatCannotBeAssigned(9.0)));
    EXPECT_EQ(graph.GetVertexCount(), 1u);
    EXPECT_EQ(graph.GetEdgeCount(), 1u);
    EXPECT_EQ(graph.GetEdgeWeight(PlainState{1}, PlainState{1}).value, 9.0);
    EXPECT_NO_THROW(graph.ValidateStructure());
  }
}

// Test state whose copy can throw, and that counts the objects that exist
class ThrowingState {
public:
  static int copies_left;  // -1: no copy throws
  static int live_count;
  
  explicit ThrowingState(int64_t id) : id_(id) { ++live_count; }
  ThrowingState(const ThrowingState& other) : id_(other.id_) {
    if (copies_left == 0) throw std::runtime_error("Copy exception");
    if (copies_left > 0) --copies_left;
    ++live_count;
  }
  ThrowingState& operator=(const ThrowingState&) = default;
  ~ThrowingState() { --live_count; }
  
  int64_t id_;
};

int ThrowingState::copies_left = -1;
int ThrowingState::live_count = 0;

TEST_F(MemoryManagementTest, ExceptionDuringVertexAdditionDoesNotLeak) {
  Graph<ThrowingState> graph;
  graph.AddVertex(ThrowingState(1));
  graph.AddVertex(ThrowingState(2));
  ASSERT_EQ(ThrowingState::live_count, 2);
  
  // Each copy that AddVertex() makes throws in turn
  const ThrowingState added(3);
  int failures = 0;
  for (bool done = false; !done; ) {
    ThrowingState::copies_left = failures;
    try {
      graph.AddVertex(added);
      done = true;
    } catch (const std::runtime_error&) {
      ++failures;
    }
    ThrowingState::copies_left = -1;
    if (!done) {
      EXPECT_EQ(ThrowingState::live_count, 3) << failures;
      EXPECT_EQ(graph.GetVertexCount(), 2u) << failures;
      EXPECT_FALSE(graph.HasVertex(3)) << failures;
    }
    ASSERT_LT(failures, 100);
  }
  
  // The first copy makes the argument; the others are in the library
  EXPECT_GT(failures, 1);
  EXPECT_EQ(graph.GetVertexCount(), 3u);
  EXPECT_EQ(ThrowingState::live_count, 4);
}

// ===== LARGE GRAPH MEMORY TESTS =====

namespace {
// A state whose copy throws once a number of copies has been made
struct CountedCopyState {
  explicit CountedCopyState(int64_t state_id) : id(state_id) {}
  CountedCopyState(const CountedCopyState& other) : id(other.id) {
    if (copies_left == 0) throw std::runtime_error("copy");
    if (copies_left > 0) --copies_left;
  }
  CountedCopyState& operator=(const CountedCopyState&) = default;
  int64_t id;
  static int copies_left;  // -1: no copy throws
};
int CountedCopyState::copies_left = -1;

// Makes each copy of a removal throw in turn. Every failure must leave the
// graph as it was. Returns the number of failures.
template <typename Remove>
int FailEachCopy(Remove remove) {
  for (int copies = 0; copies < 100; ++copies) {
    Graph<CountedCopyState> graph;
    const CountedCopyState a(1), b(2);
    graph.AddUndirectedEdge(a, b, 1.0);
    CountedCopyState::copies_left = copies;
    try {
      remove(graph, a, b);
      CountedCopyState::copies_left = -1;
      return copies;
    } catch (const std::runtime_error&) {
      CountedCopyState::copies_left = -1;
    }
    EXPECT_EQ(graph.GetVertexCount(), 2u) << copies;
    EXPECT_TRUE(graph.HasEdge(a, b)) << copies;
    EXPECT_TRUE(graph.HasEdge(b, a)) << copies;
    EXPECT_NO_THROW(graph.ValidateStructure()) << copies;
  }
  ADD_FAILURE() << "the removal never succeeded";
  return 0;
}
}  // namespace

TEST_F(MemoryManagementTest, ARemovalWhoseCopyOfAStateThrowsChangesNothing) {
  using CountedGraph = Graph<CountedCopyState>;
  using S = CountedCopyState;
  EXPECT_GT(FailEachCopy([](CountedGraph& g, const S& a, const S& b) {
              g.RemoveEdge(a, b);
            }), 0);
  EXPECT_GT(FailEachCopy([](CountedGraph& g, const S& a, const S& b) {
              g.RemoveUndirectedEdge(a, b);
            }), 0);
  EXPECT_GT(FailEachCopy([](CountedGraph& g, const S& a, const S&) {
              g.RemoveVertex(a);
            }), 0);
  EXPECT_GT(FailEachCopy([](CountedGraph& g, const S& a, const S&) {
              g.RemoveVertexWithResult(a);
            }), 0);
}

TEST_F(MemoryManagementTest, LargeGraphMemoryManagement) {
  const int VERTEX_COUNT = 1000;
  const int EDGE_COUNT = 5000;
  
  {
    Graph<MemoryTrackingState> graph;
    
    // Add many vertices
    for (int i = 0; i < VERTEX_COUNT; ++i) {
      graph.AddVertex(MemoryTrackingState(i));
    }
    
    // Add many edges (random connections)
    for (int i = 0; i < EDGE_COUNT; ++i) {
      int src = i % VERTEX_COUNT;
      int dst = (i * 7 + 3) % VERTEX_COUNT;  // Pseudo-random destination
      graph.AddEdge(MemoryTrackingState(src), MemoryTrackingState(dst), i * 0.1);
    }
    
    EXPECT_EQ(graph.GetVertexCount(), static_cast<size_t>(VERTEX_COUNT));
    
    // Clear half the vertices
    for (int i = 0; i < VERTEX_COUNT / 2; ++i) {
      graph.RemoveVertex(MemoryTrackingState(i * 2));
    }
    
    EXPECT_EQ(graph.GetVertexCount(), static_cast<size_t>(VERTEX_COUNT / 2));
  }
  
  // TearDown will verify all memory was properly cleaned up
}

// ===== CYCLIC REFERENCE TESTS =====

TEST_F(MemoryManagementTest, CyclicGraphStructureNoLeak) {
  {
    Graph<MemoryTrackingState> graph;
    
    // Create a cyclic graph structure
    for (int i = 0; i < 10; ++i) {
      graph.AddVertex(MemoryTrackingState(i));
    }
    
    // Create cycles
    for (int i = 0; i < 10; ++i) {
      graph.AddEdge(MemoryTrackingState(i), 
                    MemoryTrackingState((i + 1) % 10), 1.0);
      graph.AddEdge(MemoryTrackingState(i), 
                    MemoryTrackingState((i + 5) % 10), 2.0);
    }
    
    // Graph with cycles should still clean up properly
  }
  
  // TearDown will verify no memory leaks
}

// ===== SELF-REFERENTIAL EDGE TESTS =====

TEST_F(MemoryManagementTest, SelfLoopMemoryManagement) {
  Graph<MemoryTrackingState> graph;
  
  // Create vertices with self-loops
  for (int i = 0; i < 5; ++i) {
    graph.AddVertex(MemoryTrackingState(i));
    graph.AddEdge(MemoryTrackingState(i), MemoryTrackingState(i), 1.0);
  }
  
  // Remove vertices with self-loops
  for (int i = 0; i < 5; ++i) {
    graph.RemoveVertex(MemoryTrackingState(i));
  }
  
  EXPECT_EQ(graph.GetVertexCount(), 0u);
  EXPECT_EQ(graph.GetEdgeCount(), 0u);
}

// ===== TREE MEMORY MANAGEMENT TESTS =====

TEST_F(MemoryManagementTest, TreeDestructorCleansUpMemory) {
  {
    Tree<MemoryTrackingState> tree;
    
    // Build a tree structure - Tree auto-creates root when adding first edge
    tree.AddEdge(MemoryTrackingState(0), MemoryTrackingState(1), 1.0);
    tree.AddEdge(MemoryTrackingState(0), MemoryTrackingState(2), 1.0);
    tree.AddEdge(MemoryTrackingState(1), MemoryTrackingState(3), 1.0);
    tree.AddEdge(MemoryTrackingState(1), MemoryTrackingState(4), 1.0);
    
    // Tree goes out of scope, should clean up
  }
  
  // TearDown will verify all memory was cleaned up
}

TEST_F(MemoryManagementTest, TreeSubtreeRemovalCleansUpMemory) {
  Tree<MemoryTrackingState> tree;
  
  // Build a tree - Tree auto-creates vertices when adding edges
  tree.AddEdge(MemoryTrackingState(0), MemoryTrackingState(1), 1.0);
  tree.AddEdge(MemoryTrackingState(0), MemoryTrackingState(2), 1.0);
  tree.AddEdge(MemoryTrackingState(1), MemoryTrackingState(3), 1.0);
  tree.AddEdge(MemoryTrackingState(1), MemoryTrackingState(4), 1.0);
  tree.AddEdge(MemoryTrackingState(2), MemoryTrackingState(5), 1.0);
  
  int destruction_before = MemoryTrackingState::destruction_count;
  
  // Remove a subtree
  tree.RemoveSubtree(MemoryTrackingState(1));
  
  // Should have destroyed the subtree vertices
  EXPECT_GT(MemoryTrackingState::destruction_count, destruction_before);
  
  // Verify subtree is removed
  EXPECT_EQ(tree.FindVertex(MemoryTrackingState(1)), tree.vertex_end());
  EXPECT_EQ(tree.FindVertex(MemoryTrackingState(3)), tree.vertex_end());
  EXPECT_EQ(tree.FindVertex(MemoryTrackingState(4)), tree.vertex_end());
  
  // Other vertices should still exist
  EXPECT_NE(tree.FindVertex(MemoryTrackingState(0)), tree.vertex_end());
  EXPECT_NE(tree.FindVertex(MemoryTrackingState(2)), tree.vertex_end());
  EXPECT_NE(tree.FindVertex(MemoryTrackingState(5)), tree.vertex_end());
}

// A cost, an element or an attribute that owns something gives it back when
// it leaves the container or another value takes its place.
using Owner = std::shared_ptr<int>;

struct Place {
  int64_t id;
};

long OwnersInside(const Owner& owner) { return owner.use_count() - 1; }

TEST(ReleaseTest, AGraphGivesTheCostOfARemovedOrUpdatedEdgeBack) {
  const Owner owner = std::make_shared<int>(0);
  Graph<Place, Owner> graph;
  graph.AddEdge(Place{1}, Place{2}, owner);
  ASSERT_EQ(OwnersInside(owner), 1);
  graph.RemoveEdge(Place{1}, Place{2});
  EXPECT_EQ(OwnersInside(owner), 0) << "RemoveEdge";

  graph.AddEdge(Place{1}, Place{2}, owner);
  graph.AddEdge(Place{1}, Place{2}, nullptr);
  EXPECT_EQ(OwnersInside(owner), 0) << "an update";

  graph.AddEdge(Place{1}, Place{2}, owner);
  graph.RemoveVertex(2);
  EXPECT_EQ(OwnersInside(owner), 0) << "RemoveVertex of the destination";

  graph.AddEdge(Place{1}, Place{2}, owner);
  graph.RemoveVertex(1);
  EXPECT_EQ(OwnersInside(owner), 0) << "RemoveVertex of the source";
}

TEST(ReleaseTest, ATreeGivesTheCostAboveARemovedSubtreeBack) {
  const Owner owner = std::make_shared<int>(0);
  Tree<Place, Owner> tree;
  tree.AddEdge(Place{1}, Place{2}, owner);
  ASSERT_EQ(OwnersInside(owner), 1);
  tree.RemoveSubtree(2);
  EXPECT_EQ(OwnersInside(owner), 0) << "RemoveSubtree";

  tree.AddEdge(Place{1}, Place{2}, owner);
  tree.AddEdge(Place{1}, Place{2}, nullptr);
  EXPECT_EQ(OwnersInside(owner), 0) << "an update";
}

struct OwningItem {
  int64_t id = 0;
  Owner owner;
};

struct LowerItemFirst {
  bool operator()(const OwningItem& a, const OwningItem& b) const {
    return a.id < b.id;
  }
};

TEST(ReleaseTest, AQueueGivesAnUpdatedElementBack) {
  const Owner owner = std::make_shared<int>(0);
  DynamicPriorityQueue<OwningItem, LowerItemFirst> queue;
  OwningItem item;
  item.id = 1;
  item.owner = owner;
  queue.Push(item);
  item.owner = nullptr;
  ASSERT_EQ(OwnersInside(owner), 1);
  queue.Push(item);
  EXPECT_EQ(OwnersInside(owner), 0) << "Push";

  item.owner = owner;
  queue.Update(item);
  item.owner = nullptr;
  ASSERT_EQ(OwnersInside(owner), 1);
  queue.Update(item);
  EXPECT_EQ(OwnersInside(owner), 0) << "Update";
}

TEST(ReleaseTest, AnAttributeMapGivesAValueBack) {
  const Owner owner = std::make_shared<int>(0);
  AttributeMap attributes;
  attributes.SetAttribute("a", owner);
  attributes.SetAttribute("a", 1);
  EXPECT_EQ(OwnersInside(owner), 0) << "another value";

  attributes.SetAttribute("a", owner);
  attributes.RemoveAttribute("a");
  EXPECT_EQ(OwnersInside(owner), 0) << "RemoveAttribute";

  attributes.SetAttribute("a", owner);
  attributes.ClearAttributes();
  EXPECT_EQ(OwnersInside(owner), 0) << "ClearAttributes";

  attributes.SetAttribute("a", owner);
  attributes = AttributeMap();
  EXPECT_EQ(OwnersInside(owner), 0) << "an assignment";
}

}  // namespace
