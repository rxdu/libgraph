/*
 * dfs_comprehensive_test.cpp
 *
 * Created on: Aug 2025
 * Description: Comprehensive tests for DFS algorithm edge cases and error conditions
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <vector>
#include <atomic>

#include "graph/graph.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/search_algorithm.hpp"

using namespace xmotion;

namespace {

// Test state for DFS comprehensive testing
struct DFSTestState {
  int id;
  explicit DFSTestState(int i) : id(i) {}
  bool operator==(const DFSTestState& other) const { return id == other.id; }
  int GetId() const { return id; }
};

class DFSComprehensiveTest : public ::testing::Test {
protected:
  void SetUp() override {
    graph_ = std::make_unique<Graph<DFSTestState, double>>();
  }

  void TearDown() override {
    graph_.reset();
  }

  std::unique_ptr<Graph<DFSTestState, double>> graph_;
};

// Test DFS with nullptr graph
TEST_F(DFSComprehensiveTest, NullptrGraphHandling) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  // Test with nullptr graph
  auto path = DFS::Search<DFSTestState, double, DefaultIndexer<DFSTestState>>(
      nullptr, context, DFSTestState(1), DFSTestState(2));
  
  EXPECT_TRUE(path.empty());
}

// Test DFS with empty graph
TEST_F(DFSComprehensiveTest, EmptyGraphHandling) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(2));
  
  EXPECT_TRUE(path.empty());
}

// Test DFS with non-existent start vertex
TEST_F(DFSComprehensiveTest, NonExistentStartVertex) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  graph_->AddVertex(DFSTestState(2));
  
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(2));
  
  EXPECT_TRUE(path.empty());
}

// Test DFS with non-existent goal vertex
TEST_F(DFSComprehensiveTest, NonExistentGoalVertex) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  graph_->AddVertex(DFSTestState(1));
  
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(2));
  
  EXPECT_TRUE(path.empty());
}

// Test DFS with single vertex (start == goal)
TEST_F(DFSComprehensiveTest, SingleVertexPath) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  graph_->AddVertex(DFSTestState(1));
  
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(1));
  
  EXPECT_EQ(path.size(), 1);
  EXPECT_EQ(path[0].id, 1);
}

// Test DFS with disconnected graph components
TEST_F(DFSComprehensiveTest, DisconnectedComponents) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  // Component 1: 1 -> 2
  graph_->AddVertex(DFSTestState(1));
  graph_->AddVertex(DFSTestState(2));
  graph_->AddEdge(DFSTestState(1), DFSTestState(2), 1.0);
  
  // Component 2: 3 -> 4 (disconnected)
  graph_->AddVertex(DFSTestState(3));
  graph_->AddVertex(DFSTestState(4));
  graph_->AddEdge(DFSTestState(3), DFSTestState(4), 1.0);
  
  // Try to find path between disconnected components
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(3));
  
  EXPECT_TRUE(path.empty());
}

// Test DFS with cycles
TEST_F(DFSComprehensiveTest, GraphWithCycles) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  // Create cycle: 1 -> 2 -> 3 -> 1
  graph_->AddVertex(DFSTestState(1));
  graph_->AddVertex(DFSTestState(2));
  graph_->AddVertex(DFSTestState(3));
  graph_->AddEdge(DFSTestState(1), DFSTestState(2), 1.0);
  graph_->AddEdge(DFSTestState(2), DFSTestState(3), 1.0);
  graph_->AddEdge(DFSTestState(3), DFSTestState(1), 1.0);
  
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(3));
  
  EXPECT_FALSE(path.empty());
  EXPECT_EQ(path.front().id, 1);
  EXPECT_EQ(path.back().id, 3);
}

// Test DFS TraverseAll method
TEST_F(DFSComprehensiveTest, TraverseAllMethod) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  // Create connected component
  for (int i = 1; i <= 5; ++i) {
    graph_->AddVertex(DFSTestState(i));
  }
  for (int i = 1; i < 5; ++i) {
    graph_->AddEdge(DFSTestState(i), DFSTestState(i + 1), 1.0);
  }
  
  // Test TraverseAll with valid start
  bool result = DFS::TraverseAll(graph_.get(), context, DFSTestState(1));
  EXPECT_TRUE(result);
  
  // Test TraverseAll with nullptr graph
  bool null_result = DFS::TraverseAll<DFSTestState, double, DefaultIndexer<DFSTestState>>(
      nullptr, context, DFSTestState(1));
  EXPECT_FALSE(null_result);
  
  // Test TraverseAll with non-existent start
  bool invalid_result = DFS::TraverseAll(graph_.get(), context, DFSTestState(10));
  EXPECT_FALSE(invalid_result);
}

// Test DFS IsReachable method
TEST_F(DFSComprehensiveTest, IsReachableMethod) {
  // Create path: 1 -> 2 -> 3
  graph_->AddVertex(DFSTestState(1));
  graph_->AddVertex(DFSTestState(2));
  graph_->AddVertex(DFSTestState(3));
  graph_->AddEdge(DFSTestState(1), DFSTestState(2), 1.0);
  graph_->AddEdge(DFSTestState(2), DFSTestState(3), 1.0);
  
  // Test reachable vertices
  EXPECT_TRUE(DFS::IsReachable(graph_.get(), DFSTestState(1), DFSTestState(3)));
  EXPECT_TRUE(DFS::IsReachable(graph_.get(), DFSTestState(1), DFSTestState(2)));
  
  // Test unreachable vertex
  graph_->AddVertex(DFSTestState(4)); // Isolated vertex
  EXPECT_FALSE(DFS::IsReachable(graph_.get(), DFSTestState(1), DFSTestState(4)));
  
  // Test same vertex
  EXPECT_TRUE(DFS::IsReachable(graph_.get(), DFSTestState(1), DFSTestState(1)));
}

// Test DFS with shared_ptr graph overloads
TEST_F(DFSComprehensiveTest, SharedPtrGraphOverloads) {
  auto shared_graph = std::make_shared<Graph<DFSTestState, double>>();
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  shared_graph->AddVertex(DFSTestState(1));
  shared_graph->AddVertex(DFSTestState(2));
  shared_graph->AddEdge(DFSTestState(1), DFSTestState(2), 1.0);
  
  // Test shared_ptr overload with context
  auto path1 = DFS::Search(shared_graph, context, DFSTestState(1), DFSTestState(2));
  EXPECT_EQ(path1.size(), 2);
  
  // Test shared_ptr overload without context (legacy)
  auto path2 = DFS::Search(shared_graph, DFSTestState(1), DFSTestState(2));
  EXPECT_EQ(path2.size(), 2);
}

// Test DFS with complex branching structure
TEST_F(DFSComprehensiveTest, ComplexBranchingStructure) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  /*
   * Create complex structure:
   *     1
   *   /   \
   *  2     3
   * / \   / \
   *4   5 6   7
   *         /
   *        8
   */
  for (int i = 1; i <= 8; ++i) {
    graph_->AddVertex(DFSTestState(i));
  }
  
  graph_->AddEdge(DFSTestState(1), DFSTestState(2), 1.0);
  graph_->AddEdge(DFSTestState(1), DFSTestState(3), 1.0);
  graph_->AddEdge(DFSTestState(2), DFSTestState(4), 1.0);
  graph_->AddEdge(DFSTestState(2), DFSTestState(5), 1.0);
  graph_->AddEdge(DFSTestState(3), DFSTestState(6), 1.0);
  graph_->AddEdge(DFSTestState(3), DFSTestState(7), 1.0);
  graph_->AddEdge(DFSTestState(7), DFSTestState(8), 1.0);
  
  // Test multiple paths exist - DFS should find one
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(8));
  
  EXPECT_FALSE(path.empty());
  EXPECT_EQ(path.front().id, 1);
  EXPECT_EQ(path.back().id, 8);
  
  // Verify DFS traversal order characteristics (depth-first behavior)
  EXPECT_GE(path.size(), 4); // Minimum path length from 1 to 8
}

// Test DFS strategy with custom comparator
TEST_F(DFSComprehensiveTest, CustomTransitionComparator) {
  SearchContext<DFSTestState, int, DefaultIndexer<DFSTestState>> context;
  Graph<DFSTestState, int> int_graph;
  
  int_graph.AddVertex(DFSTestState(1));
  int_graph.AddVertex(DFSTestState(2));
  int_graph.AddVertex(DFSTestState(3));
  int_graph.AddEdge(DFSTestState(1), DFSTestState(2), 5);
  int_graph.AddEdge(DFSTestState(2), DFSTestState(3), 3);
  
  auto path = DFS::Search(&int_graph, context, DFSTestState(1), DFSTestState(3));
  
  EXPECT_EQ(path.size(), 3);
  EXPECT_EQ(path[0].id, 1);
  EXPECT_EQ(path[1].id, 2);
  EXPECT_EQ(path[2].id, 3);
}

// Test DFS with self-loop edges
TEST_F(DFSComprehensiveTest, SelfLoopHandling) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  
  graph_->AddVertex(DFSTestState(1));
  graph_->AddVertex(DFSTestState(2));
  graph_->AddEdge(DFSTestState(1), DFSTestState(1), 1.0); // Self-loop
  graph_->AddEdge(DFSTestState(1), DFSTestState(2), 1.0);
  
  auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(2));
  
  EXPECT_EQ(path.size(), 2);
  EXPECT_EQ(path[0].id, 1);
  EXPECT_EQ(path[1].id, 2);
}

// A reused context gives the same path on every search
TEST_F(DFSComprehensiveTest, ContextReuseKeepsResult) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;

  const int GRAPH_SIZE = 100;
  for (int i = 1; i <= GRAPH_SIZE; ++i) {
    graph_->AddVertex(DFSTestState(i));
    if (i > 1) {
      graph_->AddEdge(DFSTestState(i-1), DFSTestState(i), 1.0);
    }
  }

  for (int i = 0; i < 10; ++i) {
    context.Reset();
    auto path = DFS::Search(graph_.get(), context, DFSTestState(1), DFSTestState(GRAPH_SIZE));
    EXPECT_EQ(path.size(), GRAPH_SIZE);
  }
}

// Two branches leave the start. A depth-first search follows the branch added
// first to its end before it tries the other one, so the path it returns
// depends on which branch reaches the goal first in that order, not on which
// is shorter.
TEST_F(DFSComprehensiveTest, FollowsTheFirstBranchToItsEnd) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  for (int i = 0; i <= 4; ++i) graph_->AddVertex(DFSTestState(i));
  // Long branch first: 0 -> 1 -> 3 -> 4. Short branch second: 0 -> 2 -> 4.
  graph_->AddEdge(DFSTestState(0), DFSTestState(1), 1.0);
  graph_->AddEdge(DFSTestState(0), DFSTestState(2), 1.0);
  graph_->AddEdge(DFSTestState(1), DFSTestState(3), 1.0);
  graph_->AddEdge(DFSTestState(3), DFSTestState(4), 1.0);
  graph_->AddEdge(DFSTestState(2), DFSTestState(4), 1.0);

  auto path = DFS::Search(graph_.get(), context, DFSTestState(0), DFSTestState(4));
  ASSERT_EQ(path.size(), 4u);
  EXPECT_EQ(path[1].id, 1);
  EXPECT_EQ(path[2].id, 3);

  // Vertex 2 is reached only after the first branch is exhausted, so a
  // traversal reaches it from the start and reaches 4 from 3.
  ASSERT_TRUE(DFS::TraverseAll(graph_.get(), context, DFSTestState(0)));
  EXPECT_EQ(context.GetSearchInfo(4).GetParent(), 3);
  EXPECT_EQ(context.GetSearchInfo(2).GetParent(), 0);
}

// The same graph with the short branch added first: the search takes it.
TEST_F(DFSComprehensiveTest, TakesTheShortBranchWhenItWasAddedFirst) {
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;
  for (int i = 0; i <= 4; ++i) graph_->AddVertex(DFSTestState(i));
  graph_->AddEdge(DFSTestState(0), DFSTestState(2), 1.0);
  graph_->AddEdge(DFSTestState(0), DFSTestState(1), 1.0);
  graph_->AddEdge(DFSTestState(1), DFSTestState(3), 1.0);
  graph_->AddEdge(DFSTestState(3), DFSTestState(4), 1.0);
  graph_->AddEdge(DFSTestState(2), DFSTestState(4), 1.0);

  auto path = DFS::Search(graph_.get(), context, DFSTestState(0), DFSTestState(4));
  ASSERT_EQ(path.size(), 3u);
  EXPECT_EQ(path[1].id, 2);
}

// Test concurrent DFS searches with shared strategy instance
// This verifies the thread-safety fix where the timestamp counter is stored
// in SearchContext instead of the DfsStrategy
TEST_F(DFSComprehensiveTest, ConcurrentSearchesWithSharedStrategy) {
  // Create a graph suitable for concurrent searches
  const int GRAPH_SIZE = 50;
  for (int i = 1; i <= GRAPH_SIZE; ++i) {
    graph_->AddVertex(DFSTestState(i));
    if (i > 1) {
      graph_->AddEdge(DFSTestState(i-1), DFSTestState(i), 1.0);
    }
    // Add some cross-edges for more interesting graph structure
    if (i > 5) {
      graph_->AddEdge(DFSTestState(i), DFSTestState(i-5), 2.0);
    }
  }

  // Create a shared strategy instance (this was previously unsafe)
  auto strategy = MakeDfsStrategy<DFSTestState, double, DefaultIndexer<DFSTestState>>();

  const int NUM_THREADS = 10;
  const int SEARCHES_PER_THREAD = 20;
  std::vector<std::thread> threads;
  std::atomic<int> success_count{0};
  std::atomic<int> failure_count{0};

  // Lambda for each thread to execute concurrent DFS searches
  auto search_task = [&](int thread_id) {
    // Each thread has its own SearchContext (this is the correct usage pattern)
    SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;

    for (int i = 0; i < SEARCHES_PER_THREAD; ++i) {
      context.Reset();

      // Search from vertex 1 to a random goal
      int goal = (thread_id * SEARCHES_PER_THREAD + i) % (GRAPH_SIZE - 1) + 2;
      auto start_it = graph_->FindVertex(DFSTestState(1));
      auto goal_it = graph_->FindVertex(DFSTestState(goal));

      if (start_it != graph_->vertex_end() && goal_it != graph_->vertex_end()) {
        // Use the SearchAlgorithm directly with the shared strategy
        auto path = SearchAlgorithm<decltype(strategy), DFSTestState, double, DefaultIndexer<DFSTestState>>
            ::Search(graph_.get(), context, start_it, goal_it, strategy);

        // Verify the path is valid
        if (!path.empty()) {
          // Path should start at vertex 1
          if (path[0].id == 1 && path.back().id == goal) {
            success_count++;
          } else {
            failure_count++;
          }
        } else {
          // Empty path could be valid if no path exists, but in our graph all vertices are reachable
          failure_count++;
        }
      }
    }
  };

  // Launch threads
  for (int t = 0; t < NUM_THREADS; ++t) {
    threads.emplace_back(search_task, t);
  }

  // Wait for all threads to complete
  for (auto& t : threads) {
    t.join();
  }

  // All searches should succeed
  EXPECT_EQ(failure_count.load(), 0) << "Some concurrent DFS searches failed";
  EXPECT_EQ(success_count.load(), NUM_THREADS * SEARCHES_PER_THREAD)
      << "Not all concurrent searches completed successfully";
}

// DfsStrategy keeps its timestamp counter in the SearchContext. A search
// through the strategy leaves the counter there, and Reset() clears it.
TEST_F(DFSComprehensiveTest, ContextAttributeResetBetweenSearches) {
  // Create simple graph
  for (int i = 1; i <= 5; ++i) {
    graph_->AddVertex(DFSTestState(i));
    if (i > 1) {
      graph_->AddEdge(DFSTestState(i-1), DFSTestState(i), 1.0);
    }
  }

  using Strategy = DfsStrategy<DFSTestState, double, DefaultIndexer<DFSTestState>>;
  using Algorithm =
      SearchAlgorithm<Strategy, DFSTestState, double, DefaultIndexer<DFSTestState>>;
  const Strategy strategy;
  const Graph<DFSTestState, double>* graph = graph_.get();
  const auto start = graph->FindVertex(DFSTestState(1));
  const auto goal = graph->FindVertex(DFSTestState(5));
  SearchContext<DFSTestState, double, DefaultIndexer<DFSTestState>> context;

  // First search
  auto path1 = Algorithm::Search(graph, context, start, goal, strategy);
  EXPECT_EQ(path1.size(), 5);

  // Check that timestamp counter was used
  EXPECT_TRUE(context.HasContextAttribute(Strategy::TIMESTAMP_COUNTER_KEY));
  int64_t first_counter =
      context.GetContextAttributeOr<int64_t>(Strategy::TIMESTAMP_COUNTER_KEY, 0);
  EXPECT_GT(first_counter, 0);

  // Reset context
  context.Reset();

  // Counter should be cleared
  int64_t reset_counter =
      context.GetContextAttributeOr<int64_t>(Strategy::TIMESTAMP_COUNTER_KEY, 0);
  EXPECT_EQ(reset_counter, 0);

  // Second search should work correctly
  auto path2 = Algorithm::Search(graph, context, start, goal, strategy);
  EXPECT_EQ(path2.size(), 5);

  // Counter should be populated again
  int64_t second_counter =
      context.GetContextAttributeOr<int64_t>(Strategy::TIMESTAMP_COUNTER_KEY, 0);
  EXPECT_GT(second_counter, 0);
}

}  // namespace
