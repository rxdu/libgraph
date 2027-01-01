/*
 * threadsafe_search_test.cpp
 *
 * Created on: 2025
 * Description: Tests for thread-safe search algorithms using SearchContext
 *
 * Copyright (c) 2021 Ruixiang Du (rdu)
 */

#include <thread>
#include <atomic>
#include <vector>
#include <functional>
#include <future>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/astar.hpp"
#include "graph/impl/default_indexer.hpp"

using namespace xmotion;

namespace {

// Test state for thread-safe search tests
class ThreadSafeSearchState {
public:
  ThreadSafeSearchState(int64_t id) : id_(id) {}
  int64_t id_;
  int64_t GetId() const { return id_; }
  
  bool operator==(const ThreadSafeSearchState& other) const {
    return id_ == other.id_;
  }
};

class ThreadSafeSearchTest : public testing::Test {
protected:
  void SetUp() override {
    // Create a test graph: 0 -> 1 -> 2 -> 3 -> 4
    //                     |    |    |    |    |
    //                     v    v    v    v    v  
    //                     5 -> 6 -> 7 -> 8 -> 9
    for (int i = 0; i < 10; ++i) {
      test_graph_.AddVertex(ThreadSafeSearchState(i));
    }
    
    // Horizontal edges (cost 1.0)
    for (int i = 0; i < 4; ++i) {
      test_graph_.AddEdge(ThreadSafeSearchState(i), ThreadSafeSearchState(i + 1), 1.0);
      test_graph_.AddEdge(ThreadSafeSearchState(i + 5), ThreadSafeSearchState(i + 6), 1.0);
    }
    
    // Vertical edges (cost 2.0) 
    for (int i = 0; i < 5; ++i) {
      test_graph_.AddEdge(ThreadSafeSearchState(i), ThreadSafeSearchState(i + 5), 2.0);
    }
    
    // Diagonal shortcuts (cost 3.0)
    test_graph_.AddEdge(ThreadSafeSearchState(0), ThreadSafeSearchState(6), 3.0);
    test_graph_.AddEdge(ThreadSafeSearchState(1), ThreadSafeSearchState(7), 3.0);
    test_graph_.AddEdge(ThreadSafeSearchState(2), ThreadSafeSearchState(8), 3.0);
  }
  
  static std::vector<int64_t> Ids(const Path<ThreadSafeSearchState>& path) {
    std::vector<int64_t> ids;
    for (const auto& state : path) ids.push_back(state.id_);
    return ids;
  }

  // The path that `search` finds for each pair of the ten vertices, one
  // search at a time. [start][goal] is empty where there is no path. The
  // concurrent tests compare what each thread gets with this table.
  template <typename SearchFunc>
  std::vector<std::vector<std::vector<int64_t>>> PathsFoundAlone(
      SearchFunc search) const {
    std::vector<std::vector<std::vector<int64_t>>> table(
        10, std::vector<std::vector<int64_t>>(10));
    for (int start = 0; start < 10; ++start) {
      for (int goal = 0; goal < 10; ++goal) {
        table[start][goal] = Ids(search(start, goal));
      }
    }
    return table;
  }

  Graph<ThreadSafeSearchState, double> test_graph_;
};

// ===== BASIC FUNCTIONALITY TESTS =====

TEST_F(ThreadSafeSearchTest, SearchContextBasicOperations) {
  SearchContext<ThreadSafeSearchState, double, DefaultIndexer<ThreadSafeSearchState>> context;
  
  EXPECT_TRUE(context.Empty());
  EXPECT_EQ(context.Size(), 0);
  
  auto& info = context.GetSearchInfo(123);
  EXPECT_EQ(info.GetGCost<double>(), std::numeric_limits<double>::max());
  EXPECT_FALSE(info.GetChecked());
  
  EXPECT_FALSE(context.Empty());
  EXPECT_EQ(context.Size(), 1);
  EXPECT_TRUE(context.HasSearchInfo(123));
  
  info.SetGCost(5.0);
  info.SetChecked(true);
  
  const auto& const_info = context.GetSearchInfo(123);
  EXPECT_EQ(const_info.GetGCost<double>(), 5.0);
  EXPECT_TRUE(const_info.GetChecked());
  
  context.Reset();
  EXPECT_EQ(context.Size(), 1);
  EXPECT_EQ(context.GetSearchInfo(123).GetGCost<double>(), std::numeric_limits<double>::max());
  EXPECT_FALSE(context.GetSearchInfo(123).GetChecked());
  
  context.Clear();
  EXPECT_TRUE(context.Empty());
  EXPECT_EQ(context.Size(), 0);
}

TEST_F(ThreadSafeSearchTest, DijkstraThreadSafeBasicPath) {
  SearchContext<ThreadSafeSearchState, double, DefaultIndexer<ThreadSafeSearchState>> context;
  
  auto path = Dijkstra::Search(&test_graph_, context,
                               ThreadSafeSearchState(0), 
                               ThreadSafeSearchState(4));
  
  ASSERT_EQ(path.size(), 5);
  for (size_t i = 0; i < path.size(); ++i) {
    EXPECT_EQ(path[i].id_, i);
  }
  
  // Verify context has search information
  EXPECT_FALSE(context.Empty());
  EXPECT_TRUE(context.HasSearchInfo(0));
  EXPECT_TRUE(context.HasSearchInfo(4));
  EXPECT_EQ(context.GetSearchInfo(0).GetGCost<double>(), 0.0);
  EXPECT_EQ(context.GetSearchInfo(4).GetGCost<double>(), 4.0);
}

TEST_F(ThreadSafeSearchTest, AStarThreadSafeBasicPath) {
  SearchContext<ThreadSafeSearchState, double, DefaultIndexer<ThreadSafeSearchState>> context;
  
  auto heuristic = [](const ThreadSafeSearchState& s1, const ThreadSafeSearchState& s2) {
    return std::abs(s1.id_ - s2.id_);
  };
  
  auto path = AStar::Search(&test_graph_, context,
                            ThreadSafeSearchState(0), 
                            ThreadSafeSearchState(9),
                            heuristic);
  
  EXPECT_FALSE(path.empty());
  EXPECT_EQ(path.front().id_, 0);
  EXPECT_EQ(path.back().id_, 9);
  
  // A* should find a reasonable path
  EXPECT_LE(path.size(), 8); // Should not be longer than naive path
}

TEST_F(ThreadSafeSearchTest, ConvenienceMethodsWork) {
  // Test methods that create their own context
  auto dijkstra_path = Dijkstra::Search(&test_graph_,
                                        ThreadSafeSearchState(0), 
                                        ThreadSafeSearchState(4));
  EXPECT_EQ(dijkstra_path.size(), 5);
  
  auto heuristic = [](const ThreadSafeSearchState& s1, const ThreadSafeSearchState& s2) {
    return std::abs(s1.id_ - s2.id_);
  };
  
  auto astar_path = AStar::Search(&test_graph_,
                                  ThreadSafeSearchState(0), 
                                  ThreadSafeSearchState(9),
                                  heuristic);
  EXPECT_FALSE(astar_path.empty());
}

// ===== THREAD SAFETY TESTS =====

TEST_F(ThreadSafeSearchTest, ConcurrentDijkstraSearches) {
  const int NUM_THREADS = 8;
  const int SEARCHES_PER_THREAD = 10;
  
  std::atomic<int> successful_searches(0);
  std::atomic<int> failed_searches(0);
  std::vector<std::future<void>> futures;
  
  for (int t = 0; t < NUM_THREADS; ++t) {
    futures.push_back(std::async(std::launch::async, [&, t]() {
      for (int s = 0; s < SEARCHES_PER_THREAD; ++s) {
        try {
          // Each thread searches different paths
          int start_id = (t * 2) % 5; // 0, 2, 4, 1, 3, 0, 2, 4
          int goal_id = start_id + 5; // Bottom row
          
          auto path = Dijkstra::Search(&test_graph_,
                                                 ThreadSafeSearchState(start_id),
                                                 ThreadSafeSearchState(goal_id));
          
          if (!path.empty() && path.front().id_ == start_id && path.back().id_ == goal_id) {
            successful_searches++;
          } else {
            failed_searches++;
          }
        } catch (...) {
          failed_searches++;
        }
      }
    }));
  }
  
  // Wait for all threads to complete
  for (auto& future : futures) {
    future.wait();
  }
  
  EXPECT_EQ(successful_searches.load(), NUM_THREADS * SEARCHES_PER_THREAD);
  EXPECT_EQ(failed_searches.load(), 0);
}

// Each thread gets the path the same search finds when it runs alone. The
// heuristic is not admissible on this graph, so that path is not always a
// shortest one; the test is about concurrency, not about optimality.
TEST_F(ThreadSafeSearchTest, ConcurrentAStarSearches) {
  const int NUM_THREADS = 6;
  const int SEARCHES_PER_THREAD = 15;

  auto heuristic = [](const ThreadSafeSearchState& s1, const ThreadSafeSearchState& s2) {
    return static_cast<double>(std::abs(s1.id_ - s2.id_));
  };
  const auto alone = PathsFoundAlone([&](int start, int goal) {
    return AStar::Search(&test_graph_, ThreadSafeSearchState(start),
                         ThreadSafeSearchState(goal), heuristic);
  });

  std::atomic<int> matching(0);
  std::atomic<int> differing(0);
  std::atomic<int> thrown(0);
  std::vector<std::future<void>> futures;

  for (int t = 0; t < NUM_THREADS; ++t) {
    futures.push_back(std::async(std::launch::async, [&, t, heuristic]() {
      for (int s = 0; s < SEARCHES_PER_THREAD; ++s) {
        try {
          int start_id = t % 10;
          int goal_id = (start_id + 5 + s) % 10;

          auto path = AStar::Search(&test_graph_,
                                    ThreadSafeSearchState(start_id),
                                    ThreadSafeSearchState(goal_id),
                                    heuristic);
          if (Ids(path) == alone[start_id][goal_id]) {
            matching++;
          } else {
            differing++;
          }
        } catch (...) {
          thrown++;
        }
      }
    }));
  }

  for (auto& future : futures) {
    future.wait();
  }

  EXPECT_EQ(matching.load(), NUM_THREADS * SEARCHES_PER_THREAD);
  EXPECT_EQ(differing.load(), 0);
  EXPECT_EQ(thrown.load(), 0);
}

TEST_F(ThreadSafeSearchTest, MixedConcurrentSearchAlgorithms) {
  const int NUM_THREADS = 10;
  const int OPERATIONS_PER_THREAD = 8;
  
  std::atomic<int> dijkstra_success(0);
  std::atomic<int> astar_success(0);
  std::atomic<int> failures(0);
  std::vector<std::future<void>> futures;
  
  auto heuristic = [](const ThreadSafeSearchState& s1, const ThreadSafeSearchState& s2) {
    return std::abs(s1.id_ - s2.id_);
  };
  
  for (int t = 0; t < NUM_THREADS; ++t) {
    futures.push_back(std::async(std::launch::async, [&, t, heuristic]() {
      for (int op = 0; op < OPERATIONS_PER_THREAD; ++op) {
        try {
          int start_id = (t + op) % 5;
          int goal_id = start_id + 5;
          
          if (op % 2 == 0) {
            // Use Dijkstra
            auto path = Dijkstra::Search(&test_graph_,
                                                   ThreadSafeSearchState(start_id),
                                                   ThreadSafeSearchState(goal_id));
            if (!path.empty()) {
              dijkstra_success++;
            } else {
              failures++;
            }
          } else {
            // Use A*
            auto path = AStar::Search(&test_graph_,
                                                ThreadSafeSearchState(start_id),
                                                ThreadSafeSearchState(goal_id),
                                                heuristic);
            if (!path.empty()) {
              astar_success++;
            } else {
              failures++;
            }
          }
        } catch (...) {
          failures++;
        }
      }
    }));
  }
  
  // Wait for all threads to complete
  for (auto& future : futures) {
    future.wait();
  }
  
  EXPECT_GT(dijkstra_success.load(), 0);
  EXPECT_GT(astar_success.load(), 0);
  EXPECT_EQ(failures.load(), 0);
  
  std::cout << "Mixed concurrent: " << dijkstra_success.load() << " Dijkstra, "
            << astar_success.load() << " A*, " << failures.load() << " failures\n";
}

// ===== PERFORMANCE AND STRESS TESTS =====

// Twenty threads, each of which gets the path Dijkstra finds when it runs
// alone, and no exception.
TEST_F(ThreadSafeSearchTest, HighConcurrencyStressTest) {
  const int NUM_THREADS = 20;
  const int OPERATIONS_PER_THREAD = 50;

  const auto alone = PathsFoundAlone([&](int start, int goal) {
    return Dijkstra::Search(&test_graph_, ThreadSafeSearchState(start),
                            ThreadSafeSearchState(goal));
  });

  std::atomic<int> matching(0);
  std::atomic<int> differing(0);
  std::atomic<int> thrown(0);
  std::vector<std::future<void>> futures;

  for (int t = 0; t < NUM_THREADS; ++t) {
    futures.push_back(std::async(std::launch::async, [&, t]() {
      for (int op = 0; op < OPERATIONS_PER_THREAD; ++op) {
        try {
          int start_id = (t * 7 + op * 3) % 10;
          int goal_id = (start_id + 5) % 10;

          auto path = Dijkstra::Search(&test_graph_,
                                       ThreadSafeSearchState(start_id),
                                       ThreadSafeSearchState(goal_id));
          if (Ids(path) == alone[start_id][goal_id]) {
            matching++;
          } else {
            differing++;
          }
        } catch (...) {
          thrown++;
        }
      }
    }));
  }

  for (auto& future : futures) {
    future.wait();
  }

  EXPECT_EQ(matching.load(), NUM_THREADS * OPERATIONS_PER_THREAD);
  EXPECT_EQ(differing.load(), 0);
  EXPECT_EQ(thrown.load(), 0);
}

TEST_F(ThreadSafeSearchTest, NoPathFoundThreadSafety) {
  // Create a disconnected graph for testing no-path scenarios
  Graph<ThreadSafeSearchState, double> disconnected_graph;
  
  // Island 1: 0-1-2
  for (int i = 0; i < 3; ++i) {
    disconnected_graph.AddVertex(ThreadSafeSearchState(i));
  }
  disconnected_graph.AddEdge(ThreadSafeSearchState(0), ThreadSafeSearchState(1), 1.0);
  disconnected_graph.AddEdge(ThreadSafeSearchState(1), ThreadSafeSearchState(2), 1.0);
  
  // Island 2: 10-11-12
  for (int i = 10; i < 13; ++i) {
    disconnected_graph.AddVertex(ThreadSafeSearchState(i));
  }
  disconnected_graph.AddEdge(ThreadSafeSearchState(10), ThreadSafeSearchState(11), 1.0);
  disconnected_graph.AddEdge(ThreadSafeSearchState(11), ThreadSafeSearchState(12), 1.0);
  
  const int NUM_THREADS = 4;
  std::vector<std::future<bool>> futures;
  
  for (int t = 0; t < NUM_THREADS; ++t) {
    futures.push_back(std::async(std::launch::async, [&]() {
      try {
        // Try to find path between disconnected components
        auto path = Dijkstra::Search(&disconnected_graph,
                                               ThreadSafeSearchState(0),
                                               ThreadSafeSearchState(10));
        return path.empty(); // Should be empty (no path)
      } catch (...) {
        return false; // Exception is failure
      }
    }));
  }
  
  // All threads should return true (empty path, no exceptions)
  for (auto& future : futures) {
    EXPECT_TRUE(future.get());
  }
}

}  // namespace
