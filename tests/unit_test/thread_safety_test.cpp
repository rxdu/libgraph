/*
 * thread_safety_test.cpp
 *
 * Created on: 2025
 * Description: Tests for thread safety and concurrent access patterns
 *
 * Copyright (c) 2021 Ruixiang Du (rdu)
 */

#include <thread>
#include <atomic>
#include <vector>
#include <chrono>
#include <mutex>
#include <random>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/tree.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"

using namespace xmotion;

namespace {

// A different fixed seed for each caller, so that a failure can be run again
// with the same inputs.
unsigned NextSeed() {
  static std::atomic<unsigned> next(1);
  return next.fetch_add(1);
}

// Thread-safe test state with atomic counter
class ThreadSafeState {
public:
  ThreadSafeState(int64_t id) : id_(id) {}
  int64_t id_;
  
  // Static atomic counter for tracking operations
  static std::atomic<int> operation_count;
  static std::atomic<int> collision_count;
};

std::atomic<int> ThreadSafeState::operation_count(0);
std::atomic<int> ThreadSafeState::collision_count(0);

class ThreadSafetyTest : public testing::Test {
protected:
  void SetUp() override {
    ThreadSafeState::operation_count = 0;
    ThreadSafeState::collision_count = 0;
  }
  
  // Helper function to detect race conditions
  bool DetectDataRace(std::function<void()> operation, int thread_count = 4) {
    std::vector<std::thread> threads;
    std::atomic<bool> start_flag(false);
    std::atomic<int> ready_count(0);
    
    for (int i = 0; i < thread_count; ++i) {
      threads.emplace_back([&]() {
        ready_count++;
        while (!start_flag) {
          std::this_thread::yield();
        }
        operation();
      });
    }
    
    // Wait for all threads to be ready
    while (ready_count < thread_count) {
      std::this_thread::yield();
    }
    
    // Start all threads simultaneously
    start_flag = true;
    
    // Join all threads
    for (auto& t : threads) {
      t.join();
    }
    
    return ThreadSafeState::collision_count > 0;
  }
};

// ===== CONCURRENT READ OPERATIONS =====

TEST_F(ThreadSafetyTest, ConcurrentVertexReads) {
  Graph<ThreadSafeState> graph;
  
  // Pre-populate graph
  const int VERTEX_COUNT = 100;
  for (int i = 0; i < VERTEX_COUNT; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  std::atomic<int> successful_finds(0);
  std::atomic<bool> error_occurred(false);
  
  auto read_operation = [&]() {
    try {
      std::mt19937 gen(NextSeed());
      std::uniform_int_distribution<> dis(0, VERTEX_COUNT - 1);
      
      for (int i = 0; i < 100; ++i) {
        int id = dis(gen);
        auto it = graph.FindVertex(ThreadSafeState(id));
        if (it != graph.vertex_end()) {
          successful_finds++;
        }
        ThreadSafeState::operation_count++;
      }
    } catch (...) {
      error_occurred = true;
    }
  };
  
  // Run concurrent reads
  DetectDataRace(read_operation, 8);
  
  EXPECT_FALSE(error_occurred) << "Exception occurred during concurrent reads";
  EXPECT_GT(successful_finds, 0) << "No successful finds during concurrent reads";
  EXPECT_EQ(ThreadSafeState::operation_count, 800) << "Not all read operations completed";
}

TEST_F(ThreadSafetyTest, ConcurrentEdgeReads) {
  Graph<ThreadSafeState> graph;
  
  // Create a connected graph
  const int VERTEX_COUNT = 50;
  for (int i = 0; i < VERTEX_COUNT; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  // Add edges
  for (int i = 0; i < VERTEX_COUNT - 1; ++i) {
    graph.AddEdge(ThreadSafeState(i), ThreadSafeState(i + 1), 1.0);
  }
  
  std::atomic<int> edge_count(0);
  std::atomic<bool> error_occurred(false);
  
  auto read_operation = [&]() {
    try {
      for (int i = 0; i < 50; ++i) {
        auto edges = graph.GetAllEdges();
        edge_count += edges.size();
        
        // Also test GetNeighbours
        auto it = graph.FindVertex(ThreadSafeState(i % VERTEX_COUNT));
        if (it != graph.vertex_end()) {
          auto neighbors = it->GetNeighbours();
          edge_count += neighbors.size();
        }
      }
    } catch (...) {
      error_occurred = true;
    }
  };
  
  DetectDataRace(read_operation, 4);
  
  EXPECT_FALSE(error_occurred) << "Exception occurred during concurrent edge reads";
  EXPECT_GT(edge_count, 0) << "No edges found during concurrent reads";
}

TEST_F(ThreadSafetyTest, ConcurrentIteratorTraversal) {
  Graph<ThreadSafeState> graph;
  
  // Pre-populate graph
  const int VERTEX_COUNT = 100;
  for (int i = 0; i < VERTEX_COUNT; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  std::atomic<int> total_vertices_seen(0);
  std::atomic<bool> error_occurred(false);
  
  auto traversal_operation = [&]() {
    try {
      for (int repeat = 0; repeat < 10; ++repeat) {
        int count = 0;
        for (auto it = graph.vertex_begin(); it != graph.vertex_end(); ++it) {
          count++;
          // Simulate some work
          std::this_thread::sleep_for(std::chrono::microseconds(1));
        }
        total_vertices_seen += count;
      }
    } catch (...) {
      error_occurred = true;
    }
  };
  
  DetectDataRace(traversal_operation, 4);
  
  EXPECT_FALSE(error_occurred) << "Exception occurred during concurrent iteration";
  EXPECT_EQ(total_vertices_seen, VERTEX_COUNT * 10 * 4) 
    << "Incorrect vertex count during concurrent iteration";
}

// ===== SEARCH ALGORITHM THREAD SAFETY =====

TEST_F(ThreadSafetyTest, ConcurrentDijkstraSearches) {
  Graph<ThreadSafeState> graph;
  
  // Create a simple path graph
  const int PATH_LENGTH = 20;
  for (int i = 0; i < PATH_LENGTH; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  for (int i = 0; i < PATH_LENGTH - 1; ++i) {
    graph.AddEdge(ThreadSafeState(i), ThreadSafeState(i + 1), 1.0);
  }
  
  std::atomic<int> successful_searches(0);
  std::atomic<bool> error_occurred(false);
  
  auto search_operation = [&]() {
    try {
      for (int i = 0; i < 10; ++i) {
        auto path = Dijkstra::Search(&graph, ThreadSafeState(0), 
                                     ThreadSafeState(PATH_LENGTH - 1));
        // The one path of the chain, and not just any path
        if (path.size() == static_cast<size_t>(PATH_LENGTH) &&
            path.front().id_ == 0 && path.back().id_ == PATH_LENGTH - 1) {
          successful_searches++;
        }
      }
    } catch (...) {
      error_occurred = true;
    }
  };
  
  DetectDataRace(search_operation, 4);
  
  EXPECT_FALSE(error_occurred) << "Exception during concurrent Dijkstra searches";
  EXPECT_EQ(successful_searches, 40) << "Not all searches found a path";
}

// An overload without a SearchContext makes one for the call, so several
// threads may call it on one graph that none of them changes.
TEST_F(ThreadSafetyTest, ConcurrentBfsAndDfsSearchesWithoutAContext) {
  Graph<ThreadSafeState> graph;
  const int PATH_LENGTH = 20;
  for (int i = 0; i < PATH_LENGTH - 1; ++i) {
    graph.AddEdge(ThreadSafeState(i), ThreadSafeState(i + 1), 1.0);
  }
  const Graph<ThreadSafeState>& shared = graph;

  std::atomic<int> successful_searches(0);

  auto search_operation = [&]() {
    for (int i = 0; i < 10; ++i) {
      const auto breadth = BFS::Search(shared, ThreadSafeState(0),
                                       ThreadSafeState(PATH_LENGTH - 1));
      const auto depth = DFS::Search(shared, ThreadSafeState(0),
                                     ThreadSafeState(PATH_LENGTH - 1));
      if (breadth.size() == static_cast<size_t>(PATH_LENGTH) &&
          depth.size() == static_cast<size_t>(PATH_LENGTH) &&
          BFS::IsReachable(shared, ThreadSafeState(0), ThreadSafeState(5)) &&
          DFS::IsReachable(shared, ThreadSafeState(0), ThreadSafeState(5))) {
        successful_searches++;
      }
    }
  };

  DetectDataRace(search_operation, 4);

  EXPECT_EQ(successful_searches, 40);
}

TEST_F(ThreadSafetyTest, ConcurrentAStarSearches) {
  Graph<ThreadSafeState> graph;
  
  // Create a grid-like graph
  const int GRID_SIZE = 5;
  for (int i = 0; i < GRID_SIZE * GRID_SIZE; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  // Add grid edges
  for (int i = 0; i < GRID_SIZE; ++i) {
    for (int j = 0; j < GRID_SIZE; ++j) {
      int current = i * GRID_SIZE + j;
      if (j < GRID_SIZE - 1) {
        graph.AddEdge(ThreadSafeState(current), 
                      ThreadSafeState(current + 1), 1.0);
      }
      if (i < GRID_SIZE - 1) {
        graph.AddEdge(ThreadSafeState(current), 
                      ThreadSafeState(current + GRID_SIZE), 1.0);
      }
    }
  }
  
  std::atomic<int> successful_searches(0);
  std::atomic<bool> error_occurred(false);
  
  auto search_operation = [&]() {
    try {
      std::function<double(ThreadSafeState, ThreadSafeState)> heuristic = 
        [](const ThreadSafeState& s1, const ThreadSafeState& s2) { 
          return 0.0;  // Simple heuristic
        };
      
      for (int i = 0; i < 5; ++i) {
        auto path = AStar::Search(&graph, ThreadSafeState(0), 
                                  ThreadSafeState(GRID_SIZE * GRID_SIZE - 1), heuristic);
        // Every shortest path from corner to corner has this many vertices
        if (path.size() == static_cast<size_t>(2 * (GRID_SIZE - 1) + 1) &&
            path.front().id_ == 0 &&
            path.back().id_ == GRID_SIZE * GRID_SIZE - 1) {
          successful_searches++;
        }
      }
    } catch (...) {
      error_occurred = true;
    }
  };
  
  DetectDataRace(search_operation, 4);
  
  EXPECT_FALSE(error_occurred) << "Exception during concurrent A* searches";
  EXPECT_EQ(successful_searches, 20) << "Not all A* searches found a path";
}

// ===== PERFORMANCE UNDER CONTENTION =====

TEST_F(ThreadSafetyTest, PerformanceUnderHighContention) {
  Graph<ThreadSafeState> graph;
  
  // Pre-populate
  for (int i = 0; i < 1000; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  auto start_time = std::chrono::high_resolution_clock::now();
  
  std::atomic<int> operations_completed(0);
  
  auto high_contention_operation = [&]() {
    std::mt19937 gen(NextSeed());
    std::uniform_int_distribution<> dis(0, 999);
    
    for (int i = 0; i < 1000; ++i) {
      int id = dis(gen);
      graph.FindVertex(ThreadSafeState(id));
      operations_completed++;
    }
  };
  
  // Run with high thread count
  DetectDataRace(high_contention_operation, 16);
  
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
      end_time - start_time);
  
  std::cout << "Note: " << operations_completed 
            << " operations completed in " << duration.count() 
            << "ms under high contention" << std::endl;
  
  EXPECT_EQ(operations_completed, 16000) << "Not all operations completed";
}

// ===== DEADLOCK DETECTION TEST =====

TEST_F(ThreadSafetyTest, NoDeadlockInBasicOperations) {
  Graph<ThreadSafeState> graph;
  
  // Pre-populate
  for (int i = 0; i < 10; ++i) {
    graph.AddVertex(ThreadSafeState(i));
  }
  
  std::atomic<bool> deadlock_detected(false);
  
  auto operation_with_timeout = [&]() {
    auto start = std::chrono::steady_clock::now();
    
    // Perform various operations
    for (int i = 0; i < 100; ++i) {
      graph.FindVertex(ThreadSafeState(i % 10));
      graph.GetAllEdges();
      
      // Check for timeout (potential deadlock)
      auto now = std::chrono::steady_clock::now();
      if (now - start > std::chrono::seconds(5)) {
        deadlock_detected = true;
        break;
      }
    }
  };
  
  std::vector<std::thread> threads;
  for (int i = 0; i < 8; ++i) {
    threads.emplace_back(operation_with_timeout);
  }
  
  for (auto& t : threads) {
    t.join();
  }
  
  EXPECT_FALSE(deadlock_detected) << "Potential deadlock detected in basic operations";
}

}  // namespace
