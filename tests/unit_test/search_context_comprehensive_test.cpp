/*
 * search_context_comprehensive_test.cpp
 *
 * Created on: Aug 2025
 * Description: Comprehensive tests for SearchContext and attribute system
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
#include "graph/exceptions.hpp"

using namespace xmotion;

namespace {

// Test state for search context testing
struct ContextTestState {
  int id;
  explicit ContextTestState(int i) : id(i) {}
  bool operator==(const ContextTestState& other) const { return id == other.id; }
  int GetId() const { return id; }
};

// Custom cost type for testing
struct CustomCost {
  double primary;
  int secondary;
  
  CustomCost(double p = 0.0, int s = 0) : primary(p), secondary(s) {}
  
  bool operator==(const CustomCost& other) const {
    return primary == other.primary && secondary == other.secondary;
  }
  
  bool operator<(const CustomCost& other) const {
    if (primary != other.primary) return primary < other.primary;
    return secondary < other.secondary;
  }
  
  static CustomCost max() {
    return CustomCost(std::numeric_limits<double>::max(), 
                     std::numeric_limits<int>::max());
  }
};

}  // namespace

// Specialize CostTraits for CustomCost
namespace xmotion {
template<>
struct CostTraits<CustomCost> {
    static CustomCost infinity() { return CustomCost::max(); }
};
}  // namespace xmotion

namespace {

class SearchContextComprehensiveTest : public ::testing::Test {
protected:
  void SetUp() override {
    context_ = std::make_unique<SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>>();
    custom_context_ = std::make_unique<SearchContext<ContextTestState, CustomCost, DefaultIndexer<ContextTestState>>>();
    graph_ = std::make_unique<Graph<ContextTestState, double>>();
  }

  void TearDown() override {
    context_.reset();
    custom_context_.reset();
    graph_.reset();
  }

  std::unique_ptr<SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>> context_;
  std::unique_ptr<SearchContext<ContextTestState, CustomCost, DefaultIndexer<ContextTestState>>> custom_context_;
  std::unique_ptr<Graph<ContextTestState, double>> graph_;
};

// Test SearchVertexInfo basic functionality
TEST_F(SearchContextComprehensiveTest, SearchVertexInfoBasicFunctionality) {
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo info;
  
  // Test initial state
  EXPECT_FALSE(info.GetChecked());
  EXPECT_FALSE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), std::numeric_limits<double>::max());
  
  // Test setting values
  info.SetChecked(true);
  info.SetInOpenList(true);
  info.SetParent(42);
  info.SetGCost(3.14);
  info.SetHCost(2.71);
  info.SetFCost(5.85);
  
  EXPECT_TRUE(info.GetChecked());
  EXPECT_TRUE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), 42);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), 3.14);
  EXPECT_DOUBLE_EQ(info.GetHCost<double>(), 2.71);
  EXPECT_DOUBLE_EQ(info.GetFCost<double>(), 5.85);
}

// Test custom attributes functionality
TEST_F(SearchContextComprehensiveTest, CustomAttributesFunctionality) {
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo info;
  
  // Test setting custom attributes
  info.SetAttribute("custom_int", 42);
  info.SetAttribute("custom_string", std::string("hello"));
  info.SetAttribute("custom_double", 3.14159);
  info.SetAttribute("custom_bool", true);
  
  // Test getting custom attributes
  EXPECT_EQ(info.GetAttribute<int>("custom_int"), 42);
  EXPECT_EQ(info.GetAttribute<std::string>("custom_string"), "hello");
  EXPECT_DOUBLE_EQ(info.GetAttribute<double>("custom_double"), 3.14159);
  EXPECT_TRUE(info.GetAttribute<bool>("custom_bool"));
  
  // Test GetAttributeOr with existing keys
  EXPECT_EQ(info.GetAttributeOr<int>("custom_int", 0), 42);
  
  // Test GetAttributeOr with non-existing keys
  EXPECT_EQ(info.GetAttributeOr<int>("non_existing", 999), 999);

  // A key that holds another type gives the default, as a missing key does
  EXPECT_EQ(info.GetAttributeOr<int>("custom_string", 7), 7);
  EXPECT_EQ(info.GetAttributeOr<std::string>("custom_int", "none"), "none");
  
  // Test HasAttribute
  EXPECT_TRUE(info.HasAttribute("custom_int"));
  EXPECT_FALSE(info.HasAttribute("non_existing"));
  
  // Test GetAttributeKeys
  auto keys = info.GetAttributeKeys();
  EXPECT_GE(keys.size(), 4); // At least our 4 custom attributes
  
  // Test RemoveAttribute
  EXPECT_TRUE(info.RemoveAttribute("custom_int"));
  EXPECT_FALSE(info.HasAttribute("custom_int"));
  EXPECT_FALSE(info.RemoveAttribute("non_existing"));
}

// Test SearchContext basic operations
TEST_F(SearchContextComprehensiveTest, SearchContextBasicOperations) {
  EXPECT_TRUE(context_->Empty());
  EXPECT_EQ(context_->Size(), 0);
  
  // Add search info
  auto& info1 = context_->GetSearchInfo(1);
  info1.SetGCost(1.5);
  
  auto& info2 = context_->GetSearchInfo(2);
  info2.SetGCost(2.5);
  
  EXPECT_FALSE(context_->Empty());
  EXPECT_EQ(context_->Size(), 2);
  EXPECT_TRUE(context_->HasSearchInfo(1));
  EXPECT_TRUE(context_->HasSearchInfo(2));
  EXPECT_FALSE(context_->HasSearchInfo(3));
  
  // Test const access
  const auto& const_context = *context_;
  const auto& const_info1 = const_context.GetSearchInfo(1);
  EXPECT_DOUBLE_EQ(const_info1.GetGCost<double>(), 1.5);
  
  // Test exception for non-existent vertex
  EXPECT_THROW(const_context.GetSearchInfo(999), ElementNotFoundError);
}

// Test SearchContext with custom cost types
TEST_F(SearchContextComprehensiveTest, CustomCostTypes) {
  auto& info = custom_context_->GetSearchInfo(1);
  
  CustomCost cost1(3.14, 42);
  CustomCost cost2(2.71, 24);
  
  info.SetGCost(cost1);
  info.SetHCost(cost2);
  
  auto retrieved_g = info.GetGCost<CustomCost>();
  auto retrieved_h = info.GetHCost<CustomCost>();
  
  EXPECT_EQ(retrieved_g.primary, 3.14);
  EXPECT_EQ(retrieved_g.secondary, 42);
  EXPECT_EQ(retrieved_h.primary, 2.71);
  EXPECT_EQ(retrieved_h.secondary, 24);
  
  // Test default infinity value
  auto& info2 = custom_context_->GetSearchInfo(2);
  auto default_g = info2.GetGCost<CustomCost>();
  auto infinity = CostTraits<CustomCost>::infinity();
  
  EXPECT_EQ(default_g.primary, infinity.primary);
  EXPECT_EQ(default_g.secondary, infinity.secondary);
}

// Test SearchContext vertex attribute methods
TEST_F(SearchContextComprehensiveTest, VertexAttributeMethods) {
  // Test SetVertexAttribute and GetVertexAttribute
  context_->SetVertexAttribute(1, "score", 100.0);
  context_->SetVertexAttribute(1, "name", std::string("vertex1"));
  context_->SetVertexAttribute(1, "active", true);
  
  EXPECT_DOUBLE_EQ(context_->GetVertexAttribute<double>(1, "score"), 100.0);
  EXPECT_EQ(context_->GetVertexAttribute<std::string>(1, "name"), "vertex1");
  EXPECT_TRUE(context_->GetVertexAttribute<bool>(1, "active"));
  
  // Test GetVertexAttributeOr, with a field of a search as well
  context_->SetVertexAttribute(1, "h_cost", 4.5);
  EXPECT_DOUBLE_EQ(context_->GetVertexAttributeOr(1, "h_cost", -1.0), 4.5);
  EXPECT_DOUBLE_EQ(context_->GetVertexAttributeOr(1, "score", 0.0), 100.0);
  EXPECT_DOUBLE_EQ(context_->GetVertexAttributeOr(1, "missing", 999.0), 999.0);
  EXPECT_EQ(context_->GetVertexAttributeOr(999, "score", -1.0), -1.0); // Non-existent vertex
  
  // Test HasVertexAttribute
  EXPECT_TRUE(context_->HasVertexAttribute(1, "score"));
  EXPECT_FALSE(context_->HasVertexAttribute(1, "missing"));
  EXPECT_FALSE(context_->HasVertexAttribute(999, "score"));
  
  // Test GetVertexAttributeKeys
  auto keys = context_->GetVertexAttributeKeys(1);
  EXPECT_GE(keys.size(), 3);
  
  auto empty_keys = context_->GetVertexAttributeKeys(999);
  EXPECT_TRUE(empty_keys.empty());
}

// Test SearchContext convenience methods
TEST_F(SearchContextComprehensiveTest, ConvenienceMethods) {
  // Test SetGCost and GetGCost
  context_->SetGCost(1, 5.5);
  EXPECT_DOUBLE_EQ(context_->GetGCost<double>(1), 5.5);
  EXPECT_DOUBLE_EQ(context_->GetGCost<double>(999), std::numeric_limits<double>::max());
  
  // Test SetParent and GetParent
  context_->SetParent(1, 42);
  EXPECT_EQ(context_->GetParent(1), 42);
  EXPECT_EQ(context_->GetParent(999), -1);
}

// Test SearchContext copy and move operations
TEST_F(SearchContextComprehensiveTest, CopyAndMoveOperations) {
  // Set up original context
  auto& info1 = context_->GetSearchInfo(1);
  info1.SetGCost(1.5);
  info1.SetAttribute("custom", 42);
  
  auto& info2 = context_->GetSearchInfo(2);
  info2.SetGCost(2.5);
  info2.SetAttribute("custom", 24);
  
  // Test SearchVertexInfo copy constructor
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo copied_info(info1);
  EXPECT_DOUBLE_EQ(copied_info.GetGCost<double>(), 1.5);
  EXPECT_EQ(copied_info.GetAttribute<int>("custom"), 42);
  
  // Test SearchVertexInfo copy assignment
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo assigned_info;
  assigned_info = info2;
  EXPECT_DOUBLE_EQ(assigned_info.GetGCost<double>(), 2.5);
  EXPECT_EQ(assigned_info.GetAttribute<int>("custom"), 24);
  
  // Test SearchVertexInfo move operations
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo moved_info(std::move(copied_info));
  EXPECT_DOUBLE_EQ(moved_info.GetGCost<double>(), 1.5);
  EXPECT_EQ(moved_info.GetAttribute<int>("custom"), 42);
}

// Test SearchContext Reset functionality
TEST_F(SearchContextComprehensiveTest, ResetFunctionality) {
  // Populate context
  for (int i = 1; i <= 10; ++i) {
    auto& info = context_->GetSearchInfo(i);
    info.SetGCost(static_cast<double>(i));
    info.SetAttribute("value", i * 10);
  }
  
  EXPECT_EQ(context_->Size(), 10);
  
  // Reset should clear values but keep entries for memory efficiency
  context_->Reset();
  
  // Size should remain the same (entries kept for reuse)
  EXPECT_EQ(context_->Size(), 10);
  
  // But values should be reset to defaults
  for (int i = 1; i <= 10; ++i) {
    const auto& info = context_->GetSearchInfo(i);
    // Note: After reset, attributes are cleared, so accessing them may throw
    EXPECT_FALSE(info.HasAttribute("value"));
  }
  
  // Clear should remove all entries
  context_->Clear();
  EXPECT_EQ(context_->Size(), 0);
  EXPECT_TRUE(context_->Empty());
}

// After Reset() a vertex keeps its attribute map, empty. Every read then
// gives the default, as it does for a vertex that never had a map.
TEST_F(SearchContextComprehensiveTest, ResetVertexInfoReadsAsUnset) {
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo info;
  info.SetChecked(true);
  info.SetParent(42);
  info.SetGCost(3.5);
  info.SetAttribute("custom_int", 42);

  info.Reset();

  EXPECT_FALSE(info.GetChecked());
  EXPECT_FALSE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), std::numeric_limits<double>::max());
  EXPECT_EQ(info.GetAttributeOr<int>("custom_int", 5), 5);
}

// Reset() clears the entries handed out since the last Reset(), and the tests
// below check that this is every entry that holds a value: over rounds that
// write different vertices, after Clear(), and after a move.

namespace {

using PlainContext =
    SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>;

// True if no entry of the context holds a cost, a parent or a checked mark
::testing::AssertionResult EveryEntryIsUnset(const PlainContext& context,
                                             int64_t first_id, int64_t last_id) {
  for (int64_t id = first_id; id <= last_id; ++id) {
    if (!context.HasSearchInfo(id)) continue;
    const auto& info = context.GetSearchInfo(id);
    if (info.GetChecked() || info.GetParent() != -1 ||
        info.GetGCost<double>() != std::numeric_limits<double>::max()) {
      return ::testing::AssertionFailure()
             << "vertex " << id << " still holds a value";
    }
  }
  return ::testing::AssertionSuccess();
}

void WriteEntries(PlainContext& context, int64_t first_id, int64_t last_id) {
  for (int64_t id = first_id; id <= last_id; ++id) {
    auto& info = context.GetSearchInfo(id);
    info.SetChecked(true);
    info.SetParent(id + 1);
    info.SetGCost(static_cast<double>(id));
  }
}

}  // namespace

TEST_F(SearchContextComprehensiveTest, ResetClearsWhatEachRoundWrote) {
  // A large round, then small rounds on other vertices, then the large one
  // again: an entry written in any round must be clean after the next Reset
  WriteEntries(*context_, 0, 199);
  context_->Reset();
  EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 299));

  for (int round = 0; round < 3; ++round) {
    WriteEntries(*context_, 200 + round * 10, 209 + round * 10);
    WriteEntries(*context_, round, round + 4);
    context_->Reset();
    EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 299)) << "round " << round;
  }

  WriteEntries(*context_, 0, 199);
  context_->Reset();
  EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 299));
  EXPECT_EQ(context_->Size(), 230u);
}

TEST_F(SearchContextComprehensiveTest, ResetWithoutAWriteInBetweenIsHarmless) {
  WriteEntries(*context_, 0, 9);
  context_->Reset();
  context_->Reset();
  WriteEntries(*context_, 5, 14);
  context_->Reset();
  EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 14));
}

TEST_F(SearchContextComprehensiveTest, ResetAfterClearTouchesNoRemovedEntry) {
  WriteEntries(*context_, 0, 49);
  context_->Clear();
  EXPECT_EQ(context_->Size(), 0u);
  context_->Reset();  // must not write to the entries Clear() removed

  WriteEntries(*context_, 0, 9);
  context_->Reset();
  EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 49));
  EXPECT_EQ(context_->Size(), 10u);
}

TEST_F(SearchContextComprehensiveTest, MovedContextResetsItsEntries) {
  WriteEntries(*context_, 0, 49);
  context_->SetStartVertexId(7);

  PlainContext moved(std::move(*context_));
  EXPECT_EQ(moved.Size(), 50u);
  EXPECT_EQ(moved.GetStartVertexId(), 7);
  EXPECT_DOUBLE_EQ(moved.GetSearchInfo(42).GetGCost<double>(), 42.0);
  moved.Reset();
  EXPECT_TRUE(EveryEntryIsUnset(moved, 0, 49));

  // The source is empty and works as a new context
  EXPECT_EQ(context_->Size(), 0u);
  EXPECT_FALSE(context_->HasStartVertex());
  WriteEntries(*context_, 0, 9);
  context_->Reset();
  EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 9));

  // Move assignment, onto a context that holds entries of its own
  WriteEntries(*context_, 100, 109);
  WriteEntries(moved, 20, 29);
  *context_ = std::move(moved);
  EXPECT_EQ(context_->Size(), 50u);
  EXPECT_FALSE(context_->HasSearchInfo(100));
  context_->Reset();
  EXPECT_TRUE(EveryEntryIsUnset(*context_, 0, 49));
  EXPECT_EQ(moved.Size(), 0u);
}

// Parent links that form a cycle cannot come from a correct search. Following
// them must end in an error, not run until memory is exhausted.
TEST_F(SearchContextComprehensiveTest, ReconstructPathStopsOnAParentCycle) {
  for (int i = 1; i <= 4; ++i) {
    graph_->AddVertex(ContextTestState(i));
  }

  // 1 is the start; 2, 3 and 4 point at each other in a ring.
  context_->SetStartVertexId(1);
  context_->GetSearchInfo(1).ClearParent();
  context_->GetSearchInfo(2).SetParent(4);
  context_->GetSearchInfo(3).SetParent(2);
  context_->GetSearchInfo(4).SetParent(3);

  EXPECT_THROW(context_->ReconstructPath(graph_.get(), 4), DataCorruptionError);

  // The same ring when no start vertex was recorded
  SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>> no_start;
  no_start.GetSearchInfo(2).SetParent(4);
  no_start.GetSearchInfo(3).SetParent(2);
  no_start.GetSearchInfo(4).SetParent(3);
  EXPECT_THROW(no_start.ReconstructPath(graph_.get(), 4), DataCorruptionError);
}

// Test ReconstructPath functionality
TEST_F(SearchContextComprehensiveTest, ReconstructPathFunctionality) {
  // Set up graph
  for (int i = 1; i <= 4; ++i) {
    graph_->AddVertex(ContextTestState(i));
  }
  
  graph_->AddEdge(ContextTestState(1), ContextTestState(2), 1.0);
  graph_->AddEdge(ContextTestState(2), ContextTestState(3), 1.0);
  graph_->AddEdge(ContextTestState(3), ContextTestState(4), 1.0);
  
  // Set up search context as if a search was performed: 1 -> 2 -> 3 -> 4
  auto& info1 = context_->GetSearchInfo(1);
  info1.ClearParent(); // Start vertex
  
  auto& info2 = context_->GetSearchInfo(2);
  info2.SetParent(1);
  
  auto& info3 = context_->GetSearchInfo(3);
  info3.SetParent(2);
  
  auto& info4 = context_->GetSearchInfo(4);
  info4.SetParent(3);
  
  // Reconstruct path
  auto path = context_->ReconstructPath(graph_.get(), 4);
  
  EXPECT_EQ(path.size(), 4);
  EXPECT_EQ(path[0].id, 1);
  EXPECT_EQ(path[1].id, 2);
  EXPECT_EQ(path[2].id, 3);
  EXPECT_EQ(path[3].id, 4);
  
  // A vertex the context holds nothing for was not reached
  EXPECT_TRUE(context_->ReconstructPath(graph_.get(), 999).empty());
  
  // Test with unreachable goal (no parent chain)
  auto& info5 = context_->GetSearchInfo(5);
  info5.ClearParent(); // Isolated
  
  auto empty_path = context_->ReconstructPath(graph_.get(), 5);
  EXPECT_TRUE(empty_path.empty());
}

// A thousand vertices keep their own costs and attributes
TEST_F(SearchContextComprehensiveTest, LargeData) {
  const int LARGE_N = 1000;

  for (int i = 1; i <= LARGE_N; ++i) {
    auto& info = context_->GetSearchInfo(i);
    info.SetGCost(static_cast<double>(i));
    info.SetHCost(static_cast<double>(i * 2));
    info.SetAttribute("iteration", i);
    info.SetAttribute("name", "vertex_" + std::to_string(i));
  }

  double sum = 0.0;
  for (int i = 1; i <= LARGE_N; ++i) {
    const auto& info = context_->GetSearchInfo(i);
    sum += info.GetGCost<double>();
    sum += info.GetAttribute<int>("iteration");
  }

  EXPECT_EQ(context_->Size(), LARGE_N);
  // each vertex adds its id twice: 2 * (1 + ... + N)
  EXPECT_EQ(sum, static_cast<double>(LARGE_N) * (LARGE_N + 1));
}

// Test error conditions and edge cases
TEST_F(SearchContextComprehensiveTest, ErrorConditionsAndEdgeCases) {
  typename SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>>::SearchVertexInfo info;
  
  // Test accessing attributes when none exist
  EXPECT_FALSE(info.HasAttribute("nonexistent"));
  EXPECT_THROW(info.GetAttribute<int>("nonexistent"), std::out_of_range);
  EXPECT_EQ(info.GetAttributeOr<int>("nonexistent", 42), 42);
  
  // Test empty attribute keys
  auto keys = info.GetAttributeKeys();
  EXPECT_TRUE(keys.empty());
  
  // Test removing non-existent attribute
  EXPECT_FALSE(info.RemoveAttribute("nonexistent"));
  
  // Test SearchContext edge cases
  EXPECT_THROW(context_->GetVertexAttribute<int>(999, "key"), ElementNotFoundError);
  
  // Test Reset on empty context
  SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>> empty_context;
  empty_context.Reset(); // Should not crash
  empty_context.Clear(); // Should not crash
  
  EXPECT_TRUE(empty_context.Empty());
  EXPECT_EQ(empty_context.Size(), 0);
}

// Test iterator-based SearchContext access
TEST_F(SearchContextComprehensiveTest, IteratorBasedAccess) {
  // Set up graph and context
  for (int i = 1; i <= 3; ++i) {
    graph_->AddVertex(ContextTestState(i));
  }
  
  auto vertex1_it = graph_->FindVertex(ContextTestState(1));
  auto vertex2_it = graph_->FindVertex(ContextTestState(2));
  
  // Test non-const iterator access
  auto& info1 = context_->GetSearchInfo(vertex1_it);
  info1.SetGCost(1.5);
  
  auto& info2 = context_->GetSearchInfo(vertex2_it);
  info2.SetGCost(2.5);
  
  // Test const iterator access
  const auto& const_info1 = context_->GetSearchInfo(vertex1_it);
  EXPECT_DOUBLE_EQ(const_info1.GetGCost<double>(), 1.5);
  
  // Test with const vertex iterator
  auto const_vertex1_it = static_cast<const Graph<ContextTestState, double>&>(*graph_).FindVertex(ContextTestState(1));
  auto& info1_from_const_it = context_->GetSearchInfo(const_vertex1_it);
  EXPECT_DOUBLE_EQ(info1_from_const_it.GetGCost<double>(), 1.5);
}

// Test explicit start vertex tracking
TEST_F(SearchContextComprehensiveTest, StartVertexTracking) {
  // Initially no start vertex set
  EXPECT_FALSE(context_->HasStartVertex());
  EXPECT_EQ(context_->GetStartVertexId(), -1);

  // Set start vertex
  context_->SetStartVertexId(42);
  EXPECT_TRUE(context_->HasStartVertex());
  EXPECT_EQ(context_->GetStartVertexId(), 42);

  // Change start vertex
  context_->SetStartVertexId(123);
  EXPECT_TRUE(context_->HasStartVertex());
  EXPECT_EQ(context_->GetStartVertexId(), 123);

  // Reset should clear start vertex
  context_->Reset();
  EXPECT_FALSE(context_->HasStartVertex());
  EXPECT_EQ(context_->GetStartVertexId(), -1);

  // Set again after reset
  context_->SetStartVertexId(999);
  EXPECT_TRUE(context_->HasStartVertex());
  EXPECT_EQ(context_->GetStartVertexId(), 999);
}

TEST_F(SearchContextComprehensiveTest, ResetNodesExpandedSetsTheCountToZero) {
  context_->IncrementNodesExpanded();
  context_->IncrementNodesExpanded();
  ASSERT_EQ(context_->GetNodesExpanded(), 2u);
  context_->ResetNodesExpanded();
  EXPECT_EQ(context_->GetNodesExpanded(), 0u);
}

// Test configurable pre-allocation
TEST_F(SearchContextComprehensiveTest, ConfigurablePreallocation) {
  // Test constructor with explicit reserve size
  SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>> large_context(10000);

  // The capacity is at least what was asked for
  EXPECT_GE(large_context.Capacity(), 10000u);

  // Test Reserve method
  SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>> resizable_context;
  EXPECT_LT(resizable_context.Capacity(), 5000u);
  resizable_context.Reserve(5000);
  EXPECT_GE(resizable_context.Capacity(), 5000u);

  // Should be able to add many entries without issues
  for (int i = 0; i < 1000; ++i) {
    resizable_context.GetSearchInfo(i).SetGCost(static_cast<double>(i));
  }
  EXPECT_EQ(resizable_context.Size(), 1000);

  // Test default constructor still works
  SearchContext<ContextTestState, double, DefaultIndexer<ContextTestState>> default_context;
  default_context.GetSearchInfo(42).SetGCost(3.14);
  EXPECT_DOUBLE_EQ(default_context.GetSearchInfo(42).GetGCost<double>(), 3.14);
}

// Test path reconstruction with explicit start vertex
TEST_F(SearchContextComprehensiveTest, PathReconstructionWithStartVertex) {
  // Build graph: 1 -> 2 -> 3 -> 4
  for (int i = 1; i <= 4; ++i) {
    graph_->AddVertex(ContextTestState(i));
  }
  graph_->AddEdge(ContextTestState(1), ContextTestState(2), 1.0);
  graph_->AddEdge(ContextTestState(2), ContextTestState(3), 1.0);
  graph_->AddEdge(ContextTestState(3), ContextTestState(4), 1.0);

  // Set up search context with parent pointers as if search was performed
  // Start = 1, Goal = 4
  context_->SetStartVertexId(1);

  context_->GetSearchInfo(1).ClearParent();  // Start has no parent
  context_->GetSearchInfo(2).SetParent(1);
  context_->GetSearchInfo(3).SetParent(2);
  context_->GetSearchInfo(4).SetParent(3);

  // Reconstruct path from 4 to 1
  auto path = context_->ReconstructPath<ContextTestState>(graph_.get(), 4);

  ASSERT_EQ(path.size(), 4);
  EXPECT_EQ(path[0].id, 1);
  EXPECT_EQ(path[1].id, 2);
  EXPECT_EQ(path[2].id, 3);
  EXPECT_EQ(path[3].id, 4);

  // Test single-vertex path (start == goal)
  context_->Reset();
  context_->SetStartVertexId(1);
  context_->GetSearchInfo(1).ClearParent();

  auto single_path = context_->ReconstructPath<ContextTestState>(graph_.get(), 1);
  ASSERT_EQ(single_path.size(), 1);
  EXPECT_EQ(single_path[0].id, 1);
}

// The context reads and writes the parent a search keeps for a vertex. A
// vertex the context holds nothing for has no parent, and asking for it adds
// nothing to the context.
TEST(SearchContextShortcutTest, ParentOfAVertex) {
  SearchContext<ContextTestState, double> context;

  context.SetParent(5, 3);
  EXPECT_EQ(context.GetParent(5), 3);
  EXPECT_EQ(context.GetSearchInfo(5).GetParent(), 3);

  EXPECT_EQ(context.GetParent(99), -1);
  EXPECT_FALSE(context.HasSearchInfo(99));
}

// The g cost of a vertex the context holds nothing for is the value that
// stands for "not reached" in the cost type, as it is for a vertex the
// context holds with no g cost set.
TEST(SearchContextShortcutTest, GCostOfAnUnknownVertexIsTheInfinityOfItsType) {
  SearchContext<ContextTestState, CustomCost> context;

  EXPECT_TRUE(context.GetGCost<CustomCost>(99) ==
              CostTraits<CustomCost>::infinity());
  EXPECT_FALSE(context.HasSearchInfo(99));
  EXPECT_TRUE(context.GetSearchInfo(7).GetGCost<CustomCost>() ==
              CostTraits<CustomCost>::infinity());

  context.SetGCost(7, CustomCost(2.5, 1));
  EXPECT_TRUE(context.GetGCost<CustomCost>(7) == CustomCost(2.5, 1));

  SearchContext<ContextTestState, double> plain;
  EXPECT_EQ(plain.GetGCost<double>(99), std::numeric_limits<double>::max());
  // Also where the type named is not the cost type of the context
  EXPECT_EQ(plain.GetGCost<int>(99), std::numeric_limits<int>::max());
  EXPECT_EQ(plain.GetGCost<float>(99), std::numeric_limits<float>::max());
}

// Reset() unsets what each function that writes for a vertex id has written,
// also for a vertex the context held nothing for
TEST(SearchContextResetTest, NothingWrittenForAVertexOutlivesAReset) {
  SearchContext<ContextTestState, double> context;
  context.SetGCost(1, 2.5);
  context.SetParent(2, 1);
  context.SetVertexAttribute(3, "tag", 7);
  context.GetSearchInfo(4).SetChecked(true);
  ASSERT_EQ(context.Size(), 4u);
  context.Reset();
  EXPECT_EQ(context.Size(), 4u);
  for (int64_t id = 1; id <= 4; ++id) {
    const auto& info = context.GetSearchInfo(id);
    EXPECT_EQ(info.GetGCost<double>(), std::numeric_limits<double>::max())
        << id;
    EXPECT_FALSE(info.HasParent()) << id;
    EXPECT_FALSE(info.GetChecked()) << id;
    EXPECT_FALSE(context.HasVertexAttribute(id, "tag")) << id;
  }
}

TEST(SearchContextMoveTest, AMovedFromContextEmptiesTheOneItIsAssignedTo) {
  SearchContext<ContextTestState, double> source;
  source.SetGCost(7, 2.5);
  const SearchContext<ContextTestState, double> taken(std::move(source));
  SearchContext<ContextTestState, double> target;
  target.SetGCost(8, 1.5);
  target.SetStartVertexId(8);
  target = std::move(source);
  EXPECT_EQ(target.Size(), 0u);
  EXPECT_FALSE(target.HasSearchInfo(8));
  EXPECT_FALSE(target.HasStartVertex());
}

TEST(SearchContextMoveTest, AContextMovedToItselfKeepsWhatItHolds) {
  SearchContext<ContextTestState, double> context;
  context.SetGCost(7, 2.5);
  context.SetStartVertexId(7);
  SearchContext<ContextTestState, double>& same = context;
  context = std::move(same);
  EXPECT_EQ(context.Size(), 1u);
  EXPECT_EQ(context.GetGCost<double>(7), 2.5);
  EXPECT_TRUE(context.HasStartVertex());
}

}  // namespace
