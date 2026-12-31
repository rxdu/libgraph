/*
 * search_vertex_info_test.cpp
 *
 * SearchVertexInfo keeps the six fields every search writes (checked, in
 * open list, parent, g, h and f cost) in place. The attribute map is for a
 * caller's own data. The six fields stay reachable by their names through
 * the attribute functions, as they were when the map held them.
 */

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

// A cost whose copy assignment throws once a number of them has been made
struct ThrowingCost {
  double value = 0.0;
  ThrowingCost() = default;
  explicit ThrowingCost(double v) : value(v) {}
  ThrowingCost(const ThrowingCost&) = default;
  ThrowingCost& operator=(const ThrowingCost& other) {
    if (assignments_left == 0) throw std::runtime_error("assignment");
    if (assignments_left > 0) --assignments_left;
    value = other.value;
    return *this;
  }
  static int assignments_left;  // -1: none throws
};
int ThrowingCost::assignments_left = -1;

// A cost type that is not arithmetic
struct StepCost {
  int steps;
  StepCost() : steps(0) {}
  explicit StepCost(int s) : steps(s) {}
  bool operator<(const StepCost& other) const { return steps < other.steps; }
  bool operator>(const StepCost& other) const { return steps > other.steps; }
  bool operator==(const StepCost& other) const { return steps == other.steps; }
  StepCost operator+(const StepCost& other) const {
    return StepCost(steps + other.steps);
  }
};

// A cost type whose unary operator& does not give its address
struct CostWithItsOwnAddressOf {
  int steps;
  CostWithItsOwnAddressOf() : steps(0) {}
  explicit CostWithItsOwnAddressOf(int s) : steps(s) {}
  bool operator<(const CostWithItsOwnAddressOf& other) const {
    return steps < other.steps;
  }
  CostWithItsOwnAddressOf operator+(const CostWithItsOwnAddressOf& other) const {
    return CostWithItsOwnAddressOf(steps + other.steps);
  }
  const CostWithItsOwnAddressOf* operator&() const {
    static const CostWithItsOwnAddressOf decoy(999);
    return std::addressof(decoy);
  }
};

using Info = SearchContext<Node>::SearchVertexInfo;
using StepInfo = SearchContext<Node, StepCost>::SearchVertexInfo;

const double kUnset = std::numeric_limits<double>::max();

double ZeroHeuristic(Node, Node) { return 0.0; }

bool Has(const std::vector<std::string>& keys, const std::string& key) {
  return std::find(keys.begin(), keys.end(), key) != keys.end();
}

void SetAllSix(Info& info) {
  info.SetChecked(true);
  info.SetInOpenList(true);
  info.SetParent(42);
  info.SetGCost(1.5);
  info.SetHCost(2.5);
  info.SetFCost(4.0);
}

Graph<Node, double> MakeGraph() {
  Graph<Node, double> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  graph.AddEdge(Node{0}, Node{3}, 5.0);
  graph.AddEdge(Node{3}, Node{4}, 1.0);
  return graph;
}

}  // namespace

namespace xmotion {
template <>
struct CostTraits<ThrowingCost> {
  static ThrowingCost infinity() { return ThrowingCost(1e9); }
};
}  // namespace xmotion

namespace xmotion {
template <>
struct CostTraits<StepCost> {
  static StepCost infinity() {
    return StepCost(std::numeric_limits<int>::max());
  }
};
template <>
struct CostTraits<CostWithItsOwnAddressOf> {
  static CostWithItsOwnAddressOf infinity() {
    return CostWithItsOwnAddressOf(std::numeric_limits<int>::max());
  }
};
}  // namespace xmotion

// ---- The six fields are kept in place ------------------------------------

// A cost read by its attribute name is the cost of the vertex, also for a
// cost type that overloads unary operator&
TEST(SearchVertexInfoTest, ACostThatOverloadsAddressOfIsReadByItsName) {
  SearchContext<Node, CostWithItsOwnAddressOf>::SearchVertexInfo info;
  info.SetGCost(CostWithItsOwnAddressOf(3));

  EXPECT_EQ(info.GetAttribute<CostWithItsOwnAddressOf>("g_cost").steps, 3);
  EXPECT_EQ(info.GetAttributeOr<CostWithItsOwnAddressOf>(
                    "g_cost", CostWithItsOwnAddressOf(5))
                .steps,
            3);
}

TEST(SearchVertexInfoTest, TheSixFieldsNeedNoAttributeMap) {
  Info info;
  SetAllSix(info);

  EXPECT_EQ(info.attributes, nullptr);
  EXPECT_TRUE(info.GetChecked());
  EXPECT_TRUE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), 42);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), 1.5);
  EXPECT_DOUBLE_EQ(info.GetHCost<double>(), 2.5);
  EXPECT_DOUBLE_EQ(info.GetFCost<double>(), 4.0);
}

TEST(SearchVertexInfoTest, ASearchCreatesNoAttributeMap) {
  const Graph<Node, double> graph = MakeGraph();
  SearchContext<Node> context;

  ASSERT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{4}).size(), 5u);
  for (int64_t id = 0; id <= 4; ++id) {
    EXPECT_EQ(context.GetSearchInfo(id).attributes, nullptr) << "Dijkstra " << id;
  }
  ASSERT_EQ(AStar::Search(graph, context, Node{0}, Node{4}, ZeroHeuristic).size(),
            5u);
  for (int64_t id = 0; id <= 4; ++id) {
    EXPECT_EQ(context.GetSearchInfo(id).attributes, nullptr) << "A* " << id;
  }
  ASSERT_EQ(BFS::Search(graph, context, Node{0}, Node{4}).size(), 3u);
  for (int64_t id = 0; id <= 4; ++id) {
    EXPECT_EQ(context.GetSearchInfo(id).attributes, nullptr) << "BFS " << id;
  }
  ASSERT_FALSE(DFS::Search(graph, context, Node{0}, Node{4}).empty());
  for (int64_t id = 0; id <= 4; ++id) {
    EXPECT_EQ(context.GetSearchInfo(id).attributes, nullptr) << "DFS " << id;
  }
}

TEST(SearchVertexInfoTest, AnUnsetFieldReadsAsItsDefault) {
  Info info;

  EXPECT_FALSE(info.GetChecked());
  EXPECT_FALSE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), kUnset);
  EXPECT_DOUBLE_EQ(info.GetHCost<double>(), kUnset);
  EXPECT_DOUBLE_EQ(info.GetFCost<double>(), kUnset);
}

TEST(SearchVertexInfoTest, ACostTypeThatIsNotArithmeticIsKept) {
  StepInfo info;
  EXPECT_EQ(info.GetGCost<StepCost>().steps, std::numeric_limits<int>::max());

  info.SetGCost(StepCost(3));
  info.SetHCost(StepCost(4));
  info.SetFCost(StepCost(7));

  EXPECT_EQ(info.GetGCost<StepCost>().steps, 3);
  EXPECT_EQ(info.GetHCost<StepCost>().steps, 4);
  EXPECT_EQ(info.GetFCost<StepCost>().steps, 7);
  EXPECT_EQ(info.GetAttribute<StepCost>("g_cost").steps, 3);
  EXPECT_EQ(info.attributes, nullptr);
}

TEST(SearchVertexInfoTest, ResetUnsetsTheFieldsAndTheCustomAttributes) {
  Info info;
  SetAllSix(info);
  info.SetAttribute("mine", 7);

  info.Reset();

  EXPECT_FALSE(info.GetChecked());
  EXPECT_FALSE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), kUnset);
  EXPECT_DOUBLE_EQ(info.GetHCost<double>(), kUnset);
  EXPECT_DOUBLE_EQ(info.GetFCost<double>(), kUnset);
  EXPECT_FALSE(info.HasAttribute("mine"));
  EXPECT_TRUE(info.GetAttributeKeys().empty());
}

TEST(SearchVertexInfoTest, CopiesAndMovesCarryEveryField) {
  Info info;
  SetAllSix(info);
  info.SetAttribute("mine", 7);

  Info copied(info);
  Info assigned;
  assigned = info;
  for (const Info* each : {&copied, &assigned}) {
    EXPECT_TRUE(each->GetChecked());
    EXPECT_TRUE(each->GetInOpenList());
    EXPECT_EQ(each->GetParent(), 42);
    EXPECT_DOUBLE_EQ(each->GetGCost<double>(), 1.5);
    EXPECT_DOUBLE_EQ(each->GetHCost<double>(), 2.5);
    EXPECT_DOUBLE_EQ(each->GetFCost<double>(), 4.0);
    EXPECT_EQ(each->GetAttribute<int>("mine"), 7);
  }

  // A copy has fields of its own
  copied.SetGCost(9.0);
  copied.SetChecked(false);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), 1.5);
  EXPECT_TRUE(info.GetChecked());

  Info moved(std::move(info));
  EXPECT_TRUE(moved.GetChecked());
  // The object moved from has every field unset
  EXPECT_FALSE(info.GetChecked());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), kUnset);
  EXPECT_TRUE(info.GetAttributeKeys().empty());
  EXPECT_EQ(moved.GetParent(), 42);
  EXPECT_DOUBLE_EQ(moved.GetFCost<double>(), 4.0);
  EXPECT_EQ(moved.GetAttribute<int>("mine"), 7);

  Info move_assigned;
  move_assigned = std::move(moved);
  EXPECT_TRUE(move_assigned.GetInOpenList());
  EXPECT_DOUBLE_EQ(move_assigned.GetGCost<double>(), 1.5);
  EXPECT_DOUBLE_EQ(move_assigned.GetHCost<double>(), 2.5);
  EXPECT_EQ(move_assigned.GetAttribute<int>("mine"), 7);

  // A write to the new object stays in the new object
  move_assigned.SetGCost(8.0);
  move_assigned.SetParent(3);
  EXPECT_DOUBLE_EQ(move_assigned.GetGCost<double>(), 8.0);
  EXPECT_EQ(move_assigned.GetParent(), 3);
}

// An object without an attribute of the caller's has none to give, and the
// target does not keep its own
TEST(SearchVertexInfoTest, AnAssignmentLeavesNoAttributeOfTheTarget) {
  Info plain;
  plain.SetGCost(1.5);
  Info by_copy;
  by_copy.SetAttribute("mine", 7);
  by_copy = plain;
  EXPECT_FALSE(by_copy.HasAttribute("mine"));
  EXPECT_DOUBLE_EQ(by_copy.GetGCost<double>(), 1.5);

  Info by_move;
  by_move.SetAttribute("mine", 7);
  by_move = std::move(plain);
  EXPECT_FALSE(by_move.HasAttribute("mine"));
  EXPECT_DOUBLE_EQ(by_move.GetGCost<double>(), 1.5);
}

TEST(SearchVertexInfoTest, AnInfoWithNothingSetUnsetsTheTarget) {
  const Info nothing;
  for (const bool by_move : {false, true}) {
    SCOPED_TRACE(by_move);
    Info info;
    info.SetChecked(true);
    info.SetInOpenList(true);
    info.SetParent(1);
    info.SetGCost(3.0);
    info.SetAttribute("mine", 7);
    if (by_move) {
      info = Info();
    } else {
      info = nothing;
    }
    EXPECT_FALSE(info.GetChecked());
    EXPECT_FALSE(info.GetInOpenList());
    EXPECT_FALSE(info.HasParent());
    EXPECT_EQ(info.GetGCost<double>(), CostTraits<double>::infinity());
    EXPECT_FALSE(info.HasAttribute("mine"));
  }
}

// The open list's slot number says where this object is in a queue. It is
// not a search result: a copy is in no queue, and Reset() or an assignment
// does not take the object out of one.
TEST(SearchVertexInfoTest, TheOpenListSlotStaysWithItsObject) {
  Info info;
  EXPECT_EQ(*info.OpenListSlot(), 0u);
  *info.OpenListSlot() = 5;

  Info copied(info);
  Info moved(std::move(Info(info)));
  EXPECT_EQ(*copied.OpenListSlot(), 0u);
  EXPECT_EQ(*moved.OpenListSlot(), 0u);

  Info other;
  SetAllSix(other);
  info = other;
  EXPECT_EQ(*info.OpenListSlot(), 5u);
  info = std::move(other);
  EXPECT_EQ(*info.OpenListSlot(), 5u);
  info.Reset();
  EXPECT_EQ(*info.OpenListSlot(), 5u);

  const Info& read_only = info;
  EXPECT_EQ(*read_only.OpenListSlot(), 5u);
  EXPECT_FALSE(info.HasAttribute("open_list_slot"));
  EXPECT_TRUE(info.GetAttributeKeys().empty());
}

// ---- The six fields by name ------------------------------------------------

TEST(SearchVertexInfoTest, ASetFieldIsReadByItsName) {
  Info info;
  SetAllSix(info);

  EXPECT_TRUE(info.GetAttribute<bool>("is_checked"));
  EXPECT_TRUE(info.GetAttribute<bool>("is_in_openlist"));
  EXPECT_EQ(info.GetAttribute<int64_t>("parent_id"), 42);
  EXPECT_DOUBLE_EQ(info.GetAttribute<double>("g_cost"), 1.5);
  EXPECT_DOUBLE_EQ(info.GetAttribute<double>("h_cost"), 2.5);
  EXPECT_DOUBLE_EQ(info.GetAttribute<double>("f_cost"), 4.0);
  EXPECT_DOUBLE_EQ(info.GetAttributeOr<double>("g_cost", 0.0), 1.5);
  EXPECT_EQ(info.GetAttributeOr<int64_t>("parent_id", -7), 42);

  for (const char* key : {"is_checked", "is_in_openlist", "parent_id",
                          "g_cost", "h_cost", "f_cost"}) {
    EXPECT_TRUE(info.HasAttribute(key)) << key;
  }
}

TEST(SearchVertexInfoTest, AnUnsetFieldIsAbsentByItsName) {
  Info info;
  info.SetGCost(1.5);

  EXPECT_TRUE(info.HasAttribute("g_cost"));
  EXPECT_FALSE(info.HasAttribute("f_cost"));
  EXPECT_FALSE(info.HasAttribute("is_checked"));
  EXPECT_THROW(info.GetAttribute<double>("f_cost"), std::out_of_range);
  EXPECT_DOUBLE_EQ(info.GetAttributeOr<double>("f_cost", 3.0), 3.0);
  EXPECT_TRUE(info.GetAttributeOr<bool>("is_checked", true));

  const std::vector<std::string> keys = info.GetAttributeKeys();
  EXPECT_EQ(keys.size(), 1u);
  EXPECT_TRUE(Has(keys, "g_cost"));
}

TEST(SearchVertexInfoTest, TheKeysHoldTheSetFieldsAndTheCustomAttributes) {
  Info info;
  SetAllSix(info);
  info.SetAttribute("mine", 7);

  const std::vector<std::string> keys = info.GetAttributeKeys();
  EXPECT_EQ(keys.size(), 7u);
  for (const char* key : {"is_checked", "is_in_openlist", "parent_id",
                          "g_cost", "h_cost", "f_cost", "mine"}) {
    EXPECT_TRUE(Has(keys, key)) << key;
  }
}

TEST(SearchVertexInfoTest, AFieldIsWrittenByItsName) {
  Info info;
  info.SetAttribute("is_checked", true);
  info.SetAttribute("is_in_openlist", true);
  info.SetAttribute("parent_id", int64_t{9});
  info.SetAttribute("g_cost", 2.0);
  info.SetAttribute("h_cost", 3.0);
  info.SetAttribute("f_cost", 5.0);

  EXPECT_TRUE(info.GetChecked());
  EXPECT_TRUE(info.GetInOpenList());
  EXPECT_EQ(info.GetParent(), 9);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), 2.0);
  EXPECT_DOUBLE_EQ(info.GetHCost<double>(), 3.0);
  EXPECT_DOUBLE_EQ(info.GetFCost<double>(), 5.0);
}

TEST(SearchVertexInfoTest, AFieldIsRemovedByItsName) {
  Info info;
  SetAllSix(info);

  EXPECT_TRUE(info.RemoveAttribute("g_cost"));
  EXPECT_FALSE(info.RemoveAttribute("g_cost"));
  EXPECT_TRUE(info.RemoveAttribute("is_checked"));
  EXPECT_TRUE(info.RemoveAttribute("parent_id"));

  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), kUnset);
  EXPECT_FALSE(info.GetChecked());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_FALSE(info.HasAttribute("g_cost"));
  EXPECT_DOUBLE_EQ(info.GetHCost<double>(), 2.5);
  EXPECT_EQ(info.GetAttributeKeys().size(), 3u);
}

// A value of another type under a field's name is an attribute like any
// other, and the field itself reads as unset. The last write decides.
TEST(SearchVertexInfoTest, AnotherTypeUnderAFieldNameIsAnAttribute) {
  Info info;
  info.SetGCost(1.5);
  info.SetAttribute("g_cost", std::string("text"));

  EXPECT_EQ(info.GetAttribute<std::string>("g_cost"), "text");
  EXPECT_THROW(info.GetAttribute<double>("g_cost"), std::bad_cast);
  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), kUnset);
  EXPECT_DOUBLE_EQ(info.GetAttributeOr<double>("g_cost", 6.0), 6.0);
  EXPECT_EQ(info.GetAttributeKeys().size(), 1u);

  info.SetGCost(2.5);

  EXPECT_DOUBLE_EQ(info.GetAttribute<double>("g_cost"), 2.5);
  EXPECT_THROW(info.GetAttribute<std::string>("g_cost"), std::bad_cast);
  EXPECT_EQ(info.GetAttributeOr<std::string>("g_cost", "none"), "none");
  EXPECT_EQ(info.GetAttributeKeys().size(), 1u);
}

// `attributes` is a public member. A caller that resets it while it holds a
// value under a field's name must not break a later write of the field.
TEST(SearchVertexInfoTest, AFieldIsWrittenAfterTheMapWasResetByTheCaller) {
  Info info;
  info.SetAttribute("g_cost", std::string("text"));
  info.attributes.reset();

  info.SetGCost(2.5);

  EXPECT_DOUBLE_EQ(info.GetGCost<double>(), 2.5);
  EXPECT_EQ(info.GetAttributeKeys().size(), 1u);
}

// A copy knows, as the original does, that the map holds the name of a
// field. If it did not, a cost set on the copy would leave the value in the
// map, and removing the name would remove one of the two.
TEST(SearchVertexInfoTest, ACopyKnowsWhichFieldNamesItsMapHolds) {
  Info original;
  original.SetAttribute("g_cost", std::string("text"));
  Info assigned;
  assigned = original;
  Info copied(original);
  for (auto* info : {&assigned, &copied}) {
    info->SetGCost(2.5);
    EXPECT_EQ(info->GetAttributeKeys().size(), 1u);
    EXPECT_TRUE(info->RemoveAttribute("g_cost"));
    EXPECT_FALSE(info->HasAttribute("g_cost"));
  }
}

TEST(SearchVertexInfoTest, ACopyWhoseCostThrowsLeavesEachNameWithOneValue) {
  using ThrowingInfo = SearchContext<Node, ThrowingCost>::SearchVertexInfo;
  // The assignment of each of the three costs throws in turn
  for (int before = 0; before < 3; ++before) {
    ThrowingInfo source;
    source.SetGCost(ThrowingCost(5));
    source.SetHCost(ThrowingCost(6));
    source.SetChecked(true);
    source.SetInOpenList(true);
    source.SetParent(7);
    source.SetAttribute("note", 1);

    for (const bool move : {false, true}) {
      ThrowingInfo target;
      target.SetAttribute("g_cost", std::string("text"));

      ThrowingCost::assignments_left = before;
      if (move) {
        EXPECT_THROW(target = std::move(source), std::runtime_error);
      } else {
        EXPECT_THROW(target = source, std::runtime_error);
      }
      ThrowingCost::assignments_left = -1;

      EXPECT_EQ(source.GetAttributeKeys().size(), 6u) << before << move;
      EXPECT_EQ(source.GetGCost().value, 5) << before << move;
      EXPECT_EQ(target.GetAttributeKeys().size(), 1u) << before << move;
      EXPECT_TRUE(target.HasAttribute("g_cost")) << before << move;
      EXPECT_EQ(target.GetAttributeOr<std::string>("g_cost", ""), "text")
          << before << move;
      EXPECT_FALSE(target.GetChecked()) << before << move;
      EXPECT_FALSE(target.GetInOpenList()) << before << move;
      EXPECT_EQ(target.GetParent(), -1) << before << move;
      EXPECT_FALSE(target.HasParent()) << before << move;
      target.SetGCost(ThrowingCost(1));
      EXPECT_EQ(target.GetAttributeKeys().size(), 1u) << before << move;
    }
  }
}

TEST(SearchVertexInfoTest, AMoveToItselfKeepsWhatItHolds) {
  Info info;
  info.SetGCost(2.0);
  info.SetAttribute("note", std::string("text"));
  Info& same = info;
  info = std::move(same);
  EXPECT_DOUBLE_EQ(info.GetGCost(), 2.0);
  EXPECT_EQ(info.GetAttribute<std::string>("note"), "text");
}

TEST(SearchVertexInfoTest, AFlagThatIsRemovedReadsFalse) {
  Info info;
  info.SetInOpenList(true);
  info.SetChecked(true);
  EXPECT_TRUE(info.RemoveAttribute("is_in_openlist"));
  EXPECT_FALSE(info.GetInOpenList());
  EXPECT_TRUE(info.GetChecked());
  EXPECT_TRUE(info.RemoveAttribute("is_checked"));
  EXPECT_FALSE(info.GetChecked());
}

TEST(SearchVertexInfoTest, TheContextReadsAFieldByItsName) {
  const Graph<Node, double> graph = MakeGraph();
  SearchContext<Node> context;
  ASSERT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{4}).size(), 5u);

  EXPECT_DOUBLE_EQ(context.GetVertexAttribute<double>(4, "g_cost"), 4.0);
  EXPECT_EQ(context.GetVertexAttribute<int64_t>(4, "parent_id"), 3);
  EXPECT_TRUE(context.HasVertexAttribute(4, "is_checked"));
  EXPECT_TRUE(Has(context.GetVertexAttributeKeys(4), "f_cost"));
}

TEST(SearchVertexInfoTest, AFlagSetToFalseIsAFieldThatIsSet) {
  Info info;
  info.SetChecked(false);
  EXPECT_TRUE(info.HasAttribute("is_checked"));
  EXPECT_FALSE(info.HasAttribute("is_in_openlist"));
  info.SetInOpenList(false);
  EXPECT_TRUE(info.HasAttribute("is_in_openlist"));
  EXPECT_EQ(info.GetAttributeKeys().size(), 2u);
}

TEST(SearchVertexInfoTest, AFieldNameHeldAsAnotherTypeIsRemoved) {
  Info info;
  info.SetAttribute("g_cost", std::string("not a cost"));
  EXPECT_TRUE(info.RemoveAttribute("g_cost"));
  EXPECT_FALSE(info.HasAttribute("g_cost"));
  EXPECT_FALSE(info.RemoveAttribute("g_cost"));
}

// Each name is as long as the name of a field
TEST(SearchVertexInfoTest, AnAttributeOfTheCallersOwnLeavesTheFields) {
  Info info;
  info.SetGCost(1.0);
  info.SetHCost(2.0);
  info.SetFCost(3.0);
  info.SetParent(5);
  info.SetChecked(true);
  info.SetInOpenList(true);

  info.SetAttribute("weight", 1.5);
  info.SetAttribute("robot_tag", int64_t{9});
  info.SetAttribute("is_blocked", false);
  info.SetAttribute("is_reserved_by", false);

  EXPECT_EQ(info.GetGCost(), 1.0);
  EXPECT_EQ(info.GetHCost(), 2.0);
  EXPECT_EQ(info.GetFCost(), 3.0);
  EXPECT_EQ(info.GetParent(), 5);
  EXPECT_TRUE(info.GetChecked());
  EXPECT_TRUE(info.GetInOpenList());
  EXPECT_EQ(info.GetAttribute<double>("weight"), 1.5);
  EXPECT_EQ(info.GetAttribute<int64_t>("robot_tag"), 9);
  EXPECT_EQ(info.GetAttributeKeys().size(), 10u);
}

// The attribute map is made by the first attribute, so an info without one
// takes another way through a move
TEST(SearchVertexInfoMoveTest, AMoveLeavesEveryFieldOfTheSourceUnset) {
  using Info = SearchContext<Node, double>::SearchVertexInfo;
  for (const bool with_attribute : {false, true}) {
    for (const bool assign : {false, true}) {
      Info source;
      source.SetChecked(true);
      source.SetInOpenList(true);
      source.SetParent(1);
      source.SetGCost(2.0);
      source.SetHCost(3.0);
      source.SetFCost(5.0);
      if (with_attribute) source.SetAttribute("tag", 7);
      Info target;
      if (assign) {
        target = std::move(source);
      } else {
        Info made(std::move(source));
        target = made;
      }
      EXPECT_TRUE(target.GetChecked());
      EXPECT_EQ(target.GetParent(), 1);
      EXPECT_EQ(target.GetGCost<double>(), 2.0);
      EXPECT_EQ(target.HasAttribute("tag"), with_attribute);

      const double unset = CostTraits<double>::infinity();
      EXPECT_FALSE(source.GetChecked()) << with_attribute << assign;
      EXPECT_FALSE(source.GetInOpenList()) << with_attribute << assign;
      EXPECT_FALSE(source.HasParent()) << with_attribute << assign;
      EXPECT_EQ(source.GetGCost<double>(), unset) << with_attribute << assign;
      EXPECT_EQ(source.GetHCost<double>(), Info().GetHCost<double>())
          << with_attribute << assign;
      EXPECT_EQ(source.GetFCost<double>(), unset) << with_attribute << assign;
      EXPECT_FALSE(source.HasAttribute("tag")) << with_attribute << assign;
    }
  }
}
