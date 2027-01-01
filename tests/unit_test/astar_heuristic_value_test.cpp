/*
 * astar_heuristic_value_test.cpp
 *
 * What AStar does with a heuristic value it cannot search with: one that is
 * negative, NaN or infinite, or that the cost type cannot hold. The rule is
 * the rule of an edge cost, and it holds in every build. docs/adr/0023 holds
 * the decision.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cfloat>
#include <climits>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Cell {
  int64_t id;
};

std::vector<int64_t> Ids(const std::vector<Cell>& path) {
  std::vector<int64_t> ids;
  for (const Cell& cell : path) ids.push_back(cell.id);
  return ids;
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInfinity = std::numeric_limits<double>::infinity();

// A heuristic that gives `value` for the vertex `at` and 0 for every other
// vertex. `towards` restricts it to one goal; -1 stands for every goal.
template <typename Value>
struct BadAt {
  int64_t at;
  Value value;
  int64_t towards;
  BadAt(int64_t a, Value v, int64_t t = -1) : at(a), value(v), towards(t) {}
  Value operator()(const Cell& from, const Cell& goal) const {
    const bool this_goal = towards < 0 || goal.id == towards;
    return from.id == at && this_goal ? value : Value();
  }
};

// 0 -> 1 -> 2 -> 3, and a longer way round through 4
template <typename Cost>
Graph<Cell, Cost> Line() {
  Graph<Cell, Cost> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Cost(1));
  graph.AddEdge(Cell{1}, Cell{2}, Cost(1));
  graph.AddEdge(Cell{2}, Cell{3}, Cost(1));
  graph.AddEdge(Cell{0}, Cell{4}, Cost(5));
  graph.AddEdge(Cell{4}, Cell{3}, Cost(5));
  return graph;
}

class BadHeuristicValueTest : public testing::TestWithParam<double> {};

TEST_P(BadHeuristicValueTest, EveryEntryPointThrowsForAVertexItEstimates) {
  const Graph<Cell, double> graph = Line<double>();
  const BadAt<double> heuristic(2, GetParam());
  SearchContext<Cell, double> context;
  const std::vector<Cell> goals{Cell{3}};

  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3}, heuristic),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(graph, Cell{0}, Cell{3}, heuristic),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::SearchWithResult(graph, context, Cell{0}, Cell{3}, heuristic),
      InvalidArgumentError);
  for (const SearchLimits& limits :
       {SearchLimits::Unlimited(), SearchLimits::MaxExpansions(100)}) {
    EXPECT_THROW(AStar::SearchWithLimits(graph, context, Cell{0}, Cell{3},
                                         heuristic, limits),
                 InvalidArgumentError);
  }
  EXPECT_THROW(
      AStar::SearchMultiGoal(graph, context, Cell{0}, goals, heuristic),
      InvalidArgumentError);
}

// The estimate of the start is asked for before any edge is relaxed.
TEST_P(BadHeuristicValueTest, TheValueOfTheStartIsChecked) {
  const Graph<Cell, double> graph = Line<double>();
  const BadAt<double> heuristic(0, GetParam());
  SearchContext<Cell, double> context;

  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3}, heuristic),
               InvalidArgumentError);
  // the start keeps no cost of the search that threw
  EXPECT_EQ(context.GetSearchInfo(0).GetGCost<double>(),
            CostTraits<double>::infinity());

  EXPECT_THROW(AStar::SearchWithLimits(graph, context, Cell{0}, Cell{3},
                                       heuristic,
                                       SearchLimits::MaxExpansions(100)),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Cell{0},
                                      std::vector<Cell>{Cell{3}}, heuristic),
               InvalidArgumentError);
}

TEST_P(BadHeuristicValueTest, TheValueOfTheGoalIsChecked) {
  const Graph<Cell, double> graph = Line<double>();
  SearchContext<Cell, double> context;
  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3},
                             BadAt<double>(3, GetParam())),
               InvalidArgumentError);
}

// The estimate of a search to the nearest of several goals is the smallest
// heuristic value over the goals. Each value is checked before the smallest
// is taken: a NaN is the smallest of no list unless it comes first.
TEST_P(BadHeuristicValueTest, InAMultiGoalSearchTheValueTowardsEachGoalIsChecked) {
  const Graph<Cell, double> graph = Line<double>();
  SearchContext<Cell, double> context;
  const std::vector<Cell> goals{Cell{3}, Cell{4}};

  for (int64_t towards : {3, 4}) {
    for (int64_t at : {0, 1}) {
      EXPECT_THROW(
          AStar::SearchMultiGoal(graph, context, Cell{0}, goals,
                                 BadAt<double>(at, GetParam(), towards)),
          InvalidArgumentError)
          << "vertex " << at << " towards goal " << towards;
    }
  }
}

TEST_P(BadHeuristicValueTest, TheErrorNamesTheVertexAndTheGoal) {
  Graph<Cell, double> graph;
  graph.AddEdge(Cell{0}, Cell{17}, 1.0);
  graph.AddEdge(Cell{17}, Cell{23}, 1.0);
  try {
    AStar::Search(graph, Cell{0}, Cell{23}, BadAt<double>(17, GetParam()));
    FAIL() << "expected InvalidArgumentError";
  } catch (const InvalidArgumentError& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("from vertex 17 to the goal vertex 23"),
              std::string::npos)
        << what;
    EXPECT_NE(what.find("negative, NaN or infinite"), std::string::npos)
        << what;
  }
}

// A search that threw leaves a context the next search can use.
TEST_P(BadHeuristicValueTest, TheContextServesTheNextSearch) {
  const Graph<Cell, double> graph = Line<double>();
  SearchContext<Cell, double> context;
  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3},
                             BadAt<double>(2, GetParam())),
               InvalidArgumentError);

  const auto result = AStar::SearchWithResult(graph, context, Cell{0}, Cell{3},
                                              BadAt<double>(2, 0.0));
  EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2, 3}));
  EXPECT_EQ(result.total_cost, 3.0);
}

// The vertex the search was about to reach keeps no cost of the search that
// threw: the estimate is asked for before the cost is written.
TEST_P(BadHeuristicValueTest, TheVertexThatWasEstimatedKeepsNoCost) {
  const Graph<Cell, double> graph = Line<double>();
  SearchContext<Cell, double> context;
  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3},
                             BadAt<double>(2, GetParam())),
               InvalidArgumentError);
  ASSERT_TRUE(context.HasSearchInfo(2));
  EXPECT_EQ(context.GetSearchInfo(2).GetGCost<double>(),
            CostTraits<double>::infinity());
  EXPECT_FALSE(context.GetSearchInfo(2).HasParent());
}

INSTANTIATE_TEST_SUITE_P(NegativeNaNAndInfinite, BadHeuristicValueTest,
                         testing::Values(kNaN, -1.0, -1e-300, -1e17, -1e300,
                                         -kInfinity, kInfinity));

// The search asks for the estimate of a vertex when it finds a shorter way
// to it. A vertex it never reaches is never estimated.
TEST(BadHeuristicValueTest, AVertexTheSearchDoesNotReachIsNotEstimated) {
  Graph<Cell, double> graph = Line<double>();
  graph.AddEdge(Cell{9}, Cell{0}, 1.0);  // no edge leads to 9
  SearchContext<Cell, double> context;
  const auto path =
      AStar::Search(graph, context, Cell{0}, Cell{3}, BadAt<double>(9, kNaN));
  EXPECT_EQ(Ids(path), (std::vector<int64_t>{0, 1, 2, 3}));
}

// Zero and the largest finite value are estimates. A consistent heuristic
// gives a large finite value to a vertex that cannot reach the goal.
TEST(BadHeuristicValueTest, ZeroAndALargeFiniteValueAreAccepted) {
  Graph<Cell, double> graph = Line<double>();
  graph.AddEdge(Cell{1}, Cell{7}, 1.0);  // 7 is a dead end
  SearchContext<Cell, double> context;

  for (double large : {1e300, std::numeric_limits<double>::max()}) {
    const auto result = AStar::SearchWithResult(graph, context, Cell{0},
                                                Cell{3}, BadAt<double>(7, large));
    EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2, 3})) << large;
    EXPECT_EQ(result.total_cost, 3.0) << large;
  }
}

// The estimate of each vertex is the value the heuristic returned, also
// where that has another arithmetic type than the cost
template <typename Cost, typename Value>
void ExpectTheEstimateIsTheValue() {
  Graph<Cell, Cost> graph;
  for (int64_t id = 0; id < 4; ++id) {
    graph.AddEdge(Cell{id}, Cell{id + 1}, Cost{2});
  }
  SearchContext<Cell, Cost> context;
  const auto path = AStar::Search(
      graph, context, Cell{0}, Cell{4},
      [](Cell from, Cell to) { return static_cast<Value>(to.id - from.id); });
  EXPECT_EQ(path.size(), 5u);
  for (int64_t id = 0; id <= 4; ++id) {
    EXPECT_EQ(context.GetSearchInfo(id).GetHCost(), static_cast<Cost>(4 - id));
  }
}

TEST(EstimateTest, AValueOfAnotherTypeIsTakenAsItIs) {
  ExpectTheEstimateIsTheValue<double, double>();
  ExpectTheEstimateIsTheValue<double, int>();
  ExpectTheEstimateIsTheValue<float, double>();
  ExpectTheEstimateIsTheValue<int, double>();
}

// The estimate max() for a vertex that cannot reach the goal keeps it at the
// end of the open list, also where the path to it costs nothing
TEST(LargestEstimateTest, ADeadEndReachedAtNoCostIsNotExpanded) {
  const double largest = (std::numeric_limits<double>::max)();
  Graph<int> graph;
  graph.AddEdge(0, 1, 5.0);
  graph.AddEdge(1, 2, 5.0);
  for (int id = 100; id < 110; ++id) graph.AddEdge(0, id, 0.0);
  SearchContext<int> context;
  const auto result = AStar::SearchWithResult(
      graph, context, 0, 2, [largest](int from, int) {
        return from >= 100 ? largest : 10.0 - 5.0 * from;
      });
  EXPECT_EQ(result.path, (std::vector<int>{0, 1, 2}));
  EXPECT_EQ(result.nodes_expanded, 3u);
}

TEST(BadHeuristicValueTest, AFloatAndALongDoubleAreCheckedAsADouble) {
  const Graph<Cell, float> floats = Line<float>();
  EXPECT_THROW(
      AStar::Search(floats, Cell{0}, Cell{3},
                    BadAt<float>(2, std::numeric_limits<float>::quiet_NaN())),
      InvalidArgumentError);
  EXPECT_THROW(AStar::Search(floats, Cell{0}, Cell{3}, BadAt<float>(2, -1.0f)),
               InvalidArgumentError);

  const Graph<Cell, long double> longs = Line<long double>();
  EXPECT_THROW(
      AStar::Search(longs, Cell{0}, Cell{3},
                    BadAt<long double>(
                        2, std::numeric_limits<long double>::infinity())),
      InvalidArgumentError);
}

// The check does not depend on which number types meet
TEST(BadHeuristicValueTest, ANumberOfAnotherTypeOverEachKindOfCost) {
  const Graph<Cell, double> doubles = Line<double>();
  for (float value : {-1.0f, std::numeric_limits<float>::quiet_NaN(),
                      std::numeric_limits<float>::infinity()}) {
    EXPECT_THROW(
        AStar::Search(doubles, Cell{0}, Cell{3}, BadAt<float>(2, value)),
        InvalidArgumentError)
        << value;
  }
  EXPECT_THROW(AStar::Search(doubles, Cell{0}, Cell{3}, BadAt<int>(2, -1)),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(doubles, Cell{0}, Cell{3}, BadAt<long>(2, -1L)),
               InvalidArgumentError);

  const Graph<Cell, float> floats = Line<float>();
  EXPECT_THROW(AStar::Search(floats, Cell{0}, Cell{3}, BadAt<int>(2, -1)),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(floats, Cell{0}, Cell{3},
                             BadAt<long double>(2, 1e300L)),
               InvalidArgumentError);

  EXPECT_THROW(AStar::Search(Line<int>(), Cell{0}, Cell{3},
                             BadAt<long double>(2, 1e18L)),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(Line<int64_t>(), Cell{0}, Cell{3},
                             BadAt<long double>(2, 1e30L)),
               InvalidArgumentError);
}

TEST(BadHeuristicValueTest, ASignedIntegerValueThatIsNegative) {
  const Graph<Cell, int> graph = Line<int>();
  SearchContext<Cell, int> context;
  EXPECT_THROW(
      AStar::Search(graph, context, Cell{0}, Cell{3}, BadAt<int>(2, -1)),
      InvalidArgumentError);
  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3},
                             BadAt<int>(0, std::numeric_limits<int>::min())),
               InvalidArgumentError);

  // the largest value of the type is a large finite estimate
  Graph<Cell, int> with_dead_end = Line<int>();
  with_dead_end.AddEdge(Cell{1}, Cell{7}, 1);
  const auto result = AStar::SearchWithResult(
      with_dead_end, context, Cell{0}, Cell{3},
      BadAt<int>(7, std::numeric_limits<int>::max()));
  EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2, 3}));
  EXPECT_EQ(result.total_cost, 3);
}

// A heuristic may return another type than the cost type, such as a
// straight-line distance over integer costs. Its value is checked as it is
// returned: the conversion of a NaN or of a negative value to an integer
// type has no defined result to check.
TEST(BadHeuristicValueTest, AValueOfAnotherTypeIsCheckedBeforeItIsConverted) {
  const Graph<Cell, int> ints = Line<int>();
  EXPECT_THROW(AStar::Search(ints, Cell{0}, Cell{3}, BadAt<double>(2, kNaN)),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(ints, Cell{0}, Cell{3}, BadAt<double>(2, -0.5)),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(ints, Cell{0}, Cell{3}, BadAt<double>(2, kInfinity)),
      InvalidArgumentError);

  const Graph<Cell, unsigned> counts = Line<unsigned>();
  EXPECT_THROW(AStar::Search(counts, Cell{0}, Cell{3}, BadAt<int>(2, -1)),
               InvalidArgumentError);
  SearchContext<Cell, unsigned> context;
  EXPECT_THROW(AStar::SearchMultiGoal(counts, context, Cell{0},
                                      std::vector<Cell>{Cell{4}, Cell{3}},
                                      BadAt<int>(1, -1, 3)),
               InvalidArgumentError);

  // a value that is an estimate is converted as before
  EXPECT_EQ(Ids(AStar::Search(ints, Cell{0}, Cell{3}, BadAt<double>(2, 0.5))),
            (std::vector<int64_t>{0, 1, 2, 3}));
}

// Outside the range of the cost type a floating-point value has no defined
// conversion, and an integer becomes another value. The search refuses it.
// Each pair below is the last value that fits and the first that does not.
TEST(BadHeuristicValueTest, AValueTheCostTypeCannotHoldIsRefused) {
  // vertex 7 is a dead end, the kind of vertex that gets a large estimate
  Graph<Cell, int> ints = Line<int>();
  ints.AddEdge(Cell{1}, Cell{7}, 1);
  const std::vector<int64_t> shortest{0, 1, 2, 3};

  // a double over int costs: the whole part counts
  EXPECT_EQ(Ids(AStar::Search(ints, Cell{0}, Cell{3},
                              BadAt<double>(7, 2147483647.5))),
            shortest);
  EXPECT_THROW(
      AStar::Search(ints, Cell{0}, Cell{3}, BadAt<double>(7, 2147483648.0)),
      InvalidArgumentError);
  EXPECT_THROW(AStar::Search(ints, Cell{0}, Cell{3}, BadAt<double>(7, 1e18)),
               InvalidArgumentError);

  // a wider integer over int costs
  EXPECT_EQ(Ids(AStar::Search(ints, Cell{0}, Cell{3},
                              BadAt<long long>(7, INT_MAX))),
            shortest);
  EXPECT_THROW(AStar::Search(ints, Cell{0}, Cell{3},
                             BadAt<long long>(7, 1LL + INT_MAX)),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(ints, Cell{0}, Cell{3},
                             BadAt<unsigned>(7, 1u + INT_MAX)),
               InvalidArgumentError);

  // an int over costs of one byte: 256 would become 0
  Graph<Cell, uint8_t> bytes = Line<uint8_t>();
  bytes.AddEdge(Cell{1}, Cell{7}, uint8_t(1));
  EXPECT_EQ(Ids(AStar::Search(bytes, Cell{0}, Cell{3}, BadAt<int>(7, 255))),
            shortest);
  EXPECT_THROW(AStar::Search(bytes, Cell{0}, Cell{3}, BadAt<int>(7, 256)),
               InvalidArgumentError);

  // a double over float costs
  Graph<Cell, float> floats = Line<float>();
  floats.AddEdge(Cell{1}, Cell{7}, 1.0f);
  const double largest_float = FLT_MAX;
  EXPECT_EQ(Ids(AStar::Search(floats, Cell{0}, Cell{3},
                              BadAt<double>(7, largest_float))),
            shortest);
  EXPECT_THROW(
      AStar::Search(floats, Cell{0}, Cell{3},
                    BadAt<double>(7, std::nextafter(largest_float, DBL_MAX))),
      InvalidArgumentError);

  // a narrower type always fits
  Graph<Cell, double> doubles = Line<double>();
  doubles.AddEdge(Cell{1}, Cell{7}, 1.0);
  EXPECT_EQ(Ids(AStar::Search(doubles, Cell{0}, Cell{3},
                              BadAt<float>(7, FLT_MAX))),
            shortest);
  EXPECT_EQ(Ids(AStar::Search(doubles, Cell{0}, Cell{3},
                              BadAt<uint64_t>(7, UINT64_MAX))),
            shortest);
}

// A heuristic may return a reference to a value it keeps.
struct KeptValues {
  double bad;
  double zero;
  const double& operator()(const Cell& from, const Cell&) const {
    return from.id == 2 ? bad : zero;
  }
};

struct KeptWide {
  long long wide;
  long long zero;
  const long long& operator()(const Cell& from, const Cell&) const {
    return from.id == 7 ? wide : zero;
  }
};

TEST(BadHeuristicValueTest, AValueReturnedByReferenceIsChecked) {
  const Graph<Cell, double> doubles = Line<double>();
  EXPECT_THROW(AStar::Search(doubles, Cell{0}, Cell{3}, KeptValues{kNaN, 0.0}),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(doubles, Cell{0}, Cell{3}, KeptValues{-1.0, 0.0}),
               InvalidArgumentError);

  // and its range, where the type is not the cost type
  Graph<Cell, int> ints = Line<int>();
  ints.AddEdge(Cell{1}, Cell{7}, 1);
  EXPECT_EQ(Ids(AStar::Search(ints, Cell{0}, Cell{3}, KeptWide{INT_MAX, 0})),
            (std::vector<int64_t>{0, 1, 2, 3}));
  EXPECT_THROW(
      AStar::Search(ints, Cell{0}, Cell{3}, KeptWide{1LL + INT_MAX, 0}),
      InvalidArgumentError);
  // a value that the conversion to int would turn into 5
  EXPECT_THROW(
      AStar::Search(ints, Cell{0}, Cell{3}, KeptWide{(1LL << 32) + 5, 0}),
      InvalidArgumentError);
}

// A value of a type that is not arithmetic, for an arithmetic cost type: it
// is checked once it is a cost.
struct Meters {
  double value;
  operator double() const { return value; }
};

enum Penalty { kNone = 0, kBelowZero = -1000000 };

TEST(BadHeuristicValueTest, AValueOfAClassOrAnEnumerationIsCheckedOnceItIsACost) {
  const Graph<Cell, double> doubles = Line<double>();
  for (double bad : {kNaN, -1.0, -1e300, kInfinity, -kInfinity}) {
    EXPECT_THROW(
        AStar::Search(doubles, Cell{0}, Cell{3},
                      [bad](const Cell& from, const Cell&) {
                        return Meters{from.id == 2 ? bad : 0.0};
                      }),
        InvalidArgumentError)
        << bad;
  }
  EXPECT_EQ(Ids(AStar::Search(doubles, Cell{0}, Cell{3},
                              [](const Cell&, const Cell&) {
                                return Meters{0.0};
                              })),
            (std::vector<int64_t>{0, 1, 2, 3}));

  // a std::reference_wrapper converts to the value it refers to
  static const double kept_nan = kNaN;
  static const double kept_zero = 0.0;
  EXPECT_THROW(AStar::Search(doubles, Cell{0}, Cell{3},
                             [](const Cell& from, const Cell&) {
                               return std::cref(from.id == 2 ? kept_nan
                                                             : kept_zero);
                             }),
               InvalidArgumentError);

  const Graph<Cell, int> ints = Line<int>();
  EXPECT_THROW(AStar::Search(ints, Cell{0}, Cell{3},
                             [](const Cell& from, const Cell&) {
                               return from.id == 2 ? kBelowZero : kNone;
                             }),
               InvalidArgumentError);
  SearchContext<Cell, int> context;
  EXPECT_THROW(AStar::SearchMultiGoal(
                   ints, context, Cell{0}, std::vector<Cell>{Cell{4}, Cell{3}},
                   [](const Cell& from, const Cell& goal) {
                     return from.id == 1 && goal.id == 3 ? kBelowZero : kNone;
                   }),
               InvalidArgumentError);
}

// FitsType() at the edge of each kind of conversion
TEST(FitsTypeTest, TheLastValueThatFitsAndTheFirstThatDoesNot) {
  using cost_checks::FitsType;

  // floating point to integer: below two to the number of value bits
  EXPECT_TRUE(FitsType<int32_t>(2147483647.0));
  EXPECT_TRUE(FitsType<int32_t>(std::nextafter(2147483648.0, 0.0)));
  EXPECT_FALSE(FitsType<int32_t>(2147483648.0));
  EXPECT_TRUE(FitsType<uint32_t>(4294967295.5));
  EXPECT_FALSE(FitsType<uint32_t>(4294967296.0));
  EXPECT_TRUE(FitsType<int64_t>(std::nextafter(9223372036854775808.0, 0.0)));
  EXPECT_FALSE(FitsType<int64_t>(9223372036854775808.0));
  EXPECT_TRUE(FitsType<uint64_t>(std::nextafter(18446744073709551616.0, 0.0)));
  EXPECT_FALSE(FitsType<uint64_t>(18446744073709551616.0));
  EXPECT_TRUE(FitsType<uint8_t>(255.9f));
  EXPECT_FALSE(FitsType<uint8_t>(256.0f));
  EXPECT_FALSE(FitsType<int64_t>(FLT_MAX));
  EXPECT_TRUE(FitsType<int>(0.0));

  // floating point to floating point
  EXPECT_TRUE(FitsType<float>(static_cast<double>(FLT_MAX)));
  EXPECT_FALSE(
      FitsType<float>(std::nextafter(static_cast<double>(FLT_MAX), DBL_MAX)));
  EXPECT_FALSE(FitsType<float>(DBL_MAX));
  EXPECT_TRUE(FitsType<double>(FLT_MAX));
  EXPECT_TRUE(FitsType<long double>(DBL_MAX));
  EXPECT_TRUE(FitsType<double>(DBL_MAX));
  if (std::numeric_limits<long double>::max_exponent >
      std::numeric_limits<double>::max_exponent) {
    EXPECT_TRUE(FitsType<double>(static_cast<long double>(DBL_MAX)));
    EXPECT_FALSE(FitsType<double>(
        std::nextafter(static_cast<long double>(DBL_MAX), LDBL_MAX)));
  }

  // integer to integer, of either sign
  EXPECT_TRUE(FitsType<uint8_t>(255));
  EXPECT_FALSE(FitsType<uint8_t>(256));
  EXPECT_TRUE(FitsType<int8_t>(127u));
  EXPECT_FALSE(FitsType<int8_t>(128u));
  EXPECT_TRUE(FitsType<int>(static_cast<unsigned>(INT_MAX)));
  EXPECT_FALSE(FitsType<int>(static_cast<unsigned>(INT_MAX) + 1u));
  EXPECT_TRUE(FitsType<int64_t>(static_cast<uint64_t>(INT64_MAX)));
  EXPECT_FALSE(FitsType<int64_t>(static_cast<uint64_t>(INT64_MAX) + 1u));
  EXPECT_TRUE(FitsType<uint64_t>(INT64_MAX));
  EXPECT_TRUE(FitsType<unsigned>(INT_MAX));
  EXPECT_TRUE(FitsType<int64_t>(UINT32_MAX));
  EXPECT_TRUE(FitsType<int>(static_cast<short>(SHRT_MAX)));
  EXPECT_TRUE(FitsType<bool>(1));
  EXPECT_FALSE(FitsType<bool>(2));

  // an integer in a floating-point type, and the same type
  EXPECT_TRUE(FitsType<float>(UINT64_MAX));
  EXPECT_TRUE(FitsType<double>(INT64_MAX));
  EXPECT_TRUE(FitsType<int>(INT_MAX));
  EXPECT_TRUE(FitsType<float>(FLT_MAX));
}

// A cost of a class type: the library cannot tell what its values mean.
struct Rank {
  int level;
  explicit Rank(int l = 0) : level(l) {}
  Rank operator+(const Rank& other) const { return Rank(level + other.level); }
  bool operator<(const Rank& other) const { return level < other.level; }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<Rank> {
  static Rank infinity() { return Rank(1000000); }
};
}  // namespace xmotion

namespace {

TEST(BadHeuristicValueTest, ACostTypeThatIsNotArithmeticIsNotChecked) {
  Graph<Cell, Rank> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Rank(1));
  graph.AddEdge(Cell{1}, Cell{2}, Rank(1));
  const auto path = AStar::Search(
      graph, Cell{0}, Cell{2},
      [](const Cell& from, const Cell&) { return Rank(from.id == 1 ? -3 : 0); });
  EXPECT_EQ(Ids(path), (std::vector<int64_t>{0, 1, 2}));
}

// A line with the start in its middle. With the distance as the estimate the
// search goes to the nearer goal only; without one it goes both ways.
TEST(EstimateTest, ACostOfAClassTypeIsEstimatedTowardsSeveralGoals) {
  Graph<Cell, Rank> graph;
  for (int64_t id = 0; id < 20; ++id) {
    graph.AddUndirectedEdge(Cell{id}, Cell{id + 1}, Rank(1));
  }
  const std::vector<Cell> goals{Cell{20}, Cell{18}};
  SearchContext<Cell, Rank> context;
  const auto result = AStar::SearchMultiGoal(
      graph, context, Cell{10}, goals, [](const Cell& from, const Cell& goal) {
        return Rank(static_cast<int>(
            from.id < goal.id ? goal.id - from.id : from.id - goal.id));
      });
  EXPECT_EQ(result.goal_vertex_id, 18);
  EXPECT_EQ(result.total_cost.level, 8);
  EXPECT_EQ(result.nodes_expanded, 9u) << "10 to 18";
  EXPECT_GT(Dijkstra::SearchMultiGoal(graph, context, Cell{10}, goals)
                .nodes_expanded,
            9u);
}

// A cost of a class type made from a number. The library does not know what
// a number means to it, so a heuristic that returns the number is not
// checked either.
struct Score {
  double value;
  Score(double v = 0.0) : value(v) {}  // NOLINT: converts on purpose
  Score operator+(const Score& other) const {
    return Score(value + other.value);
  }
  bool operator<(const Score& other) const { return value < other.value; }
};

// A cost that can be assigned a number and cannot be made from one. Release
// 3.x assigned the value of the heuristic, so such a type compiled.
struct AssignedOnly {
  double value;
  AssignedOnly() : value(0.0) {}
  AssignedOnly& operator=(double v) {
    value = v;
    return *this;
  }
  AssignedOnly operator+(const AssignedOnly& other) const {
    AssignedOnly sum;
    sum.value = value + other.value;
    return sum;
  }
  bool operator<(const AssignedOnly& other) const {
    return value < other.value;
  }
};

AssignedOnly Assigned(double value) {
  AssignedOnly cost;
  cost = value;
  return cost;
}

// A cost in thousandths that is made from a whole number of them and is
// assigned a number of units. The same double means another cost in the
// two, and the constructor drops its fraction.
struct Milli {
  int thousandths;
  Milli(int t = 0) : thousandths(t) {}  // NOLINT: converts on purpose
  Milli& operator=(double units) {
    thousandths = static_cast<int>(units * 1000.0 + 0.5);
    return *this;
  }
  Milli operator+(const Milli& other) const {
    return Milli(thousandths + other.thousandths);
  }
  bool operator<(const Milli& other) const {
    return thousandths < other.thousandths;
  }
};

// A fixed-point number of the program's own, which std::numeric_limits
// describes. It is not a type the library takes as a number: its value is
// checked once it is a cost.
struct Fixed {
  long raw;  // in 256ths
  operator double() const { return static_cast<double>(raw) / 256.0; }
};

// A cost and a type derived from it. The cost is assigned a value of the
// derived type by an operator of its own.
struct Marked;
struct Mark {
  long value = 0;
  bool assigned_a_marked = false;
  Mark() = default;
  Mark& operator=(const Marked& other);
  Mark operator+(const Mark& other) const {
    Mark sum;
    sum.value = value + other.value;
    return sum;
  }
  bool operator<(const Mark& other) const { return value < other.value; }
};
struct Marked : Mark {
  int extra = 0;
};
inline Mark& Mark::operator=(const Marked& other) {
  value = other.value;
  assigned_a_marked = true;
  return *this;
}

// A cost that can be copied and has a deleted move constructor. From C++17
// a function can return one it makes in its return statement.
struct CopiedOnly {
  long value;
  CopiedOnly() : value(0) {}
  explicit CopiedOnly(long v) : value(v) {}
  CopiedOnly(const CopiedOnly&) = default;
  CopiedOnly(CopiedOnly&&) = delete;
  CopiedOnly& operator=(const CopiedOnly&) = default;
  CopiedOnly& operator=(long v) {
    value = v;
    return *this;
  }
  CopiedOnly operator+(const CopiedOnly& other) const {
    return CopiedOnly(value + other.value);
  }
  bool operator<(const CopiedOnly& other) const { return value < other.value; }
};

}  // namespace

namespace std {
template <>
struct numeric_limits<Fixed> : numeric_limits<long> {};
}  // namespace std

namespace xmotion {
template <>
struct CostTraits<Mark> {
  static Mark infinity() {
    Mark far;
    far.value = 1000000000L;
    return far;
  }
};
template <>
struct CostTraits<CopiedOnly> {
  static CopiedOnly infinity() { return CopiedOnly(1000000000L); }
};
template <>
struct CostTraits<Score> {
  static Score infinity() { return Score(1e300); }
};
template <>
struct CostTraits<AssignedOnly> {
  static AssignedOnly infinity() { return Assigned(1e300); }
};
template <>
struct CostTraits<Milli> {
  static Milli infinity() { return Milli(1000000000); }
};
}  // namespace xmotion

namespace {

// A cost of a class type may have an estimate below the zero cost, which a
// consistent heuristic can give for a vertex that is not a goal. The smallest
// estimate over the goals is then that one: vertex 1 is taken before vertex 2.
TEST(EstimateTest, AnEstimateBelowTheZeroCostIsTheSmallest) {
  Graph<Cell, Score> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Score(1.0));
  graph.AddEdge(Cell{1}, Cell{3}, Score(1.0));
  graph.AddEdge(Cell{0}, Cell{2}, Score(3.0));
  const std::vector<Cell> goals{Cell{2}, Cell{3}};
  const auto heuristic = [](const Cell& from, const Cell& goal) {
    if (goal.id == 2) return Score(from.id == 1 || from.id == 3 ? 100.0 : 0.0);
    return Score(from.id == 1 ? -1.0 : 0.0);
  };
  SearchContext<Cell, Score> context;
  const auto result = AStar::SearchMultiGoal(graph, context, Cell{0}, goals,
                                             heuristic);
  EXPECT_EQ(result.goal_vertex_id, 3);
  EXPECT_EQ(result.total_cost.value, 2.0);
}

TEST(BadHeuristicValueTest, ANumberForACostOfAClassTypeIsNotChecked) {
  Graph<Cell, Score> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Score(1.0));
  graph.AddEdge(Cell{1}, Cell{2}, Score(1.0));
  for (double value : {-1.0, kNaN, kInfinity, 1e300}) {
    std::vector<Cell> path;
    EXPECT_NO_THROW(path = AStar::Search(
                        graph, Cell{0}, Cell{2},
                        [value](const Cell& from, const Cell&) {
                          return from.id == 1 ? value : 0.0;
                        }))
        << value;
    EXPECT_EQ(Ids(path), (std::vector<int64_t>{0, 1, 2})) << value;
  }
}

TEST(BadHeuristicValueTest, ACostThatIsAssignedTheValueAndNotMadeFromIt) {
  Graph<Cell, AssignedOnly> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Assigned(1.0));
  graph.AddEdge(Cell{1}, Cell{2}, Assigned(1.0));
  graph.AddEdge(Cell{0}, Cell{2}, Assigned(5.0));
  SearchContext<Cell, AssignedOnly> context;
  const auto path =
      AStar::Search(graph, context, Cell{0}, Cell{2},
                    [](const Cell& from, const Cell&) {
                      return from.id == 1 ? 1.0 : 0.0;
                    });
  EXPECT_EQ(Ids(path), (std::vector<int64_t>{0, 1, 2}));
  EXPECT_EQ(context.GetSearchInfo(1).GetHCost().value, 1.0);
}

// Release 3.x assigned what the heuristic returns to a cost. A class that
// can also be made from the value is assigned it all the same.
TEST(BadHeuristicValueTest, ACostOfAClassTypeIsAssignedAValueOfAnotherType) {
  Graph<Cell, Milli> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Milli(400));
  graph.AddEdge(Cell{1}, Cell{2}, Milli(600));
  SearchContext<Cell, Milli> context;
  const auto path = AStar::Search(graph, context, Cell{0}, Cell{2},
                                  [](const Cell& from, const Cell&) {
                                    return from.id == 0   ? 1.0
                                           : from.id == 1 ? 0.6
                                                          : 0.0;
                                  });
  EXPECT_EQ(Ids(path), (std::vector<int64_t>{0, 1, 2}));
  // 0.6 units, not the cost made from 0.6, which is 0
  EXPECT_EQ(context.GetSearchInfo(1).GetHCost().thousandths, 600);
  EXPECT_EQ(context.GetSearchInfo(0).GetHCost().thousandths, 1000);
}

TEST(BadHeuristicValueTest, AValueOfATypeDerivedFromTheCostIsAssigned) {
  Graph<Cell, Mark> graph;
  Mark one;
  one.value = 1;
  graph.AddEdge(Cell{0}, Cell{1}, one);
  graph.AddEdge(Cell{1}, Cell{2}, one);
  SearchContext<Cell, Mark> context;
  const auto path = AStar::Search(graph, context, Cell{0}, Cell{2},
                                  [](const Cell& from, const Cell&) {
                                    Marked estimate;
                                    estimate.value = from.id == 2 ? 0 : 1;
                                    return estimate;
                                  });
  EXPECT_EQ(Ids(path), (std::vector<int64_t>{0, 1, 2}));
  EXPECT_TRUE(context.GetSearchInfo(1).GetHCost().assigned_a_marked);
  EXPECT_EQ(context.GetSearchInfo(1).GetHCost().value, 1);
}

TEST(BadHeuristicValueTest, AClassThatNumericLimitsDescribesIsCheckedAsACost) {
  EXPECT_TRUE(std::numeric_limits<Fixed>::is_specialized);
  EXPECT_FALSE(cost_checks::IsCheckedNumber<Fixed>::value);
  const Graph<Cell, double> graph = Line<double>();
  SearchContext<Cell, double> context;
  EXPECT_EQ(Ids(AStar::Search(graph, context, Cell{0}, Cell{3},
                              [](const Cell& from, const Cell&) {
                                return Fixed{from.id == 2 ? 128 : 0};
                              })),
            (std::vector<int64_t>{0, 1, 2, 3}));
  EXPECT_EQ(context.GetSearchInfo(2).GetHCost(), 0.5);
  EXPECT_THROW(AStar::Search(graph, context, Cell{0}, Cell{3},
                             [](const Cell& from, const Cell&) {
                               return Fixed{from.id == 2 ? -256 : 0};
                             }),
               InvalidArgumentError);
}

// The estimate towards several goals is the smallest of several, kept in a
// variable. It is returned by a copy.
TEST(BadHeuristicValueTest, ACostWithADeletedMoveConstructorIsEstimated) {
  Graph<Cell, CopiedOnly> graph;
  graph.AddEdge(Cell{0}, Cell{1}, CopiedOnly(1));
  graph.AddEdge(Cell{1}, Cell{2}, CopiedOnly(1));
  graph.AddEdge(Cell{1}, Cell{3}, CopiedOnly(5));
  SearchContext<Cell, CopiedOnly> context;
  const auto heuristic = [](const Cell& from, const Cell& goal) {
    return CopiedOnly(from.id == goal.id ? 0 : 1);
  };
  EXPECT_EQ(Ids(AStar::Search(graph, context, Cell{0}, Cell{2}, heuristic)),
            (std::vector<int64_t>{0, 1, 2}));
  const auto result = AStar::SearchMultiGoal(
      graph, context, Cell{0}, std::vector<Cell>{Cell{3}, Cell{2}}, heuristic);
  EXPECT_TRUE(result.found);
  EXPECT_EQ(Ids(result.path), (std::vector<int64_t>{0, 1, 2}));

  // a value of another type, which the cost is assigned
  const auto in_longs = [](const Cell& from, const Cell& goal) {
    return from.id == goal.id ? 0L : 1L;
  };
  EXPECT_EQ(Ids(AStar::Search(graph, context, Cell{0}, Cell{2}, in_longs)),
            (std::vector<int64_t>{0, 1, 2}));
  EXPECT_EQ(context.GetSearchInfo(1).GetHCost().value, 1);
}

// A cost of a class type that counts its copies: the check of a heuristic
// value adds none to a search.
struct Counted {
  static int copies;
  int value;
  explicit Counted(int v = 0) : value(v) {}
  Counted(const Counted& other) : value(other.value) { ++copies; }
  Counted& operator=(const Counted& other) {
    value = other.value;
    ++copies;
    return *this;
  }
  Counted operator+(const Counted& other) const {
    return Counted(value + other.value);
  }
  bool operator<(const Counted& other) const { return value < other.value; }
};
int Counted::copies = 0;

// A cost that counts the copies made of it, and can be moved without one
// where `Movable` is true. Where it is false the cost has a copy
// constructor only, which a move then calls.
template <bool Movable>
struct CountedWhenCopied {
  static int copies;
  int value;
  explicit CountedWhenCopied(int v = 0) : value(v) {}
  CountedWhenCopied(const CountedWhenCopied& other) : value(other.value) {
    ++copies;
  }
  template <bool CanMove = Movable,
            typename = typename std::enable_if<CanMove>::type>
  CountedWhenCopied(CountedWhenCopied&& other) noexcept
      : value(other.value) {}
  CountedWhenCopied& operator=(const CountedWhenCopied&) = default;
  CountedWhenCopied& operator=(int v) {
    value = v;
    return *this;
  }
  CountedWhenCopied operator+(const CountedWhenCopied& other) const {
    return CountedWhenCopied(value + other.value);
  }
  bool operator<(const CountedWhenCopied& other) const {
    return value < other.value;
  }
};
template <bool Movable>
int CountedWhenCopied<Movable>::copies = 0;

}  // namespace

namespace xmotion {
template <>
struct CostTraits<Counted> {
  static Counted infinity() { return Counted(1000000); }
};
template <bool Movable>
struct CostTraits<CountedWhenCopied<Movable>> {
  static CountedWhenCopied<Movable> infinity() {
    return CountedWhenCopied<Movable>(1000000);
  }
};
}  // namespace xmotion

namespace {

// What a strategy does with the value of the heuristic, written out: the
// library must copy a cost of a class type no more often than this.
TEST(BadHeuristicValueTest, AValueOfAClassTypeIsNotCopiedOnItsWay) {
  using Strategy =
      AStarStrategy<Cell, Counted, DefaultIndexer<Cell>,
                    Counted (*)(const Cell&, const Cell&)>;
  Graph<Cell, Counted> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Counted(1));
  SearchContext<Cell, Counted> context;
  const Strategy strategy(
      +[](const Cell&, const Cell&) { return Counted(2); });

  auto& start = context.GetSearchInfo(0);
  Counted::copies = 0;
  strategy.InitializeVertex(start, graph.FindVertex(0), graph.FindVertex(1),
                            context);
  const int copies_of_the_library = Counted::copies;

  // The same steps with the heuristic called in place
  auto& other = context.GetSearchInfo(1);
  Counted::copies = 0;
  {
    const Counted h_cost = Counted(2);
    other.SetGCost(Counted{});
    const Counted f_cost = Counted{} + h_cost;
    other.SetHCost(h_cost);
    other.SetFCost(f_cost);
  }
  EXPECT_EQ(copies_of_the_library, Counted::copies);
}

// The estimate towards several goals is the smallest of several, held in a
// variable, and so is a cost that is assigned a heuristic value of another
// type. The cost is made where the caller wants it, so it leaves the
// variable without a copy and without a move: a search towards a list of
// one goal, and one with a heuristic of another type, make as many copies as
// a search towards that goal. The cost with a copy constructor only would
// count a move as a copy.
template <typename Cost>
void ExpectNoCopyOutOfAVariable() {
  Graph<Cell, Cost> graph;
  graph.AddEdge(Cell{0}, Cell{1}, Cost(1));
  graph.AddEdge(Cell{1}, Cell{2}, Cost(1));
  graph.AddEdge(Cell{0}, Cell{2}, Cost(5));
  const auto heuristic = [](const Cell& from, const Cell& goal) {
    return Cost(from.id == goal.id ? 0 : 1);
  };
  SearchContext<Cell, Cost> context;

  Cost::copies = 0;
  const auto to_one = AStar::SearchWithResult(graph, context, Cell{0}, Cell{2},
                                              heuristic);
  const int copies_to_one_goal = Cost::copies;
  Cost::copies = 0;
  const auto to_a_list = AStar::SearchMultiGoal(
      graph, context, Cell{0}, std::vector<Cell>{Cell{2}}, heuristic);
  const int copies_to_a_list = Cost::copies;

  ASSERT_TRUE(to_one.found);
  ASSERT_TRUE(to_a_list.found);
  EXPECT_EQ(to_a_list.total_cost.value, to_one.total_cost.value);
  EXPECT_EQ(copies_to_a_list, copies_to_one_goal);

  Cost::copies = 0;
  const auto assigned = AStar::SearchWithResult(
      graph, context, Cell{0}, Cell{2},
      [](const Cell& from, const Cell& goal) {
        return from.id == goal.id ? 0 : 1;
      });
  EXPECT_TRUE(assigned.found);
  EXPECT_EQ(assigned.total_cost.value, to_one.total_cost.value);
  EXPECT_EQ(Cost::copies, copies_to_one_goal);
}

TEST(BadHeuristicValueTest, ACostHeldInAVariableLeavesItWithoutACopy) {
  ExpectNoCopyOutOfAVariable<CountedWhenCopied<true>>();
}

// What the library's own return of a variable looks like, to learn whether
// this build makes a returned variable where the caller wants it. A compiler
// may do so and need not.
CountedWhenCopied<false> ReturnedFromAVariable() {
  CountedWhenCopied<false> cost;
  cost = 1;
  return cost;
}

TEST(BadHeuristicValueTest, ACostHeldInAVariableLeavesItWithoutAMove) {
  using Cost = CountedWhenCopied<false>;
  Cost::copies = 0;
  const Cost made = ReturnedFromAVariable();
  if (Cost::copies != 0) {
    // Without that, each return of a variable is a move, which this cost
    // counts, and the library cannot avoid it
    GTEST_SKIP() << "this build copies a returned variable (value "
                 << made.value << ")";
  }
  ExpectNoCopyOutOfAVariable<Cost>();
}

}  // namespace

namespace {
// Not of the cost type, and turned into it when it is assigned
struct ConvertedEstimate {
  double value;
  operator double() const { return value; }
};
}  // namespace

TEST(ConvertedEstimateTest, TheErrorNamesTheVertexAndTheGoal) {
  Graph<Cell, double> graph;
  graph.AddEdge(Cell{0}, Cell{17}, 1.0);
  graph.AddEdge(Cell{17}, Cell{23}, 1.0);
  const auto heuristic = [](const Cell& from, const Cell&) {
    return ConvertedEstimate{from.id == 17 ? -1.0 : 0.0};
  };
  try {
    AStar::Search(graph, Cell{0}, Cell{23}, heuristic);
    FAIL() << "expected InvalidArgumentError";
  } catch (const InvalidArgumentError& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("from vertex 17 to the goal vertex 23"),
              std::string::npos)
        << what;
  }
}

// ADR 0023: each shorter path to a vertex asks for its estimate again
TEST(EstimateTest, AVertexIsEstimatedForEachShorterPathToIt) {
  Graph<Cell, double> graph;
  graph.AddEdge(Cell{1}, Cell{2}, 10.0);
  graph.AddEdge(Cell{1}, Cell{3}, 1.0);
  graph.AddEdge(Cell{3}, Cell{2}, 1.0);
  graph.AddEdge(Cell{2}, Cell{4}, 1.0);
  int estimates_of_2 = 0;
  const auto heuristic = [&estimates_of_2](const Cell& from, const Cell&) {
    if (from.id == 2) ++estimates_of_2;
    return 0.0;
  };
  EXPECT_EQ(Ids(AStar::Search(graph, Cell{1}, Cell{4}, heuristic)),
            (std::vector<int64_t>{1, 3, 2, 4}));
  EXPECT_EQ(estimates_of_2, 2);
}

// A way that costs as much as the one the search has is no shorter one
TEST(EstimateTest, AVertexIsNotEstimatedAgainForAWayOfEqualCost) {
  Graph<Cell, double> graph;
  graph.AddEdge(Cell{1}, Cell{2}, 1.0);
  graph.AddEdge(Cell{1}, Cell{3}, 1.0);
  graph.AddEdge(Cell{2}, Cell{4}, 1.0);
  graph.AddEdge(Cell{3}, Cell{4}, 1.0);
  graph.AddEdge(Cell{4}, Cell{5}, 1.0);
  int estimates = 0;
  const auto heuristic = [&estimates](const Cell&, const Cell&) {
    ++estimates;
    return 0.0;
  };
  EXPECT_EQ(AStar::Search(graph, Cell{1}, Cell{5}, heuristic).size(), 4u);
  EXPECT_EQ(estimates, 5);
}
