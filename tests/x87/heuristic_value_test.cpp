/*
 * heuristic_value_test.cpp
 *
 * Description: The check of a heuristic value where the compiler keeps a
 *   floating-point value in a wider format than its type, as x87 arithmetic
 *   does. There a value can lie inside the range of an integer cost type
 *   while it is tested and outside it when it is converted. The build gives
 *   this program -mfpmath=387 and the GNU dialect, in which GCC keeps the
 *   wider value across a call that it inlines.
 *
 *   The GNU dialect also makes the 128-bit integer types arithmetic, so the
 *   test of cost_checks::FitsType() for them is here.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cfloat>
#include <cmath>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <vector>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/impl/cost_checks.hpp"
#include "graph/search/astar.hpp"

#if defined(FLT_EVAL_METHOD) && FLT_EVAL_METHOD == 0
#error "Build this program so that a value is kept in a wider format than its type, for example with -mfpmath=387."
#endif

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

// Read through volatile objects, so that the compiler computes with them at
// run time and in its wider format.
volatile double g_two_to_31 = 2147483648.0;
volatile double g_tiny = 1.0 / 33554432.0;  // 2^-25

// For vertex 1: 2^31 - 2^-25. The difference needs 56 bits. The 64-bit
// format of x87 holds it, and it lies below 2^31 there; a double does not,
// and it rounds to 2^31, which an int cannot hold.
//
// A function object, so that the compiler can put the subtraction where
// the search asks for the value. A value that a call returns has gone
// through a register that holds a double.
struct JustBelowTwoTo31Type {
  double two_to_31;
  double tiny;
  double operator()(const Node& from, const Node&) const {
    return from.id == 1 ? two_to_31 - tiny : 0.0;
  }
};

TEST(HeuristicValueWideEvaluationTest, TheValueIsTestedAsItIsStored) {
  const JustBelowTwoTo31Type JustBelowTwoTo31{g_two_to_31, g_tiny};
  // What the difference is once it is a double
  volatile double stored = JustBelowTwoTo31(Node{1}, Node{2});
  ASSERT_EQ(stored, 2147483648.0);

  Graph<Node, int> graph;
  graph.AddEdge(Node{0}, Node{1}, 1);
  graph.AddEdge(Node{1}, Node{2}, 1);
  SearchContext<Node, int> context;
  EXPECT_THROW(
      AStar::Search(graph, context, Node{0}, Node{2}, JustBelowTwoTo31),
      InvalidArgumentError);

  // The same value fits a cost type of 32 value bits
  Graph<Node, unsigned> counts;
  counts.AddEdge(Node{0}, Node{1}, 1u);
  counts.AddEdge(Node{1}, Node{2}, 1u);
  SearchContext<Node, unsigned> count_context;
  EXPECT_EQ(AStar::Search(counts, count_context, Node{0}, Node{2},
                          JustBelowTwoTo31)
                .size(),
            3u);
  EXPECT_EQ(count_context.GetSearchInfo(1).GetHCost(), 2147483648u);
}

TEST(HeuristicValueWideEvaluationTest, AsStoredGivesTheValueOfTheType) {
  const double two_to_31 = g_two_to_31;
  const double tiny = g_tiny;
  EXPECT_EQ(cost_checks::AsStored(two_to_31 - tiny), 2147483648.0);
  EXPECT_FALSE(cost_checks::FitsType<int>(
      cost_checks::AsStored(two_to_31 - tiny)));
  EXPECT_EQ(cost_checks::AsStored(7), 7);
}

#if defined(__SIZEOF_INT128__)
__extension__ typedef unsigned __int128 Unsigned128;
__extension__ typedef __int128 Signed128;

// An unsigned type of 128 bits reaches past the largest float. FLT_MAX is
// 2^128 - 2^104: it fits a float, and the next whole number does not.
TEST(FitsTypeWideIntegerTest, AnIntegerPastTheLargestFloatDoesNotFit) {
  if (!std::is_arithmetic<Unsigned128>::value) {
    GTEST_SKIP() << "the 128-bit types are not arithmetic in this dialect";
  }
  using cost_checks::FitsType;
  const Unsigned128 largest_float = static_cast<Unsigned128>(FLT_MAX);
  const Unsigned128 largest = ~static_cast<Unsigned128>(0);

  EXPECT_TRUE(FitsType<float>(largest_float));
  EXPECT_FALSE(FitsType<float>(largest_float + 1));
  EXPECT_FALSE(FitsType<float>(largest));
  EXPECT_TRUE(FitsType<float>(static_cast<Unsigned128>(0)));

  // every value of the signed type, and of either in a double, fits
  const Signed128 largest_signed = static_cast<Signed128>(largest >> 1);
  EXPECT_TRUE(FitsType<float>(largest_signed));
  EXPECT_TRUE(FitsType<double>(largest));
  EXPECT_TRUE(FitsType<long double>(largest));

  // and the other way
  EXPECT_TRUE(FitsType<Unsigned128>(FLT_MAX));
  EXPECT_FALSE(FitsType<Signed128>(FLT_MAX));
  EXPECT_FALSE(FitsType<Unsigned128>(std::ldexp(1.0, 128)));
  EXPECT_TRUE(FitsType<Unsigned128>(std::nextafter(std::ldexp(1.0, 128), 0.0)));
  EXPECT_FALSE(FitsType<uint64_t>(largest));
  EXPECT_TRUE(FitsType<uint64_t>(static_cast<Unsigned128>(UINT64_MAX)));
  EXPECT_FALSE(FitsType<uint64_t>(static_cast<Unsigned128>(UINT64_MAX) + 1));
}
#endif

}  // namespace
