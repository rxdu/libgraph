/*
 * header_hygiene_test.cpp
 *
 * What the library's headers leave in a program beyond namespace xmotion.
 * A program may have its own void_t at global scope; the headers must not
 * declare one there, and must not leave their helper macros defined.
 * This file fails to compile if they do.
 */

// A program's own void_t, declared before any header of the library
template <class...>
struct program_make_void {
  typedef void type;
};
template <class... Ts>
using void_t = typename program_make_void<Ts...>::type;

#include "graph/attributes.hpp"
#include "graph/edge.hpp"
#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/impl/debug_checks.hpp"
#include "graph/impl/default_indexer.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/search/traversal_support.hpp"
#include "graph/tree.hpp"
#include "graph/vertex.hpp"

#ifdef GENERATE_HAS_MEM_VAR
#error "default_indexer.hpp leaves GENERATE_HAS_MEM_VAR defined"
#endif
#ifdef GENERATE_HAS_MEM_FUNC
#error "default_indexer.hpp leaves GENERATE_HAS_MEM_FUNC defined"
#endif

#include <cstdint>
#include <type_traits>

#include <gtest/gtest.h>

namespace {

struct WithGetId {
  int64_t GetId() const { return 4; }
};

// The program's void_t is still the program's, and the indexer still finds
// the member it looks for.
TEST(HeaderHygieneTest, AProgramKeepsItsOwnNamesAtGlobalScope) {
  static_assert(std::is_same<void_t<int, double>, void>::value,
                "the program's void_t is not void");
  const WithGetId state;
  EXPECT_EQ(xmotion::DefaultIndexer<WithGetId>()(state), 4);
}

}  // namespace
