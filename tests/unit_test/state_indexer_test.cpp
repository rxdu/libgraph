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
#include <cstdint>
#include <cstdint>
#include <limits>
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
  // an argument of another integer type than the state's
  EXPECT_EQ(DefaultIndexer<int64_t>()(5), 5);
  EXPECT_EQ(DefaultIndexer<int>()(int64_t{6}), 6);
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

template <typename T>
struct NarrowId {
  T id;
};
template <typename T>
struct NarrowIdUnderscore {
  T id_;
};
template <typename T>
struct NarrowGetId {
  T value;
  T GetId() const { return value; }
};

// The largest value of an unsigned type is an id of its own, not -1
template <typename T>
void ExpectTheLargestIsKept() {
  const T largest = (std::numeric_limits<T>::max)();
  const int64_t wanted = static_cast<int64_t>(largest);
  EXPECT_GT(wanted, 0);
  EXPECT_EQ(DefaultIndexer<T>()(largest), wanted);
  EXPECT_EQ(DefaultIndexer<NarrowId<T>>()(NarrowId<T>{largest}), wanted);
  EXPECT_EQ(DefaultIndexer<NarrowIdUnderscore<T>>()(
                NarrowIdUnderscore<T>{largest}),
            wanted);
  EXPECT_EQ(DefaultIndexer<NarrowGetId<T>>()(NarrowGetId<T>{largest}), wanted);
}

TEST(DefaultIndexerTest, AnUnsignedIdOfFewerBitsKeepsItsValue) {
  ExpectTheLargestIsKept<uint8_t>();
  ExpectTheLargestIsKept<uint16_t>();
  ExpectTheLargestIsKept<uint32_t>();
}

namespace {
// Each has an id_ as well, with another value: where `id` is passed over,
// the indexer reads that one
struct BitFieldId {
  unsigned id : 20;
  unsigned layer : 12;
  int64_t id_;
};
struct ReferenceId {
  const int64_t& id;
  int64_t id_;
};
template <typename T>
struct AnyId {
  T id;
  int64_t id_;
};
struct BitFieldIdUnderscore {
  unsigned id_ : 20;
  unsigned layer : 12;
};
struct ReferenceIdUnderscore {
  const int64_t& id_;
};
enum class RoomNumber { kHall = 7 };
}  // namespace

// Each is a data member of every object that converts to an int64_t
TEST(DefaultIndexerTest, AMemberOfAnyKindThatConvertsIsAnId) {
  const int64_t seven = 7;
  EXPECT_EQ(DefaultIndexer<BitFieldId>()(BitFieldId{7u, 1u, 1}), 7);
  EXPECT_EQ(DefaultIndexer<ReferenceId>()(ReferenceId{seven, 1}), 7);
  EXPECT_EQ(DefaultIndexer<AnyId<double>>()(AnyId<double>{7.0, 1}), 7);
  EXPECT_EQ(DefaultIndexer<AnyId<RoomNumber>>()(
                AnyId<RoomNumber>{RoomNumber::kHall, 1}),
            7);
  const AnyId<int64_t> with_id{7, 1};
  EXPECT_EQ(DefaultIndexer<const AnyId<int64_t>*>()(&with_id), 7);
}

// If one of these were passed over, this file would not compile
TEST(DefaultIndexerTest, AMemberOfAnyKindNamedWithAnUnderscoreIsAnId) {
  const int64_t seven = 7;
  EXPECT_EQ(DefaultIndexer<BitFieldIdUnderscore>()(
                BitFieldIdUnderscore{7u, 1u}),
            7);
  EXPECT_EQ(DefaultIndexer<ReferenceIdUnderscore>()(
                ReferenceIdUnderscore{seven}),
            7);
  EXPECT_EQ(DefaultIndexer<NarrowIdUnderscore<double>>()(
                NarrowIdUnderscore<double>{7.0}),
            7);
  EXPECT_EQ(DefaultIndexer<NarrowIdUnderscore<RoomNumber>>()(
                NarrowIdUnderscore<RoomNumber>{RoomNumber::kHall}),
            7);
  const NarrowIdUnderscore<int64_t> with_id_{7};
  EXPECT_EQ(DefaultIndexer<const NarrowIdUnderscore<int64_t>*>()(&with_id_), 7);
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

namespace {

// States that have something named `id` which is not a number an indexer
// can read, beside a member `id_` that is. DefaultIndexer reads `id_`.

// The usual accessor of a private-by-convention member
struct StateWithAnAccessorNamedId {
  int64_t id_;
  int64_t id() const { return id_; }
};

// A member `id` the indexer may not read
class StateWithAPrivateId {
 public:
  explicit StateWithAPrivateId(int64_t value) : id_(value) {}
  int64_t id_;

 private:
  int64_t id = 0;
};

// A type named `id`
struct StateWithATypeNamedId {
  typedef int id;
  int64_t id_;
};

// A class that cannot be derived from
struct FinalState final {
  int64_t id;
};

template <typename State>
std::vector<int64_t> SortedVertexIds(const Graph<State>& graph) {
  std::vector<int64_t> ids;
  for (auto it = graph.vertex_begin(); it != graph.vertex_end(); ++it) {
    ids.push_back(it->vertex_id);
  }
  std::sort(ids.begin(), ids.end());
  return ids;
}

}  // namespace

TEST(DefaultIndexerTest, AnAccessorNamedIdIsNotTakenForTheMemberId) {
  Graph<StateWithAnAccessorNamedId> graph;
  graph.AddVertex(StateWithAnAccessorNamedId{4});
  graph.AddVertex(StateWithAnAccessorNamedId{5});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, APrivateMemberNamedIdIsPassedOver) {
  Graph<StateWithAPrivateId> graph;
  graph.AddVertex(StateWithAPrivateId(4));
  graph.AddVertex(StateWithAPrivateId(5));
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, ATypeNamedIdIsPassedOver) {
  Graph<StateWithATypeNamedId> graph;
  graph.AddVertex(StateWithATypeNamedId{4});
  graph.AddVertex(StateWithATypeNamedId{5});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, AFinalClassWithAMemberId) {
  Graph<FinalState> graph;
  graph.AddVertex(FinalState{4});
  graph.AddVertex(FinalState{5});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

namespace {

// Indexers of shapes a caller may write. A graph takes each of them.
union UnionIndexer {
  int unused;
  int64_t operator()(const ScaledState& state) const { return state.value; }
};

struct FinalIndexer final {
  int64_t operator()(const ScaledState& state) const { return state.value; }
};

class IndexerWithAPrivateConstructor {
 public:
  int64_t operator()(const ScaledState& state) const { return state.value; }

 private:
  IndexerWithAPrivateConstructor() = default;
  friend class xmotion::Graph<ScaledState, double,
                              IndexerWithAPrivateConstructor>;
  friend struct xmotion::Vertex<ScaledState, double,
                                IndexerWithAPrivateConstructor>;
};

template <typename Indexer>
std::size_t VerticesOfATwoVertexGraph() {
  Graph<ScaledState, double, Indexer> graph;
  graph.AddEdge(ScaledState{1}, ScaledState{2}, 1.0);
  return graph.GetVertexCount();
}

}  // namespace

TEST(StateIndexerTest, AUnionAFinalClassAndAPrivateConstructorAreIndexers) {
  EXPECT_EQ(VerticesOfATwoVertexGraph<UnionIndexer>(), 2u);
  EXPECT_EQ(VerticesOfATwoVertexGraph<FinalIndexer>(), 2u);
  EXPECT_EQ(VerticesOfATwoVertexGraph<IndexerWithAPrivateConstructor>(), 2u);
}

namespace {

// States that let DefaultIndexer, and nothing else, read their id

class StateWithAPrivateIdAndAFriend {
 public:
  explicit StateWithAPrivateIdAndAFriend(int64_t value) : id_(value) {}

 private:
  int64_t id_;
  friend struct xmotion::DefaultIndexer<StateWithAPrivateIdAndAFriend>;
};

class StateWithAProtectedIdAndAFriend {
 public:
  explicit StateWithAProtectedIdAndAFriend(int64_t value) : id(value) {}

 protected:
  int64_t id;
  friend struct xmotion::DefaultIndexer<StateWithAProtectedIdAndAFriend>;
};

class StateHeldByPointerWithAFriend {
 public:
  explicit StateHeldByPointerWithAFriend(int64_t value) : id_(value) {}

 private:
  int64_t id_;
  friend struct xmotion::DefaultIndexer<StateHeldByPointerWithAFriend*>;
};

// GetId() counts where it is public, also for an indexer that is a friend
class StateWithAPrivateGetIdAndAFriend {
 public:
  explicit StateWithAPrivateGetIdAndAFriend(int64_t value) : id(value) {}

 private:
  int64_t id;
  int64_t GetId() const { return 100 + id; }
  friend struct xmotion::DefaultIndexer<StateWithAPrivateGetIdAndAFriend>;
};

#if defined(__GNUC__) && !defined(__clang__)
// The trait that looks for GetId() is a friend as well, and finds it. Clang 18
// does not compile a file that uses such a state and another class with a
// GetId(), with release 3.7.0 as well.
class StateWithAPrivateGetIdOpenToTheTrait {
 public:
  explicit StateWithAPrivateGetIdOpenToTheTrait(int64_t value)
      : id(value) {}

 private:
  int64_t id;
  int64_t GetId() const { return 100 + id; }
  friend struct xmotion::has_memfunc_GetId<StateWithAPrivateGetIdOpenToTheTrait>;
  friend struct xmotion::DefaultIndexer<StateWithAPrivateGetIdOpenToTheTrait>;
};
#endif

// GetId() returns a value that does not compare with a bool
enum class Kind { kFirst = 77 };
struct StateWithAnEnumeratedGetId {
  int64_t id;
  Kind GetId() const { return Kind::kFirst; }
};

// GetId() cannot be called on a temporary
struct StateWithAGetIdForLvalues {
  int64_t id;
  int64_t GetId() & { return 77; }
};

// The program says in a specialization of the trait that GetId() is not an id
template <typename T>
struct StateWithAClosedGetId {
  T id;
  T GetId() const { return 100 + id; }
};

// GetId() cannot be called on a const state
struct StateWithAGetIdThatIsNotConst {
  int64_t id;
  int64_t GetId() { return 100 + id; }
};

// An id of a class type whose conversion to a number is not const
struct IdThatConvertsWhenNotConst {
  int64_t value;
  operator int64_t() { return value; }
};

struct StateWithAnIdThatConvertsWhenNotConst {
  IdThatConvertsWhenNotConst id;
};

// Something named `id` that every object of the type shares, beside a
// member `id_` of each object. The shared one cannot tell two states apart.
struct StateWithAnEnumeratorNamedId {
  enum { id = 5 };
  int64_t id_;
};

struct StateWithAStaticMemberNamedId {
  static int64_t id;
  int64_t id_;
};
int64_t StateWithAStaticMemberNamedId::id = 99;

}  // namespace

namespace xmotion {
template <typename T>
struct has_memfunc_GetId<StateWithAClosedGetId<T>, void> : std::false_type {};
}  // namespace xmotion

TEST(DefaultIndexerTest, APrivateIdIsReadWhereTheStateMakesTheIndexerAFriend) {
  Graph<StateWithAPrivateIdAndAFriend> graph;
  graph.AddVertex(StateWithAPrivateIdAndAFriend(4));
  graph.AddVertex(StateWithAPrivateIdAndAFriend(5));
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, AProtectedIdIsReadWhereTheStateMakesTheIndexerAFriend) {
  Graph<StateWithAProtectedIdAndAFriend> graph;
  graph.AddVertex(StateWithAProtectedIdAndAFriend(4));
  graph.AddVertex(StateWithAProtectedIdAndAFriend(5));
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, APrivateGetIdIsPassedOverByAFriendIndexer) {
  Graph<StateWithAPrivateGetIdAndAFriend> graph;
  graph.AddVertex(StateWithAPrivateGetIdAndAFriend(4));
  graph.AddVertex(StateWithAPrivateGetIdAndAFriend(5));
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

#if defined(__GNUC__) && !defined(__clang__)
TEST(DefaultIndexerTest, APrivateGetIdIsReadWhereTheTraitIsAFriendToo) {
  Graph<StateWithAPrivateGetIdOpenToTheTrait> graph;
  graph.AddVertex(StateWithAPrivateGetIdOpenToTheTrait(4));
  graph.AddVertex(StateWithAPrivateGetIdOpenToTheTrait(5));
#if __GNUC__ < 12
  // GCC 11 does not give the trait the access of a friend here
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
#else
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{104, 105}));
#endif
}
#endif

int OverloadFor(std::true_type) { return 1; }
int OverloadFor(std::false_type) { return 0; }

TEST(DefaultIndexerTest, TheTraitIsUsedAsAnIntegralConstant) {
  EXPECT_EQ(OverloadFor(has_memfunc_GetId<StateWithAllThree>()), 1);
  EXPECT_EQ(OverloadFor(has_memfunc_GetId<StateWithIdAndId_>()), 0);
  EXPECT_TRUE(has_memfunc_GetId<StateWithAllThree>());
  const bool& by_reference = has_memfunc_GetId<StateWithIdAndId_>::value;
  EXPECT_FALSE(by_reference);
  static_assert(std::is_base_of<std::true_type,
                                has_memfunc_GetId<StateWithAllThree, void>>::value,
                "the trait is not derived from std::true_type");
}

TEST(DefaultIndexerTest, AProgramSpecializesTheTraitForItsOwnTemplate) {
  Graph<StateWithAClosedGetId<int64_t>> graph;
  graph.AddVertex(StateWithAClosedGetId<int64_t>{4});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4}));
}

TEST(DefaultIndexerTest, AGetIdThatDoesNotCountIsPassedOver) {
  Graph<StateWithAnEnumeratedGetId> of_enum;
  of_enum.AddVertex(StateWithAnEnumeratedGetId{4});
  EXPECT_EQ(SortedVertexIds(of_enum), (std::vector<int64_t>{4}));

  Graph<StateWithAGetIdForLvalues> of_lvalue;
  of_lvalue.AddVertex(StateWithAGetIdForLvalues{4});
  EXPECT_EQ(SortedVertexIds(of_lvalue), (std::vector<int64_t>{4}));
}

TEST(DefaultIndexerTest, AGetIdThatIsNotConstIsPassedOverForAConstState) {
  StateWithAGetIdThatIsNotConst state{4};
  Graph<const StateWithAGetIdThatIsNotConst*> graph_of_const;
  graph_of_const.AddVertex(&state);
  EXPECT_EQ(SortedVertexIds(graph_of_const), (std::vector<int64_t>{4}));

  Graph<StateWithAGetIdThatIsNotConst*> graph;
  graph.AddVertex(&state);
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{104}));
}

TEST(DefaultIndexerTest, APrivateIdBehindAPointerIsReadByAFriendIndexer) {
  StateHeldByPointerWithAFriend first(4);
  StateHeldByPointerWithAFriend second(5);
  Graph<StateHeldByPointerWithAFriend*> graph;
  graph.AddVertex(&first);
  graph.AddVertex(&second);
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, AnIdWhoseConversionIsNotConstIsRead) {
  Graph<StateWithAnIdThatConvertsWhenNotConst> graph;
  graph.AddVertex(StateWithAnIdThatConvertsWhenNotConst{{4}});
  graph.AddVertex(StateWithAnIdThatConvertsWhenNotConst{{5}});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, AnEnumeratorNamedIdIsPassedOver) {
  Graph<StateWithAnEnumeratorNamedId> graph;
  graph.AddVertex(StateWithAnEnumeratorNamedId{4});
  graph.AddVertex(StateWithAnEnumeratorNamedId{5});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

TEST(DefaultIndexerTest, AStaticMemberNamedIdIsPassedOver) {
  Graph<StateWithAStaticMemberNamedId> graph;
  graph.AddVertex(StateWithAStaticMemberNamedId{4});
  graph.AddVertex(StateWithAStaticMemberNamedId{5});
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

namespace {

struct Waypoint {
  int64_t id;
};

// A state that adds to std::shared_ptr by deriving from it
struct WaypointHandle : std::shared_ptr<Waypoint> {
  WaypointHandle() = default;
  explicit WaypointHandle(int64_t id)
      : std::shared_ptr<Waypoint>(std::make_shared<Waypoint>(Waypoint{id})) {}
};

}  // namespace

TEST(DefaultIndexerTest, AStateDerivedFromASharedPtrIsReadThroughThePointer) {
  EXPECT_EQ(DefaultIndexer<WaypointHandle>()(WaypointHandle(4)), 4);

  Graph<WaypointHandle> graph;
  graph.AddVertex(WaypointHandle(4));
  graph.AddVertex(WaypointHandle(5));
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{4, 5}));
}

// The call operator for a std::shared_ptr takes the type pointed to as its
// template argument, for a caller who names it
TEST(DefaultIndexerTest, TheCallForASharedPtrTakesThePointeeAsItsArgument) {
  const std::shared_ptr<Waypoint> waypoint = std::make_shared<Waypoint>();
  waypoint->id = 6;
  const DefaultIndexer<std::shared_ptr<Waypoint>> indexer;
  EXPECT_EQ(indexer.operator()<Waypoint>(waypoint), 6);
  EXPECT_EQ(indexer(waypoint), 6);
}

// An argument without a type of its own is a State. Read as a
// std::shared_ptr it would be a null pointer.
TEST(DefaultIndexerTest, AnEmptyBraceIsADefaultState) {
  struct Cell {
    int64_t id = 9;
  };
  EXPECT_EQ(DefaultIndexer<Cell>()({}), 9);
}

// An id uses all the bits of an int64_t. One that was cut to 32 bits would
// make one vertex of two states, without an error.
namespace {
struct WideId {
  int64_t id;
};

struct WideIdUnderscore {
  int64_t id_;
};

struct WideGetId {
  int64_t key;
  int64_t GetId() const { return key; }
};

template <typename State>
void ExpectWideIdsKeptApart() {
  const int64_t wide = (int64_t{1} << 32) + 1;
  for (const int64_t id : {wide, -wide, (std::numeric_limits<int64_t>::max)(),
                           (std::numeric_limits<int64_t>::min)()}) {
    EXPECT_EQ(DefaultIndexer<State>()(State{id}), id);
  }

  // 1 and wide have the same lower 32 bits
  Graph<State> graph;
  graph.AddEdge(State{1}, State{2}, 1.0);
  graph.AddEdge(State{2}, State{wide}, 1.0);
  EXPECT_EQ(SortedVertexIds(graph), (std::vector<int64_t>{1, 2, wide}));
  EXPECT_EQ(Dijkstra::Search(graph, State{1}, State{wide}).size(), 3u);
}
}  // namespace

TEST(DefaultIndexerTest, AnIdUsesAllTheBitsOfAnInt64) {
  ExpectWideIdsKeptApart<int64_t>();
  ExpectWideIdsKeptApart<WideId>();
  ExpectWideIdsKeptApart<WideIdUnderscore>();
  ExpectWideIdsKeptApart<WideGetId>();
}

TEST(DefaultIndexerTest, ASharedPtrIsReadByGetIdBeforeId) {
  struct Both {
    int64_t id;
    int64_t GetId() const { return 100 + id; }
  };
  const auto state = std::make_shared<Both>(Both{5});
  EXPECT_EQ(DefaultIndexer<std::shared_ptr<Both>>()(state), 105);
  EXPECT_EQ(DefaultIndexer<Both*>()(state.get()), 105);
  EXPECT_EQ(DefaultIndexer<Both>()(*state), 105);
}
