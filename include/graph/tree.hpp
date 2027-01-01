/*
 * tree.hpp
 *
 * Created on: Dec 30, 2018 07:28
 * Description: Tree, a directed graph in which every vertex has at most one
 * parent and no edges form a cycle. The comment above the class says what
 * the class keeps true and which of Graph's functions it offers.
 *
 * Copyright (c) 2018-2021 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_TREE_HPP
#define XMOTION_GRAPH_TREE_HPP

#include <vector>
#include <tuple>
#include <utility>
#include <cstdint>
#include <type_traits>
#include <cstddef>

#include "graph/graph.hpp"

namespace xmotion {

/**
 * @brief A directed graph in which every vertex has at most one parent
 *
 * @section tree_invariants What the class keeps true
 *
 * Through every member function it offers:
 * - Each vertex has at most one parent
 * - No edges form a cycle
 * - The root vertex has no parent
 *
 * The class does not keep every vertex reachable from the root. To move a
 * subtree, a caller removes the edge above it with RemoveEdge() and adds
 * another with AddEdge(); between the two calls the subtree is detached.
 * RemoveVertex() detaches what was below the vertex in the same way. A tree
 * whose root is removed, by whichever function, has no root until AddRoot()
 * names one, or until it is empty and AddEdge() adds its first edge.
 * IsConnected() and IsValidTree() report whether every vertex is reachable
 * from the root.
 *
 * @section tree_and_graph Tree and Graph
 *
 * A Tree is built on a Graph and is not one: it converts to no Graph
 * reference or pointer that could change it. It offers the functions of
 * Graph that read, those that remove, and reserve(); they are listed
 * under "From Graph" below. Graph's functions that add a vertex alone are not offered,
 * since such a vertex would have no parent and no path from the root:
 * AddRoot() adds a root and AddEdge() every other vertex. AddEdge() also
 * sets the root in two cases: the first edge of an empty tree makes its
 * source the root, and an edge into the root moves the root to the top of
 * the branch the edge comes from.
 *
 * AsGraph() gives the tree as a graph that cannot be changed, which is what
 * a search takes: `Dijkstra::Search(tree.AsGraph(), context, start, goal)`.
 *
 * A vertex_iterator or a Vertex pointer reaches the edge lists of a vertex,
 * which are public members of Vertex. A change made there is not checked.
 *
 * @section tree_exception_safety Exception safety
 *
 * - AddRoot(): root added or tree unchanged
 * - AddEdge(): throws StructureViolationError and leaves the tree unchanged
 *   if the edge would break an invariant
 * - AddEdges(): the edges before the refused one stay
 * - RemoveSubtree(): subtree removed or tree unchanged
 *
 * @section thread_safety_tree Thread safety
 *
 * Several threads may read a tree that no thread changes. A change needs
 * external synchronization.
 */
template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
class Tree : private Graph<State, Transition, StateIndexer> {
 public:
  using GraphType = Graph<State, Transition, StateIndexer>;
  using Edge = typename GraphType::Edge;
  using Vertex = typename GraphType::Vertex;

  using vertex_iterator = typename GraphType::vertex_iterator;
  using const_vertex_iterator = typename GraphType::const_vertex_iterator;
  using edge_iterator = typename GraphType::edge_iterator;
  using const_edge_iterator = typename GraphType::const_edge_iterator;
  using vertex_range = typename GraphType::vertex_range;
  using const_vertex_range = typename GraphType::const_vertex_range;

  Tree() = default;
  Tree(const Tree&) = default;
  Tree& operator=(const Tree&) = default;

  /// The tree moved from is left empty, with no root. With an empty vertex
  /// map a root id that stayed set would find no vertex, so clearing the
  /// flag changes no answer; it keeps the two members in step.
  Tree(Tree&& other) noexcept
      : GraphType(std::move(other)),
        has_root_(other.has_root_),
        root_id_(other.root_id_) {
    other.has_root_ = false;
  }

  /// The two trees exchange their contents, as Graph's move assignment
  /// exchanges the vertices. Each is a tree afterwards.
  Tree& operator=(Tree&& other) noexcept {
    if (this != &other) swap(other);
    return *this;
  }

  /// The tree as a graph that cannot be changed. A search takes this.
  const GraphType& AsGraph() const noexcept { return *this; }

  /// Exchanges the vertices, the edges and the root of two trees
  void swap(Tree& other) noexcept {
    GraphType::swap(other);
    std::swap(has_root_, other.has_root_);
    std::swap(root_id_, other.root_id_);
  }

  /** @name From Graph
   *  The functions of Graph that a tree offers unchanged. Graph documents
   *  each. RemoveVertex() and RemoveEdge() remove one vertex or one edge;
   *  what was below it stays in the tree, detached, until AddEdge()
   *  attaches it again or, in a tree without a root, AddRoot() makes its
   *  top the root.
   */
  ///@{
  using GraphType::vertex_begin;
  using GraphType::vertex_end;
  using GraphType::vertex_cbegin;
  using GraphType::vertex_cend;
  using GraphType::vertices;
  using GraphType::FindVertex;
  using GraphType::HasVertex;
  using GraphType::GetVertex;
  using GraphType::GetVertexSafe;
  using GraphType::GetVertexDegree;
  using GraphType::GetInDegree;
  using GraphType::GetOutDegree;
  using GraphType::GetNeighbors;
  using GraphType::GetAllEdges;
  using GraphType::HasEdge;
  using GraphType::GetEdgeWeight;
  using GraphType::GetVertexCount;
  using GraphType::GetEdgeCount;
  using GraphType::empty;
  using GraphType::size;
  using GraphType::reserve;
  using GraphType::ValidateEdgeWeight;
  using GraphType::ValidateAllEdgeWeights;
  using GraphType::ValidateStructure;
  using GraphType::RemoveVertex;
  using GraphType::RemoveVertices;
  using GraphType::RemoveVertexWithResult;
  using GraphType::RemoveEdge;
  using GraphType::ClearAll;
  ///@}

  /** @name Tree Operations
   *  Add and remove vertices and edges.
   */
  ///@{
  /// Gives a tree that has no root one. That is an empty tree, and a tree
  /// whose root was removed. A state that names no vertex is added as a root
  /// without children. A state that names a vertex without a parent, which
  /// is the top of a detached branch, makes that vertex the root; its state
  /// is not stored again. Other branches stay detached until AddEdge()
  /// attaches them.
  /// @return the root, or vertex_end() if the tree has a root, or if the
  ///         state names a vertex that has a parent; the tree is then
  ///         unchanged
  vertex_iterator AddRoot(State state);

  /// This function returns the root vertex of the tree, or vertex_end() if
  /// the tree has none. A tree that is const gives a const iterator.
  vertex_iterator GetRootVertex() noexcept {
    auto& map = GraphType::vertex_map_;
    return vertex_iterator(has_root_ ? map.find(root_id_) : map.end());
  }
  const_vertex_iterator GetRootVertex() const noexcept {
    const auto& map = GraphType::vertex_map_;
    return const_vertex_iterator(has_root_ ? map.find(root_id_) : map.end());
  }

  /// Returns the parent of a vertex, or vertex_end() for a vertex that has
  /// none: the root, and the top of a detached branch.
  /// @throws ElementNotFoundError if the vertex is not in the tree
  /// @throws StructureViolationError if the vertex has more than one parent
  /// A const tree gives a vertex that cannot be changed.
  vertex_iterator GetParentVertex(int64_t state_id);
  const_vertex_iterator GetParentVertex(int64_t state_id) const;

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type* = nullptr>
  vertex_iterator GetParentVertex(State state) {
    return GetParentVertex(GraphType::GetStateIndex(state));
  }

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type* = nullptr>
  const_vertex_iterator GetParentVertex(State state) const {
    return GetParentVertex(GraphType::GetStateIndex(state));
  }

  /// Number of edges from the root to the vertex, counted on the way up over
  /// the first parent of each vertex. Returns -1 if the vertex is not in the
  /// tree, or if that way does not end at the root: the tree has no root, or
  /// the vertex is in a detached branch. After a change made in the edge
  /// lists of the vertices, which can give one a second parent, the way can
  /// also lead into a cycle or past the root.
  int32_t GetVertexDepth(int64_t state_id) const;

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type* = nullptr>
  int32_t GetVertexDepth(T state) const {
    return GetVertexDepth(GraphType::GetStateIndex(state));
  }

  /// This function is used to add an edge between the vertices associated with
  /// the given two states. Update the transition if edge already exists.
  /// The first edge of an empty tree makes sstate the root. An edge into the
  /// root moves the root to the top of sstate's branch, which is sstate
  /// when the edge adds it. No other edge changes the root.
  /// The time is that of Graph::AddEdge(). An edge into a vertex that the
  /// tree holds and that has no parent also takes one step for each vertex
  /// from sstate up to the top of its branch.
  /// @throws StructureViolationError if the edge would give dstate a second
  ///         parent or close a cycle. The tree is then unchanged.
  void AddEdge(State sstate, State dstate, Transition trans);

  /// Adds the edges one by one with AddEdge(). Stops at the first edge that
  /// AddEdge() refuses; the edges before it stay.
  /// @throws StructureViolationError as AddEdge() does
  void AddEdges(const std::vector<std::tuple<State, State, Transition>>& edges);

  /// Adds an edge between two vertices that are both in the tree already.
  /// @return false if either vertex is missing or AddEdge() refuses the edge
  bool AddEdgeWithResult(State from, State to, Transition trans);

  /// Same with AddEdgeWithResult()
  bool AddUndirectedEdgeWithResult(State from, State to, Transition trans) {
    return AddEdgeWithResult(from, to, trans);
  }

  /// Same with AddEdge()
  void AddUndirectedEdge(State sstate, State dstate, Transition trans) {
    InsertEdge(sstate, dstate, trans);
  }

  /// Removes the edge from sstate to dstate, as RemoveEdge() does: an
  /// edge of a tree has one direction. Returns the number of edges it
  /// removed, 0 or 1, as Graph::RemoveUndirectedEdge() returns a count.
  std::size_t RemoveUndirectedEdge(State sstate, State dstate) {
    return GraphType::RemoveEdge(sstate, dstate) ? 1 : 0;
  }

  /// This function removes a subtree including the specified vertex
  void RemoveSubtree(int64_t state_id);

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type* = nullptr>
  void RemoveSubtree(T state) {
    RemoveSubtree(GraphType::GetStateIndex(state));
  }
  ///@}

  /** @name Tree Validation and Query Methods */
  ///@{
  /// True if the root has no parent, every other vertex has exactly one, and
  /// a walk over the edges from the root meets every vertex once. A tree
  /// with a detached branch, or with vertices and no root, is not valid. An
  /// empty tree is valid and has no root: test GetRootVertex() before use.
  bool IsValidTree() const;

  /// The largest number of edges from the root to a vertex below it; 0 for
  /// a tree without a root. Returns -1 if a walk over the edges from the
  /// root meets a vertex twice, which only a change made in the edge lists
  /// of a vertex can cause. Allocates memory for each vertex below the root,
  /// so it can throw std::bad_alloc.
  int32_t GetTreeHeight() const;

  /// Get all leaf nodes (vertices with no outgoing edges)
  std::vector<const_vertex_iterator> GetLeafNodes() const;

  /// Get direct children of a vertex
  std::vector<const_vertex_iterator> GetChildren(int64_t vertex_id) const;

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  std::vector<const_vertex_iterator> GetChildren(T state) const {
    return GetChildren(GraphType::GetStateIndex(state));
  }

  /// Get the size of a subtree rooted at the given vertex
  size_t GetSubtreeSize(int64_t vertex_id) const;

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  size_t GetSubtreeSize(T state) const {
    return GetSubtreeSize(GraphType::GetStateIndex(state));
  }

  /// Check if all vertices are reachable from root. True for an empty tree,
  /// which has no root.
  bool IsConnected() const;
  ///@}

 protected:
  // The root is kept as a vertex id. An id stays right when the tree is
  // copied or moved and when the vertex map rehashes. When the root vertex
  // is removed the lookup finds no vertex, so the tree has no root; AddEdge()
  // then clears has_root_ before it adds vertices. Only AddRoot() and
  // AddEdge() add vertices. They, swap() and the copy and move operations
  // set these two members, and each keeps them in step with the vertices.
  bool has_root_{false};
  int64_t root_id_{0};

  /// AddEdge() for a function that holds the states and the cost as objects
  /// of its own. A state is moved from if the edge adds its vertex, and the
  /// cost is copied.
  void InsertEdge(State& sstate, State& dstate, Transition& trans);

  /// The height of the tree, or -1 if a walk over the edges from the root
  /// meets a vertex twice
  int32_t LevelsBelowRoot() const;

  /// Returns the parent of a vertex, or nullptr for a vertex that has none.
  /// Throws as GetParentVertex() does.
  const Vertex* ParentVertexPtr(int64_t state_id) const;

  /// Returns the root vertex, or nullptr if the tree has none
  const Vertex* RootVertexPtr() const {
    if (!has_root_) return nullptr;
    auto it = GraphType::vertex_map_.find(root_id_);
    return it == GraphType::vertex_map_.end() ? nullptr : it->second.get();
  }
};

template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
using Tree_t = Tree<State, Transition, StateIndexer>;
}  // namespace xmotion

#include "graph/impl/tree_impl.hpp"

#endif  // XMOTION_GRAPH_TREE_HPP
