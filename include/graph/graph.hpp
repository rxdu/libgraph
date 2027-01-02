/*
 * graph.hpp
 *
 * Created on: Dec 9, 2015
 * Description:
 *
 * Major Revisions:
 *  version 0.1 Dec 09, 2015
 *  version 1.0 Sep 03, 2018
 *
 * Copyright (c) 2015-2021 Ruixiang Du (rdu)
 */

/* Reference
 *
 * Iterator:
 * [1] https://stackoverflow.com/a/16527081/2200873
 * [2]
 * https://stackoverflow.com/questions/1443793/iterate-keys-in-a-c-map/35262398#35262398
 *
 * Erase–remove idiom:
 * [3] https://en.wikipedia.org/wiki/Erase%E2%80%93remove_idiom
 *
 */

#ifndef XMOTION_GRAPH_GRAPH_HPP
#define XMOTION_GRAPH_GRAPH_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>
#include <cmath> // For std::isnan, std::isinf
#include <iterator> // For iterator_traits
#include <utility> // For std::swap
#include <tuple>
#include <functional>

#include "graph/edge.hpp" // Independent Edge class
#include "graph/impl/cost_checks.hpp"
#include "graph/impl/default_indexer.hpp"
#include "graph/impl/storage_checks.hpp"
#include "graph/vertex.hpp" // Independent Vertex class
#include "graph/exceptions.hpp" // Enhanced error handling

namespace xmotion {
namespace graph_detail {
/// The vertices at the two ends of a vertex's edges, each list sorted by
/// address, for Graph::ValidateStructure()
template <typename Vertex>
struct Neighbours {
  std::vector<const Vertex*> sources;
  std::vector<const Vertex*> destinations;
};

/// How many times a sorted list holds a vertex
template <typename Vertex>
std::size_t TimesListed(const std::vector<const Vertex*>& sorted,
                        const Vertex* vertex) {
  const auto range = std::equal_range(sorted.begin(), sorted.end(), vertex,
                                      std::less<const Vertex*>());
  return static_cast<std::size_t>(range.second - range.first);
}
}  // namespace graph_detail


/**
 * @brief What a Graph guarantees when an operation fails
 *
 * An operation fails when it cannot get memory (std::bad_alloc), or when a
 * copy of a State or of a Transition or a call of the StateIndexer throws.
 *
 * - AddVertex(), and AddEdge() and AddUndirectedEdge() for edges that are
 *   new: the graph is as it was before the call. The vertices and the edge
 *   the call had added are taken out again before the exception leaves.
 * - AddEdge() and AddUndirectedEdge() for an edge that exists assign the new
 *   cost to it. If the assignment of a Transition throws, that edge holds
 *   what the assignment left. AddUndirectedEdge() handles the two
 *   directions in turn, so the first holds the new cost when the assignment
 *   of the second throws. Nothing else has changed.
 * - AddVertexWithResult(), AddEdgeWithResult() and
 *   AddUndirectedEdgeWithResult(): as the forms above. What they return says
 *   what the call found in the graph, never that the call failed.
 * - AddVertices() and AddEdges(): the elements before the one that failed
 *   stay. RemoveVertices(): the vertices before it stay removed.
 * - Copy construction and copy assignment: the graph assigned to is as it
 *   was. Copy assignment builds the copy first and then swaps.
 * - Move construction, move assignment, swap(), ClearAll() and
 *   RemoveVertex(id) do not throw. Each new graph makes a StateIndexer of
 *   its own: if the default constructor of the indexer throws, that of the
 *   graph does too, and move construction ends the program.
 * - RemoveEdge(), RemoveUndirectedEdge() and the forms of RemoveVertex() and
 *   RemoveVertexWithResult() for a State: only a copy of a State or the
 *   indexer can throw, and both run before the graph changes.
 * - FindVertex(), GetVertex() and HasVertex() report a vertex that is not in
 *   the graph as vertex_end(), nullptr and false. GetVertexSafe() throws
 *   ElementNotFoundError.
 * - A const function changes nothing. One that returns a container, such as
 *   GetNeighbors() or GetAllEdges(), can fail for lack of memory.
 *
 * Several threads may read a graph that no thread changes. A change needs
 * external synchronization. docs/design/thread_safety.md has the details.
 */

/// Graph class template.
template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
class Graph {
  // A state of an integer type is its own vertex id: a function called with
  // an integer takes it for a vertex id, whether the caller meant an id or a
  // state. The two agree only under the default indexer, which returns the
  // integer itself. A program that specializes DefaultIndexer for an integer
  // type must keep to that: the assertion looks at the type only.
  static_assert(!std::is_integral<State>::value ||
                    std::is_same<StateIndexer, DefaultIndexer<State>>::value,
                "xmotion::Graph: a state of an integer type is its own vertex "
                "id and takes the default indexer only; wrap the integer in a "
                "struct to give it another id");

  // The graph and each vertex make their own indexer, so the indexer of a
  // pointer-to-function type would be a null pointer. Nothing else is
  // asked of the type here: inside a class that holds a graph, a trait
  // cannot yet tell whether an indexer nested in that class can be made.
  static_assert(!std::is_pointer<StateIndexer>::value,
                "xmotion::Graph: the StateIndexer cannot be a pointer to a "
                "function; the graph makes the indexer itself, so the pointer "
                "would be null. Give a class with a call operator");

public:
  // Use independent Edge and Vertex classes
  using Edge = xmotion::Edge<State, Transition, StateIndexer>;
  using Vertex = xmotion::Vertex<State, Transition, StateIndexer>;
  using GraphType = Graph<State, Transition, StateIndexer>;

  using VertexMapType = std::unordered_map<int64_t, std::unique_ptr<Vertex>>;
  using VertexMapTypeIterator = typename VertexMapType::iterator;
  using VertexMapTypeConstIterator = typename VertexMapType::const_iterator;

  /*---------------------------------------------------------------------------------*/
  /*                              Vertex Iterator */
  /*---------------------------------------------------------------------------------*/
  ///@{
  /// Const vertex iterator for unified access.
  /// Wraps the "value" part of VertexMapType::const_iterator
  class const_vertex_iterator {
  private:
    VertexMapTypeConstIterator iter_;
    
  public:
    // Iterator traits. As for the standard's containers, value_type names
    // the type without const; pointer and reference carry the const.
    using iterator_category = std::forward_iterator_tag;
    using value_type = Vertex;
    using difference_type = std::ptrdiff_t;
    using pointer = const Vertex*;
    using reference = const Vertex&;

    const_vertex_iterator() noexcept : iter_() {}
    explicit const_vertex_iterator(VertexMapTypeConstIterator s) noexcept : iter_(s) {}
    explicit const_vertex_iterator(VertexMapTypeIterator s) noexcept : iter_(s) {}

    const Vertex *operator->() const;
    const Vertex &operator*() const;
    
    const_vertex_iterator& operator++() { ++iter_; return *this; }
    const_vertex_iterator operator++(int) { const_vertex_iterator tmp(*this); ++iter_; return tmp; }
    
    // Not members, so that a vertex_iterator on either side converts and the
    // two kinds of iterator compare with each other
    friend bool operator==(const const_vertex_iterator& a,
                           const const_vertex_iterator& b) noexcept {
      return a.iter_ == b.iter_;
    }
    friend bool operator!=(const const_vertex_iterator& a,
                           const const_vertex_iterator& b) noexcept {
      return a.iter_ != b.iter_;
    }

    // Additional STL compatibility
    void swap(const_vertex_iterator& other) noexcept {
      std::swap(iter_, other.iter_);
    }
    
    // Access to underlying iterator for STL compatibility
    VertexMapTypeConstIterator base() const noexcept { return iter_; }
  };

  class vertex_iterator {
  private:
    VertexMapTypeIterator iter_;
    
  public:
    // Iterator traits
    using iterator_category = std::forward_iterator_tag;
    using value_type = Vertex;
    using difference_type = std::ptrdiff_t;
    using pointer = Vertex*;
    using reference = Vertex&;

    vertex_iterator() noexcept : iter_() {}
    explicit vertex_iterator(VertexMapTypeIterator s) noexcept : iter_(s) {}

    // A vertex_iterator that is const still points to a vertex that can be
    // changed, as a const pointer to an object does
    Vertex *operator->() const;
    Vertex &operator*() const;
    
    vertex_iterator& operator++() { ++iter_; return *this; }
    vertex_iterator operator++(int) { vertex_iterator tmp(*this); ++iter_; return tmp; }
    
    bool operator==(const vertex_iterator& other) const noexcept { return iter_ == other.iter_; }
    bool operator!=(const vertex_iterator& other) const noexcept { return iter_ != other.iter_; }
    
    // Additional STL compatibility
    void swap(vertex_iterator& other) noexcept {
      std::swap(iter_, other.iter_);
    }
    
    // Conversion to const_vertex_iterator
    operator const_vertex_iterator() const { return const_vertex_iterator(iter_); }
    
    // Access to underlying iterator for compatibility
    VertexMapTypeIterator base() const noexcept { return iter_; }

    // Hash support for vertex_iterator
    struct Hash {
      size_t operator()(const vertex_iterator &iter) const;
    };

    // Equality comparison for vertex_iterator (for unordered containers)
    struct Equal {
      bool operator()(const vertex_iterator &a, const vertex_iterator &b) const;
    };
  };
  ///@}

  /*---------------------------------------------------------------------------------*/
  /*                              Edge Iterator */
  /*---------------------------------------------------------------------------------*/
  /** @name Edge Access
   *  Edge iterators to access edges in the vertex.
   */
  ///@{
  using edge_iterator = typename Vertex::edge_iterator;
  using const_edge_iterator = typename Vertex::const_edge_iterator;
  ///@}

public:
  // Edge and Vertex are class templates of their own headers. The aliases
  // above name them as Graph<...>::Edge and Graph<...>::Vertex.

  /*---------------------------------------------------------------------------------*/
  /*                               Graph Template */
  /*---------------------------------------------------------------------------------*/
public:
  /** @name Big Five
   *  Constructor, copy/move constructor, copy/move assignment operator,
   * destructor.
   */
  ///@{
  /** Default Graph constructor. Throws only what the default constructor of
   *  the StateIndexer throws. */
  Graph() = default;
  
  /** Copy constructor (Strong guarantee)
   *
   *  Takes an average time in proportion to the vertices and the edges. Each
   *  vertex keeps the id it has in the other graph: the StateIndexer is not
   *  called.
   *  @param other Graph to copy from
   *  @throws std::bad_alloc Memory allocation failure
   *  @throws What a copy of a State or a Transition, or the default
   *          constructor of the StateIndexer, throws
   */
  Graph(const GraphType &other);
  
  /** Move constructor (No-throw guarantee, for a StateIndexer whose default
   *  constructor does not throw)
   *  @param other Graph to move from
   */
  Graph(GraphType &&other) noexcept;
  
  /** Assignment operator (Strong guarantee via copy-and-swap)
   *  @param other Graph to assign from
   *  @return Reference to this graph
   *  @throws std::bad_alloc Memory allocation failure  
   *  @throws What the copy constructor throws
   */
  GraphType &operator=(const GraphType &other);
  
  /** Move assignment operator (No-throw guarantee)
   *  @param other Graph to move from
   *  @return Reference to this graph
   */
  GraphType &operator=(GraphType &&other) noexcept;

  /// Default Graph destructor.
  /// Graph class is only responsible for the memory recycling of its internal
  /// objects, such as vertices and edges. If a state is associated with a
  /// vertex by its pointer, the memory allocated
  //  for the state object will not be managed by the graph and needs to be
  //  recycled separately.
  ~Graph();
  
  /// Swap function for efficient assignment operations
  void swap(GraphType& other) noexcept;
  ///@}

  /** @name Vertex Access
   *  Vertex iterators to access vertices in the graph.
   */
  ///@{
  vertex_iterator vertex_begin() {
    return vertex_iterator{vertex_map_.begin()};
  }
  vertex_iterator vertex_end() { return vertex_iterator{vertex_map_.end()}; }
  const_vertex_iterator vertex_begin() const {
    return const_vertex_iterator{vertex_map_.begin()};
  }
  const_vertex_iterator vertex_end() const {
    return const_vertex_iterator{vertex_map_.end()};
  }
  
  // C++11 compatible const iterators (cbegin/cend)
  const_vertex_iterator vertex_cbegin() const {
    return const_vertex_iterator{vertex_map_.cbegin()};
  }
  const_vertex_iterator vertex_cend() const {
    return const_vertex_iterator{vertex_map_.cend()};
  }
  ///@}

  /** @name Graph Operations
   *  Modify vertex or edge of the graph.
   */
  ///@{
  /// This function is used to create a vertex in the graph that associates with
  /// the given node.
  vertex_iterator AddVertex(State state);

  /// This function checks if a vertex exists in the graph and remove it if
  /// presents.
  void RemoveVertex(int64_t state_id);

  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  void RemoveVertex(T state) {
    RemoveVertex(GetStateIndex(state));
  }

  /// This function is used to add an edge between the vertices associated with
  /// the given two states. Update the transition if edge already exists.
  void AddEdge(State sstate, State dstate, Transition trans);

  /// This function is used to remove the directed edge from src_node to
  /// dst_node.
  bool RemoveEdge(State sstate, State dstate);

  /* Undirected Graph */
  /// This function is used to add an undirected edge connecting two nodes
  void AddUndirectedEdge(State sstate, State dstate, Transition trans);

  /// Removes the edge from sstate to dstate and the edge back, whichever of
  /// the two the graph holds. Returns the number of directed edges it
  /// removed, as std::map::erase returns a count: 0, 1 or 2, and at most 1
  /// when the two states are one vertex.
  std::size_t RemoveUndirectedEdge(State sstate, State dstate);

  /// All edges of the graph. A graph that is const gives iterators to const
  /// edges.
  std::vector<edge_iterator> GetAllEdges();
  std::vector<const_edge_iterator> GetAllEdges() const;

  /// This function return the vertex iterator with specified id
  inline vertex_iterator FindVertex(int64_t vertex_id) {
    return vertex_iterator{vertex_map_.find(vertex_id)};
  }

  /// This function return the const vertex iterator with specified id
  inline const_vertex_iterator FindVertex(int64_t vertex_id) const {
    return const_vertex_iterator{vertex_map_.find(vertex_id)};
  }

  /// This function return the vertex iterator with specified state
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  inline vertex_iterator FindVertex(T state) {
    return vertex_iterator{vertex_map_.find(GetStateIndex(state))};
  }

  /// This function return the const vertex iterator with specified state
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  inline const_vertex_iterator FindVertex(T state) const {
    return const_vertex_iterator{vertex_map_.find(GetStateIndex(state))};
  }


  /* Utility functions */
  /// This function removes all edges and vertices in the graph
  void ClearAll() noexcept;
  ///@}

  /** @name API Polish - Convenience Methods
   *  Additional convenience methods for improved usability.
   */
  ///@{
  /** @name Vertex Information Access */
  ///@{
  /** Check if a vertex with the given ID exists in the graph
   *  @param vertex_id The ID of the vertex to check
   *  @return True if vertex exists, false otherwise
   */
  bool HasVertex(int64_t vertex_id) const;
  
  /** Check if a vertex with the given state exists in the graph
   *  @param state The state of the vertex to check
   *  @return True if vertex exists, false otherwise
   */
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  bool HasVertex(T state) const {
    return HasVertex(GetStateIndex(state));
  }
  
  /** Get the total degree of a vertex (in-degree + out-degree)
   *  @param vertex_id The ID of the vertex
   *  @return Total degree of the vertex, 0 if vertex doesn't exist
   */
  size_t GetVertexDegree(int64_t vertex_id) const;
  
  /** Get the in-degree of a vertex (number of incoming edges)
   *  @param vertex_id The ID of the vertex
   *  @return In-degree of the vertex, 0 if vertex doesn't exist
   */
  size_t GetInDegree(int64_t vertex_id) const;
  
  /** Get the out-degree of a vertex (number of outgoing edges)
   *  @param vertex_id The ID of the vertex
   *  @return Out-degree of the vertex, 0 if vertex doesn't exist
   */
  size_t GetOutDegree(int64_t vertex_id) const;
  ///@}
  
  /** @name Neighbor Access */
  ///@{
  /** Get all neighbor states of a vertex (vertices connected by outgoing edges)
   *  @param state The state of the vertex, or what converts to one
   *  @return Vector of neighbor states, empty if vertex doesn't exist
   *
   *  The parameter is the graph's state type and is not deduced from the
   *  argument, so an argument that converts to a state is taken. The
   *  function is a template only so that it is absent for a state of an
   *  integer type, which is its own id and is taken by the function below.
   */
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  std::vector<State> GetNeighbors(
      typename std::enable_if<true, T>::type state) const {
    return GetNeighbors(GetStateIndex(state));
  }
  
  /** Get all neighbor states of a vertex by ID
   *  @param vertex_id The ID of the vertex
   *  @return Vector of neighbor states, empty if vertex doesn't exist
   */
  std::vector<State> GetNeighbors(int64_t vertex_id) const;
  ///@}
  
  /** @name Edge Query Methods */
  ///@{
  /** Check if an edge exists between two states
   *  @param from Source state
   *  @param to Destination state
   *  @return True if edge exists, false otherwise
   */
  bool HasEdge(State from, State to) const;
  
  /** Get the weight/transition of an edge between two states
   *
   *  HasEdge() tells whether the edge is there. To look an edge up
   *  without an exception, find its source with FindVertex(from) and, if
   *  that is not vertex_end(), call FindEdge(to) on it: the result is the
   *  source's edge_end() for an edge that is not there.
   *  @param from Source state
   *  @param to Destination state
   *  @return Edge weight/transition
   *  @throws ElementNotFoundError if the graph holds no edge from the one
   *          to the other, or does not hold one of the two vertices
   */
  Transition GetEdgeWeight(State from, State to) const;
  
  /** Get the total number of directed edges
   *
   *  Counts them: the time is O(V), one step for each vertex. An undirected
   *  edge is two directed edges, or one if it joins a vertex to itself.
   *  @return Total number of edges in the graph
   */
  size_t GetEdgeCount() const noexcept;
  ///@}
  
  /** @name Safe Vertex Access */
  ///@{
  /** Get vertex pointer by ID (returns nullptr if not found)
   *  @param vertex_id The ID of the vertex
   *  @return Pointer to vertex or nullptr if not found
   */
  Vertex* GetVertex(int64_t vertex_id);
  
  /** Get const vertex pointer by ID (returns nullptr if not found)
   *  @param vertex_id The ID of the vertex
   *  @return Const pointer to vertex or nullptr if not found
   */
  const Vertex* GetVertex(int64_t vertex_id) const;
  
  /** Get vertex pointer by state (returns nullptr if not found)
   *  @param state The state of the vertex
   *  @return Pointer to vertex or nullptr if not found
   */
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  Vertex* GetVertex(T state) {
    return GetVertex(GetStateIndex(state));
  }
  
  /** Get const vertex pointer by state (returns nullptr if not found)
   *  @param state The state of the vertex
   *  @return Const pointer to vertex or nullptr if not found
   */
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  const Vertex* GetVertex(T state) const {
    return GetVertex(GetStateIndex(state));
  }
  ///@}
  
  /** @name Validation and Error Checking */
  ///@{
  /** Get vertex safely with exception on failure
   *  @param vertex_id The ID of the vertex
   *  @return Reference to vertex
   *  @throws ElementNotFoundError if vertex doesn't exist
   */
  Vertex& GetVertexSafe(int64_t vertex_id) {
    auto* vertex = GetVertex(vertex_id);
    if (!vertex) {
      throw ElementNotFoundError("Vertex", vertex_id);
    }
    return *vertex;
  }
  
  /** Get const vertex safely with exception on failure
   *  @param vertex_id The ID of the vertex
   *  @return Const reference to vertex
   *  @throws ElementNotFoundError if vertex doesn't exist
   */
  const Vertex& GetVertexSafe(int64_t vertex_id) const {
    const auto* vertex = GetVertex(vertex_id);
    if (!vertex) {
      throw ElementNotFoundError("Vertex", vertex_id);
    }
    return *vertex;
  }
  
  /** Checks that a shortest-path search can use an edge weight
   *
   *  A weight of an arithmetic type must not be negative, NaN or infinite.
   *  A weight of any other type is not checked. A build with
   *  -ffinite-math-only, which -ffast-math includes, can take the tests for
   *  NaN and infinity away: see docs/guides/advanced_features.md, "Edge
   *  Costs a Search Refuses".
   *  @param weight The edge weight to validate
   *  @throws InvalidArgumentError if the weight is negative, NaN or infinite
   */
  void ValidateEdgeWeight(Transition weight) const {
    if (const char* defect = EdgeWeightDefect(weight)) {
      throw InvalidArgumentError(std::string("Edge weight cannot be ") +
                                 defect);
    }
  }

  /** Checks the weight of every edge as ValidateEdgeWeight() does
   *
   *  Dijkstra and A* accept no edge weight of an arithmetic type that is
   *  negative, NaN or infinite. A search checks the edges it looks at and
   *  stops at its goal, so it does not check the whole graph; this function
   *  does. Run it after building or changing a graph whose weights come
   *  from data. It looks at each edge once. Neither checks a weight of any
   *  other type.
   *  @throws InvalidArgumentError naming an edge whose weight is negative,
   *          NaN or infinite
   */
  void ValidateAllEdgeWeights() const {
    for (const auto& vertex_pair : vertex_map_) {
      for (const auto& edge : vertex_pair.second->edges_to) {
        if (const char* defect = EdgeWeightDefect(edge.cost)) {
          throw InvalidArgumentError(
              std::string("Edge weight cannot be ") + defect +
              ": the edge from vertex " +
              std::to_string(vertex_pair.second->vertex_id) + " to vertex " +
              std::to_string(edge.dst->vertex_id));
        }
      }
    }
  }
  
  /** Checks that the vertices and edges agree with each other:
   *  - a vertex is stored under its own id
   *  - an edge names the vertex that holds it as its source, and a vertex of
   *    this graph as its destination
   *  - a vertex has at most one edge to another
   *  - the destination of an edge lists the source once, and a vertex lists
   *    no source that has no edge to it
   *
   *  Every function of Graph keeps these true. Only a change made in the
   *  public members of a Vertex or an Edge can break them. A pointer to a
   *  neighbour that is null, or that points to a vertex that is gone, is
   *  reported and not followed.
   *
   *  The time grows with V + E log D, where D is the largest number of edges
   *  at one vertex. The check allocates memory that grows with V + E and
   *  frees it before it returns.
   *  @throws DataCorruptionError naming the first that does not hold
   *  @throws std::bad_alloc Memory allocation failure
   */
  void ValidateStructure() const {
    // A pointer is looked up here before it is followed: one that names no
    // vertex of the graph may be null or point to memory that was freed.
    std::unordered_map<const Vertex*, graph_detail::Neighbours<Vertex>>
        neighbours;
    neighbours.reserve(vertex_map_.size());
    for (const auto& vertex_pair : vertex_map_) {
      const Vertex* vertex = vertex_pair.second.get();
      graph_detail::Neighbours<Vertex>& of_vertex = neighbours[vertex];
      of_vertex.sources.assign(vertex->vertices_from.begin(),
                               vertex->vertices_from.end());
      of_vertex.destinations.reserve(vertex->edges_to.size());
      for (const auto& edge : vertex->edges_to) {
        of_vertex.destinations.push_back(edge.dst);
      }
      std::sort(of_vertex.sources.begin(), of_vertex.sources.end(),
                std::less<const Vertex*>());
      std::sort(of_vertex.destinations.begin(), of_vertex.destinations.end(),
                std::less<const Vertex*>());
    }

    for (const auto& vertex_pair : vertex_map_) {
      const Vertex* vertex = vertex_pair.second.get();
      const graph_detail::Neighbours<Vertex>& of_vertex =
          neighbours.find(vertex)->second;
      const std::string vertex_name = std::to_string(vertex->vertex_id);

      if (vertex->vertex_id != vertex_pair.first) {
        throw DataCorruptionError("Vertex ID mismatch",
          "Vertex claims ID " + vertex_name +
          " but stored under ID " + std::to_string(vertex_pair.first));
      }

      for (const auto& edge : vertex->edges_to) {
        const auto destination = neighbours.find(edge.dst);
        if (destination == neighbours.end()) {
          throw DataCorruptionError("Dangling edge",
            "An edge from vertex " + vertex_name +
            " points to no vertex of the graph");
        }
        const std::string edge_name = "Edge from vertex " + vertex_name +
            " to vertex " + std::to_string(edge.dst->vertex_id);
        if (edge.src != vertex) {
          throw DataCorruptionError("Wrong edge source",
            edge_name + " names another vertex as its source");
        }
        const std::size_t edges_to_dst =
            graph_detail::TimesListed<Vertex>(of_vertex.destinations,
                                              edge.dst);
        if (edges_to_dst != 1) {
          throw DataCorruptionError("Parallel edges",
            edge_name + " is one of " + std::to_string(edges_to_dst));
        }
        const std::size_t listed =
            graph_detail::TimesListed<Vertex>(destination->second.sources,
                                              vertex);
        if (listed != 1) {
          throw DataCorruptionError("Missing reverse reference",
            edge_name + ": the destination lists the source " +
            std::to_string(listed) + " times");
        }
      }

      for (const Vertex* source : of_vertex.sources) {
        const auto from = neighbours.find(source);
        const bool has_edge =
            from != neighbours.end() &&
            graph_detail::TimesListed<Vertex>(from->second.destinations,
                                              vertex) != 0;
        if (!has_edge) {
          throw DataCorruptionError("Reverse reference without an edge",
            "Vertex " + vertex_name + " lists a source that has no edge to it");
        }
      }
    }
  }
  ///@}
  
  /** @name STL-like Interface */
  ///@{
  /** Check if the graph is empty
   *  @return True if no vertices exist, false otherwise
   */
  bool empty() const noexcept { return vertex_map_.empty(); }
  
  /** Get the number of vertices (same as GetVertexCount)
   *  @return Number of vertices in the graph
   */
  size_t size() const noexcept { return vertex_map_.size(); }
  
  /** Reserve space for n vertices to improve performance
   *  Sizes the hash table and allocates no vertex. A table that has
   *  grown larger can become smaller, but not too small for what it holds.
   *  @param n Number of vertices to reserve space for, those the graph
   *           holds included
   */
  void reserve(size_t n) { vertex_map_.reserve(n); }
  ///@}
  
  /** @name Batch Operations */
  ///@{
  /** Add multiple vertices at once
   *  @param states Vector of states to add as vertices
   */
  void AddVertices(const std::vector<State>& states);
  
  /** Add multiple edges at once
   *  @param edges Vector of tuples (from, to, transition) to add
   */
  void AddEdges(const std::vector<std::tuple<State, State, Transition>>& edges);
  
  /** Remove multiple vertices at once
   *  @param states Vector of states to remove
   */
  void RemoveVertices(const std::vector<State>& states);
  ///@}

  /** @name Standardized Return Types
   *  Methods with consistent return types and error reporting.
   */
  ///@{
  /** @name Consistent Add Operations */
  ///@{
  /** Add vertex with success/failure reporting (like std::map::insert)
   *  @param state The state to add as a vertex
   *  @return Pair of iterator to vertex and bool indicating if insertion took place
   */
  std::pair<vertex_iterator, bool> AddVertexWithResult(State state);
  
  /** AddEdge() that tells whether the edge is new, as
   *  std::map::insert_or_assign does
   *
   *  It adds the vertices that are missing, and an edge that is there takes
   *  the new cost.
   *  @param from Source state
   *  @param to Destination state
   *  @param trans Edge weight/transition
   *  @return True if the graph did not hold the edge before the call
   */
  bool AddEdgeWithResult(State from, State to, Transition trans);
  
  /** AddUndirectedEdge() that tells whether the edge is new
   *
   *  It adds the vertices and the directions that are missing, and a
   *  direction that is there takes the new cost.
   *  @param from First state
   *  @param to Second state
   *  @param trans Edge weight/transition
   *  @return True if the graph held neither direction before the call
   */
  bool AddUndirectedEdgeWithResult(State from, State to, Transition trans);
  ///@}
  
  /** @name Consistent Remove Operations */
  ///@{
  /** Remove vertex with success/failure reporting
   *  @param vertex_id ID of the vertex to remove
   *  @return True if vertex was removed, false if it didn't exist
   */
  bool RemoveVertexWithResult(int64_t vertex_id);
  
  /** Remove vertex by state with success/failure reporting
   *  @param state The state of the vertex to remove
   *  @return True if vertex was removed, false if it didn't exist
   */
  template <class T = State, typename std::enable_if<
                                 !std::is_integral<T>::value>::type * = nullptr>
  bool RemoveVertexWithResult(T state) {
    return RemoveVertexWithResult(GetStateIndex(state));
  }
  ///@}
  
  /** @name Standardized Counting Methods */
  ///@{
  /** Get vertex count using size_t (standardized method)
   *  @return Number of vertices as size_t
   */
  size_t GetVertexCount() const noexcept { return vertex_map_.size(); }
  ///@}
  ///@}

  /** @name Range-based For Loop Support
   *  Support for modern C++ range-based iteration.
   */
  ///@{
  /// Vertex range for non-const graphs
  class vertex_range {
  private:
    Graph* graph_;
  public:
    explicit vertex_range(Graph* g) : graph_(g) {}
    vertex_iterator begin() { return graph_->vertex_begin(); }
    vertex_iterator end() { return graph_->vertex_end(); }
  };
  
  /// Vertex range for const graphs
  class const_vertex_range {
  private:
    const Graph* graph_;
  public:
    explicit const_vertex_range(const Graph* g) : graph_(g) {}
    const_vertex_iterator begin() const { return graph_->vertex_begin(); }
    const_vertex_iterator end() const { return graph_->vertex_end(); }
  };
  
  /// Get a range of all vertices for range-based for loops
  vertex_range vertices() { return vertex_range(this); }
  const_vertex_range vertices() const { return const_vertex_range(this); }
  ///@}

protected:
  /** @name Internal variables and functions.
   *  Internal variables and functions.
   */
  ///@{
  /// Returns the vertex id of a state. DefaultIndexer says what the default
  /// one reads.
  StateIndexer GetStateIndex;

  /// What makes a weight unusable for a shortest-path search, or nullptr
  static const char* EdgeWeightDefect(const Transition& weight) noexcept {
    if (cost_checks::IsNaN(weight)) return "NaN";
    if (cost_checks::IsInfinite(weight)) return "infinite";
    if (cost_checks::IsNegativeOrNaN(weight)) return "negative";
    return nullptr;
  }
  VertexMapType vertex_map_;

  /// Makes room in the vertex table for `added` vertices beyond those it
  /// holds. Never makes the table smaller.
  void ReserveForMore(std::size_t added);

  /// Returns the iterator to the pair whose value is "state" in the vertex map.
  /// Create a new pair if one does not exit yet and return the iterator to the
  /// newly created pair.
  vertex_iterator ObtainVertexFromVertexMap(State state);

  /// The same for a state whose id the caller has. The state is moved from
  /// if the graph adds a vertex for it, and not read otherwise.
  vertex_iterator ObtainVertexById(State& state, int64_t state_id);

  /// AddEdge() for a function that holds the states and the cost as objects
  /// of its own, and has the ids of the states. A state is moved from if the
  /// edge adds its vertex. The cost is copied, from the variable it is:
  /// the cost type is not asked whether it can be moved, so it may be
  /// incomplete where a class names its graph.
  /// @return true if the edge was not there
  bool InsertEdge(State& sstate, int64_t src_id, State& dstate,
                  int64_t dst_id, Transition& trans);

  /// InsertEdge() for an edge the caller knows is not there. It is not
  /// looked for again: a second edge between the two would be added.
  void AppendEdge(State& sstate, int64_t src_id, State& dstate,
                  int64_t dst_id, Transition& trans);

  /// Adds an edge between two vertices of this graph, which is not looked
  /// for. The cost is copied as InsertEdge() says.
  void LinkVertices(Vertex* src, Vertex* dst, Transition& trans);

  /// AddUndirectedEdge() for the same kind of caller
  /// @return true if neither direction was there
  bool InsertUndirectedEdge(State& sstate, int64_t src_id, State& dstate,
                            int64_t dst_id, Transition& trans);

  /// The edge from one vertex id to another, or nullptr if there is none
  Edge* FindEdgeById(int64_t src_id, int64_t dst_id) noexcept;

  /// Removes the edge from one vertex id to another.
  /// @return true if there was such an edge
  bool RemoveEdgeById(int64_t src_id, int64_t dst_id) noexcept;
  ///@}
};

template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
using Graph_t = Graph<State, Transition, StateIndexer>;
} // namespace xmotion

#include "graph/impl/edge_impl.hpp"
#include "graph/impl/graph_impl.hpp"
#include "graph/impl/vertex_impl.hpp"

// Note: STL iterator_traits work automatically with the iterator typedefs
// defined in the iterator classes above. No explicit specialization needed.

#endif  // XMOTION_GRAPH_GRAPH_HPP
