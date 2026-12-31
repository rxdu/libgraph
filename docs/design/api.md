# API Reference

## Overview

libgraph provides a comprehensive C++11 header-only library for graph construction and pathfinding algorithms. The library is built around template classes that provide type safety and flexibility for different application domains.

### Core Template Parameters

All main classes use consistent template parameters:

```cpp
template<typename State, typename Transition = double, typename StateIndexer = DefaultIndexer<State>>
```

- **State**: The data type stored in graph vertices (your application domain objects)
- **Transition**: The data type for edge weights/costs (defaults to `double`)
- **StateIndexer**: Functor to generate unique IDs from states (auto-detects `id`, `id_`, or `GetId()`)

---

## Result Types

### Path

Simple path result as a vector of states.

```cpp
template <typename State>
using Path = std::vector<State>;
```

### PathResult

Rich search result with path, cost, and diagnostics.

```cpp
template <typename State, typename Cost = double>
struct PathResult {
    Path<State> path;           // The states from the start to the goal; with a strategy of your own, to the vertex it stopped at
    Cost total_cost{};          // Sum of the costs of the path's edges; Cost{} when found is false
    size_t nodes_expanded{0};   // Number of vertex expansions of the search
    bool found{false};          // True if a valid path was found
    bool limit_reached{false};  // True if SearchWithLimits stopped at a limit

    explicit operator bool() const noexcept;  // True if a path was found; usable in a condition
    bool empty() const noexcept;              // Check if path is empty
    size_t size() const noexcept;             // Get path length
};
```

**Usage:**
```cpp
auto strategy = MakeDijkstraStrategy<State, double, DefaultIndexer<State>>();
auto result = SearchAlgorithm<decltype(strategy), State, double, DefaultIndexer<State>>
    ::SearchWithResult(&graph, context, graph.FindVertex(start), graph.FindVertex(goal), strategy);
if (result) {
    std::cout << "Found path with cost: " << result.total_cost << "\n";
    std::cout << "Nodes expanded: " << result.nodes_expanded << "\n";
}
```

`MakeDijkstraStrategy()` and `MakeAStarStrategy()` make the strategy that `SearchAlgorithm` runs:

```cpp
template <typename State, typename Transition, typename StateIndexer,
          typename TransitionComparator = std::less<Transition>>
DijkstraStrategy<...> MakeDijkstraStrategy(
    const TransitionComparator& comp = TransitionComparator{});

template <typename State, typename Transition, typename StateIndexer,
          typename HeuristicFunc,
          typename TransitionComparator = std::less<Transition>>
AStarStrategy<...> MakeAStarStrategy(
    const HeuristicFunc& heuristic,
    const TransitionComparator& comp = TransitionComparator{});
```

### MultiGoalResult

Extended result for multi-goal search, identifying which goal was reached.

```cpp
template <typename State, typename Cost = double>
struct MultiGoalResult {
    Path<State> path;           // Sequence of states from start to reached goal
    Cost total_cost{};          // Sum of the costs of the path's edges; Cost{} when found is false
    size_t nodes_expanded{0};   // Number of vertex expansions of the search
    bool found{false};          // True if any goal was reached
    int64_t goal_vertex_id{-1}; // Vertex ID of the reached goal; -1 if not found, and `found` tells that from a goal of id -1
    size_t goal_index{0};       // Index in the goals vector (valid only if found)

    explicit operator bool() const noexcept;
    bool empty() const noexcept;
    size_t size() const noexcept;
};
```

**Usage:**
```cpp
std::vector<Location> goals = {station1, station2, station3};
auto result = Dijkstra::SearchMultiGoal(graph, context, start, goals);
if (result) {
    std::cout << "Reached goal index: " << result.goal_index << "\n";
    std::cout << "Path cost: " << result.total_cost << "\n";
}
```

### SearchLimits

Early termination configuration for real-time systems.

```cpp
struct SearchLimits {
    enum : size_t { kNoLimit = static_cast<size_t>(-1) };  // A limit that is not set

    size_t max_expansions;      // Maximum node expansions, or kNoLimit
    size_t timeout_ms;          // Time for the steps of the search in ms, or kNoLimit; the call can take longer, see below

    SearchLimits();                                    // Default: no limit
    bool HasLimits() const noexcept;                   // Check if any limits set

    // Factory methods
    static SearchLimits Unlimited() noexcept;
    static SearchLimits MaxExpansions(size_t n) noexcept;
    static SearchLimits Timeout(size_t ms) noexcept;

    // The same for a signed integer type: a negative number is a limit of 0
    template <typename Integer> static SearchLimits MaxExpansions(Integer n) noexcept;
    template <typename Integer> static SearchLimits Timeout(Integer ms) noexcept;
};
```

**Usage:**
```cpp
// Limit by expansions
auto by_expansions = SearchLimits::MaxExpansions(1000);

// Limit by time
auto by_time = SearchLimits::Timeout(50);  // 50 ms for the steps of the search

// Combine limits: 1000 expansions OR 50ms
SearchLimits both;
both.max_expansions = 1000;
both.timeout_ms = 50;
```

A search that reaches a limit before the goal returns no path and sets `limit_reached` in its `PathResult`. With `found` and `limit_reached` both false, the search had no vertex left to expand, so the goal cannot be reached. What this section says of the goal holds for `Dijkstra`, `AStar`, `BFS` and `DFS`. A strategy of your own for `SearchAlgorithm` decides itself which edges count and where a search for one goal ends. The timeout is checked after the start vertex, then once every 100 expansions, and once every 100 edges the search looks at. A search can run past it by the time 100 expansions and 100 edges take. `DFS` counts an edge only if it leads to a vertex the search has reached, and counts a step back to the parent as an edge. A timeout can stop a search among the edges of a vertex; the vertex is then counted as expanded. The timeout counts from the start of the search itself: the reset of a reused context comes first, takes time in proportion to what the search before it touched, and is not counted.

That bound is on the steps of the search. It leaves out the memory of the search, whose handling takes a time that grows with the vertices met, and the path:

- A container that is full moves what it holds to a larger one: the table of the context and its list of met vertices, the open list of `Dijkstra` and `AStar`, the stack of `DFS`. A context that is [reserved or filled](../guides/performance.md#reserving) before avoids it for the first two only, and one that is filled only up to the vertices one search has met.
- The containers of the search are freed before it returns.
- A search that has reached its goal rebuilds the path, after it has read the clock for the last time. It looks for each edge of the path among the edges of its vertex, so the time grows with the number of edges of all vertices on the path. The result then has `limit_reached` false, however late it is.

Some measured times (2026-12-30, `-O2`, a loaded 14-core machine):

| What | Graph | Time |
|---|---|---|
| The table of a new context grows | a chain of 3,000,000 vertices | 73 to 82 ms |
| The open list grows | a start with edges to 600,000 vertices | 13 to 18 ms |
| The stack of `DFS` grows | a chain of 5,000,000 vertices | 29 to 37 ms |
| `Dijkstra` frees its open list | a start with edges to 3,000,000 vertices | 7 to 8 ms |
| The path is rebuilt | a path of 1,000,000 vertices, one edge each | 40 ms |
| The path is rebuilt | a path of 4,000 vertices with 8,000,000 edges | 100 to 141 ms |

For a deadline that must be met, measure on the graph of the application with the most vertices and edges, and give a shorter timeout.

A limit of 0 means that no expansion, or no time, is left. A search whose start is not in the graph expands nothing, and so does a search of `Dijkstra`, `AStar`, `BFS` or `DFS`, or a `SearchMultiGoal` of `SearchAlgorithm`, for goals of which none is in the graph. Any other asks its limits only after it has expanded its start vertex, so with a limit of 0 it stops after that one expansion: it finds a goal that is its start. For any other goal it reports the limit, unless it has no vertex left to expand, as where the start has no edge to another vertex: its result then says that the goal cannot be reached.

`Timeout()` and `MaxExpansions()` take a negative number, such as the time left to a deadline that has passed, as a limit of 0 where the argument itself is of a signed integer type ([ADR 0028](../adr/0028-a-negative-limit-is-a-limit-of-zero.md)). They cannot do so for the difference of two unsigned numbers, which wraps around to a very large one. A caller with unsigned time stamps compares first: `SearchLimits::Timeout(now < deadline ? deadline - now : 0)`. An argument of any other type is converted to `size_t`, and so is a number assigned to a field. Do not rely on the limit that a negative one gives. It is a very large one for a class that converts to an integer, such as `std::atomic<int>`, and for an enumeration: pass the integer itself, such as `left.load()`. For a floating-point number it is 0 above -1, and the conversion is undefined behaviour from -1 down.

### CostTraits

Template specialization system for custom cost types. The default serves the arithmetic cost types: `float`, `double`, `long double` and the integer types. Every other cost type needs a specialization, see [Custom Cost Types](../guides/advanced_features.md#custom-cost-types).

```cpp
template<typename T>
struct CostTraits {
    static T infinity();  // Returns max value for type T
};
```

**Custom Specialization:**
```cpp
namespace xmotion {
template<>
struct CostTraits<MyCustomCost> {
    static MyCustomCost infinity() {
        return MyCustomCost::max();
    }
};
}  // namespace xmotion
```

The specialization belongs to namespace `xmotion`. Write it inside that namespace, as here, or at global scope as `struct xmotion::CostTraits<MyCustomCost>`.

---

## Graph Class

The main graph container using adjacency list representation.

### Template Declaration

```cpp
template<typename State, typename Transition = double, typename StateIndexer = DefaultIndexer<State>>
class Graph;
```

### Type Aliases

```cpp
using Edge = xmotion::Edge<State, Transition, StateIndexer>;
using Vertex = xmotion::Vertex<State, Transition, StateIndexer>;
using GraphType = Graph<State, Transition, StateIndexer>;
```

### Constructors and Assignment

```cpp
Graph() = default;                              // Default constructor
Graph(const GraphType& other);                  // Copy constructor
Graph(GraphType&& other) noexcept;              // Move constructor
GraphType& operator=(const GraphType& other);   // Copy assignment
GraphType& operator=(GraphType&& other) noexcept; // Move assignment
~Graph();                                       // Destructor
void swap(GraphType& other) noexcept;           // Efficient swapping
```

### Vertex Operations

```cpp
// Where a function takes a vertex by id or by state, the state form of
// RemoveVertex, FindVertex, HasVertex, GetVertex and RemoveVertexWithResult
// is a template that takes the argument's own type and hands it to the
// indexer. With DefaultIndexer an argument that only converts to a state is
// not taken; an indexer of the caller's takes what its call operator takes.
// AddVertex, GetNeighbors and the edge functions take the state type, so
// they take what converts to it.

// Add and remove
vertex_iterator AddVertex(State state);
void RemoveVertex(int64_t state_id);
void RemoveVertex(State state);

// Find vertices
vertex_iterator FindVertex(int64_t vertex_id);
vertex_iterator FindVertex(State state);
const_vertex_iterator FindVertex(int64_t vertex_id) const;
const_vertex_iterator FindVertex(State state) const;

// Check existence
bool HasVertex(int64_t vertex_id) const;
bool HasVertex(State state) const;

// Get vertex pointers (returns nullptr if not found)
Vertex* GetVertex(int64_t vertex_id);
Vertex* GetVertex(State state);
const Vertex* GetVertex(int64_t vertex_id) const;
const Vertex* GetVertex(State state) const;

// Safe access (throws ElementNotFoundError if not found)
Vertex& GetVertexSafe(int64_t vertex_id);
const Vertex& GetVertexSafe(int64_t vertex_id) const;

// Degree information
size_t GetVertexDegree(int64_t vertex_id) const;  // in + out degree
size_t GetInDegree(int64_t vertex_id) const;
size_t GetOutDegree(int64_t vertex_id) const;

// Get neighbors
std::vector<State> GetNeighbors(State state) const;
std::vector<State> GetNeighbors(int64_t vertex_id) const;
```

### Edge Operations

```cpp
// Add and remove directed edges
void AddEdge(State sstate, State dstate, Transition trans);
bool RemoveEdge(State sstate, State dstate);

// Add and remove undirected edges (bidirectional)
void AddUndirectedEdge(State sstate, State dstate, Transition trans);
std::size_t RemoveUndirectedEdge(State sstate, State dstate);  // the number of directed edges removed: 0, 1 or 2

// Query edges
bool HasEdge(State from, State to) const;
Transition GetEdgeWeight(State from, State to) const;  // throws ElementNotFoundError if there is no such edge
std::vector<edge_iterator> GetAllEdges();
std::vector<const_edge_iterator> GetAllEdges() const;  // a const graph gives const edges
```

### Graph Statistics

```cpp
size_t GetVertexCount() const noexcept;
size_t GetEdgeCount() const noexcept;
bool empty() const noexcept;
size_t size() const noexcept;
void reserve(size_t n);
```

### Batch Operations

```cpp
void AddVertices(const std::vector<State>& states);
void AddEdges(const std::vector<std::tuple<State, State, Transition>>& edges);
void RemoveVertices(const std::vector<State>& states);

// Operations with result reporting
std::pair<vertex_iterator, bool> AddVertexWithResult(State state);
bool AddEdgeWithResult(State from, State to, Transition trans);            // true if the edge is new
bool AddUndirectedEdgeWithResult(State from, State to, Transition trans);  // true if neither direction was there
bool RemoveVertexWithResult(int64_t vertex_id);
bool RemoveVertexWithResult(State state);
```

### Validation and Maintenance

```cpp
void ClearAll() noexcept;      // Clear entire graph
void ValidateStructure() const; // Throws DataCorruptionError if issues found
void ValidateEdgeWeight(Transition weight) const; // Throws InvalidArgumentError for a negative, NaN or infinite weight of an arithmetic type; checks no other type
void ValidateAllEdgeWeights() const; // The same check for every edge of the graph
```

[Edge Costs a Search Refuses](../guides/advanced_features.md#edge-costs-a-search-refuses) says when to run the check of all edges, and which build can take the tests for NaN and infinity away.

### Iterator Support

The vertices are kept in a `std::unordered_map`, so the order in which the vertex iterators visit them is not specified. A vertex's edges are visited in the order they were added.

```cpp
// Vertex iterators
vertex_iterator vertex_begin();
vertex_iterator vertex_end();
const_vertex_iterator vertex_begin() const;
const_vertex_iterator vertex_end() const;
const_vertex_iterator vertex_cbegin() const;
const_vertex_iterator vertex_cend() const;

// Range-based for loop support
vertex_range vertices();
const_vertex_range vertices() const;
```

### How Long an Iterator, a Pointer and a Reference Stay Valid

| What a caller holds | It stays valid until |
|---|---|
| a `Vertex*`, or a reference to a vertex or to its state | the vertex is removed, or the graph is assigned to, cleared or destroyed |
| a `vertex_iterator` | the same, or a call of `reserve()`, or any call that adds a vertex: `AddVertices()`, `AddEdges()`, and an `AddVertex()`, `AddEdge()` or `AddUndirectedEdge()` that adds one, also in their `WithResult` forms. `AddRoot()` of a `Tree` is one too |
| an `edge_iterator`, or a reference to an edge | the edge or its source vertex is removed, or the graph is assigned to, cleared or destroyed |

A graph that is assigned to gives up the vertices it held: a copy assignment destroys them, and a move assignment hands them to the graph moved from. A move construction keeps the vertices where they are, so a `Vertex*` then points into the new graph. A copy has vertices of its own.

`RemoveVertex()` ends the validity of the iterator to that vertex, so a loop over `vertices()` cannot remove the vertex it is at. Collect the ids first and remove them after the loop.

The same holds for a `Tree`. The iterator `AddRoot()` returns is a `vertex_iterator`: the next `AddEdge()` that adds a vertex ends its validity, and `GetRootVertex()` gives a new one.

---

## Tree Class

A directed graph in which every vertex has at most one parent and no edges form a cycle. Declared in `graph/tree.hpp`.

### Template Declaration

```cpp
template<typename State, typename Transition = double, typename StateIndexer = DefaultIndexer<State>>
class Tree;
```

A `Tree` is built on a `Graph` and is not one: it converts to no `Graph` reference or pointer that could change it. [ADR 0015](../adr/0015-a-tree-is-built-on-a-graph-and-is-not-one.md) records why.

### Construction and the Root

```cpp
Tree() = default;
Tree(const Tree& other);
Tree(Tree&& other) noexcept;              // The tree moved from is left empty
Tree& operator=(const Tree& other);
Tree& operator=(Tree&& other) noexcept;   // The two trees exchange their contents
void swap(Tree& other) noexcept;

vertex_iterator AddRoot(State state);     // vertex_end() if the tree has a root, or the state names a vertex that has a parent
vertex_iterator GetRootVertex() noexcept; // vertex_end() if the tree has none
const_vertex_iterator GetRootVertex() const noexcept;
```

The first `AddEdge()` on an empty tree makes its source the root, so `AddRoot()` is needed only for a tree of one vertex, or to name a root after the old one was removed. An edge into the root moves the root to the top of the branch the edge comes from, which is the edge's source when the edge adds it. No other edge changes the root: a tree that lost its root and still holds vertices has none until `AddRoot()` names one.

### Edges

```cpp
void AddEdge(State sstate, State dstate, Transition trans);
void AddEdges(const std::vector<std::tuple<State, State, Transition>>& edges);
bool AddEdgeWithResult(State from, State to, Transition trans);
void RemoveSubtree(int64_t state_id);     // The vertex and everything below it
void RemoveSubtree(State state);          // A template, as Graph::RemoveVertex(State) is
```

`AddEdge()` adds the vertices of its states that the tree does not hold. It throws `StructureViolationError`, and leaves the tree unchanged, for an edge that would give `dstate` a second parent or close a cycle. An edge that exists takes the new cost. The time is that of `Graph::AddEdge()`. An edge into a vertex that the tree holds and that has no parent also takes one step for each vertex from `sstate` up to the top of its branch. `AddEdgeWithResult()` adds an edge between two vertices the tree holds, and returns `false` where either is missing or the edge would break the tree. Any other exception, such as `std::bad_alloc`, leaves the call.

`AddUndirectedEdge()`, `AddUndirectedEdgeWithResult()` and `RemoveUndirectedEdge()` do what the directed forms do: an edge of a tree has one direction.

### Queries

```cpp
vertex_iterator GetParentVertex(int64_t state_id);        // vertex_end() for a vertex without a parent
const_vertex_iterator GetParentVertex(int64_t state_id) const;
int32_t GetVertexDepth(int64_t state_id) const;           // Edges from the root; -1 if the way up over the first parents does not end there
int32_t GetTreeHeight() const;                            // Largest depth; 0 for a tree without a root, -1 if a walk from the root meets a vertex twice
std::vector<const_vertex_iterator> GetLeafNodes() const;  // Vertices without an outgoing edge
std::vector<const_vertex_iterator> GetChildren(int64_t vertex_id) const;
size_t GetSubtreeSize(int64_t vertex_id) const;
bool IsValidTree() const;                                 // True for an empty tree; otherwise one root, one parent each, every vertex reached from the root
bool IsConnected() const;                                 // True for an empty tree; otherwise every vertex is reachable from the root
```

`GetParentVertex()`, `GetVertexDepth()`, `GetChildren()` and `GetSubtreeSize()` also take a state. `GetParentVertex()` throws `ElementNotFoundError` for a vertex the tree does not hold, and `StructureViolationError` for one that has two parents. Two parents, and the -1 of `GetTreeHeight()`, come only from a change made in the edge lists of a vertex.

### Functions from Graph

A tree offers the functions of `Graph` that read, those that remove, and `reserve()`; `include/graph/tree.hpp` lists them under "From Graph". It does not offer `AddVertex()`: a vertex added alone would have no parent and no path from the root.

`RemoveVertex()` and `RemoveEdge()` remove one vertex or one edge. What was below stays in the tree as a detached branch, which has no path from the root until `AddEdge()` attaches it again or, in a tree without a root, `AddRoot()` makes its top the root. `IsConnected()` and `IsValidTree()` return `false` while a branch is detached.

### Searching a Tree

`AsGraph()` gives the tree as a `const Graph<...>&`, which every entry point of `Dijkstra`, `AStar`, `BFS` and `DFS` takes.

```cpp
#include <cstdint>
#include <iostream>

#include "graph/search/dijkstra.hpp"
#include "graph/tree.hpp"

using namespace xmotion;

struct Node {
    int64_t id;
};

int main() {
    Tree<Node, double> tree;
    tree.AddEdge(Node{1}, Node{2}, 1.0);  // The first edge makes 1 the root
    tree.AddEdge(Node{1}, Node{3}, 1.0);
    tree.AddEdge(Node{2}, Node{4}, 2.5);

    std::cout << "root: " << tree.GetRootVertex()->vertex_id << "\n";
    std::cout << "parent of 4: " << tree.GetParentVertex(4)->vertex_id << "\n";
    std::cout << "depth of 4: " << tree.GetVertexDepth(4) << "\n";
    std::cout << "height: " << tree.GetTreeHeight() << "\n";
    std::cout << "leaves: " << tree.GetLeafNodes().size() << "\n";

    try {
        tree.AddEdge(Node{3}, Node{4}, 1.0);  // A second parent for 4
    } catch (const StructureViolationError&) {
        std::cout << "refused: 4 has a parent\n";
    }

    SearchContext<Node, double> context;
    const auto path = Dijkstra::Search(tree.AsGraph(), context, Node{1}, Node{4});
    std::cout << "vertices on the path from 1 to 4: " << path.size() << "\n";

    tree.RemoveSubtree(2);
    std::cout << "vertices left: " << tree.GetVertexCount() << "\n";
    return 0;
}
```

**Expected Output:**

```
root: 1
parent of 4: 2
depth of 4: 2
height: 2
leaves: 2
refused: 4 has a parent
vertices on the path from 1 to 4: 3
vertices left: 2
```

---

## SearchContext Class

Thread-local search context that externalizes search state from vertices, enabling concurrent searches on the same graph.

### Template Declaration

```cpp
template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
class SearchContext;
```

The defaults are those of `Graph`, so `SearchContext<State>` is the context of a `Graph<State>`.

### Constructors

```cpp
SearchContext();                        // Reserves hash buckets for 1000 vertices
explicit SearchContext(size_t reserve_size);  // Reserves hash buckets for reserve_size vertices
SearchContext(SearchContext&& other) noexcept;             // Move constructor
SearchContext& operator=(SearchContext&& other) noexcept;  // Move assignment
```

A context cannot be copied.

### Memory Management

```cpp
void Reserve(size_t n);                 // Reserve hash buckets, and room in the list of met vertices, for n vertices; entries are still allocated as vertices are met
size_t Capacity() const noexcept;       // Number of hash buckets
void Clear();                           // Remove all search data
void Reset();                           // Reset values, preserve memory (efficient for reuse)
size_t Size() const;                    // Number of entries: one for each vertex a search met, the caller wrote to, or a non-const GetSearchInfo() was asked for; Reset() keeps them
bool Empty() const;                     // Whether Size() is 0
```

### Search Information Access

```cpp
// Get search info for a vertex (creates if doesn't exist)
SearchVertexInfo& GetSearchInfo(int64_t vertex_id);
SearchVertexInfo& GetSearchInfo(vertex_iterator vertex_it);
SearchVertexInfo& GetSearchInfo(const_vertex_iterator vertex_it);

// Const access (throws ElementNotFoundError if not found)
const SearchVertexInfo& GetSearchInfo(int64_t vertex_id) const;
const SearchVertexInfo& GetSearchInfo(vertex_iterator vertex_it) const;
const SearchVertexInfo& GetSearchInfo(const_vertex_iterator vertex_it) const;

// A reference from the non-const GetSearchInfo() is for use until the next
// Reset() or Clear(): what is written through it after one can outlast
// later Reset() calls.

// Whether the context holds an entry for the vertex. Reset() keeps the entries,
// so this is also true of a vertex that only an earlier search met
bool HasSearchInfo(int64_t vertex_id) const;

// The g cost and the parent of a vertex. The setters make its entry if there
// is none; GetGCost() returns CostTraits<T>::infinity() for a vertex without
// a g cost, with or without an entry
void SetGCost(int64_t vertex_id, const Transition& cost);
Transition GetGCost(int64_t vertex_id) const;
template<typename T>
T GetGCost(int64_t vertex_id) const;
void SetParent(int64_t vertex_id, int64_t parent_id);
int64_t GetParent(int64_t vertex_id) const;    // -1 if it has none
bool HasParent(int64_t vertex_id) const;
```

### Diagnostics

```cpp
size_t GetNodesExpanded() const noexcept;       // Nodes expanded in current search
void IncrementNodesExpanded() noexcept;         // Called by algorithms
void ResetNodesExpanded() noexcept;             // Reset counter
```

### Multi-Goal Search Support

```cpp
bool IsMultiGoalSearch() const noexcept;        // True if the last search was for several goals and started
void SetMultiGoalSearch(bool is_multi_goal) noexcept;  // Set mode
```

`IsMultiGoalSearch()` is `false` after `Reset()`, `Clear()` and a move out of the context, and after a `SearchMultiGoal()` that cannot start: its graph is null, or its start, or each of its goals, is not in the graph.

### Start Vertex Tracking

```cpp
void SetStartVertexId(int64_t vertex_id);       // Set start vertex
int64_t GetStartVertexId() const noexcept;      // Get start vertex ID, -1 if none is set
bool HasStartVertex() const noexcept;           // Check if set
```

Every `int64_t` is the id of a vertex, -1 included. `GetStartVertexId()` and `GetParent()` return -1 for "none", and `HasStartVertex()` and `HasParent()` tell "none" from a vertex of id -1.

### Path Reconstruction

```cpp
template<typename PathState = State>
std::vector<PathState> ReconstructPath(const GraphType* graph, int64_t goal_id) const;

// Also stores in path_cost the sum of the costs of the path's edges
template<typename PathState = State>
std::vector<PathState> ReconstructPath(const GraphType* graph, int64_t goal_id,
                                       Transition& path_cost) const;
```

Both throw `InvalidArgumentError` for a null graph pointer. Both return an empty path for a vertex the last search did not reach. A vertex is reached when it has a parent or is the start vertex.

Call either before the graph changes. A context describes the graph as its search saw it, and neither the context nor the graph records a change. After a change the result is not part of the interface: an empty path, the path as it was, or, from the form with a cost, `DataCorruptionError`. Search again after a change of the graph.

### Flexible Attribute System

A value is stored under its own type and read with that type. A string literal is stored as a `std::string`.

A function that returns `const T&` gives a reference to the stored value. It stays valid until the same key is set again or removed, or the attributes are assigned to, cleared or destroyed; `SearchContext::Reset()` and `Clear()` clear them. Setting another key leaves it valid. A move takes the values along: the reference then points into the map or the context moved to, and stays valid as long as that one holds the value. Copy the value to keep it longer.

```cpp
// Vertex-level attributes
template<typename T>
void SetVertexAttribute(int64_t vertex_id, const std::string& key, const T& value);

// Throws ElementNotFoundError for a vertex without an entry, std::out_of_range
// for a key that is not set, std::bad_cast for a value that is not a T
template<typename T>
const T& GetVertexAttribute(int64_t vertex_id, const std::string& key) const;

// The default is also returned for a value that is not a T: read a counter of
// IncrementContextCounter() as int64_t, not as int
template<typename T>
T GetVertexAttributeOr(int64_t vertex_id, const std::string& key, const T& default_value) const;

bool HasVertexAttribute(int64_t vertex_id, const std::string& key) const;
std::vector<std::string> GetVertexAttributeKeys(int64_t vertex_id) const;

// Context-level attributes, for the state of a caller's own algorithm.
// No search of the library reads or writes them; Reset() removes them.
template<typename T>
void SetContextAttribute(const std::string& key, const T& value);

template<typename T>
const T& GetContextAttribute(const std::string& key) const;

template<typename T>  // The default, also for a value that is not a T
T GetContextAttributeOr(const std::string& key, const T& default_value) const;

bool HasContextAttribute(const std::string& key) const;
int64_t IncrementContextCounter(const std::string& key);  // Adds 1 to an int64_t attribute; an absent one counts from 0
```

### SearchVertexInfo

Nested struct containing search state for a single vertex.

```cpp
struct SearchVertexInfo {
    // Boolean flags
    bool GetChecked() const;
    void SetChecked(bool checked);
    bool GetInOpenList() const;
    void SetInOpenList(bool in_list);

    // Cost values, in the cost type of the context. A setter converts its
    // argument; a cost never set reads as CostTraits<Transition>::infinity()
    Transition GetGCost() const;
    void SetGCost(const Transition& cost);
    Transition GetHCost() const;
    void SetHCost(const Transition& cost);
    Transition GetFCost() const;
    void SetFCost(const Transition& cost);

    // With another type named: the attribute of that type stored under
    // "g_cost", "h_cost" or "f_cost", or CostTraits<T>::infinity()
    template<typename T> T GetGCost() const;
    template<typename T> T GetHCost() const;
    template<typename T> T GetFCost() const;

    // Parent tracking
    int64_t GetParent() const;       // -1 for a vertex without a parent
    bool HasParent() const noexcept;
    void SetParent(int64_t parent);  // Any id, -1 included
    void ClearParent() noexcept;     // Leaves the vertex without a parent

    // Attributes by name: a caller's own data, and the six fields above
    template<typename T> void SetAttribute(const std::string& key, const T& value);
    template<typename T> const T& GetAttribute(const std::string& key) const;
    template<typename T> T GetAttributeOr(const std::string& key, const T& default_value) const;
    bool HasAttribute(const std::string& key) const;
    bool RemoveAttribute(const std::string& key);
    std::vector<std::string> GetAttributeKeys() const;

    void Reset();  // Unset every field and remove every attribute

    // For a search's open list alone: where it keeps this vertex's slot number
    std::size_t* OpenListSlot() noexcept;
    const std::size_t* OpenListSlot() const noexcept;
};
```

The six fields are stored in place. A field that was never set is unset: it reads as `false`, `-1` or `CostTraits<T>::infinity()`. The setters of the costs convert their argument to the context's `Transition` type, and the getters without a `T` return that type. With another type as `T`, a getter reads the attribute of that type under the cost's name, or returns `CostTraits<T>::infinity()` if there is none.

The attribute functions also reach the six fields, under the names `is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost` and `f_cost`. [ADR 0008](../adr/0008-search-fields-are-stored-in-place.md) gives the rule for a value of another type under one of these names.

After a search that returned, `OpenListSlot()` points at 0 for every vertex that search put in its open list. A search that an exception ended may leave a number there, which a later search ignores. A caller does not write through it. [ADR 0012](../adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) records what it is for.

`Transition` must be default-constructible and copy-assignable.

---

## Search Algorithms

### Passing the Graph

Every entry point of `Dijkstra`, `AStar`, `BFS` and `DFS` takes the graph in one of these forms. The listings below show the pointer form only.

| Form | Entry points | A null graph |
|---|---|---|
| `const Graph<...>&` | all | cannot occur |
| `const Graph<...>*` | all | throws `InvalidArgumentError` |

The reference form forwards to the pointer form. A start or goal that is not in the graph is not an error: the search returns an empty path, `false`, or a result with `found == false`, and `HasVertex()` tells that from a goal that cannot be reached. A `Tree` is passed as `tree.AsGraph()`, which is a `const Graph<...>&`. [ADR 0006](../adr/0006-search-entry-points-take-the-graph-by-reference.md) records why the reference form exists.

### Dijkstra

Shortest path algorithm for graphs with non-negative edge weights. The path is optimal, up to [rounding](search_algorithms.md#rounding).

```cpp
class Dijkstra {
public:
    // Thread-safe search with external context
    template<...>
    static Path<State> Search(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{});

    // With a SearchContext made for the call
    template<...>
    static Path<State> Search(
        const Graph<...>* graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{});

    // The path with its cost and the number of expansions
    template<...>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const TransitionComparator& comp = TransitionComparator{});

    // The same, stopped at a number of expansions or a timeout
    template<...>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits,
        const TransitionComparator& comp = TransitionComparator{});

    // Single-source shortest paths to all reachable vertices
    template<...>
    static bool SearchAll(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        const TransitionComparator& comp = TransitionComparator{});

    // Multi-goal search: find path to nearest goal
    template<...>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals,
        const TransitionComparator& comp = TransitionComparator{});
};
```

`TransitionComparator` defaults to `std::less<Transition>`. [Custom Comparators](../guides/advanced_features.md#custom-comparators) says what a comparator must satisfy, and which one a search refuses.

**Usage:**
```cpp
// Basic search
auto path = Dijkstra::Search(graph, start, goal);

// Thread-safe search
SearchContext<State> context;
auto path_with_context = Dijkstra::Search(graph, context, start, goal);

// Multi-goal search
std::vector<State> goals = {goal1, goal2, goal3};
auto result = Dijkstra::SearchMultiGoal(graph, context, start, goals);
if (result.found) {
    std::cout << "Reached goal " << result.goal_index << "\n";
}
```

### AStar

Shortest path algorithm guided by a heuristic. The path is optimal, up to rounding, when the heuristic is consistent; see [Heuristic Requirements](search_algorithms.md#heuristic-requirements).

```cpp
class AStar {
public:
    // Thread-safe search with heuristic
    template<..., typename HeuristicFunc>
    static Path<State> Search(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{});

    // With a SearchContext made for the call
    template<..., typename HeuristicFunc>
    static Path<State> Search(
        const Graph<...>* graph,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{});

    // The path with its cost and the number of expansions
    template<..., typename HeuristicFunc>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{});

    // The same, stopped at a number of expansions or a timeout
    template<..., typename HeuristicFunc>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        HeuristicFunc heuristic,
        const SearchLimits& limits,
        const TransitionComparator& comp = TransitionComparator{});

    // Multi-goal search: the estimate of a vertex is the smallest
    // heuristic(vertex, goal) over the goals
    template<..., typename HeuristicFunc>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals,
        HeuristicFunc heuristic,
        const TransitionComparator& comp = TransitionComparator{});
};
```

**Heuristic Function:**
```cpp
// Heuristic signature: Transition heuristic(const State& from, const State& to)
double EuclideanDistance(const Location& from, const Location& to) {
    double dx = from.x - to.x;
    double dy = from.y - to.y;
    return std::sqrt(dx * dx + dy * dy);
}

auto path = AStar::Search(graph, context, start, goal, EuclideanDistance);
```

For an arithmetic cost type a search throws `InvalidArgumentError` for a heuristic value that is negative, NaN or infinite, and for a value of another arithmetic type that is outside the range of the cost type. [Heuristic Values a Search Refuses](../guides/advanced_features.md#heuristic-values-a-search-refuses) says which values a search asks for and how a value of another type is checked.

### BFS (Breadth-First Search)

Unweighted shortest path algorithm, optimal for graphs where all edges have equal cost.

```cpp
class BFS {
public:
    // Thread-safe search
    template<...>
    static Path<State> Search(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal);

    // With a SearchContext made for the call
    template<...>
    static Path<State> Search(
        const Graph<...>* graph,
        VertexIdentifier start,
        VertexIdentifier goal);

    // Traverse all reachable vertices
    template<...>
    static bool TraverseAll(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start);

    // Check reachability
    template<...>
    static bool IsReachable(
        const Graph<...>* graph,
        VertexIdentifier start,
        VertexIdentifier target);

    // Search that also returns the cost of the path and the expansions
    template<...>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal);

    // The same, stopped at a number of expansions or a timeout
    template<...>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits);

    // Search to the first of several goals the search reaches
    template<...>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals);
};
```

[Results, Limits and Several Goals with BFS and DFS](search_algorithms.md#results-limits-and-several-goals-with-bfs-and-dfs) gives the rules of `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal`.

### DFS (Depth-First Search)

Graph traversal algorithm for reachability testing and path finding (not necessarily optimal). It takes a vertex's edges in the order they were added; see [Order of Exploration](search_algorithms.md#order-of-exploration).

```cpp
class DFS {
public:
    // Thread-safe search
    template<...>
    static Path<State> Search(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal);

    // With a SearchContext made for the call
    template<...>
    static Path<State> Search(
        const Graph<...>* graph,
        VertexIdentifier start,
        VertexIdentifier goal);

    // Traverse all reachable vertices
    template<...>
    static bool TraverseAll(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start);

    // Check reachability
    template<...>
    static bool IsReachable(
        const Graph<...>* graph,
        VertexIdentifier start,
        VertexIdentifier goal);

    // Search that also returns the cost of the path and the expansions
    template<...>
    static PathResult<State, Transition> SearchWithResult(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal);

    // The same, stopped at a number of expansions or a timeout
    template<...>
    static PathResult<State, Transition> SearchWithLimits(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        VertexIdentifier goal,
        const SearchLimits& limits);

    // Search to the first of several goals the search reaches
    template<...>
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const Graph<...>* graph,
        SearchContext<...>& context,
        VertexIdentifier start,
        const std::vector<VertexIdentifier>& goals);
};
```

[Results, Limits and Several Goals with BFS and DFS](search_algorithms.md#results-limits-and-several-goals-with-bfs-and-dfs) gives the rules of `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal`.

### SearchAlgorithm (Base Template)

Unified search algorithm template used internally by Dijkstra and AStar. Can be used directly for advanced scenarios.

```cpp
template<typename SearchStrategy, typename State, typename Transition, typename StateIndexer>
class SearchAlgorithm {
public:
    // The iterator of a graph that is const. An iterator of a graph that is not
    // const converts to it; a vector of such iterators, as goals, does not
    using vertex_iterator = typename GraphType::const_vertex_iterator;

    // Basic search
    static Path<State> Search(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy);

    // Search with rich result
    static PathResult<State, Transition> SearchWithResult(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy);

    // Search with termination limits
    static PathResult<State, Transition> SearchWithLimits(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        vertex_iterator goal,
        const SearchStrategy& strategy,
        const SearchLimits& limits);

    // Multi-goal search
    static MultiGoalResult<State, Transition> SearchMultiGoal(
        const GraphType* graph,
        SearchContextType& context,
        vertex_iterator start,
        const std::vector<vertex_iterator>& goals,
        const SearchStrategy& strategy);
};
```

---

## DefaultIndexer

Automatic state indexing that works with common patterns.

```cpp
template<typename State>
struct DefaultIndexer;
```

### Supported Patterns

```cpp
// Member variable 'id'
struct StateWithId { int64_t id; };

// Member variable 'id_'
struct StateWithIdUnderscore { int64_t id_; };

// Member function 'GetId()'
struct StateWithGetId { int64_t GetId() const { return some_unique_value; } };
```

### Custom Indexer

```cpp
struct MyCustomIndexer {
    int64_t operator()(const MyState& state) const {
        return state.custom_unique_field;
    }
};

Graph<MyState, double, MyCustomIndexer> graph;
```

---

## Vertex Class

Vertex data structure storing state and edge information.

```cpp
template<typename State, typename Transition, typename StateIndexer>
struct Vertex {
    State state;                    // User-defined state object
    const int64_t vertex_id;        // Unique vertex identifier
    EdgeListType edges_to;          // Outgoing edges
    IncomingVertexList vertices_from;  // Vertices with an edge to this one

    Vertex(State s, int64_t id);

    edge_iterator edge_begin() noexcept;
    edge_iterator edge_end() noexcept;
    const_edge_iterator edge_begin() const noexcept;
    const_edge_iterator edge_end() const noexcept;

    bool operator==(const Vertex& other) const;  // Same vertex id
    int64_t GetVertexID() const noexcept;
    State& GetState() noexcept;
    const State& GetState() const noexcept;

    // Whether there is an edge to the vertex of a state or an id
    template <typename T>
    bool CheckNeighbour(T state_or_vertex_id) const;

    // The edge to a vertex, or edge_end(). The forms for a state are
    // templates for a state type that is not an integer
    edge_iterator FindEdge(int64_t dst_id);
    const_edge_iterator FindEdge(int64_t dst_id) const;
    edge_iterator FindEdge(State state);
    const_edge_iterator FindEdge(State state) const;

    // The vertices this one has an edge to
    std::vector<Vertex*> GetNeighbours();
    std::vector<const Vertex*> GetNeighbours() const;
};
```

The data members of `Vertex` and `Edge` are public. The accessor functions are the interface to prefer: `GetState()`, `GetVertexID()`, `edge_begin()` and `edge_end()` of a vertex, and `GetSource()`, `GetDestination()`, `GetCost()` and `SetCost()` of an edge. Through them a vertex or an edge that is `const` gives no way to change the graph. Through the members it does: `dst` of a `const` edge points to a vertex that can be changed. `Graph` and `Tree` cannot keep their invariants against a write through a member. `Graph::ValidateStructure()` reports the damage to a graph afterwards. It does not look at what makes a tree a tree, such as one parent for each vertex: `Tree::IsValidTree()` does.

---

## Edge Class

Edge data structure connecting vertices.

```cpp
template<typename State, typename Transition, typename StateIndexer>
struct Edge {
    Vertex* src;        // Source vertex pointer
    Vertex* dst;        // Destination vertex pointer
    Transition cost;    // Edge weight/cost

    Edge(Vertex* source, Vertex* destination, Transition edge_cost);

    bool operator==(const Edge& other) const;  // Same source vertex, same destination vertex, equal cost. A copied graph has other vertices

    Vertex* GetSource() noexcept;
    const Vertex* GetSource() const noexcept;
    Vertex* GetDestination() noexcept;
    const Vertex* GetDestination() const noexcept;
    const Transition& GetCost() const noexcept;
    void SetCost(Transition new_cost);
};
```

---

## Exception System

```cpp
class GraphException : public std::runtime_error;        // Base of the four below
class InvalidArgumentError : public GraphException;      // Invalid parameters
class ElementNotFoundError : public GraphException;      // A vertex or an edge that is not there
class StructureViolationError : public GraphException;   // A change a Tree refuses, or a vertex of a Tree with two parents
class DataCorruptionError : public GraphException;       // A broken invariant of a graph or a context
```

A block that catches `GraphException` does not catch an exception of the standard library, such as the `std::out_of_range` or `std::bad_cast` of reading an attribute that is not there or holds another type. `include/graph/exceptions.hpp` gives examples, and names the functions that throw each class. Three classes say more than their message: `ElementNotFoundError` has `GetElementId()` and `GetElementType()`, `StructureViolationError` has `GetConstraint()`, and `DataCorruptionError` has `GetCorruptionType()`. An operation that cannot get memory lets `std::bad_alloc` through.

**Usage:**
```cpp
try {
    auto& vertex = graph.GetVertexSafe(invalid_id);
} catch (const ElementNotFoundError& e) {
    std::cout << "Vertex not found: " << e.what() << "\n";
}
```

---

## Complexity Analysis

### Graph Operations

| Operation | Time Complexity | Space Complexity |
|-----------|----------------|------------------|
| Add Vertex | O(1) average | O(1) |
| Remove Vertex | O(m) worst case | O(1) |
| Find Vertex | O(1) average | O(1) |
| Add Edge | O(out-degree of the source); O(1) average where the edge adds one of its vertices. An undirected edge: the same for each of its two directions | O(1) |
| Remove Edge | O(m) per vertex | O(1) |
| Find Edge | O(m) per vertex | O(1) |

### Search Algorithms

| Algorithm | Time Complexity | Space Complexity | Optimality |
|-----------|----------------|------------------|------------|
| **Dijkstra** | O((m+n) log n) | O(n) | Optimal, up to [rounding](search_algorithms.md#rounding) |
| **A\*** | O((m+n) log n)*, and the [time of the heuristic](architecture.md#complexity) | O(n) | Optimal with consistent heuristic, up to rounding |
| **BFS** | O(m+n) | O(n) | Optimal for unweighted |
| **DFS** | O(m+n) | O(n) | Not optimal |

*A* performance depends on heuristic quality*

---

## Thread Safety

### Safe Operations (No Synchronization Required)

- Multiple concurrent searches using separate `SearchContext` instances
- Concurrent searches through the overloads without a `SearchContext`, each of which makes one for the call
- Read-only graph queries (vertex/edge lookup, statistics)
- Graph structure validation

### Unsafe Operations (Require External Synchronization)

- Graph modifications (adding/removing vertices or edges)
- Sharing a `SearchContext` between threads

### Recommended Pattern

```cpp
// Create graph and populate (single-threaded)
Graph<State> graph;
// ... add vertices and edges ...

// Multiple concurrent searches (thread-safe)
void worker_thread(int thread_id) {
    try {
        SearchContext<State> context;  // Each thread gets own context
        auto path = Dijkstra::Search(graph, context, start, goal);
    } catch (const std::exception& e) {
        // A search can throw, and an exception that leaves a std::thread ends the program
    }
}
```

---

## See Also

- [Quick Start Guide](../getting-started/quick_start.md) - Getting started with libgraph
- [Search Algorithms](./search_algorithms.md) - Detailed algorithm explanations
- [Advanced Features](../guides/advanced_features.md) - Custom cost types, thread safety patterns
- [Architecture](../design/architecture.md) - System design and template patterns
