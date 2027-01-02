# Architecture Overview

This document describes how libgraph is built: its template parameters, its data structures, its search framework and the points where a caller extends it. It is for contributors and for users who need more than the [API reference](api.md).

Every complete program on this page compiles against the headers under `include/graph/`; `tests/docs/check_doc_snippets.py` builds each block that includes a library header. The shorter blocks quote declarations.

## Table of Contents

- [Design Principles](#design-principles)
- [Template Parameters](#template-parameters)
- [Core Components](#core-components)
- [Memory Management](#memory-management)
- [Search Framework](#search-framework)
- [Thread Safety](#thread-safety)
- [Complexity](#complexity)
- [Extension Points](#extension-points)

## Design Principles

- **Header-only.** A user adds `include/` to the include path. There is nothing to link.
- **C++11.** The project builds with `CMAKE_CXX_STANDARD 11`.
- **Templates, not virtual functions.** The state type, the cost type and the search strategy are template parameters, so calls between them are resolved at compile time.
- **Search state lives outside the graph.** A search writes to its `SearchContext` and to objects local to the call, and never to the graph, so several searches can read one graph at once.

## Template Parameters

```cpp
template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
class Graph;
```

`Tree` and `SearchContext` take the same three parameters. The search classes `Dijkstra`, `AStar`, `BFS` and `DFS` are not templates: their functions deduce the three from the graph.

A state, a cost and an indexer meet the C++ standard's *CopyConstructible* and *CopyAssignable* requirements, as do the comparator and the element of a `DynamicPriorityQueue`. The element also has a default constructor. The sections below say what else a state, a cost and an indexer must provide. A type outside these requirements is not promised to compile; [ADR 0027](../adr/0027-what-a-type-given-to-the-library-must-provide-for-a-copy.md) records why.

### State

`State` is the data a vertex holds. The graph stores a copy of it. A state can be a value, a raw pointer or a `std::shared_ptr`.

A state type, a cost type, an indexer type, an attribute value type or a queue element type aligned more strictly than `std::max_align_t`, such as one declared `alignas(32)`, needs aligned allocation. A compiler has it as C++17, and GCC and Clang also with `-faligned-new`. Without it a use that would store such an object does not compile. A program whose own `operator new` aligns for the type defines `XMOTION_GRAPH_ALLOCATION_IS_ALIGNED` in every translation unit that includes the library, and the use compiles. A pointer or a `std::shared_ptr` to such a type is stored as any pointer. [ADR 0024](../adr/0024-a-type-aligned-beyond-max-align-is-refused-before-cxx17.md) holds the reason.

A state type or a cost type may have its own unary `operator&`, as a member or as a function that takes that type. A function template in the type's namespace that takes any type, such as `template <class T> T* operator&(T&)`, also applies to the library's own classes that are made with the type: the library calls it where it takes the address of one. Such a template must return the address of its argument. With one that returns anything else the library does not compile, or compiles and does not work.

### StateIndexer

The indexer maps a state to an `int64_t` that identifies its vertex. Two states with the same index are the same vertex.

An indexer is a class with a default constructor. The graph makes one for itself and one for each vertex, so an indexer cannot carry data of the caller's, and a pointer to a function cannot be one: such a graph does not compile. A `std::function` compiles and is empty when the graph makes it, so its first call throws `std::bad_function_call`. The call operator of an indexer is `const` and returns an integer that `int64_t` can hold.

`DefaultIndexer` (`include/graph/impl/default_indexer.hpp`) works for a state that has a member function `GetId()`, a data member `id` or a data member `id_`, and for a pointer or `std::shared_ptr` to such a state. It takes the first of the three that the state has. `id` and `id_` count where each is a data member of every object, which the indexer can read and convert to `int64_t`. A function, a type, a static member or an enumerator of that name is passed over, so a state with `id_` and an accessor `id()` is indexed by `id_`. A member the indexer may not access is passed over too; a state gives access to a private or protected `id` or `id_` with `friend struct xmotion::DefaultIndexer<State>;`, naming the graph's state type. `GetId()` counts where it is public, can be called on a temporary state, and returns a value that compares with a `bool`; that friend declaration does not make a private `GetId()` count. The conversion is a `static_cast`, so an id of a floating-point type loses its fraction, and two states whose ids differ only there are one vertex. A state of an integer type is its own id; the indexer of any other state does not take an integer. Any other state needs its own indexer:

```cpp
#include <cstdint>

#include "graph/graph.hpp"

using namespace xmotion;

struct Cell {
    int row;
    int col;
};

struct CellIndexer {
    int64_t operator()(const Cell& cell) const {
        return static_cast<int64_t>(cell.row) * 1000 + cell.col;
    }
};

using CellGraph = Graph<Cell, double, CellIndexer>;
```

### Transition

`Transition` is the cost an edge holds. What it must support depends on the search:

| Search | Requirements on `Transition` |
|---|---|
| `Dijkstra`, `AStar` | a default constructor, whose value is the cost of a path with no edge, an `operator+` that takes constant costs, an ordering, and `CostTraits<Transition>::infinity()` |
| `BFS`, `DFS`: `Search`, `TraverseAll`, `IsReachable` | a default constructor, which `SearchContext` needs; they read no edge cost |
| `BFS`, `DFS`: `SearchWithResult`, `SearchWithLimits`, `SearchMultiGoal` | a default constructor and an `operator+` that takes constant costs: they sum the costs of the path's edges |

The ordering is `operator<` by default. A caller can pass another comparator to the strategy; see [Custom search strategy](#custom-search-strategy).

One kind of cost outside the standard's requirements is tested and works from C++17 on: a cost that can be copied and has a deleted move constructor. The library copies such a cost where it moves another.

`CostTraits` (`include/graph/search/search_context.hpp`) gives the cost that stands for "not reached yet". Its primary template covers arithmetic types with `std::numeric_limits<T>::max()`. Any other cost type needs a specialization; see [Custom cost type](#custom-cost-type).

## Core Components

### Graph

`Graph` (`include/graph/graph.hpp`) is an adjacency list. It owns its vertices in one map:

```cpp
using VertexMapType = std::unordered_map<int64_t, std::unique_ptr<Vertex>>;
```

The key is the state's index. A vertex is found, added or removed through this map, and `vertex_iterator` wraps the map's iterator.

### Vertex

`Vertex` (`include/graph/vertex.hpp`) is a struct with public members:

| Member | Type | Meaning |
|---|---|---|
| `state` | `State` | the caller's data |
| `vertex_id` | `const int64_t` | the state's index |
| `edges_to` | `std::list<Edge>` | outgoing edges, in the order they were added |
| `vertices_from` | `std::list<Vertex*>` | the vertices that have an edge to this one |

A vertex cannot be copied or moved.

### Edge

`Edge` (`include/graph/edge.hpp`) is a struct with public members:

| Member | Type | Meaning |
|---|---|---|
| `src` | `Vertex*` | source vertex |
| `dst` | `Vertex*` | destination vertex |
| `cost` | `Transition` | the cost of the edge |

An undirected edge is two edges, one in each direction, or one edge if it joins a vertex to itself.

### Tree

`Tree` (`include/graph/tree.hpp`) is built on a `Graph` and keeps track of a root. It converts to no `Graph` that could change it; `AsGraph()` gives the read-only graph a search takes. Its header states which structural invariants it enforces and which members of `Graph` it offers. [ADR 0015](../adr/0015-a-tree-is-built-on-a-graph-and-is-not-one.md) records why.

## Memory Management

- The graph owns each vertex through a `std::unique_ptr` in the vertex map. Removing a vertex or destroying the graph frees it.
- A vertex owns its outgoing edges by value, in `edges_to`.
- An edge and a `vertices_from` entry hold raw `Vertex*` that own nothing. A `Vertex*` stays valid when the map rehashes, because the map holds the pointer and the vertex itself does not move. A `vertex_iterator` does not stay valid across a rehash.
- Removing a vertex removes the edges into it from its neighbours' `edges_to`, and removes it from the `vertices_from` of the vertices it pointed at.
- Copying a graph copies every vertex and edge, so the copy has vertices and edges of its own. Each vertex keeps its id: the copy does not call the `StateIndexer`. A state is copied as its type copies: for a state that is a pointer or a `std::shared_ptr`, both graphs then point to one object.

## Search Framework

All four searches keep the state of each vertex in a `SearchContext`, and their open list, queue or stack in the call. `Search` returns a `Path<State>`, which is a `std::vector<State>`. The other entry points return a result that holds one, or a `bool`.

| Class | Runs on | Header |
|---|---|---|
| `Dijkstra` | `SearchAlgorithm` with `DijkstraStrategy` | `search/dijkstra.hpp` |
| `AStar` | `SearchAlgorithm` with `AStarStrategy` | `search/astar.hpp` |
| `BFS` | its own loop on a `std::queue` | `search/bfs.hpp` |
| `DFS` | its own loop on a stack | `search/dfs.hpp` |

[Search Algorithms](search_algorithms.md) says when to use each one and what each guarantees.

### SearchAlgorithm and SearchStrategy

`SearchAlgorithm<Strategy, State, Transition, StateIndexer>` (`search/search_algorithm.hpp`) holds the loop that Dijkstra and A* share: take the vertex with the smallest priority from the open list, stop if the strategy's stop condition holds, which is by default that the vertex is the goal, and otherwise relax its successors. It expands each vertex at most once, with a strategy that keeps to its own fields: see [Custom search strategy](#custom-search-strategy).

The strategy supplies the parts that differ. `SearchStrategy` (`search/search_strategy.hpp`) is a CRTP base class: it forwards each call to a member function of the derived strategy, so the loop calls the strategy without a virtual call.

| The loop calls | The derived strategy implements | Purpose |
|---|---|---|
| `GetPriority` | `GetPriorityImpl` | the priority of a vertex in the open list |
| `InitializeVertex` | `InitializeVertexImpl` | set the costs of the start vertex |
| `AcceptsEdgeCost` | `AcceptsEdgeCostImpl` (optional) | whether the strategy can search over the cost of an edge; the loop throws `InvalidArgumentError` for one it refuses. The default accepts every cost |
| `RelaxVertex` | `RelaxVertexImpl` | update a successor's costs; return whether they improved |
| `ProcessVertex` | `ProcessVertexImpl` (optional) | a hook run when a vertex is expanded |
| `IsGoalReached` | `IsGoalReachedImpl` (optional) | the stop condition of `Search`, `SearchWithResult` and `SearchWithLimits`; the default compares with the goal. `SearchMultiGoal` does not ask it: it stops at the first of its goals |

The open list is a `DynamicPriorityQueue` with one entry per vertex. [Priority Queue](priority_queue.md) describes it, and [ADR 0001](../adr/0001-open-list-is-a-dynamic-priority-queue.md) records why. It keeps each vertex's slot number in that vertex's `SearchVertexInfo`, so a push or a pop looks nothing up; [ADR 0012](../adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) records why.

`BFS` and `DFS` need no priority, so they do not use `SearchAlgorithm`. [ADR 0004](../adr/0004-dfs-runs-on-its-own-stack.md) records why for `DFS`. Each has one loop, which takes its goal test and its limit test as template parameters (`search/traversal_support.hpp`); every search of the class runs it ([ADR 0013](../adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md)). The limit test is `traversal::SearchBudget`, which the limit loop of `SearchAlgorithm` asks too ([ADR 0014](../adr/0014-every-search-loop-asks-one-limit-test.md)).

### SearchContext

`SearchContext` (`search/search_context.hpp`) maps a vertex id to a `SearchVertexInfo`. The info holds what a search knows about that vertex: whether it was expanded (in a `BFS`, whether it was reached), its parent on the path, and its costs. It keeps these fields in place, so a search reads and writes them without a lookup; [ADR 0008](../adr/0008-search-fields-are-stored-in-place.md) records why. A caller can add attributes of its own under a name, which the info keeps in an `AttributeMap` (`attributes.hpp`). [Performance](../guides/performance.md) has what a search allocates.

The context also holds the start vertex id and the number of expansions. `Reset()` clears the values and keeps the entries. Every search calls it before anything else, also a search that then throws because its graph is null, or returns at once because its start is not in the graph. It clears only the entries handed out since the last `Reset()`; [ADR 0005](../adr/0005-reset-clears-what-the-last-search-touched.md) records why.

After a search, `ReconstructPath` follows the parent links from the goal back to the start. Its three-parameter form also sums the costs of the path's edges.

## Thread Safety

Searches that each use their own `SearchContext` can run at the same time on one graph, as long as no thread changes the graph. Changing a graph needs exclusive access. [Thread Safety](thread_safety.md) gives the rules in full.

```cpp
#include <cstdint>
#include <future>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

struct Location {
    int64_t id;
};

// Runs one search per goal, each on its own thread and its own context.
// get() throws what the search threw.
std::vector<Path<Location>> SearchAllGoals(const Graph<Location, double>& map,
                                           const Location& start,
                                           const std::vector<Location>& goals) {
    std::vector<std::future<Path<Location>>> searches;
    for (const Location& goal : goals) {
        searches.push_back(std::async(std::launch::async, [&map, &start, &goal]() {
            SearchContext<Location, double, DefaultIndexer<Location>> context;
            return Dijkstra::Search(map, context, start, goal);
        }));
    }
    std::vector<Path<Location>> paths;
    for (auto& search : searches) paths.push_back(search.get());
    return paths;
}
```

## Complexity

`V` is the number of vertices and `E` the number of edges. Hash map operations are counted at their average cost.

| Operation | Time | Why |
|---|---|---|
| `AddVertex`, `FindVertex` | O(1) | one hash map operation |
| `Graph::AddEdge` | O(out-degree of the source); O(1) where the edge adds one of its vertices | it first looks for the edge in the source's list, unless one of the vertices is new |
| `Tree::AddEdge` | as `Graph::AddEdge`; into a vertex the tree holds that has no parent, also one step for each vertex from the source up to the top of its branch | the walk up refuses an edge that would close a cycle |
| `RemoveEdge` | O(out-degree of the source + in-degree of the destination); O(1) where one of them is not in the graph | one scan of each list |
| `RemoveVertex` | the sum of the edge lists it has to scan | each neighbour's list is scanned for the vertex |
| A copy of a `Graph` or a `Tree` | O(V + E) | each vertex and edge is added once. No edge is looked for, because the graph that is copied holds none twice |
| `Dijkstra`, `AStar` | O((V + E) log V), and in `AStar` the time of the heuristic | one open-list operation per vertex and per relaxed edge. `AStar` estimates the start, and a vertex each time it finds a shorter way to it. It calls the heuristic once for each estimate, and `AStar::SearchMultiGoal` once for each entry of the goal list that names a vertex of the graph |
| `BFS`, `DFS` | O(V + E) | each vertex and edge is handled once |

A graph takes O(V + E) memory besides its hash table. The table grows with the vertices, and with the number `reserve()` is given; `AddVertices()` and `AddEdges()` size it for their whole batch, also where that names a vertex more than once. A copy sizes its own for the vertices it holds. A move assignment takes over the table of the source. Neither removing vertices nor `ClearAll()` makes the table smaller, and `ClearAll()` takes a time that follows its size. Assign a new graph to give it back. `AddVertex` takes O(V) when it makes the table grow; `reserve()` ahead of time avoids that. A `SearchContext` holds an entry for each vertex its searches have reached since it was made or cleared, also for one the graph has removed since: see [Context Reuse](../guides/performance.md#context-reuse).

## Extension Points

### Custom state type

A state needs an index. Give it an `id`, an `id_` or a `GetId()`, or pass an indexer as shown under [StateIndexer](#stateindexer).

### Custom cost type

```cpp
#include <cstdint>
#include <limits>

#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

// Cost compared by risk first, then by distance
struct RiskCost {
    int risk;
    double distance;

    RiskCost(int r = 0, double d = 0.0) : risk(r), distance(d) {}

    bool operator<(const RiskCost& other) const {
        if (risk != other.risk) return risk < other.risk;
        return distance < other.distance;
    }
    RiskCost operator+(const RiskCost& other) const {
        return RiskCost(risk + other.risk, distance + other.distance);
    }
};

namespace xmotion {
template <>
struct CostTraits<RiskCost> {
    static RiskCost infinity() {
        return RiskCost(std::numeric_limits<int>::max(),
                        std::numeric_limits<double>::max());
    }
};
}  // namespace xmotion

struct Waypoint {
    int64_t id;
};

xmotion::Path<Waypoint> SafestRoute(
    const xmotion::Graph<Waypoint, RiskCost>& graph, const Waypoint& start,
    const Waypoint& goal) {
    return xmotion::Dijkstra::Search(graph, start, goal);
}
```

Dijkstra and A* need every edge cost to be at least the zero cost `Transition{}`, and an addition that keeps the order. [Custom Comparators](../guides/advanced_features.md#custom-comparators) states each condition, and which cost types break one.

### Custom heuristic

A* takes a callable that returns the estimated cost from one state to another. The callable must be copyable: every entry point of `AStar` but `SearchMultiGoal` copies it. The search calls it through a `const` reference, so a functor whose call operator is not `const` does not compile, and neither does a lambda that has captures and is marked `mutable`. [Heuristic Requirements](search_algorithms.md#heuristic-requirements) says what the estimate must satisfy for the path to be a shortest one.

```cpp
#include <cmath>
#include <cstdint>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"

using namespace xmotion;

struct GridPoint {
    int64_t id;
    int x;
    int y;
};

double ManhattanDistance(GridPoint from, GridPoint to) {
    return std::abs(from.x - to.x) + std::abs(from.y - to.y);
}

Path<GridPoint> ShortestRoute(const Graph<GridPoint, double>& graph,
                              const GridPoint& start, const GridPoint& goal) {
    return AStar::Search(graph, start, goal, ManhattanDistance);
}
```

### Custom search strategy

A new best-first search is a class derived from `SearchStrategy` that implements `GetPriorityImpl`, `InitializeVertexImpl` and `RelaxVertexImpl`, passed to `SearchAlgorithm::Search`. `DijkstraStrategy` in `include/graph/search/dijkstra.hpp` is the shortest complete example.

A strategy keeps in a vertex's g cost the cost of the path from the start to that vertex: zero for the start, and the current vertex's g cost plus the edge cost when `RelaxVertexImpl` returns true. A strategy that orders the open list by something else keeps that key in the f cost and returns it from `GetPriorityImpl`. [ADR 0009](../adr/0009-the-g-cost-is-the-cost-of-the-path.md) records why.

The `total_cost` of a result does not come from the g cost. It is the sum of the costs of the edges of the returned path, read from the graph, whatever the strategy keeps in a vertex's costs. [ADR 0010](../adr/0010-total-cost-is-summed-from-the-edges-of-the-path.md) records why.

The functions of a strategy write costs, and attributes under names of their own. The parent, the checked mark and the open-list fields of a vertex belong to the search. The class comment in `include/graph/search/search_strategy.hpp` says what no longer holds for a strategy that changes them.

A strategy also carries the cost comparator. `MakeDijkstraStrategy` takes one, which lets a caller order a cost type that has no `operator<`.
