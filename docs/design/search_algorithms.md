# Search Algorithms Guide

This comprehensive guide covers all search algorithms available in libgraph, their use cases, performance characteristics, and implementation details.

## Table of Contents

- [Algorithm Overview](#algorithm-overview)
- [Dijkstra's Algorithm](#dijkstras-algorithm)
- [A* Algorithm](#a-algorithm)
- [Breadth-First Search (BFS)](#breadth-first-search-bfs)
- [Depth-First Search (DFS)](#depth-first-search-dfs)
- [Results, Limits and Several Goals with BFS and DFS](#results-limits-and-several-goals-with-bfs-and-dfs)
- [Algorithm Comparison](#algorithm-comparison)
- [Custom Heuristics](#custom-heuristics)
- [Performance Optimization](#performance-optimization)
- [Advanced Usage Patterns](#advanced-usage-patterns)

## Algorithm Overview

libgraph provides four core search algorithms. `Dijkstra` and `AStar` share one loop, `SearchAlgorithm`; `BFS` and `DFS` each have their own. All four offer `Search`, `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal`, and keep the state of each vertex in a `SearchContext`. `Dijkstra` also has `SearchAll`, and `BFS` and `DFS` have `TraverseAll` and `IsReachable`.

### Common Interface

```cpp
// Basic usage (creates temporary SearchContext)
auto path = Algorithm::Search(graph, start, goal);

// Thread-safe usage (external SearchContext)
SearchContext<State> context;
auto path_with_context = Algorithm::Search(graph, context, start, goal);
```

`AStar::Search` also takes a comparator of costs after its heuristic. [Advanced Features](../guides/advanced_features.md#custom-comparators) says what the comparator must satisfy.

### Unified Framework Benefits

- **Consistent API** across all algorithms
- **Thread-safe concurrent searches** using external SearchContext
- **Interchangeable algorithms** - easy to switch based on requirements
- **Performance optimization** through shared infrastructure

## Dijkstra's Algorithm

Dijkstra's algorithm finds the shortest path between vertices in a weighted graph with non-negative edge weights. [Edge Costs a Search Refuses](../guides/advanced_features.md#edge-costs-a-search-refuses) says what a search does with a negative cost.

### When to Use Dijkstra

- **Optimal paths** in weighted graphs, up to [rounding](#rounding)
- **Non-negative edge weights** (requirement)
- **Single-source shortest paths** to all reachable vertices
- **No heuristic available** for A*

### Basic Usage

```cpp
#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

struct Location {
    int64_t id;
};

// The search makes a context of its own
Path<Location> ShortestRoute(const Graph<Location>& city_map,
                             const Location& home, const Location& work) {
    return Dijkstra::Search(city_map, home, work);
}

// With the caller's context: one per thread, reusable from search to search
Path<Location> ShortestRoute(const Graph<Location>& city_map,
                             SearchContext<Location>& context,
                             const Location& home, const Location& work) {
    return Dijkstra::Search(city_map, context, home, work);
}
```

### Advanced Usage

```cpp
// Multi-criteria optimization with custom cost type
struct TravelCost {
    double time_hours;
    double fuel_cost;
    double comfort_level;

    // TravelCost{} is the cost of a path with no edge. Its comfort is the
    // highest level, 10, so that operator+ keeps the comfort of the edges.
    TravelCost(double time = 0, double fuel = 0, double comfort = 10)
        : time_hours(time), fuel_cost(fuel), comfort_level(comfort) {}
    
    bool operator<(const TravelCost& other) const {
        // Lexicographic comparison: time > cost > comfort
        if (time_hours != other.time_hours) return time_hours < other.time_hours;
        if (fuel_cost != other.fuel_cost) return fuel_cost < other.fuel_cost;
        return comfort_level > other.comfort_level;  // Higher comfort preferred
    }
    
    TravelCost operator+(const TravelCost& other) const {
        return TravelCost(time_hours + other.time_hours,
                          fuel_cost + other.fuel_cost,
                          std::min(comfort_level, other.comfort_level));
    }
};

Graph<Location, TravelCost> travel_map;
SearchContext<Location, TravelCost> context;
auto optimal_travel = Dijkstra::Search(travel_map, context, start, goal);
```

A cost type of the caller's also needs a `CostTraits` specialization, which gives the cost of a vertex that no path has reached. [Advanced Features](../guides/advanced_features.md#multi-criteria-cost-types) shows one for a type like this, and [Custom Comparators](../guides/advanced_features.md#custom-comparators) says what the order and the addition must satisfy, and what rounding does to a floating-point member that is compared first.

### Performance Characteristics

- **Time Complexity**: O((V + E) log V) using binary heap
- **Space Complexity**: O(V) for distance tracking and priority queue
- **Optimal**: Finds a shortest path for non-negative weights, up to [rounding](#rounding)
- **Preprocessing**: None required

### Rounding

With a floating-point cost, sums are rounded, so the path that Dijkstra or A* returns can cost more than a shortest one. The roundings add up along a path, so the difference can grow with the number of its edges. It matters most for `float`: past 2^24, a sum of `float` costs no longer holds every whole number. The sums of an integer cost type are exact.

### Implementation Details

Dijkstra and A* run on `SearchAlgorithm` in `include/graph/search/search_algorithm.hpp`. `BFS` and `DFS` run their own loops, on a queue and on a stack. The open list of `SearchAlgorithm` is a [`DynamicPriorityQueue`](priority_queue.md), a binary heap with decrease-key. [ADR 0001](../adr/0001-open-list-is-a-dynamic-priority-queue.md) records why.

Each open-list entry holds a vertex and a copy of its priority, and the queue holds at most one entry per vertex. When a vertex in the open list is relaxed, pushing it again replaces its priority and moves the entry to its new position.

```cpp
// Simplified flow of SearchAlgorithm::PerformSearch with the Dijkstra strategy
open_list.Push({g[start], start});

while (!open_list.Empty()) {
    auto current = open_list.Pop().vertex;
    checked[current] = true;

    if (current == goal) return ReconstructPath(context, goal);

    for (const auto& edge : current->edges_to) {
        auto successor = edge.dst;
        if (checked[successor]) continue;

        auto new_cost = g[current] + edge.cost;
        if (new_cost < g[successor]) {
            g[successor] = new_cost;
            parent[successor] = current;
            open_list.Push({new_cost, successor});  // insert, or decrease-key
        }
    }
}
```

`Dijkstra`, `AStar`, `BFS` and `DFS` expand each vertex at most once, so `nodes_expanded` and `SearchLimits::max_expansions` count vertices. `BFS` counts each vertex it takes from its queue and `DFS` each vertex it reaches; both count the goal. `SearchContext::GetNodesExpanded()` returns the count.

## A* Algorithm

A* is an extension of Dijkstra that uses a heuristic function to guide the search toward the goal, often finding paths more efficiently.

### When to Use A*

- **Heuristic available** that estimates distance to goal
- **Single-pair shortest path** (specific start and goal)
- **Large search spaces** where heuristic can prune exploration
- **Consistent heuristic** required for optimality guarantee (see [Heuristic Requirements](#heuristic-requirements))

### Basic Usage

```cpp
#include <cmath>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"

using namespace xmotion;

struct Location {
    int64_t id;
    double x;
    double y;
};

// Heuristic: the straight-line distance to the goal
double EuclideanDistance(const Location& from, const Location& to) {
    double dx = from.x - to.x;
    double dy = from.y - to.y;
    return std::sqrt(dx * dx + dy * dy);
}

// The search makes a context of its own
Path<Location> ShortestRoute(const Graph<Location>& city_map,
                             const Location& home, const Location& work) {
    return AStar::Search(city_map, home, work, EuclideanDistance);
}

// With the caller's context: one per thread, reusable from search to search
Path<Location> ShortestRoute(const Graph<Location>& city_map,
                             SearchContext<Location>& context,
                             const Location& home, const Location& work) {
    return AStar::Search(city_map, context, home, work, EuclideanDistance);
}
```

### Heuristic Functions

The quality of the heuristic function significantly impacts A* performance:

```cpp
// Manhattan distance (good for grid-based movements)
double ManhattanDistance(const GridPoint& from, const GridPoint& to) {
    return std::abs(from.x - to.x) + std::abs(from.y - to.y);
}

// Euclidean distance (good for continuous 2D spaces)
double EuclideanDistance(const Point2D& from, const Point2D& to) {
    double dx = from.x - to.x;
    double dy = from.y - to.y;
    return std::sqrt(dx * dx + dy * dy);
}

// Chebyshev distance (good for 8-directional movement)
double ChebyshevDistance(const GridPoint& from, const GridPoint& to) {
    return std::max(std::abs(from.x - to.x), std::abs(from.y - to.y));
}

// Custom domain-specific heuristic
double NetworkLatency(const NetworkNode& from, const NetworkNode& to) {
    // Estimate based on geographical distance and network topology
    double geo_distance = GeographicalDistance(from, to);
    double topology_factor = GetTopologyFactor(from, to);
    return geo_distance * topology_factor;
}
```

### Heuristic Requirements

A* returns a shortest path when the heuristic `h` is consistent:

- `h(a) <= cost(a, b) + h(b)` for every edge from `a` to `b`
- `h(goal) == 0`

With a floating-point cost, sums and estimates are rounded, so the path can cost more than a shortest one; see [Rounding](#rounding).

A consistent heuristic is also admissible: it never overestimates the remaining cost. Admissible alone is not enough. A* expands each vertex once, so it cannot use a cheaper route that reaches a vertex after that vertex was expanded. [ADR 0002](../adr/0002-astar-requires-a-consistent-heuristic.md) has an example and the reason for this design.

A cost type or a comparator of the caller's has to meet further conditions, which [Custom Comparators](../guides/advanced_features.md#custom-comparators) states.

Straight-line distance is consistent when every edge costs at least the straight-line distance between its two vertices. The library does not check that the heuristic is consistent. For an arithmetic cost type it checks each value the heuristic returns: `AStar` throws `InvalidArgumentError` for one that is negative, NaN or infinite, see [Heuristic Values a Search Refuses](../guides/advanced_features.md#heuristic-values-a-search-refuses).

The sketch below samples states to test the weaker property, admissibility:

```cpp
class HeuristicValidator {
public:
    template<typename State, typename HeuristicFunc>
    static bool IsAdmissible(const Graph<State>& graph, 
                           HeuristicFunc heuristic,
                           const State& goal,
                           size_t sample_size = 1000) {
        // Sample random states and check if heuristic <= actual distance
        for (size_t i = 0; i < sample_size; ++i) {
            State random_state = SampleRandomState(graph);
            
            double heuristic_estimate = heuristic(random_state, goal);
            double actual_distance = DijkstraDistance(graph, random_state, goal);
            
            if (heuristic_estimate > actual_distance + EPSILON) {
                return false;  // Heuristic overestimates
            }
        }
        return true;
    }
};
```

### Performance Characteristics

- **Time Complexity**: O((V + E) log V)* - can be much better with good heuristics. The [time of the heuristic](architecture.md#complexity) comes on top: with many goals, `SearchMultiGoal` can spend most of its time there
- **Space Complexity**: O(V) for search state
- **Optimal**: With a consistent heuristic, always finds an optimal path, up to [rounding](#rounding)
- **Efficiency**: Often explores fewer nodes than Dijkstra

### Advanced A* Techniques

#### Weighted A* (A* with inadmissible heuristic)

```cpp
template<typename State, typename HeuristicFunc>
std::vector<State> WeightedAStar(const Graph<State>& graph,
                                const State& start,
                                const State& goal,
                                HeuristicFunc heuristic,
                                double weight = 1.5) {
    
    auto weighted_heuristic = [&heuristic, weight](const State& from, const State& to) {
        // May overestimate for faster search. A* refuses an infinite estimate,
        // and the largest finite value, for a dead end, is infinite once scaled
        return std::min(weight * heuristic(from, to),
                        std::numeric_limits<double>::max());
    };
    
    SearchContext<State> context;
    return AStar::Search(graph, context, start, goal, weighted_heuristic);
}
```

This section used to show a bidirectional A* built on a member `SearchContext::priority_queue`; a context has no such member and the library has no bidirectional search, so the sketch is withdrawn.

## Breadth-First Search (BFS)

BFS finds the shortest path by number of edges (unweighted shortest path) using systematic level-by-level exploration.

`BFS` runs on its own queue and finds a path without reading an edge cost, so `Search`, `TraverseAll` and `IsReachable` ask of the cost type only what a `SearchContext` asks: a default constructor and a copy assignment. The entry points that return a cost [need `operator+` too](#results-limits-and-several-goals-with-bfs-and-dfs). After a `BFS` search, each vertex reached is checked in the `SearchContext` and, but for the start, has the vertex it was first reached from as its parent; its costs are unset. `SearchContext::ReconstructPath(graph, goal_id, path_cost)` gives the cost of a path it found. [ADR 0011](../adr/0011-bfs-and-dfs-leave-no-costs-in-the-context.md) records why.

### When to Use BFS

- **Unweighted graphs** or when all edges have equal cost
- **Shortest path by edge count** is desired
- **Level-order traversal** of graph structure
- **Finding all vertices at specific distance**

### Basic Usage

```cpp
#include "graph/graph.hpp"
#include "graph/search/bfs.hpp"

using namespace xmotion;

struct State {
    int64_t id;
};

// The path with the fewest edges. The search makes a context of its own.
Path<State> FewestHops(const Graph<State>& graph, const State& start,
                       const State& goal) {
    return BFS::Search(graph, start, goal);
}

// With the caller's context: one per thread, reusable from search to search
Path<State> FewestHops(const Graph<State>& graph, SearchContext<State>& context,
                       const State& start, const State& goal) {
    return BFS::Search(graph, context, start, goal);
}
```

### Advanced BFS Applications

```cpp
// Find all vertices at specific distance
template<typename State>
std::vector<State> FindVerticesAtDistance(const Graph<State>& graph, 
                                        const State& center, 
                                        size_t distance) {
    std::queue<std::pair<State, size_t>> queue;
    std::unordered_set<int64_t> visited;
    std::vector<State> result;
    
    if (graph.GetVertex(center) == nullptr) return result;
    
    DefaultIndexer<State> indexer;
    queue.push({center, 0});
    visited.insert(indexer(center));
    
    while (!queue.empty()) {
        State current_state = queue.front().first;
        size_t current_distance = queue.front().second;
        queue.pop();
        
        if (current_distance == distance) {
            result.push_back(current_state);
            continue;  // Don't explore further from this vertex
        }
        
        if (current_distance < distance) {
            auto* vertex = graph.GetVertex(current_state);
            for (const auto& edge : vertex->edges_to) {
                State neighbor = edge.dst->state;
                int64_t neighbor_id = indexer(neighbor);
                
                if (visited.find(neighbor_id) == visited.end()) {
                    visited.insert(neighbor_id);
                    queue.push({neighbor, current_distance + 1});
                }
            }
        }
    }
    
    return result;
}

// Multi-source BFS: for each vertex, the facility that reaches it over the
// fewest edges. The search follows edges forward, from the facilities. For
// the nearest facility that a vertex can go to, call it on a graph with
// every edge reversed; with undirected edges the two are the same.
template<typename State>
std::unordered_map<int64_t, State> FindNearestFacilities(
    const Graph<State>& graph,
    const std::vector<State>& facilities) {
    
    std::queue<std::pair<State, State>> queue;  // {current, nearest_facility}
    std::unordered_map<int64_t, State> nearest_facility;
    DefaultIndexer<State> indexer;
    
    // Initialize with all facilities
    for (const auto& facility : facilities) {
        if (graph.GetVertex(facility) == nullptr) continue;  // Not in the graph
        if (nearest_facility.emplace(indexer(facility), facility).second) {
            queue.push({facility, facility});
        }
    }
    
    while (!queue.empty()) {
        State current_state = queue.front().first;
        State facility = queue.front().second;
        queue.pop();
        
        auto* vertex = graph.GetVertex(current_state);
        for (const auto& edge : vertex->edges_to) {
            State neighbor = edge.dst->state;
            int64_t neighbor_id = indexer(neighbor);
            
            if (nearest_facility.emplace(neighbor_id, facility).second) {
                queue.push({neighbor, facility});
            }
        }
    }
    
    return nearest_facility;
}
```

### Performance Characteristics

- **Time Complexity**: O(V + E) - visits each vertex and edge once
- **Space Complexity**: O(V) for queue and visited set
- **Optimal**: For unweighted graphs (minimum edge count)
- **Complete**: Always finds solution if one exists

## Depth-First Search (DFS)

DFS explores as far as possible along each branch before backtracking, useful for graph traversal and structural analysis.

### Order of Exploration

`DFS` takes a vertex's edges in the order they were added to the graph, so it reaches vertices in the order a recursive depth-first search does. `DFS::Search` returns the first path found in that order, which is not the shortest in general. For the fewest edges, use `BFS::Search`.

`DFS` runs on its own stack and finds a path without reading an edge cost, so `Search`, `TraverseAll` and `IsReachable` ask of the cost type only what a `SearchContext` asks: a default constructor and a copy assignment. The entry points that return a cost [need `operator+` too](#results-limits-and-several-goals-with-bfs-and-dfs). After `DFS::TraverseAll`, each vertex reached is checked in the `SearchContext` and, but for the start, has the vertex it was first reached from as its parent. [ADR 0004](../adr/0004-dfs-runs-on-its-own-stack.md) records why.

### When to Use DFS

- **Graph traversal** and exploration
- **Topological sorting** of DAGs
- **Cycle detection** in graphs
- **Connected component analysis**
- **Path existence** queries (not necessarily shortest)

### Basic Usage

```cpp
#include "graph/graph.hpp"
#include "graph/search/dfs.hpp"

using namespace xmotion;

struct State {
    int64_t id;
};

// A path, not necessarily a shortest one. The search makes a context of its own.
Path<State> AnyPath(const Graph<State>& graph, const State& start,
                    const State& goal) {
    return DFS::Search(graph, start, goal);
}

// With the caller's context: one per thread, reusable from search to search
Path<State> AnyPath(const Graph<State>& graph, SearchContext<State>& context,
                    const State& start, const State& goal) {
    return DFS::Search(graph, context, start, goal);
}
```

### Advanced DFS Applications

```cpp
// Both functions keep the branch they follow on a stack of their own. A
// recursive form overflows the call stack where a branch is long.

// Topological sort using DFS
template<typename State>
std::vector<State> TopologicalSort(const Graph<State>& graph) {
    using Vertex = typename Graph<State>::Vertex;
    struct Step {
        const Vertex* vertex;
        typename Vertex::const_edge_iterator next_edge;
    };
    
    std::vector<State> result;
    std::unordered_map<int64_t, bool> finished;  // false while on the branch
    std::vector<Step> branch;
    
    for (const auto& root : graph.vertices()) {
        if (!finished.insert({root.vertex_id, false}).second) continue;
        branch.push_back({&root, root.edge_begin()});
        
        while (!branch.empty()) {
            const Vertex* vertex = branch.back().vertex;
            if (branch.back().next_edge == vertex->edge_end()) {
                finished[vertex->vertex_id] = true;
                result.push_back(vertex->state);  // After all of its neighbors
                branch.pop_back();
                continue;
            }
            
            const Vertex* neighbor = &*(branch.back().next_edge++)->dst;
            auto entry = finished.insert({neighbor->vertex_id, false});
            if (entry.second) {
                branch.push_back({neighbor, neighbor->edge_begin()});
            } else if (!entry.first->second) {
                throw std::runtime_error("Graph contains cycle - topological sort impossible");
            }
        }
    }
    
    std::reverse(result.begin(), result.end());  // Reverse for correct order
    return result;
}

// Find strongly connected components using Tarjan's algorithm
template<typename State>
std::vector<std::vector<State>> FindStronglyConnectedComponents(const Graph<State>& graph) {
    using Vertex = typename Graph<State>::Vertex;
    struct VertexInfo {
        size_t index;
        size_t lowlink;
        bool on_stack;
    };
    struct Step {
        const Vertex* vertex;
        typename Vertex::const_edge_iterator next_edge;
    };
    
    std::unordered_map<int64_t, VertexInfo> infos;  // The vertices met so far
    std::vector<const Vertex*> stack;               // Those without a component yet
    std::vector<Step> branch;
    std::vector<std::vector<State>> components;
    
    auto enter = [&](const Vertex* vertex) {
        const size_t index = infos.size();
        infos[vertex->vertex_id] = VertexInfo{index, index, true};
        stack.push_back(vertex);
        branch.push_back({vertex, vertex->edge_begin()});
    };
    
    for (const auto& root : graph.vertices()) {
        if (infos.count(root.vertex_id) > 0) continue;
        enter(&root);
        
        while (!branch.empty()) {
            const Vertex* vertex = branch.back().vertex;
            VertexInfo& info = infos[vertex->vertex_id];
            
            if (branch.back().next_edge != vertex->edge_end()) {
                const Vertex* neighbor = &*(branch.back().next_edge++)->dst;
                auto met = infos.find(neighbor->vertex_id);
                if (met == infos.end()) {
                    enter(neighbor);
                } else if (met->second.on_stack) {
                    info.lowlink = std::min(info.lowlink, met->second.index);
                }
                continue;
            }
            
            branch.pop_back();
            if (!branch.empty()) {
                VertexInfo& parent = infos[branch.back().vertex->vertex_id];
                parent.lowlink = std::min(parent.lowlink, info.lowlink);
            }
            
            // If the vertex is the root of a component, the stack holds it from there on
            if (info.lowlink == info.index) {
                std::vector<State> component;
                const Vertex* member;
                do {
                    member = stack.back();
                    stack.pop_back();
                    infos[member->vertex_id].on_stack = false;
                    component.push_back(member->state);
                } while (member != vertex);
                components.push_back(std::move(component));
            }
        }
    }
    
    return components;
}
```

### Performance Characteristics

- **Time Complexity**: O(V + E) - visits each vertex and edge once
- **Space Complexity**: O(V) for its stack; the search does not recurse
- **Not Optimal**: Does not guarantee shortest paths
- **Complete**: Finds a solution if one exists

## Results, Limits and Several Goals with BFS and DFS

`BFS` and `DFS` each offer three searches beside `Search`. All three run the loop that `Search` runs.

| Entry point | Returns |
|---|---|
| `SearchWithResult` | the path of `Search`, the sum of its edge costs, and the number of expansions |
| `SearchWithLimits` | the same, from a search stopped at a number of expansions or a timeout |
| `SearchMultiGoal` | the path to the first of several goals the search reaches, and which goal that is |

```cpp
#include <cstdint>
#include <iostream>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"

using namespace xmotion;

struct Room {
    int64_t id;
};

int main() {
    // 0 -> 1 -> 2 -> 3 and 0 -> 4. The edge from 0 to 1 is added first.
    Graph<Room> rooms;
    rooms.AddEdge(Room{0}, Room{1}, 2.0);
    rooms.AddEdge(Room{0}, Room{4}, 5.0);
    rooms.AddEdge(Room{1}, Room{2}, 2.0);
    rooms.AddEdge(Room{2}, Room{3}, 2.0);

    SearchContext<Room, double, DefaultIndexer<Room>> context;

    auto result = BFS::SearchWithResult(rooms, context, Room{0}, Room{3});
    std::cout << "BFS to room 3: cost " << result.total_cost << ", "
              << result.nodes_expanded << " expansions\n";

    auto limited = BFS::SearchWithLimits(rooms, context, Room{0}, Room{3},
                                         SearchLimits::MaxExpansions(2));
    std::cout << "With two expansions: found " << limited.found
              << ", limit reached " << limited.limit_reached << "\n";

    const std::vector<Room> exits = {Room{3}, Room{4}};
    auto nearest = BFS::SearchMultiGoal(rooms, context, Room{0}, exits);
    auto first = DFS::SearchMultiGoal(rooms, context, Room{0}, exits);
    std::cout << "BFS stops at room " << nearest.goal_vertex_id
              << ", DFS at room " << first.goal_vertex_id << "\n";
    return 0;
}
```

**Expected Output:**
```
BFS to room 3: cost 6, 5 expansions
With two expansions: found 0, limit reached 1
BFS stops at room 4, DFS at room 3
```

The rules:

- **Cost.** `total_cost` is the sum of the costs of the path's edges, so the cost type needs `operator+`. `Search` does not need it. The search leaves no costs in the context.
- **Expansions.** `BFS` counts each vertex it takes from its queue, and the goal when it reaches it. `DFS` counts each vertex it reaches.
- **Limit.** A search whose start is not in the graph expands nothing, and so does a search of `Dijkstra`, `AStar`, `BFS` or `DFS`, or a `SearchMultiGoal` of `SearchAlgorithm`, for goals of which none is in the graph. Any other asks its limits only after it has expanded its start, and before it counts any later expansion. So `nodes_expanded` never exceeds `SearchLimits::max_expansions`, except that it is 1 for a limit of 0. A search that a limit stops returns no path and sets `limit_reached`. A `BFS` that reaches the goal with no expansion left reports the limit. With `found` and `limit_reached` both false, no vertex was left to expand: the goal cannot be reached. A strategy of your own for `SearchAlgorithm` decides itself which edges count and where a search ends, so that does not follow there.
- **Several goals.** `BFS` stops at a goal with the fewest edges from the start; of several that have as few, at the one it reaches first. `DFS` stops at the first goal in depth-first order, which is not the nearest in general. For the goal of the lowest path cost, use `Dijkstra::SearchMultiGoal`.
- **Goal list.** An identifier that names no vertex of the graph is skipped. `goal_index` is the position in the list of the first identifier that names the goal reached.

[ADR 0013](../adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) records why.

## Algorithm Comparison

### Performance Summary

| Algorithm | Time Complexity | Space Complexity | Optimality | Best Use Case |
|-----------|----------------|------------------|------------|---------------|
| **Dijkstra** | O((V+E) log V) | O(V) | Up to [rounding](#rounding) | Weighted shortest paths |
| **A*** | O((V+E) log V)*, and the heuristic | O(V) | With consistent h, up to rounding | Heuristic-guided search |
| **BFS** | O(V + E) | O(V) | Unweighted only | Minimum edge count |
| **DFS** | O(V + E) | O(V) | No | Graph traversal |

*A* can be significantly faster than Dijkstra with a good heuristic

### Decision Matrix

Choose your algorithm based on these criteria:

```cpp
// Decision helper function
template<typename State>
class AlgorithmSelector {
public:
    enum class GraphType { WEIGHTED, UNWEIGHTED };
    enum class PathType { SHORTEST, ANY, EXPLORATION };
    enum class HeuristicAvailable { YES, NO };
    
    static std::string RecommendAlgorithm(GraphType graph_type,
                                        PathType path_type,
                                        HeuristicAvailable heuristic) {
        
        if (path_type == PathType::EXPLORATION) {
            return "DFS";
        }
        
        if (graph_type == GraphType::UNWEIGHTED && path_type == PathType::SHORTEST) {
            return "BFS";
        }
        
        if (graph_type == GraphType::WEIGHTED && path_type == PathType::SHORTEST) {
            if (heuristic == HeuristicAvailable::YES) {
                return "A*";
            } else {
                return "Dijkstra";
            }
        }
        
        if (path_type == PathType::ANY) {
            return "DFS";  // Any path will do, a long one too
        }
        
        return "Dijkstra";  // Safe default
    }
};

// Usage example
auto recommendation = AlgorithmSelector<Location>::RecommendAlgorithm(
    AlgorithmSelector<Location>::GraphType::WEIGHTED,
    AlgorithmSelector<Location>::PathType::SHORTEST,
    AlgorithmSelector<Location>::HeuristicAvailable::YES
);
// Returns "A*"
```

## Custom Heuristics

### Designing Effective Heuristics

Good heuristics should be:

1. **Admissible**: Never overestimate the true cost
2. **Consistent**: required for optimal paths (see [Heuristic Requirements](#heuristic-requirements))
3. **Efficient**: Fast to compute
4. **Informative**: Provide good estimates to guide search

### Domain-Specific Examples

Only `NetworkHeuristic` below is consistent. With the other two, `AStar` can return a path that costs more than the shortest one.

```cpp
// Game AI pathfinding with obstacles
struct GameHeuristic {
    const std::unordered_set<GridPoint>& obstacles;
    
    double operator()(const GridPoint& from, const GridPoint& to) const {
        // Base Manhattan distance
        double base_distance = std::abs(from.x - to.x) + std::abs(from.y - to.y);
        
        // Penalty for proximity to obstacles (inadmissible but often effective)
        double obstacle_penalty = 0.0;
        for (const auto& obstacle : obstacles) {
            double dist_to_obstacle = ManhattanDistance(from, obstacle);
            if (dist_to_obstacle < 3.0) {  // Close to obstacle
                obstacle_penalty += (3.0 - dist_to_obstacle) * 0.5;
            }
        }
        
        return base_distance + obstacle_penalty;
    }
};

// Network routing where a link costs at least its length divided by its
// bandwidth. The largest bandwidth of any link gives a consistent estimate.
// The bandwidth at the vertex itself would not: the links after it can be
// faster.
struct NetworkHeuristic {
    double largest_bandwidth;  // Greater than zero
    
    double operator()(const NetworkNode& from, const NetworkNode& to) const {
        return GeographicalDistance(from, to) / largest_bandwidth;
    }
};

// Multi-level heuristic for hierarchical planning (not consistent: the
// estimate jumps where a path enters another region)
struct HierarchicalHeuristic {
    const Graph<HighLevelNode>& abstract_graph;
    
    double operator()(const DetailedNode& from, const DetailedNode& to) const {
        // Map detailed nodes to high-level representation
        HighLevelNode from_abstract = MapToAbstract(from);
        HighLevelNode to_abstract = MapToAbstract(to);
        
        if (from_abstract == to_abstract) {
            // Same high-level region - use detailed heuristic
            return DetailedDistance(from, to);
        } else {
            // Different regions - use abstract path length
            SearchContext<HighLevelNode> context;
            auto abstract_path = Dijkstra::Search(abstract_graph, context, 
                                                from_abstract, to_abstract);
            
            if (!abstract_path.empty()) {
                return CalculateAbstractPathCost(abstract_path);
            }
        }
        
        return std::numeric_limits<double>::max();  // No path in abstract graph
    }
};
```

## Performance Optimization

### Search Context Reuse

A reused context keeps an entry for every vertex id it has met. [Context Reuse](../guides/performance.md#context-reuse) says when to clear it.

```cpp
class OptimizedPathfinder {
private:
    SearchContext<Location> reusable_context_;
    
public:
    OptimizedPathfinder(size_t estimated_graph_size) {
        reusable_context_.Reserve(estimated_graph_size);
    }
    
    std::vector<Location> FindPath(const Graph<Location>& graph,
                                 const Location& start,
                                 const Location& goal) {
        return Dijkstra::Search(graph, reusable_context_, start, goal);
    }
    
    // Batch pathfinding with context reuse
    std::vector<std::vector<Location>> FindMultiplePaths(
        const Graph<Location>& graph,
        const std::vector<std::pair<Location, Location>>& queries) {
        
        std::vector<std::vector<Location>> results;
        results.reserve(queries.size());
        
        for (const auto& query : queries) {
            results.push_back(Dijkstra::Search(graph, reusable_context_, 
                                             query.first, query.second));
        }
        
        return results;
    }
};
```

### Algorithm Selection Based on Graph Properties

```cpp
template<typename State, typename Transition>
class AdaptivePathfinder {
public:
    std::vector<State> FindOptimalPath(const Graph<State, Transition>& graph,
                                     const State& start,
                                     const State& goal) {
        
        // Analyze graph properties
        size_t vertex_count = graph.GetVertexCount();
        double edge_density = CalculateEdgeDensity(graph);
        bool has_negative_weights = HasNegativeWeights(graph);
        
        SearchContext<State, Transition> context;
        
        // Select algorithm based on graph characteristics
        if (has_negative_weights) {
            throw std::invalid_argument("Negative weights not supported");
        }
        
        if (vertex_count < 100) {
            // Small graph - Dijkstra is fine
            return Dijkstra::Search(graph, context, start, goal);
        }
        
        if (edge_density < 0.1) {
            // Sparse graph - BFS might be appropriate for unweighted
            if (IsUnweighted(graph)) {
                return BFS::Search(graph, context, start, goal);
            }
        }
        
        // A* only where the straight line is a consistent heuristic: every edge
        // costs at least the distance between its two vertices, in the unit of
        // the costs. Otherwise its path need not be a shortest one
        if (HasSpatialCoordinates(start) && HasSpatialCoordinates(goal) &&
            EveryEdgeCostsAtLeastItsLength(graph)) {
            auto heuristic = [](const State& from, const State& to) {
                return EuclideanDistance(ExtractCoordinates(from), 
                                       ExtractCoordinates(to));
            };
            return AStar::Search(graph, context, start, goal, heuristic);
        }
        
        // Default to Dijkstra
        return Dijkstra::Search(graph, context, start, goal);
    }
};
```

## Advanced Usage Patterns

### Nearest State That Satisfies a Predicate

To find the closest state of a kind, such as the nearest hospital, collect the states that qualify and pass them to `Dijkstra::SearchMultiGoal`. One search stops at the nearest of them.

```cpp
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

template <typename State, typename Predicate>
MultiGoalResult<State, double> SearchNearestMatching(
    const Graph<State, double>& graph, const State& start, Predicate matches) {
    std::vector<State> goals;
    for (const auto& vertex : graph.vertices()) {
        if (matches(vertex.state)) goals.push_back(vertex.state);
    }

    SearchContext<State, double, DefaultIndexer<State>> context;
    return Dijkstra::SearchMultiGoal(graph, context, start, goals);
}

// Usage example
enum class LocationType { HOME, HOSPITAL };

struct Location {
    int64_t id;
    LocationType type;
};

MultiGoalResult<Location, double> NearestHospital(
    const Graph<Location, double>& graph, const Location& start) {
    return SearchNearestMatching(graph, start, [](const Location& loc) {
        return loc.type == LocationType::HOSPITAL;
    });
}
```

`result.found` says whether any matching state can be reached. `result.path` runs from the start to it, and `result.total_cost` is its cost.

### Path Post-processing

```cpp
#include <stdexcept>
#include <vector>

#include "graph/graph.hpp"

using namespace xmotion;

template <typename State>
class PathOptimizer {
public:
    // Remove waypoints that a direct edge makes unnecessary
    static std::vector<State> SmoothPath(const Graph<State, double>& graph,
                                         const std::vector<State>& original_path) {
        if (original_path.size() <= 2) return original_path;

        std::vector<State> smoothed_path;
        smoothed_path.push_back(original_path.front());

        size_t current = 0;
        while (current < original_path.size() - 1) {
            size_t farthest = current + 1;

            // Find the farthest waypoint a single edge reaches
            for (size_t test = current + 2; test < original_path.size(); ++test) {
                if (graph.HasEdge(original_path[current], original_path[test])) {
                    farthest = test;
                }
            }

            smoothed_path.push_back(original_path[farthest]);
            current = farthest;
        }

        return smoothed_path;
    }

    // Check that every step of the path is an edge of the graph
    static bool ValidatePath(const Graph<State, double>& graph,
                             const std::vector<State>& path) {
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            if (!graph.HasEdge(path[i], path[i + 1])) {
                return false;  // Gap in path
            }
        }
        return true;
    }

    // Sum the edge costs along the path
    static double CalculatePathCost(const Graph<State, double>& graph,
                                    const std::vector<State>& path) {
        double total_cost = 0.0;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            if (!graph.HasEdge(path[i], path[i + 1])) {
                throw std::runtime_error("Invalid path - missing edge");
            }
            total_cost += graph.GetEdgeWeight(path[i], path[i + 1]);
        }
        return total_cost;
    }
};
```

`SmoothPath` leaves out waypoints that a direct edge skips. Where no edge skips one, the path stays as it is. The smoothed path can cost more than the original, because a direct edge can cost more than the steps it replaces.

This comprehensive guide provides the foundation for effectively using all search algorithms in libgraph, from basic pathfinding to advanced optimization techniques.