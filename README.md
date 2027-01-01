# libgraph: a C++ Graph Library

![GitHub Workflow Status](https://github.com/rxdu/libgraph/actions/workflows/ci.yml/badge.svg)
[![codecov](https://codecov.io/gh/rxdu/libgraph/branch/main/graph/badge.svg?token=09RJHODBCK)](https://codecov.io/gh/rxdu/libgraph)

A modern, header-only C++11 library for graph construction and pathfinding algorithms. Designed for high performance with thread-safe concurrent searches and generic cost types.

## Key Features

- **High Performance**: O(m+n) space complexity, a priority queue with decrease-key, the search state of each vertex kept in a reusable context
- **Thread-Safe**: Concurrent searches using external SearchContext, no race conditions
- **Generic**: Custom cost types, comparators, and state indexing - works with any data structure
- **Complete Algorithm Suite**: A*, Dijkstra, BFS and DFS share four entry points: `Search`, `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal`
- **Robust**: Comprehensive exception handling, structure validation, memory safety via RAII
- **Well-Documented**: Extensive API reference, tutorials, and working examples

### Generic State Types
```cpp
struct GameState {
    int x, y, health, ammo;
    int64_t GetId() const { return y*1000 + x; }  // Auto-detected by DefaultIndexer
};
Graph<GameState> game_world;
```

### Custom Cost Types
```cpp
struct TravelCost {
    double time, distance, comfort;
    bool operator<(const TravelCost& other) const { /* lexicographic comparison */ }
};
Graph<Location, TravelCost> multi_criteria_graph;
```
To search by such a cost, `Dijkstra` and `AStar` also need its `operator+` and a `CostTraits` specialization: see [Custom Cost Types](docs/guides/advanced_features.md#custom-cost-types).

### Performance Optimization
```cpp
graph.reserve(10000);           // Size the vertex table ahead of time
context.Reserve(10000);         // Size the search table ahead of time
graph.AddVertices(state_list);  // Batch operations
```

---

## Architecture Highlights

### Modern C++ Design Patterns
- **CRTP Strategy Pattern**: Zero-overhead polymorphism for search algorithms
- **RAII Memory Management**: Automatic cleanup with `std::unique_ptr`, no memory leaks
- **Template Metaprogramming**: Compile-time optimization and type safety
- **STL Compatibility**: Full iterator support, range-based for loops

### Template System
```cpp
template<typename State, typename Transition = double, typename StateIndexer = DefaultIndexer<State>>
class Graph;
```
- **State**: Your vertex data (locations, game states, etc.)
- **Transition**: Edge weights (distance, time, cost, custom types)
- **StateIndexer**: Automatic ID generation from states

### Performance Characteristics
Optimal space complexity O(m+n) using adjacency lists, besides a hash table that does not shrink when vertices are removed:

| **Operation** | **Time Complexity** | **Space** |
|---------------|-------------------|-----------|
| Add/Find Vertex | O(1) average | O(1) |  
| Add Edge | O(out-degree of the source) | O(1) |
| Search Algorithms | O((m+n) log n), and in `AStar` the [time of the heuristic](docs/design/architecture.md#complexity) | O(n) |
| Thread-Safe Search | the same | O(n) per context; one that is reused holds each vertex it has met |

### Thread Safety

**Concurrent read-only searches** are fully supported:
```cpp
// Each thread gets independent search context
void worker_thread(const Graph<Location>* graph) {
    try {
        SearchContext<Location> context;  // Thread-local state
        auto path = Dijkstra::Search(graph, context, start, goal);  // Thread-safe
    } catch (const std::exception& e) {
        // A search can throw, and an exception that leaves a std::thread ends the program
    }
}
```

**Thread-Safety Model:**
- **Graph**: Read-only access only during concurrent searches (const pointer accepted)
- **SearchContext**: Each concurrent search requires its own instance
- **Strategy objects**: A search changes nothing in one, so it can be shared across threads where its comparator and heuristic are safe to call from several
- **Overloads without a SearchContext**: Each makes a context for the call, so concurrent calls are safe; reuse a context of your own to keep its memory between searches

**Graph modifications** require external synchronization (by design for performance).

### Production Features

**Rich search results** with cost and diagnostics:
```cpp
auto result = Dijkstra::SearchWithResult(graph, context, start, goal);
if (result.found) {
    std::cout << "Cost: " << result.total_cost << ", Expanded: " << result.nodes_expanded;
}
```

**Bounded search** for real-time systems:
```cpp
auto limits = SearchLimits::MaxExpansions(1000);  // or SearchLimits::Timeout(50)
auto result = Dijkstra::SearchWithLimits(graph, context, start, goal, limits);
```
A timeout stops the steps of the search. The whole call can take longer: see [SearchLimits](docs/design/api.md#searchlimits). [Real-Time Planning](docs/guides/real_time_planning.md) shows how to plan under a deadline.

**Multi-goal search** (find nearest goal):
```cpp
std::vector<Location> goals = {charging_station1, charging_station2, charging_station3};
auto result = Dijkstra::SearchMultiGoal(graph, context, robot_position, goals);
// result.goal_index tells which goal was reached
```

---

## Build & Integration

### Requirements
- A **C++11** compiler. CI builds and tests the library with GCC 11 and 13 and with Clang 18, on Ubuntu 22.04 and 24.04. Older compilers and MSVC are not tested
- **Exceptions and run-time type information**, which the compilers have on by default. With `-fno-exceptions` or `-fno-rtti` no search compiles
- **CMake 3.10.2+** to build the samples and to install the library; **CMake 3.16+** to build the tests, which GoogleTest requires
- **Optional**: Doxygen for API documentation

### Integration Options

#### 1. Header-Only
```bash
git clone https://github.com/rxdu/libgraph.git
mkdir -p /your/project/include
cp -r libgraph/include/graph /your/project/include/
```
```cpp
#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"  // Ready to use!
```

#### 2. CMake Submodule
```cmake
# Add to your CMakeLists.txt
add_subdirectory(third_party/libgraph)
target_link_libraries(your_target PRIVATE xmotion::graph)
```
The library then builds no samples and installs none of its files with your project. Write `set(GRAPH_INSTALL ON)` before the `add_subdirectory` line if your project installs an export set, with `install(EXPORT ...)`, that holds a target linking the library. If it also exports that target from its build folder, with `export(EXPORT ...)`, export the library there as well: `export(EXPORT graphTargets NAMESPACE xmotion:: FILE ${CMAKE_BINARY_DIR}/graphTargets.cmake)`. A project that uses the exported files includes this one first. The options of the library's own build, such as `BUILD_TESTING` and `ENABLE_ASAN`, exist only when the library is the project being built.

#### 3. System Installation
```bash
mkdir build && cd build
cmake ..
sudo make install
```
```cmake
# In your project's CMakeLists.txt
find_package(graph REQUIRED)
target_link_libraries(your_app PRIVATE xmotion::graph)
```

#### 4. Debian Package Installation
```bash
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release .. && make -j4 && cpack
sudo dpkg -i graph_4.0.0_amd64.deb  # Adjust version as needed
```

### Build Examples and Tests
```bash
git clone --recursive https://github.com/rxdu/libgraph.git
cd libgraph
mkdir build && cd build
cmake -DBUILD_TESTING=ON ..
cmake --build .

# Run examples
./bin/simple_graph_demo
./bin/thread_safe_search_demo

# Run the unit tests
./bin/utests
```

### Your First Graph
```cpp
#include <string>

#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

struct Location { int id; std::string name; };

int main() {
    Location home{0, "Home"}, work{1, "Work"}, store{2, "Store"};

    // Create the graph and add weighted edges (distances in km)
    Graph<Location> map;
    map.AddEdge(home, work, 10.0);
    map.AddEdge(home, store, 3.0);
    map.AddEdge(store, work, 4.0);

    // Find the shortest path
    auto path = Dijkstra::Search(map, home, work);
    // Result: Home -> Store -> Work (7 km, shorter than the direct 10 km edge)
    return path.size() == 3 ? 0 : 1;
}
```

**[Complete Getting Started Guide →](docs/getting-started/quick_start.md)**

---

## Documentation

### **For New Users**
- **[Getting Started Guide](docs/getting-started/quick_start.md)** - From zero to working graph in 20 minutes
- **[API Reference](docs/design/api.md)** - `Graph`, `Tree`, the searches, their results and the search context
- **[Tutorial Series](docs/getting-started/tutorials/)** - Progressive learning path

### **For Advanced Users**
- **[Architecture Overview](docs/design/architecture.md)** - System design and template patterns
- **[Advanced Features](docs/guides/advanced_features.md)** - Custom costs, validation, thread safety
- **[Migrating from 3.x to 4.0](docs/guides/migrating_to_4.md)** - What 4.0.0 removes and what replaces it
- **[Search Algorithms Guide](docs/design/search_algorithms.md)** - Deep dive into A*, Dijkstra, BFS, DFS

### **For Contributors**
- **[Performance Testing](docs/guides/performance.md)** - Benchmarking and optimization
- **[Thread Safety Design](docs/design/thread_safety.md)** - Concurrent search architecture
- **[Search Framework](docs/design/architecture.md#search-framework)** - Modern strategy pattern implementation

---

## Contributing & Support

### Getting Help
- **[Complete Documentation](docs/)** - Comprehensive guides and tutorials
- **[Report Issues](https://github.com/rxdu/libgraph/issues)** - Bug reports and feature requests
- **[Discussions](https://github.com/rxdu/libgraph/discussions)** - Questions and community support

### Contributing
- **Fork & Pull Request** workflow for contributions
- **Follow existing code style** and patterns
- **Add tests** for new functionality
- **Update documentation** for public API changes

### License & Citation

This library is distributed under **MIT License**.

```bibtex
@misc{libgraph2025,
  title={libgraph: High-Performance C++ Graph Library},
  author={Ruixiang Du and contributors},
  year={2025},
  url={https://github.com/rxdu/libgraph}
}
```

**[→ Complete Roadmap & TODO List](TODO.md)**

---

**Built for the C++ community**
