# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

libgraph is a modern, header-only C++11 library for graph construction and pathfinding algorithms. It provides high-performance graph operations with thread-safe concurrent searches and support for generic cost types. The library implements a Graph class using an adjacency list representation with O(m+n) space complexity and provides a unified search framework with A*, Dijkstra, BFS, and DFS algorithms.

## Build Commands

### Basic Build
```bash
mkdir build && cd build
cmake ..
cmake --build .
```

### Build with Tests
```bash
mkdir build && cd build
cmake -DBUILD_TESTING=ON ..
cmake --build .
```

### Build with Coverage
```bash
mkdir build && cd build
cmake -DBUILD_TESTING=ON -DCOVERAGE_CHECK=ON ..
cmake --build .
```

### Run Tests
```bash
cd build
make test
# or run directly
./bin/utests
```

### Generate Documentation
```bash
cd docs
doxygen doxygen/Doxyfile
```

### Create Installation Package
```bash
cd build
cpack  # Creates .deb package
```

## Code Architecture

### Core Components

The library is organized around three main template classes in the `xmotion` namespace:

1. **Graph<State, Transition, StateIndexer>** (`include/graph/graph.hpp`)
   - Main graph class using adjacency list representation
   - Uses `std::unordered_map<int64_t, std::unique_ptr<Vertex>>` for vertex storage
   - Each vertex contains `std::list<Edge>` for edges
   - Supports directed and undirected graphs
   - Provides vertex/edge iterators for traversal

2. **Tree<State, Transition, StateIndexer>** (`include/graph/tree.hpp`)
   - Specialized graph structure for tree representations
   - Enforces tree properties (single parent, no cycles)

3. **Search Algorithms** (`include/graph/search/`)
   - `AStar`: A* pathfinding with custom heuristics
   - `Dijkstra`: Shortest path algorithm for weighted graphs
   - `BFS`: Breadth-first search for unweighted shortest paths
   - `DFS`: Depth-first search for graph traversal
   - All algorithms keep the state of each vertex in a `SearchContext`, and their open list, queue or stack in the call, so concurrent searches with a context each can share one graph that no thread changes
   - Dynamic priority queue implementation for efficient priority updates

### State Indexing System

The library uses a StateIndexer functor to generate unique indices for graph vertices:
- **DefaultIndexer** (`include/graph/impl/default_indexer.hpp`): Automatically works with states that have `GetId()`, `id_`, or `id`
- Custom indexers can be defined by implementing `operator()(State)` returning `int64_t`

### Priority Queue Implementation

Dijkstra and A* keep their open list in a priority queue with decrease-key; BFS and DFS run on their own queue and stack:
- **DynamicPriorityQueue** (`include/graph/impl/dynamic_priority_queue.hpp`): Supports priority updates, crucial for efficient graph searches

## Testing Structure

`docs/design/testing.md` says what each kind of test compares its result with, and how to run the tests.

- **Unit Tests** (`tests/unit_test/`): Core functionality tests using Google Test
  - Graph construction, modification, iteration
  - Search algorithm correctness
  - Priority queue operations
  - Tree operations
- **Allocation Tests** (`tests/unit_test/search_allocation_test.cpp`): Count the allocations of a search on a reused context, and make one allocation fail to see what a function leaves behind; built as `allocation_tests`, which CTest and the mutation check run
- **Floating-Point Environment Tests** (`tests/fenv/`): A search raises no overflow flag for a sum it refuses; built as `fenv_tests` with the option that makes the compiler keep the flags, which CTest and the mutation check run
- **x87 Tests** (`tests/x87/`): The range check of a path cost and the check of a heuristic value where a floating-point value is kept in a wider format than its type; built as `x87_tests` by GCC for x86 only, which CTest and the mutation check run
- **Timing Tests** (`tests/benchmark/`): Wall-clock and scaling measurements, built as `timing_tests` and run by hand; CTest does not run them. `search_bench` reports the time and allocations of one search
- **Test Support** (`tests/support/`): Graph generators and reference algorithms that share no code with the library, used to check search results
- **Development Programs** (`tests/devel_test/`): Programs that print their results; CTest runs them as smoke tests, except `test_unified_benchmarks`, which measures time
- **Package Tests** (`tests/package/`): A small project that CTest configures, builds and runs against the library, once added with `add_subdirectory` and once installed and found by version; CTest also installs it, to see that the library's files go with it only on request
- **C++11 Programs** (`tests/cxx11/`): `instantiation.cpp` instantiates the public templates and calls each search entry point as C++11 with warnings as errors; the unit tests compile as C++17 because GoogleTest requires it. `aligned_by_the_program.cpp` stores an over-aligned state in a program whose own `operator new` aligns for it
- **Must-Not-Compile Check** (`tests/compile_fail/check_compile_fail.py`): Compiles each case of `cases.cpp` and fails if one compiles; CTest runs it as `compile_fail` for C++11, as `compile_fail_gnu` for its GNU dialect, and as `compile_fail_cxx17` for C++17, where the cases that hold until C++14 must compile
- **Documentation Check** (`tests/docs/check_doc_snippets.py`): Compiles the docs' code blocks that include a library header, and compares a program's output with the output its page claims
- **Mutation Check** (`tests/mutation/mutation_check.py`): Plants known bugs one at a time and reports any that no test notices; CI runs it on `main` and on a pull request that changes the library or its tests
- **Fresh-Seed Check** (`tests/fresh_seeds/fresh_seed_check.py`): Repeats the random unit tests on new seeds; CI runs it every night

## Important Implementation Details

- The library is header-only; all implementation is in `.hpp` files
- Graph vertices are stored as pointers in an unordered_map for O(1) average access
- Edge lists use std::list for O(1) insertion
- The library exports as `xmotion::graph` when installed via CMake
- Namespace `xmotion` is used throughout to avoid naming conflicts
- Thread-safe concurrent searches using external `SearchContext`
- Support for custom cost types with `CostTraits` specialization
- RAII memory management with `std::unique_ptr` for exception safety
- Modern C++ design patterns including CRTP for zero-overhead polymorphism

## Documentation Structure

### Design (docs/design/)
- **api.md**: API reference covering the header files
- **architecture.md**: System design, template patterns, and implementation details
- **search_algorithms.md**: Guide to A*, Dijkstra, BFS, DFS with examples
- **priority_queue.md**: The open list's data structure and its cost in a search
- **thread_safety.md**: What may run concurrently and what may not
- **real_time.md**: Study of what keeps a search from real-time use, with its measurements and open questions
- **testing.md**: What each kind of test compares its result with, and how to run the tests

### Guides (docs/guides/)
- **advanced_features.md**: Custom costs, thread safety, performance optimization
- **performance.md**: Performance guidance
- **real_time_planning.md**: How to plan paths under a deadline, with a complete program
- **examples.md**: Application sketches across gaming, robotics, GPS, networks; they are not complete programs
- **migrating_to_4.md**: What 4.0.0 removes and what replaces each interface

### Getting Started (docs/getting-started/)
- **quick_start.md**: From installation to a first working graph
- **tutorials/01-basic-graph.md**: Fundamental operations
- **tutorials/02-pathfinding.md**: Search algorithms

### Decisions and Lessons
- **docs/adr/**: One record per design decision, with the alternatives it rejected
- **docs/LESSONS.md**: Lessons from past mistakes in this project

### Supporting Documentation
- **README.md**: Project overview with quick start
- **docs/index.md**: Documentation homepage
- **docs/doxygen/mainpage.md**: Main page for the Doxygen API documentation

## Documentation Standards

### File Naming Convention
- Use **underscores** for documentation files (e.g., `search_algorithms.md`, `advanced_features.md`)
- Maintain consistency across all documentation links

### Content Guidelines
- **Professional tone**: No emojis or casual language in technical documentation
- **Complete code examples**: All code snippets must be compilable and working. A block that includes a library header is compiled by `tests/docs/check_doc_snippets.py`
- **Progressive complexity**: Start simple, build to advanced concepts
- **Real-world focus**: Emphasize practical applications and use cases
- **Performance awareness**: Include complexity analysis and optimization guidance

### Cross-Reference Standards
- Link to related sections using relative paths
- Maintain up-to-date cross-references between documentation files
- Include file:line_number references for code locations when relevant

## Sample Code Structure

### Working Examples (sample/)
- **simple_graph_demo.cpp**: Basic graph construction and pathfinding
- **thread_safe_search_demo.cpp**: Concurrent search demonstrations
- **lexicographic_cost_demo.cpp**: Multi-criteria optimization with custom cost types
- **tuple_cost_demo.cpp**: std::tuple-based automatic lexicographic comparison
- **incremental_search_demo.cpp**: A graph grown one step at a time and searched after each step
- **graph_type_demo.cpp**: Graphs whose state is a value, a pointer and a `std::shared_ptr`, with their edges printed

### Code Quality Standards
- All sample code must compile and run successfully
- Include comprehensive error handling and validation
- Demonstrate best practices for memory management and thread safety
- Provide clear comments explaining design decisions and usage patterns