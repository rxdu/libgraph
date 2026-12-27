# Migrating from 3.x to 4.0

Release 4.0.0 removes the interfaces that 3.x deprecated or labelled as legacy. This page lists each one with its replacement. A program that uses none of them compiles against 4.0.0 unchanged.

## Removed and Replaced

### `BfsStrategy`, `DfsStrategy`, `MakeBfsStrategy`, `MakeDfsStrategy`

`BFS` and `DFS` offer the searches these strategies ran through `SearchAlgorithm`.

| 3.x, through `SearchAlgorithm` with the strategy | 4.0 |
|---|---|
| `Search` | `BFS::Search`, `DFS::Search` |
| `SearchWithResult` | `BFS::SearchWithResult`, `DFS::SearchWithResult` |
| `SearchWithLimits` | `BFS::SearchWithLimits`, `DFS::SearchWithLimits` |
| `SearchMultiGoal` | `BFS::SearchMultiGoal`, `DFS::SearchMultiGoal` |

The class takes a vertex by state or by id where the strategy form took an iterator. [ADR 0013](../adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) lists what else differs: the order in which `DFS` takes a vertex's edges, which of two equally near goals `BFS` reaches, and how expansions are counted.

`include/graph/search/bfs.hpp` and `dfs.hpp` no longer include `search_algorithm.hpp` and `search_strategy.hpp`. A file that uses `SearchAlgorithm` or `SearchStrategy` includes those headers itself, or `dijkstra.hpp` or `astar.hpp`, which include them.
