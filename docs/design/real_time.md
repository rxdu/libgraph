# Real-time use of a search

**Status:** a study of release 4.0.0, made on 2027-01-01. Nothing below is decided or built. The open questions are at the end.

## Result

- **In a planning thread of its own, 4.0.0 can be used with a deadline**, if the program follows the four steps of "What a program can do with 4.0.0".
- **Inside a control loop that must never be late, 4.0.0 cannot be used.** It allocates, its look-ups have no bound that holds for every graph, and part of each call is outside the timeout.
- **Removing the allocations that `TODO.md` names would not change that.** In these measurements they are not what makes a call late.

## What a call does that has no fixed bound

The [guidance of ROS 2](https://docs.ros.org/en/jazzy/Tutorials/Demos/Real-Time-Programming.html) for real-time code is to keep page faults, allocation and blocking out of it. A search of this library takes no lock of its own. It allocates, and several of its steps grow with the graph.

"Warm" means that the context holds an entry for every vertex of the graph.

| Step of a call | What it grows with | Inside the timeout | Measured |
|---|---|---|---|
| `SearchContext::Reset()` at the start | the vertices the search before it met | no | 54 µs for 22,500 vertices, 0.46 ms for 90,000, 8.5 ms for 1,000,000 |
| First meeting with a vertex | one allocation each, and a larger table now and then | yes | 22,527 allocations for 22,500 vertices on a new context |
| Growth of the open list, the stack of `DFS`, the queue of `BFS` | the vertices that wait in it | yes, but one growth cannot be interrupted | next table |
| Two hash look-ups for each edge (`Graph::FindVertex()`, `SearchContext::GetSearchInfo()`) | normally constant; the number of vertices if their ids collide | yes | 1.1 ms becomes 407 ms, below |
| The path, with its cost | the edges of every vertex on the path | no | 100 vertices on the path: 21 µs with 100 edges each, 7.1 ms with 10,000 |
| The path, without its cost | the length of the path | no | 1 µs for 101 vertices |
| An exception, such as for a refused edge cost | the calls it leaves | no | 8 allocations |

`SearchMultiGoal` takes no limits, so a search for the nearest of several goals has no deadline at all. A search that reaches a limit returns no path.

### Allocations of one call on a warm context

| Search, corner to corner on a square grid | 22,500 vertices | 360,000 vertices |
|---|---|---|
| `Dijkstra`, `AStar` | 17, the largest 12 KB | 23, the largest 49 KB |
| `Dijkstra`, stopped by a limit | 4 | 8 |
| `BFS` | 365 | 5,641 |
| `DFS` | 33, the largest 0.5 MB | 41, the largest 8.4 MB |

### Ids that collide

The hash of an integer in the GNU C++ library is the integer itself. Ids that are all multiples of the table's size therefore share one bucket, and each look-up walks through all of them.

| Vertices | Ids 0, 1, 2, ... | Ids in steps of the table's size |
|---|---|---|
| 900 | 0.08 ms | 3.3 ms |
| 3,600 | 0.35 ms | 54 ms |
| 10,000 | 1.1 ms | 407 ms |

This is a worst case made on purpose. Seven usual ways to make an id from a cell's coordinates were tried on 300 by 300 cells. The largest bucket held 4 vertices, for `x * 1000000 + y`, and at most 2 for the other six. So it is unlikely in practice, and nothing in the library rules it out.

## How late a call is

`Dijkstra::SearchWithLimits()` with a timeout of 1 ms that passes, on a warm context. The figures are the time past that millisecond, median and largest.

| Vertices | The search before it met every vertex | The search before it was short |
|---|---|---|
| 22,500 | 56 µs, 86 µs | 17 µs, 20 µs |
| 90,000 | 466 µs, 785 µs | 12 µs, 17 µs |
| 1,000,000 | 8.5 ms, 9.9 ms | 21 µs, 25 µs |

The difference between the two columns is `Reset()`. A program that calls `Reset()` itself, once it has used the result, moves that time out of the next call.

## What makes the slow calls slow

The same Dijkstra search again and again, 22,500 vertices, 3,000 calls each, the variants in turn on one core. Times in ms.

| Variant | Median | 99.9% | Largest |
|---|---|---|---|
| A busy loop without the library | 3.24 | 3.31 | 3.34 |
| 4.0.0, a new context for each call | 3.81 | 6.49 | 7.82 |
| 4.0.0, warm context | 3.36 | 6.12 | 7.34 |
| 4.0.0, warm context, allocations served from a block made before | 3.22 | 5.52 | 7.38 |
| Prototype 1: open list and path kept between calls, no allocation | 2.99 | 5.77 | 7.60 |
| Prototype 2: a flat copy of the graph, no allocation and no hash table | 1.49 | 1.59 | 1.62 |

- **Observed:** with its allocations served from a block made before, 4.0.0 is 4% faster at the median, and its slowest call is as slow as before. Prototype 1 is 11% faster, part of which can come from the checks it leaves out. With the flat graph the slowest calls come close to the median.
- **Observed:** run alone and not in turn, 4.0.0 had a median of 3.09 ms and 7.30 ms at 99.9%, prototype 1 had 2.84 and 3.97, and prototype 2 had 1.42 and 1.55. The gain of prototype 1 at the slow end is thus not the same in every run; that of prototype 2 is.
- **Inferred, not measured:** the vertices, edges and entries of 4.0.0 are separate blocks of memory, and following them depends on the caches, which other programs share.
- **Observed:** four other threads that allocated and freed 1 to 8 MB blocks without a pause made `Dijkstra` 9% slower and `BFS` 29% slower at the median, and 1% and 7% slower at 99.9%. Prototype 2 was 2% slower at the median.

## What a program can do with 4.0.0

1. Warm the context once at the start, and again after vertices are added: call `context.Reserve(graph.GetVertexCount())`, then `context.GetSearchInfo(id)` for each vertex, then `context.Reset()`. A search then adds no entry (checked with the count of allocations and `Size()`). No search is needed for it. The comment of `SearchContext::Reserve()` and [Reserving](../guides/performance.md#reserving) do not say so; the comment says that only an earlier search can do it, which is wrong.
2. Run the search in a thread of its own, and hand the finished path to the control loop.
3. Use `SearchWithLimits()`, with a timeout shorter than the deadline by the time of the path.
4. Call `context.Reset()` once the result is used, before the next deadline starts.

`Dijkstra` and `AStar` then make 17 to 23 small allocations in a call. They cannot be avoided in 4.0.0.

## Ways forward

| | A. Recipe only | B. Repair the present search | C. A search of its own for real-time use |
|---|---|---|---|
| What is made | The four steps above, in the guide | The context keeps the open list; the caller gives the memory of the path; the reset counts against the timeout; `SearchMultiGoal` takes limits | A read-only flat copy of a graph, and a workspace whose memory is all made before the first search |
| Allocations in a call | 17 to 23 | 0 | 0 |
| Look-ups with a bound for every graph | no | no | yes: an array index for each edge |
| Time past a 1 ms timeout at 1,000,000 vertices, after a full search | 21 µs median if step 4 is followed, else 8.5 ms | 8.5 ms, unless the reset is made constant too | 1 µs median, 2 µs largest (prototype 2) |
| Time of a search | as now | at most 11% less (prototype 1) | less than half (prototype 2) |
| What it costs | Nothing in the library | Changes in the four present searches, each a risk to code that has just been released | New public types to keep. The copy takes 20 ms for 90,000 vertices and 253 ms for 1,000,000, and has to be made again when vertices or edges are added. It holds 116 MB for 1,000,000 vertices with its workspace |

C only adds to the interface, so a 4.x release can have it.

**Recommendation (the agent's): A now. C if a search has to run where it must never be late, or if a planning thread needs the speed. Not B:** it takes work in all four searches and still leaves the look-ups without a bound, so it does not reach what C does.

## Open questions

### Q40 (easy to change): Where the search runs

- **Options:** **a.** In a planning thread, with a deadline of some tens of milliseconds, where a late path is a nuisance and the robot goes on with the last one. **b.** Inside a loop that must never be late.
- **Recommendation (the agent's):** a. The control loop then depends on no search at all. With a, way A is enough, and C is a matter of speed.

### Q41 (easy to change): The graph

- **Options:** **a.** Its vertices and edges are fixed while the robot runs, and only costs change. **b.** Vertices or edges come and go while it runs.
- **Recommendation (the agent's):** none; it is a fact about the robot. With a, C copies once at the start. With b, the time of the copy counts, or C has to take changes in place, which this study did not look at. The number of vertices is needed as well.

### Q42 (hard to reverse): What a search gives at its deadline

- **Options:** **a.** No path, as now; the robot keeps its last one. **b.** The path to the best vertex reached so far. **c.** A path to the goal that is found early and improved while time is left, with a bound on how much longer than the shortest it is, as [ARA*](https://papers.nips.cc/paper/2382-ara-anytime-a-with-provable-bounds-on-sub-optimality) gives.
- **Recommendation (the agent's):** a for now. b and c change what a robot does when it is late, so they need a decision of their own.
- **Flips if:** the robot has no safe last path to go on with, as at its first plan or after an obstacle closes it.
- **Trace:** the robot drives along a path, a person steps into it, and the new search passes its deadline. Name what the robot does in the next second.

## How it was measured

- Release 4.0.0 (`7e068d6`), g++ 13.3, `-std=c++11 -O2`, Ubuntu 24.04, an Intel Core Ultra 5 235HX with 14 cores, otherwise idle. Square grids with four neighbours and costs from 1 to 5, corner to corner.
- The programs: `git show 766864a:tests/benchmark/real_time_study/<file>`. `sites.cpp` counts allocations, `latency.cpp` compares the variants, `deadline.cpp` measures the time past a timeout, `path.cpp` the path, `hash.cpp` the ids, and `more.cpp` the runs alone, the busy threads and the flat copy. `proto.hpp` holds the prototypes.
- **These are measurements and not bounds.** The kernel is the ordinary one of Ubuntu, without `PREEMPT_RT`, and the program had no real-time priority and did not lock its memory. Nothing ran on the computer of a robot.
- The prototypes returned the same path cost as 4.0.0 on the two grids of `latency.cpp`. They have had no other test. They check no edge cost, take `double` costs only, and stand for a design, not for code to release.
