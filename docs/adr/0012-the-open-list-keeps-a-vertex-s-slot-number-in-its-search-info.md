# ADR 0012: The open list keeps a vertex's slot number in its search info

- **Status:** Accepted
- **Decided:** 2026-12-27, by the agent, under the project owner's instruction to fix the allocation a search makes for each vertex on a reused context. The owner has not reviewed the design below.

## Decision

`DynamicPriorityQueue` takes a fourth template parameter, `Positions`: the position store, which keeps the slot number of each element. The default, `MapPositions`, is the hash map the queue had, so a queue declared as before behaves as before.

The open list of `SearchAlgorithm` uses a store of its own, `OpenListPositions`. It keeps a vertex's slot number in that vertex's `SearchVertexInfo`, which the search already holds when it pushes the vertex. An open-list entry carries a pointer to the info.

`SearchVertexInfo::OpenListSlot()` gives the place of that number. The queue sets it back to 0 when the vertex is popped and, for the vertices still waiting, when the queue is destroyed, so it is 0 after a search that returned. (Corrected 2026-12-29: that holds for the vertices that search put in its open list. A number that a search ended by an exception left on another vertex stays, and a later search ignores it; `docs/design/api.md` states it so.) The number belongs to the info object: a copy, a move and `Reset()` leave it as it is, and the attribute functions do not list it.

The queue uses a number from a store only after checking it against its own record: the number `s` must be from 1 to the number of elements, and the queue's slot `s` must point back at the place the number came from. A number that fails the check counts as absent.

The open list is still a `DynamicPriorityQueue` with one entry per vertex and decrease-key, as [ADR 0001](0001-open-list-is-a-dynamic-priority-queue.md) decides.

## Context

A search on a context that an earlier search had filled allocated about once per vertex: 26,893 times for 22,500 vertices ([ADR 0008](0008-search-fields-are-stored-in-place.md), "Consequences"). A caller reuses a context so that a search in a real-time path does not allocate.

A program that recorded the call site of each allocation of one such search found 26,870 of them at one site on 2026-12-27: the node that the queue's `std::unordered_map` allocates for each `emplace`. The standard library allocates the node before it looks for the key, so a push that only lowered a priority allocated too. The other 23 allocations were the growth of the queue's arrays and its map's buckets, and the path.

## Measurements

Taken on 2026-12-27 with `tests/benchmark/search_bench.cpp`, built with g++ 13.3 at `-O2`. One search runs corner to corner on a 150 by 150 4-connected grid with random edge costs, 22,500 vertices. "Before" is v3.5.0. The allocation figures do not vary between runs.

| Search | Allocations before | Allocations after | Bytes allocated before | Bytes allocated after |
|---|---|---|---|---|
| Dijkstra, new context | 49,405 | 22,529 | 5,572,896 | 5,106,976 |
| Dijkstra, reused context | 26,893 | 17 | 685,168 | 39,248 |
| A*, new context | 50,119 | 22,527 | 5,589,744 | 5,106,624 |
| BFS, new context | 22,877 | 22,877 | 5,078,736 | 5,258,736 |

A new context still allocates one map entry per vertex it meets; that is what reusing a context avoids. `BFS` has no open list, and its bytes rise by the 8 bytes each info gained.

The 17 allocations that remain on a reused context are the open list's two arrays and their growth (6) and the path: the list of vertex ids that `ReconstructPath` builds by doubling (10) and the path it returns (1). (Corrected 2026-12-31: this record called the six the growth of the arrays, but every search allocates the two arrays before they grow.) The count grows with the logarithm of the search's size:

| Grid | Vertices | Allocations, Dijkstra on a reused context |
|---|---|---|
| 50 by 50 | 2,500 | 11 |
| 150 by 150 | 22,500 | 17 |
| 300 by 300 | 90,000 | 20 |
| 600 by 600 | 360,000 | 23 |

The times are from the same program on one x86-64 Linux machine. Each is the median of 31 searches, and each range is over three runs of the program, taken in turn with the other version.

| Search | Time before | Time after |
|---|---|---|
| Dijkstra, new context | 4.38 to 4.39 ms | 3.65 to 3.69 ms |
| Dijkstra, reused context | 3.85 to 3.88 ms | 3.14 to 3.19 ms |
| A*, new context | 4.94 to 4.96 ms | 4.24 to 4.28 ms |
| BFS, new context | 1.61 to 1.62 ms | 1.64 to 1.68 ms |

On a 300 by 300 grid, Dijkstra on a reused context went from 23.3 ms to 20.3 ms, in one run of 11 searches each.

## Why this design

- The slot number sits in memory the search already has in hand. A push or a pop allocates nothing and looks nothing up in a second hash table. (Corrected 2027-01-01: a push into a full heap allocates larger arrays, and a cost type adds what it allocates itself.)
- It is the textbook form of a heap with decrease-key: each item records where it is in the heap.
- One heap implementation serves both stores. The sift code, its tests and its planted bugs are shared.
- The queue clears the numbers it wrote, when an element leaves and when the queue is destroyed. No other code has to know that a search stopped with vertices waiting.
- The numbers sit in memory the queue does not own, so the queue does not trust them. A comparator or a cost assignment that throws during a sift loses the element being moved, and its number stays in its info. Without the check, the next search on that context wrote to the heap slot the stale number named, which could lie outside the heap; a test that makes a comparator throw crashed. With the check, memory safety does not depend on every number having been cleared.

## Alternatives rejected

- **Keep the map and give it an allocator that draws nodes from a pool.** The queue stays independent of the context. A push still hashes, and a queue made for each search still allocates its pool, unless the pool also moves into the context.
- **Look for the key before inserting it.** It removes the allocation of a push that lowers a priority, 4,370 of the 26,870, and keeps one for every vertex.
- **A second heap class for the search.** Two implementations of the sifts to test, and the open list would no longer be the `DynamicPriorityQueue` that ADR 0001 names.
- **Keep the slot number in the context's private entry, beside the info.** `SearchVertexInfo` would not change, but the search has a reference to the info and not to the entry, so each push would look the vertex up again.
- **Have `SearchContext::Reset()` clear the numbers.** Implemented first. A stale number then survives from the end of one search to the `Reset()` of the next, and its meaning depends on every search calling `Reset()` first.
- **Make the sifts restore the element when a comparison throws**, so that no number is ever left behind. It needs a handler in both sift loops and holds only for an element type whose move cannot throw. The check covers every way a number can go stale, with one comparison and one load for each push.

## Consequences

- `sizeof(SearchVertexInfo)` goes from 144 to 152 bytes with `double` costs on x86-64 with g++ 13.3.
- An open-list entry holds a pointer to a vertex's info. A context keeps an info at one address until `Clear()`, so the pointer holds for the search. A strategy that calls `Clear()` on the context during a search breaks it; none in the library does.
- A queue with a store that keeps its numbers outside the queue cannot be copied, and one object can be in one such queue at a time. `OpenListPositions` deletes its copy operations, so copying an open list does not compile.
- `DynamicPriorityQueue` has a destructor, and its move assignment first releases the elements the target held.
- After a search that an exception ended, a vertex's info may hold a number other than 0. A later search ignores it, and nothing else reads it.
- A store needs `Obtain`, `Release` and `ReleaseAll`. `Find` is needed only by `Update()` and `Contains()`, which the search does not call, so `OpenListPositions` has none.
- A search on a reused context still allocates a number of times that grows with the logarithm of its size. `TODO.md` holds what removing those would take.

## Verification

- `tests/unit_test/search_allocation_test.cpp` is a program of its own, `allocation_tests`, which CTest runs. It counts the allocations of five searches on a reused context over a grid of 10,000 vertices and allows 40. Against v3.5.0 each of the five made 12,036 or 12,046.
- `priority_queue_test.cpp` runs random pushes, updates and pops on a queue whose store keeps the numbers outside it, and checks after every operation that an object has a number exactly while it is in the queue. It also checks `Clear()`, both moves and the destructor, and that a queue ignores numbers it did not write: inside the heap, at its last slot, one past it and far outside it.
- `search_variants_test.cpp` makes a caller's comparator throw at each of the first 1,500 comparisons of a search in turn, and after each runs a search on the same context, which must return a shortest path. Before the check was added, this test crashed.
- `search_reference_test.cpp` checks after every search with an open list that no vertex keeps a slot number, on a new context and on a reused one.
- Planted bugs `h1` to `h9` are killed, and `q5` and `q8` were moved to the new code and are killed.
