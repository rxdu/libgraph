# DynamicPriorityQueue Design

`DynamicPriorityQueue` (`include/graph/impl/dynamic_priority_queue.hpp`) is a binary heap in which an element's priority can change after it is inserted.

Dijkstra and A* use it as their open list, as does `DfsStrategy`. Each open-list entry holds a vertex and a copy of its priority; see `OpenList` in `include/graph/search/search_algorithm.hpp`. [ADR 0001](../adr/0001-open-list-is-a-dynamic-priority-queue.md) records why the open list is this queue.

## Why priorities change

When Dijkstra or A* finds a shorter path to a vertex that is already in the open list, the vertex's priority drops. A queue with updates holds each vertex once. A queue without updates must hold a vertex once per priority it has had, and skip the older entries when they are popped.

## Data structure

```cpp
template <typename T, typename Comparator = std::less<T>,
          typename ItemIndexer = DefaultIndexer<T>>
class DynamicPriorityQueue {
  std::size_t element_num_;                                // number of elements
  std::vector<T> array_;                                   // the heap; slot 0 is unused
  std::vector<std::size_t*> position_;                     // per slot: where the map keeps this element's slot number
  std::unordered_map<int64_t, std::size_t> element_map_;   // slot number of each element, by item index
};
```

The element in slot `i` has its parent in slot `i / 2` and its children in slots `2i` and `2i + 1`. Slot 1 is the root, which `Pop()` returns.

`ItemIndexer` gives each element an `int64_t` that identifies it. Two elements with the same index are the same element; pushing the second replaces the first.

## Invariants

1. For every slot `i` from 1 to `element_num_`, `element_map_` maps the index of `array_[i]` to `i`.
2. For every such slot, `position_[i]` points at that map value.
3. `element_map_` has no entry for an element that is not in the heap.
4. No element is ordered before its parent.

A sift moves elements between slots. For each element it moves, it writes the new slot number through `position_`, which keeps invariant 1 without a map lookup. A pointer to a value of a `std::unordered_map` stays valid when the map rehashes, so invariant 2 holds as the map grows.

A member-wise copy would break invariant 2: the copy's pointers would point into the source's map. The copy operations therefore rebuild `position_` for the copy. A move keeps the map's elements where they are, and leaves the source empty.

## Operations

| Operation | What it does | Time | Map lookups |
|---|---|---|---|
| `Push(element)` | inserts the element, or replaces the one with the same index and restores the order | O(log n) | 1 |
| `Update(element)` | replaces the element with the same index and restores the order; does nothing if there is none | O(log n) | 1 |
| `Pop()` | removes and returns the root | O(log n) | 1 |
| `Peek()` | returns the root | O(1) | 0 |
| `Contains(element)` | says whether an element with this index is in the queue | O(1) average | 1 |
| `Clear()` | removes every element | O(n) | 0 |

`Pop()` and `Peek()` on an empty queue return a default-constructed `T`.

The constructor that takes a vector builds the heap in O(n). Where two elements of the vector have the same index, the later one replaces the earlier, as with `Push()`.

`Update` sifts the element up and then down from where it landed; at most one of the two moves it. It does not choose a direction by comparing the new element with the stored one, because a comparator that reads the priority from outside the element sees the same priority on both.

The comparator may read the priority from the element or from outside it. If it reads from outside, call `Push()` or `Update()` for an element after every change to its priority, before any other queue operation.

The queue uses O(n) memory: the heap, one pointer per slot, and the position map.

## Cost in a search

Measured on 2026-12-25 with g++ 13.3 at `-O2 -DNDEBUG` on one x86-64 Linux machine. The queue operations of one Dijkstra search were recorded (28,334 pushes and 22,500 pops, corner to corner on a 150 by 150 8-connected grid with random cell weights) and replayed on a queue alone. Each figure is the median of 31 replays; three repetitions agreed within 0.1 ms.

| Queue | Time for the recorded operations |
|---|---|
| `DynamicPriorityQueue` through v3.3.0, which looked up the position map for every element a sift moved | 2.9 ms |
| `DynamicPriorityQueue` now | 1.5 ms |
| `std::priority_queue` with lazy deletion | 1.1 ms |

The whole search took 28 ms before the change and 27 ms after it. Most of the rest was the per-vertex search state, which [ADR 0008](../adr/0008-search-fields-are-stored-in-place.md) has since moved in place; it gives the times of a whole search now. The programs that recorded and replayed the queue operations are not in the repository.

## Example

```cpp
#include <cstdint>
#include <iostream>

#include "graph/impl/dynamic_priority_queue.hpp"

using namespace xmotion;

struct Task {
    int64_t id;
    double cost;
};

struct CheaperFirst {
    bool operator()(const Task& a, const Task& b) const { return a.cost < b.cost; }
};

int main() {
    DynamicPriorityQueue<Task, CheaperFirst> queue;
    queue.Push(Task{1, 5.0});
    queue.Push(Task{2, 3.0});
    queue.Push(Task{3, 8.0});

    queue.Push(Task{3, 1.0});  // task 3 is in the queue: its cost drops to 1.0

    while (!queue.Empty()) {
        const Task task = queue.Pop();
        std::cout << task.id << " " << task.cost << "\n";  // 3 1, then 2 3, then 1 5
    }
    return 0;
}
```

## Tests

`tests/unit_test/priority_queue_test.cpp` compares every pop with a linear scan over a plain map, under random pushes, priority changes in both directions and pops. It does so with the priority inside the element and outside it, and for a copied and a moved queue. [Testing](testing.md) describes the approach, and `tests/mutation/mutation_check.py` plants eight bugs in the queue (`q1` to `q8`).
