# DynamicPriorityQueue Design

`DynamicPriorityQueue` (`include/graph/impl/dynamic_priority_queue.hpp`) is a binary heap in which an element's priority can change after it is inserted.

`Pop()` and `Peek()` give the element that the comparator orders before every other. With a less-than comparator, the default, that is the smallest element. `std::priority_queue` is the other way round: with the same comparator it gives the largest.

Dijkstra and A* use it as their open list. Each open-list entry holds a vertex, a copy of its priority and a pointer to its search info; see `OpenList` in `include/graph/search/search_algorithm.hpp`. [ADR 0001](../adr/0001-open-list-is-a-dynamic-priority-queue.md) records why the open list is this queue.

## Why priorities change

When Dijkstra or A* finds a shorter path to a vertex that is already in the open list, the vertex's priority drops. A queue with updates holds each vertex once. A queue without updates must hold a vertex once per priority it has had, and skip the older entries when they are popped.

## Data structure

```cpp
template <typename T, typename Comparator = std::less<T>,
          typename ItemIndexer = DefaultIndexer<T>,
          typename Positions = MapPositions<T, ItemIndexer>>
class DynamicPriorityQueue {
  std::size_t element_num_;              // number of elements
  std::vector<T> array_;                 // the heap; slot 0 is unused
  std::vector<std::size_t*> position_;   // per slot: where the store keeps this element's slot number
  Positions positions_;                  // the position store: the slot number of each element
};
```

The element in slot `i` has its parent in slot `i / 2` and its children in slots `2i` and `2i + 1`. Slot 1 is the root, which `Pop()` returns.

## Position store

The position store keeps one `std::size_t` for each element of the queue: its slot number. It keeps the number at an address that does not change while the element is in the queue.

The queue uses a number from the store only after checking it against `position_`: an element is in the queue when its number `s` is from 1 to `element_num_` and `position_[s]` points at that number. A store may keep the numbers in memory the queue does not own, where a caller, or a queue that an exception ended during a sift, can leave one. Such a number fails the check, and the element counts as not in the queue.

| Function of a store | What it does | Needed by |
|---|---|---|
| `Obtain(element)` | returns where the element's number is kept; makes a place that holds 0 if there is none | `Push()`, the vector constructor, a copy |
| `Release(element, position)` | the element leaves the queue | `Pop()` |
| `ReleaseAll(positions, count)` | every element leaves the queue | `Clear()`, the destructor, a move |
| `Find(element)` | returns where the number is kept, or null if the element is not in the queue | `Update()`, `Contains()` |

The queue makes its store with the default constructor of the store, or, where the queue is given an indexer, from that indexer. A store needs the constructor that the program uses.

A copy of a store has numbers of its own, because a queue and its copy each change theirs. A store that keeps the numbers in the objects the elements refer to cannot give a copy that, and deletes its copy operations.

A move of a store keeps each number at its address, because a moved queue goes on using the addresses it has. A store that keeps the numbers in itself, and declares a destructor or its copy operations and no move, is copied where it is moved, and the copy holds the numbers at other addresses. A queue with such a store can be copied and copy assigned, and must not be moved.

`MapPositions`, the default, is a `std::unordered_map<int64_t, std::size_t>` of the queue's own. A queue that is made without an indexer or a comparator makes them itself. One that is a pointer to a function is therefore given to the constructor. A queue made without it holds a null pointer, as a standard container does, and is of use once it is assigned a queue that was given the pointer. `ItemIndexer` gives each element the `int64_t` that is its key. Two elements with the same index are the same element; pushing the second replaces the first.

A store of another kind decides itself which elements are the same, and `ItemIndexer` is then not used. The open list of a search keeps a vertex's number in that vertex's `SearchVertexInfo`, so a push or a pop looks nothing up. The queue itself allocates only the two arrays of the heap, when it is made and when they grow, and a cost adds what it allocates itself; [ADR 0012](../adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) records why. With such a store an object can be in one queue at a time, and the queue cannot be copied.

## Invariants

1. For every slot `i` from 1 to `element_num_`, the store's number for `array_[i]` is `i`.
2. For every such slot, `position_[i]` points at that number.
3. After `Pop()`, `Clear()` or the destructor, the store has 0 or no number for each element that left.
4. No element is ordered before its parent.

A sift moves elements between slots. For each element it moves, it writes the new slot number through `position_`, which keeps invariant 1 without a lookup. A pointer to a value of a `std::unordered_map` stays valid when the map rehashes, so invariant 2 holds as the map of `MapPositions` grows.

A member-wise copy would break invariant 2: the copy's pointers would point into the source's store. The copy operations therefore copy the store and rebuild `position_` for the copy. A move keeps the numbers where they are, and leaves the source empty. A move assignment first releases the elements the target held. The destructor releases every element, which keeps invariant 3 for a store that outlives the queue.

If the comparator, or a copy, a move or an assignment of `T`, throws during a sift, the element being moved can be lost, and a store outside the queue keeps its number. The queue is then fit only to be destroyed. The check above makes that number harmless to a later queue.

`Pop` first makes the value it returns from the root as `std::move_if_noexcept` would: a copy for a `T` that can be copied and whose move can throw, a move for any other. It tells the store that the root has left after that, and with the new value, because a store may not know a moved-from element. If the copy or the move throws, the queue holds its elements and the store knows them all. The root is unchanged after a copy, and as the move left it after a move. If the store throws when it is told, `Pop` puts a value that it moved out back into the root by move assignment, and the queue holds the elements it held. If that assignment throws too, its exception leaves `Pop` and the root stays as the move left it. A throw later, while the last element takes the place of the root and is sifted down, is the case of the paragraph above. A throw of a copy or a move the compiler makes to return the value finds the root gone.

A root that was copied still holds what the element owns. `Pop` moves that value out and destroys it once the store is told, so that the queue does not keep a resource the move takes along. A `T` whose move is a copy keeps its resource in a slot without an element until another element takes the slot, or until `Clear()` or the destructor. If the move throws, `Pop` still returns its copy, and what the move left stays in the queue until another element takes its slot.

A lack of memory while the queue grows is different: a `Push` that cannot grow its arrays, and a copy assignment that cannot get memory for its copy of the elements and the store, leave the queue as it was. `Push` grows `position_` before `array_`, so `array_` is never the longer of the two, and the copy assignment makes its copy before it changes the target. An element type whose move or copy allocates can also fail inside the sift; that is the case of the paragraph above.

A comparator or an indexer whose own copy, move or assignment throws meets a fixed order. A copy assignment and a move assignment assign the comparator first: if that throws, the target holds the elements it held. They take the store over next, and a copy assignment then binds its elements to the store where it is, since a store without a move of its own was copied. In the default store only the indexer can throw there, in its assignment or in a call, and the target is then left empty. A store without a move of its own is copied there, so it can also run out of memory at that point, with the same result. A move constructor moves the comparator, then the store, then the arrays. After a move that throws, the source holds its elements and its store knows them; its comparator is what the failed move left of it.

The default store moves its map in every move, so the slot numbers stay where they are. It copies an indexer whose move is deleted.

## Operations

| Operation | What it does | Time | Lookups in `MapPositions` |
|---|---|---|---|
| `Push(element)` | inserts the element, or replaces the one with the same index and restores the order | O(log n) amortized: one that finds no free slot, or makes the map grow, takes O(n) | 1 |
| `Update(element)` | replaces the element with the same index and restores the order; does nothing if there is none | O(log n) | 1 |
| `Pop()` | removes and returns the root | O(log n) | 1 |
| `Peek()` | returns the root | O(1) | 0 |
| `Contains(element)` | says whether an element with this index is in the queue | O(1) average | 1 |
| `Clear()` | removes every element | O(c), where c is the size of its memory, as said below | 0 |

`Pop()` and `Peek()` on an empty queue throw `std::out_of_range` and leave the queue as it was.

The constructor that takes a vector builds the heap in O(n). Where two elements of the vector have the same index, the later one replaces the earlier, as with `Push()`.

`Update` sifts the element up and then down from where it landed; at most one of the two moves it. It does not choose a direction by comparing the new element with the stored one, because a comparator that reads the priority from outside the element sees the same priority on both.

The comparator may read the priority from the element or from outside it. If it reads from outside, call `Push()` or `Update()` for an element after every change to its priority, before any other queue operation.

The queue uses O(c) memory: the heap, one pointer per slot, and the position store. The number c starts as the capacity the queue is made with, or as twice the length of the vector it is made from, and grows with the most elements it holds at one time. `Pop()` and `Clear()` do not make it smaller. A move takes over the memory of the source. A copy takes O(c) and gets memory of its own, which can be less than that of the source: a copy of a queue that was cleared has no free slot, and grows again as it is filled. An assignment gives up the memory the target had, so assign a new queue to give it back.

`Push()` allocates when the heap has used up its memory, and then doubles it. After `Clear()` the heap keeps its memory, so it does not grow until the queue passes its former size. With `MapPositions` a push also allocates a map node for each element that enters the queue. These are the allocations of the queue itself. The queue also fills its memory with elements it makes by their default constructor, and copies, moves and assigns elements. An element type adds what it allocates there.

## Cost in a search

Measured on 2026-12-25 with g++ 13.3 at `-O2 -DNDEBUG` on one x86-64 Linux machine. The queue operations of one Dijkstra search were recorded (28,334 pushes and 22,500 pops, corner to corner on a 150 by 150 8-connected grid with random cell weights) and replayed on a queue alone. Each figure is the median of 31 replays; three repetitions agreed within 0.1 ms.

| Queue | Time for the recorded operations |
|---|---|
| `DynamicPriorityQueue` through v3.3.0, which looked up the position map for every element a sift moved | 2.9 ms |
| `DynamicPriorityQueue` now | 1.5 ms |
| `std::priority_queue` with lazy deletion | 1.1 ms |

The whole search took 28 ms before the change and 27 ms after it. Most of the rest was the per-vertex search state, which [ADR 0008](../adr/0008-search-fields-are-stored-in-place.md) has since moved in place. The programs that recorded and replayed the queue operations are not in the repository.

The table is for a queue with `MapPositions`. A search's open list has used its own store since; ADR 0012 gives the allocations of a whole search with it.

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

`tests/unit_test/priority_queue_test.cpp` compares every pop with a linear scan over a plain map, under random pushes, priority changes in both directions and pops. It does so with the priority inside the element and outside it, for a copied and a moved queue, and for a store that keeps the slot numbers outside the queue. [Testing](testing.md) describes the approach, and `tests/mutation/mutation_check.py` plants bugs in the queue: its entries whose file is `impl/dynamic_priority_queue.hpp`.
