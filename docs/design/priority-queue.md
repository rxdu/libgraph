# DynamicPriorityQueue Implementation and Design

## Overview

The `DynamicPriorityQueue` is a binary heap that supports **dynamic priority updates**: the ability to change an element's priority after insertion.

It is a standalone container. Dijkstra, A* and DFS do not use it. Their open list is a `std::priority_queue` whose entries each hold a copy of the priority; see [Search Algorithms](search_algorithms.md#implementation-details) and `OpenList` in `include/graph/search/search_algorithm.hpp`.

## Why Dynamic Priority Updates Matter

In graph search algorithms:
- **Dijkstra**: When we find a shorter path to a vertex, we need to update its distance (priority)
- **A***: When we discover a better path, we need to update the f-cost (g + h)
- A queue with updates holds each vertex once. A queue without updates must hold a vertex once per priority it has had, and skip the older entries when they are popped.

## Implementation Design

### Core Data Structure

```cpp
template <typename T, typename Comparator, typename ItemIndexer>
class DynamicPriorityQueue {
private:
    std::vector<T> array_;                              // Binary heap array (index 0 unused)
    std::unordered_map<int64_t, std::size_t> element_map_;  // Maps element ID to heap position
    std::size_t element_num_;                           // Current number of elements
};
```

### Binary Heap Layout

```
Position 0: Sentinel (unused, simplifies parent comparison)
Position 1: Root (min/max element)
For element at position i:
  - Parent: i/2
  - Left child: 2*i
  - Right child: 2*i + 1
```

**Example Min-Heap:**
```
Array indices: [0] [1] [2] [3] [4] [5] [6]
Array values:  [-] [2] [5] [8] [9] [7] [10]

Tree structure:
        2 (1)
       /     \
     5 (2)   8 (3)
    /   \    /
   9(4) 7(5) 10(6)
```

## Key Operations

### 1. Push (Insert)
```cpp
void Push(const T& element)
```
- **If new element**: Add to end, percolate up, update map
- **If exists**: Call Update() instead
- **Complexity**: O(log n) for new, O(log n) for update

### 2. Pop (Extract Min/Max)
```cpp
T Pop()
```
1. Save root element (min/max)
2. Remove from element_map_
3. Move last element to root
4. Percolate down to restore heap property
5. Return saved element
- **Complexity**: O(log n)

### 3. Update (Change Priority)
```cpp
void Update(const T& element)
```
1. Find element position via element_map_
2. Compare new vs old priority
3. If decreased: percolate up
4. If increased: percolate down
- **Complexity**: O(log n) instead of O(n) linear search
- **Requirement**: the comparator must read the priority from the element itself. `Update()` compares the element passed in with the copy stored in the heap to choose a direction. A comparator that reads the priority from elsewhere, such as a `SearchContext`, sees the same priority on both sides, so a lowered priority is percolated down instead of up and the heap is left out of order.

### 4. Contains (Check Existence)
```cpp
bool Contains(const T& element)
```
- Direct lookup in element_map_
- **Complexity**: O(1) average case

## Critical Bug Fixes (Aug 2025)

### Bug 1: Memory Leak in DeleteMin()

**Before (Buggy):**
```cpp
void DeleteMin() {
    if (Empty()) return;
    array_[1] = std::move(array_[element_num_--]);
    PercolateDown(1);
    // BUG: Never removed array_[1] from element_map_!
}
```

**After (Fixed):**
```cpp
void DeleteMin() {
    if (Empty()) return;
    
    // Remove the min element from map
    element_map_.erase(GetItemIndex(array_[1]));
    
    if (element_num_ > 1) {
        array_[1] = std::move(array_[element_num_]);
        element_map_[GetItemIndex(array_[1])] = 1;
    }
    element_num_--;
    
    if (element_num_ > 0) {
        PercolateDown(1);
    }
}
```

**Impact:**
- **Memory**: Prevented unbounded growth of element_map_
- **Correctness**: Contains() now correctly returns false for popped elements
- **Performance**: Avoided map bloat that would slow down lookups

### Bug 2: Missing Map Updates in PercolateUp()

**Before (Buggy):**
```cpp
void PercolateUp(const T& element, std::size_t index) {
    for (; Compare(element, array_[index / 2]); index /= 2) {
        array_[index] = std::move(array_[index / 2]);
        // BUG: Never updated element_map_ for moved elements!
    }
    array_[index] = element;
    element_map_[GetItemIndex(element)] = index;  // Only final position
}
```

**After (Fixed):**
```cpp
void PercolateUp(const T& element, std::size_t index) {
    array_[0] = element;  // Sentinel for cleaner loop
    
    while (index > 1 && Compare(element, array_[index / 2])) {
        array_[index] = std::move(array_[index / 2]);
        element_map_[GetItemIndex(array_[index])] = index;  // Update each move
        index /= 2;
    }
    
    array_[index] = element;
    element_map_[GetItemIndex(element)] = index;
}
```

**Impact:**
- **Correctness**: Update() now finds elements at correct positions
- **Search Algorithms**: A* and Dijkstra can properly update vertex priorities

### Bug 3: Missing Map Updates in PercolateDown()

**Before (Buggy):**
```cpp
void PercolateDown(std::size_t index) {
    // ... moving elements down
    array_[index] = std::move(array_[child]);
    // BUG: element_map_ not updated for moved elements
}
```

**After (Fixed):**
```cpp
void PercolateDown(std::size_t index) {
    T tmp = std::move(array_[index]);
    
    while (index * 2 <= element_num_) {
        // ... find smaller child
        if (Compare(array_[child], tmp)) {
            array_[index] = std::move(array_[child]);
            element_map_[GetItemIndex(array_[index])] = index;  // Update map
            index = child;
        } else {
            break;
        }
    }
    
    array_[index] = std::move(tmp);
    element_map_[GetItemIndex(array_[index])] = index;  // Final position
}
```

## Impact of These Fixes

Without them:

1. `Update()` could move the wrong element, because the map pointed at a stale position.
2. `Contains()` returned true for elements that had already been popped.
3. The map grew for as long as the queue was in use.

With them, every operation keeps `element_map_` in step with `array_`, and the costs in [Performance Characteristics](#performance-characteristics) hold.

## Usage Example

```cpp
// Custom element with ID for indexing
struct Vertex {
    int64_t id;
    double cost;
    
    int64_t GetId() const { return id; }
};

// Comparator for min-heap based on cost
struct VertexCompare {
    bool operator()(const Vertex& a, const Vertex& b) const {
        return a.cost < b.cost;  // Min-heap
    }
};

// Usage in Dijkstra-like algorithm
DynamicPriorityQueue<Vertex, VertexCompare> pq;

// Initial vertices
pq.Push(Vertex{1, 0.0});    // Start vertex
pq.Push(Vertex{2, INF});
pq.Push(Vertex{3, INF});

// Process vertices
while (!pq.Empty()) {
    Vertex current = pq.Pop();
    
    // Process neighbors
    for (auto& neighbor : GetNeighbors(current)) {
        double new_cost = current.cost + edge_weight;
        
        if (new_cost < neighbor.cost) {
            neighbor.cost = new_cost;
            pq.Update(neighbor);  // Dynamic update!
        }
    }
}
```

## Performance Characteristics

| Operation | Time Complexity | Space Complexity |
|-----------|----------------|------------------|
| Push (new) | O(log n) | O(1) amortized |
| Push (update) | O(log n) | O(1) |
| Pop | O(log n) | O(1) |
| Update | O(log n) | O(1) |
| Contains | O(1) average | O(1) |
| Peek | O(1) | O(1) |

**Space Usage**: O(n) for heap array + O(n) for element map = O(n) total

## Testing and Validation

The implementation includes comprehensive tests:

1. **Basic Operations**: Push, Pop, Peek, Contains
2. **Heap Property**: Maintains min/max ordering
3. **Update Correctness**: Elements move to correct positions
4. **Map Consistency**: element_map_ always synchronized with array_
5. **Stress Testing**: 1000+ operations with random priorities

These tests cover the queue alone, with the priority stored in each element. They say nothing about the search algorithms, which do not use the queue.

## Design Trade-offs

### Why Not std::priority_queue?
- No update operation
- No contains check
- Would require delete + re-insert (inefficient)

### Why Maintain element_map_?
- **Pro**: O(1) contains check, O(log n) updates
- **Con**: Extra O(n) memory
- **Verdict**: Essential for graph algorithms

### Why Index 0 Sentinel?
- Simplifies parent comparison: `Compare(element, array_[index/2])`
- No special case for root
- Minor memory waste (1 element)

## Conclusion

The DynamicPriorityQueue keeps a position map beside a binary heap so that an element's priority can change in O(log n). Its elements must carry their own priority, as [Update](#3-update-change-priority) requires.
