/*
 * dynamic_priority_queue.hpp
 *
 * Created on: Sep 04, 2018 12:10
 * Description:
 * A dynamic array (std::vector) is used to contain elements of the queue.
 * Position 0 of the vector is not used for convenience of indexing:
 *
 * "For any element in array position i, the left child is in position 2i, the
 * right child is in the cell after the left child (2i + 1), and the parent is
 * in position i/2."
 *
 * Reference:
 * [1] Data Structures & Algorithm Analysis in C++, 4th edition. Mark A. Weiss.
 * Published by Pearson (2013).
 * [2] https://github.com/csbence/DynamicPriorityQueue
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#ifndef DYNAMIC_PRIORITY_QUEUE_HPP
#define DYNAMIC_PRIORITY_QUEUE_HPP

#include <list>
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <iostream>

#include "graph/impl/default_indexer.hpp"

namespace xmotion {
/// A priority queue implementation that supports element priority update.
template <typename T, typename Comparator = std::less<T>,
          typename ItemIndexer = DefaultIndexer<T>>
class DynamicPriorityQueue {
 public:
  /// Construct a queue with initial capacity
  DynamicPriorityQueue(std::size_t initial_capacity = 100) {
    array_.resize(initial_capacity);
  }

  /// Construct a queue that orders with the given comparator and indexes with
  /// the given indexer, for a comparator or indexer that carries state
  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare,
                       const ItemIndexer& indexer = ItemIndexer())
      : GetItemIndex(indexer), Compare(compare) {
    array_.resize(initial_capacity);
  }

  /// Construct a queue with given elements
  DynamicPriorityQueue(const std::vector<T>& elements) {
    array_.resize(elements.size() * 2);
    for (std::size_t i = 0; i < elements.size(); ++i) {
      array_[i + 1] = elements[i];
      element_map_[GetItemIndex(elements[i])] = i + 1;
    }
    element_num_ = elements.size();
    // Build heap using Floyd's algorithm
    for (int i = element_num_ / 2; i > 0; --i) {
      PercolateDown(i);
    }
  }

  /// Push new element to queue, update value if element already exists
  void Push(const T& element) {
    // Grow when there is no free slot after the last element. Position 0 is
    // not an element slot, and the array is empty after Clear() or when the
    // queue was built with no capacity.
    if (element_num_ + 1 >= array_.size()) {
      array_.resize(std::max<std::size_t>(array_.size() * 2, element_num_ + 2));
    }

    // check whether element is already in queue
    if (!Contains(element)) {
      PercolateUp(element, ++element_num_);
    } else {
      Update(element);
    }
  }

  /// Peek min/max element without removing it.
  /// Assumption: default constructed T is assumed to be invalid
  T Peek() const {
    if (Empty()) return T();
    return array_[1];
  }

  /// Get min/max element and remove it from queue.
  /// Assumption: default constructed T is assumed to be invalid
  T Pop() {
    if (Empty()) return T();
    // Take the index before the move: a moved-from element may not have one
    const int64_t min_index = GetItemIndex(array_[1]);
    auto min = std::move(array_[1]);
    DeleteMin(min_index);
    return min;
  }

  /// Update value of an existing element in queue, do nothing if the element
  /// not exists already
  void Update(const T& element) {
    // do nothing if element is not in queue
    auto index_entry = element_map_.find(GetItemIndex(element));
    if (index_entry == element_map_.end()) return;
    auto index = index_entry->second;
    array_[index] = element;
    // Restore order in both directions; at most one of the two moves the
    // element. The direction is not taken from comparing `element` with the
    // stored copy: a comparator that reads the priority from outside the
    // element sees the same priority on both.
    PercolateUp(element, index);
    PercolateDown(element_map_[GetItemIndex(element)]);
  }

  /// Empty all elements in queue
  void Clear() {
    element_num_ = 0;
    array_.clear();
    element_map_.clear();
  }

  /// Check whether the queue is empty
  bool Empty() const noexcept { return (element_num_ == 0); }

  /// Get number of elements in the queue
  std::size_t GetQueueElementNumber() const noexcept { return element_num_; }
  
  /// Get queue size (STL-compatible name)
  std::size_t size() const noexcept { return element_num_; }

  /// Check whether an element is in the queue
  bool Contains(const T& element) const {
    return element_map_.find(GetItemIndex(element)) != element_map_.end();
  }

  /// Print queue (for debugging)
  void PrintQueue() {
    for (std::size_t i = 1; i < element_num_ + 1; ++i) {
      std::cout << array_[i] << " ";
    }
    std::cout << std::endl;
  }

 private:
  std::size_t element_num_ = 0;
  std::vector<T> array_;
  std::unordered_map<int64_t, std::size_t> element_map_;

  ItemIndexer GetItemIndex;
  Comparator Compare;

  /// Remove the root, whose item index is `min_index`
  void DeleteMin(int64_t min_index) {
    if (Empty()) return;

    // Remove the min element from map
    element_map_.erase(min_index);
    
    if (element_num_ > 1) {
      // Move last element to root
      array_[1] = std::move(array_[element_num_]);
      element_map_[GetItemIndex(array_[1])] = 1;
    }
    element_num_--;
    
    if (element_num_ > 0) {
      PercolateDown(1);
    }
  }

  void PercolateUp(const T& element, std::size_t index) {
    // Use sentinel at position 0 for cleaner loop
    array_[0] = element;
    
    // Bubble up, updating map for each moved element
    while (index > 1 && Compare(element, array_[index / 2])) {
      array_[index] = std::move(array_[index / 2]);
      element_map_[GetItemIndex(array_[index])] = index;
      index /= 2;
    }
    
    // Place element at final position
    array_[index] = element;
    element_map_[GetItemIndex(element)] = index;
  }

  void PercolateDown(std::size_t index) {
    T tmp = std::move(array_[index]);
    std::size_t child;
    
    // Sink down, updating map for each moved element
    while (index * 2 <= element_num_) {
      child = index * 2;
      
      // Find smaller child
      if (child != element_num_ && 
          Compare(array_[child + 1], array_[child])) {
        ++child;
      }
      
      // Check if we need to continue sinking
      if (Compare(array_[child], tmp)) {
        array_[index] = std::move(array_[child]);
        element_map_[GetItemIndex(array_[index])] = index;
        index = child;
      } else {
        break;
      }
    }
    
    // Place element at final position
    array_[index] = std::move(tmp);
    element_map_[GetItemIndex(array_[index])] = index;
  }
};
}  // namespace xmotion

#endif /* DYNAMIC_PRIORITY_QUEUE_HPP */
