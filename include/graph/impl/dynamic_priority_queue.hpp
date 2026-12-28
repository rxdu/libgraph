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
 * Each element's slot number is kept by a position store, so that a sift
 * can record a move without a lookup. docs/design/priority_queue.md has
 * the invariants.
 *
 * Reference:
 * [1] Data Structures & Algorithm Analysis in C++, 4th edition. Mark A. Weiss.
 * Published by Pearson (2013).
 * [2] https://github.com/csbence/DynamicPriorityQueue
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_DYNAMIC_PRIORITY_QUEUE_HPP
#define XMOTION_GRAPH_IMPL_DYNAMIC_PRIORITY_QUEUE_HPP

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <utility>
#include <functional>

#include "graph/impl/default_indexer.hpp"
#include "graph/impl/storage_checks.hpp"

namespace xmotion {
/// The default position store of DynamicPriorityQueue: a hash map of the
/// queue's own, from an element's item index to its slot number.
///
/// A position store keeps one std::size_t per element of the queue, at an
/// address that does not change while the element is in the queue. The value
/// is the element's slot number, and 0 for an element that is not in the
/// queue. A store has these four functions; Find() is needed only by
/// Update() and Contains() of the queue. A store of another kind may keep
/// the numbers anywhere, such as in the objects the elements refer to.
template <typename T, typename ItemIndexer = DefaultIndexer<T>>
class MapPositions {
 public:
  MapPositions() = default;
  MapPositions(const ItemIndexer& indexer) : GetItemIndex(indexer) {}

  /// Where the element's slot number is kept, or null if the element is not
  /// in the queue
  const std::size_t* Find(const T& element) const {
    auto entry = map_.find(GetItemIndex(element));
    return entry == map_.end() ? nullptr : &entry->second;
  }

  /// Where the element's slot number is kept. Makes a place that holds 0 if
  /// the element has none. A pointer to a map value stays valid when the map
  /// rehashes.
  std::size_t* Obtain(const T& element) {
    return &map_[GetItemIndex(element)];
  }

  /// The element leaves the queue. `position` is what Obtain() returned for
  /// it; it is not used after this call.
  void Release(const T& element, std::size_t* /*position*/) {
    map_.erase(GetItemIndex(element));
  }

  /// Every element leaves the queue. Slots 1 to `count` of `positions` hold
  /// what Obtain() returned for them.
  void ReleaseAll(const std::vector<std::size_t*>& /*positions*/,
                  std::size_t /*count*/) {
    map_.clear();
  }

 private:
  std::unordered_map<int64_t, std::size_t> map_;
  ItemIndexer GetItemIndex;
};

/// A priority queue implementation that supports element priority update.
///
/// Pop() and Peek() give the element that Comparator orders before every
/// other. With a less-than comparator, the default, that is the smallest
/// element. std::priority_queue is the other way round: with the same
/// comparator it gives the largest.
///
/// Positions is the position store. With the default, two elements with the
/// same item index are the same element. A store of another kind decides
/// that itself, and ItemIndexer is then not used.
template <typename T, typename Comparator = std::less<T>,
          typename ItemIndexer = DefaultIndexer<T>,
          typename Positions = MapPositions<T, ItemIndexer>>
class DynamicPriorityQueue {
 public:
  /// Construct a queue with initial capacity
  DynamicPriorityQueue(std::size_t initial_capacity = 100) {
    array_.resize(initial_capacity);
    position_.resize(initial_capacity);
  }

  /// Construct a queue that orders with the given comparator, for a
  /// comparator that carries state
  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare)
      : Compare(compare) {
    array_.resize(initial_capacity);
    position_.resize(initial_capacity);
  }

  /// Construct a queue that orders with the given comparator and indexes with
  /// the given indexer, for a comparator or indexer that carries state
  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare,
                       const ItemIndexer& indexer)
      : positions_(indexer), Compare(compare) {
    array_.resize(initial_capacity);
    position_.resize(initial_capacity);
  }

  /// Construct a queue with given elements. Where two elements have the
  /// same item index, the later one replaces the earlier, as with Push().
  DynamicPriorityQueue(const std::vector<T>& elements) {
    array_.resize(elements.size() * 2);
    position_.resize(elements.size() * 2);
    for (const T& element : elements) {
      std::size_t* position = positions_.Obtain(element);
      if (!Holds(position)) {
        array_[element_num_ + 1] = element;
        position_[element_num_ + 1] = position;
        ++element_num_;
        *position = element_num_;
      } else {
        array_[*position] = element;
      }
    }
    // Build heap using Floyd's algorithm
    for (std::size_t i = element_num_ / 2; i > 0; --i) {
      PercolateDown(i);
    }
  }

  /// A copy gets a position store of its own. The copy operations are
  /// written out because position_ holds pointers into the store, which a
  /// member-wise copy would leave pointing into the source. They need a
  /// store that can be copied; one that keeps the slot numbers outside the
  /// queue cannot.
  DynamicPriorityQueue(const DynamicPriorityQueue& other)
      : element_num_(other.element_num_),
        array_(other.array_),
        position_(other.position_.size()),
        positions_(other.positions_),
        Compare(other.Compare) {
    RebindPositions();
  }

  /// Copies first and then takes the copy over, so a copy that runs out of
  /// memory leaves this queue as it was.
  DynamicPriorityQueue& operator=(const DynamicPriorityQueue& other) {
    if (this != &other) {
      DynamicPriorityQueue copy(other);
      *this = std::move(copy);
    }
    return *this;
  }

  /// A moved-from queue is empty. A moved store keeps the slot numbers where
  /// they are, so the pointers in position_ stay valid.
  DynamicPriorityQueue(DynamicPriorityQueue&& other)
      : element_num_(other.element_num_),
        array_(std::move(other.array_)),
        position_(std::move(other.position_)),
        positions_(std::move(other.positions_)),
        Compare(std::move(other.Compare)) {
    other.ForgetElements();
  }

  DynamicPriorityQueue& operator=(DynamicPriorityQueue&& other) {
    if (this != &other) {
      Clear();
      element_num_ = other.element_num_;
      array_ = std::move(other.array_);
      position_ = std::move(other.position_);
      positions_ = std::move(other.positions_);
      Compare = std::move(other.Compare);
      other.ForgetElements();
    }
    return *this;
  }

  /// The elements leave the queue, so a store that keeps the slot numbers
  /// outside the queue is left with none.
  ~DynamicPriorityQueue() {
    static_assert(storage_checks::IsAlignedWhenAllocated<T>::value,
                  "xmotion::DynamicPriorityQueue: an element aligned more "
                  "strictly than std::max_align_t needs C++17, where "
                  "allocated memory is aligned for every type; as C++11 or "
                  "C++14 it would be stored misaligned");
    positions_.ReleaseAll(position_, element_num_);
  }

  /// Push new element to queue, update value if element already exists
  void Push(const T& element) {
    // Grow when there is no free slot after the last element. Position 0 is
    // not an element slot, and the array is empty after Clear() or when the
    // queue was built with no capacity.
    if (element_num_ + 1 >= array_.size()) {
      const std::size_t size =
          std::max<std::size_t>(array_.size() * 2, element_num_ + 2);
      // position_ first: the test above reads the length of array_, so
      // array_ must never be the longer of the two. If the second growth
      // runs out of memory, the next Push grows both again.
      position_.resize(size);
      array_.resize(size);
    }

    // The store finds the element's slot number or makes room for it
    std::size_t* position = positions_.Obtain(element);
    if (!Holds(position)) {
      // The slot counts as occupied only once it holds the element and its
      // position, so that position_ has a valid pointer for every element
      array_[element_num_ + 1] = element;
      position_[element_num_ + 1] = position;
      ++element_num_;
      PercolateUp(element_num_);
    } else {
      UpdateAt(*position, element);
    }
  }

  /// The element the comparator orders first, which stays in the queue
  /// @throws std::out_of_range if the queue is empty
  T Peek() const {
    if (Empty()) ThrowEmpty("Peek");
    return array_[1];
  }

  /// Removes and returns the element the comparator orders first
  /// @throws std::out_of_range if the queue is empty; the queue is unchanged.
  /// For an element that can be copied and whose move can throw, Pop copies
  /// the root before it takes it out; if that copy throws, the queue is
  /// unchanged too. A throw after it, such as of a copy the compiler makes
  /// to return the value, finds the root gone.
  T Pop() {
    if (Empty()) ThrowEmpty("Pop");
    // As std::move_if_noexcept chooses: move where the move cannot throw
    // or there is no copy to make
    return TakeRoot(std::integral_constant<
        bool, std::is_nothrow_move_constructible<T>::value ||
                  !std::is_copy_constructible<T>::value>());
  }

  /// Update value of an existing element in queue, do nothing if the element
  /// not exists already
  void Update(const T& element) {
    // do nothing if element is not in queue
    const std::size_t* position = positions_.Find(element);
    if (position == nullptr || !Holds(position)) return;
    UpdateAt(*position, element);
  }

  /// Empty all elements in queue
  void Clear() {
    positions_.ReleaseAll(position_, element_num_);
    element_num_ = 0;
    array_.clear();
    position_.clear();
  }

  /// Check whether the queue is empty
  bool Empty() const noexcept { return (element_num_ == 0); }

  /// Get number of elements in the queue
  std::size_t size() const noexcept { return element_num_; }

  /// Check whether an element is in the queue
  bool Contains(const T& element) const {
    const std::size_t* position = positions_.Find(element);
    return position != nullptr && Holds(position);
  }

 private:
  std::size_t element_num_ = 0;
  /// The heap. Element i has its children at 2i and 2i + 1; slot 0 is unused.
  std::vector<T> array_;
  /// For each heap slot, where the position store keeps that element's slot
  /// number. A sift writes through this pointer and does no lookup.
  std::vector<std::size_t*> position_;
  /// Keeps the slot number of each element
  Positions positions_;

  Comparator Compare;

  [[noreturn]] static void ThrowEmpty(const char* function) {
    throw std::out_of_range(std::string("DynamicPriorityQueue::") + function +
                            ": the queue is empty");
  }

  /// Whether the number at `position` is the slot of an element of this
  /// queue. A store may keep the numbers in memory the queue does not own,
  /// where something else can leave one: a queue that an exception ended
  /// during a sift, or a caller. The queue therefore uses a number only
  /// after checking it against its own record of that slot.
  bool Holds(const std::size_t* position) const {
    const std::size_t slot = *position;
    return slot != 0 && slot <= element_num_ && position_[slot] == position;
  }

  /// Point each occupied slot at its entry in this queue's position store
  void RebindPositions() {
    for (std::size_t i = 1; i <= element_num_; ++i) {
      position_[i] = positions_.Obtain(array_[i]);
      *position_[i] = i;
    }
  }

  /// Leave a moved-from queue empty. Its elements and their slot numbers
  /// now belong to the queue it was moved to.
  void ForgetElements() {
    element_num_ = 0;
    array_.clear();
    position_.clear();
    positions_.ReleaseAll(position_, 0);
  }

  /// Replace the element in a slot and restore the heap order
  void UpdateAt(std::size_t index, const T& element) {
    array_[index] = element;
    // Restore order in both directions; at most one of the two moves the
    // element. The direction is not taken from comparing `element` with the
    // stored copy: a comparator that reads the priority from outside the
    // element sees the same priority on both.
    PercolateDown(PercolateUp(index));
  }

  /// Pop() for an element that Pop moves out: one whose move cannot throw,
  /// and one that cannot be copied. The store is told before the move: it
  /// may not know a moved-from element.
  T TakeRoot(std::true_type) {
    positions_.Release(array_[1], position_[1]);
    T min = std::move(array_[1]);
    RemoveRoot();
    return min;
  }

  /// Pop() for an element that can be copied and whose move can throw. The
  /// root is copied before the store is told, so a throw of that copy
  /// leaves the root in the queue.
  T TakeRoot(std::false_type) {
    T min = array_[1];
    positions_.Release(array_[1], position_[1]);
    RemoveRoot();
    return min;
  }

  /// Remove the root, which the position store has released
  void RemoveRoot() {
    if (element_num_ > 1) {
      // Move last element to root
      array_[1] = std::move(array_[element_num_]);
      position_[1] = position_[element_num_];
      *position_[1] = 1;
    }
    element_num_--;

    if (element_num_ > 0) {
      PercolateDown(1);
    }
  }

  /// Move the element in a slot towards the root until its parent is not
  /// worse. Returns the slot it ends in.
  std::size_t PercolateUp(std::size_t index) {
    T element = std::move(array_[index]);
    std::size_t* position = position_[index];

    while (index > 1 && Compare(element, array_[index / 2])) {
      array_[index] = std::move(array_[index / 2]);
      position_[index] = position_[index / 2];
      *position_[index] = index;
      index /= 2;
    }

    array_[index] = std::move(element);
    position_[index] = position;
    *position = index;
    return index;
  }

  /// Move the element in a slot away from the root until no child is better
  void PercolateDown(std::size_t index) {
    T tmp = std::move(array_[index]);
    std::size_t* position = position_[index];
    std::size_t child;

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
        position_[index] = position_[child];
        *position_[index] = index;
        index = child;
      } else {
        break;
      }
    }

    array_[index] = std::move(tmp);
    position_[index] = position;
    *position = index;
  }
};
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_DYNAMIC_PRIORITY_QUEUE_HPP
