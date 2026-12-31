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
namespace queue_detail {
/// A pointer to a function that is null until it is set. It is called as the
/// pointer is, through its conversion to one.
template <typename Pointer>
struct NullUntilSet {
  NullUntilSet() = default;
  NullUntilSet(Pointer function) : pointer(function) {}
  operator Pointer() const { return pointer; }
  Pointer pointer = nullptr;
};

/// The type of a member that holds a caller's function object. A pointer is
/// null where the queue is made without one, as in a standard container. A
/// class is held as it is and default-initialized: `T{}` does not compile
/// for each class that `T` alone makes.
template <typename Function>
using Held = typename std::conditional<std::is_pointer<Function>::value,
                                       NullUntilSet<Function>, Function>::type;
}  // namespace queue_detail

/// The default position store of DynamicPriorityQueue: a hash map of the
/// queue's own, from an element's item index to its slot number.
///
/// A position store keeps one std::size_t per element of the queue, at an
/// address that does not change while the element is in the queue. The value
/// is the element's slot number, and 0 for an element that is not in the
/// queue. A store has these four functions; Find() is needed only by
/// Update() and Contains() of the queue. A store of another kind may keep
/// the numbers anywhere, such as in the objects the elements refer to.
///
/// The queue makes its store with the store's default constructor, or from
/// the item indexer where it is given one.
///
/// A copy of a store has numbers of its own: a queue and its copy each
/// change theirs. A store that keeps the numbers in the objects cannot give
/// a copy that, and deletes its copy operations.
///
/// A move of a store keeps each number at its address: a moved queue goes
/// on using the addresses it has. A store that keeps the numbers in itself,
/// and declares a destructor or its copy operations and no move, is copied
/// where it is moved, and does not keep them: a queue with such a store can
/// be copied and copy assigned, and must not be moved.
template <typename T, typename ItemIndexer = DefaultIndexer<T>>
class MapPositions {
  using Map = std::unordered_map<int64_t, std::size_t>;

 public:
  /// Makes the indexer itself. One that is a pointer to a function is null:
  /// such a queue takes no element until it is assigned a queue that was
  /// given its indexer.
  MapPositions() = default;
  MapPositions(const ItemIndexer& indexer) : GetItemIndex(indexer) {}
  MapPositions(const MapPositions&) = default;
  MapPositions& operator=(const MapPositions&) = default;

  /// A move takes the map over, so the slot numbers stay where they are,
  /// whatever the indexer can do: an indexer whose move is deleted is
  /// copied. Only the indexer can throw, and it goes first, so a move that
  /// throws leaves both maps as they were.
  MapPositions(MapPositions&& other) noexcept(
      std::is_nothrow_move_constructible<ItemIndexer>::value &&
      std::is_nothrow_move_constructible<Map>::value)
      : GetItemIndex(MovedIfItCanBe(
            other.GetItemIndex, std::is_move_constructible<ItemIndexer>())),
        map_(std::move(other.map_)) {}
  MapPositions& operator=(MapPositions&& other) noexcept(
      std::is_nothrow_move_assignable<ItemIndexer>::value &&
      std::is_nothrow_move_assignable<Map>::value) {
    GetItemIndex = MovedIfItCanBe(other.GetItemIndex,
                                  std::is_move_assignable<ItemIndexer>());
    map_ = std::move(other.map_);
    return *this;
  }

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
  template <typename U>
  static U&& MovedIfItCanBe(U& value, std::true_type) {
    return std::move(value);
  }
  template <typename U>
  static U& MovedIfItCanBe(U& value, std::false_type) {
    return value;
  }

  // Declared before the map: a move of the store takes them in this order
  queue_detail::Held<ItemIndexer> GetItemIndex;
  Map map_;
};

/// A priority queue implementation that supports element priority update.
/// An element has a default constructor and can be copied.
///
/// Pop() and Peek() give the element that Comparator orders before every
/// other. With a less-than comparator, the default, that is the smallest
/// element. std::priority_queue is the other way round: with the same
/// comparator it gives the largest.
///
/// Positions is the position store. With the default, two elements with the
/// same item index are the same element. A store of another kind decides
/// that itself, and ItemIndexer is then not used.
///
/// If the comparator throws, or a copy, a move or an assignment of an
/// element does while elements change places, an element can be lost: the
/// queue can then only be destroyed. Pop() and the copy and move operations
/// say which of their failures leave a queue that can be used.
template <typename T, typename Comparator = std::less<T>,
          typename ItemIndexer = DefaultIndexer<T>,
          typename Positions = MapPositions<T, ItemIndexer>>
class DynamicPriorityQueue {
 public:
  /// Construct a queue with initial capacity. A comparator or an indexer
  /// that is a pointer to a function is null in such a queue, which takes
  /// one element at most, and none without its indexer, until it is
  /// assigned a queue that was given them.
  DynamicPriorityQueue(std::size_t initial_capacity = 100) {
    RequireAlignedStorage();
    array_.resize(initial_capacity);
    position_.resize(initial_capacity);
  }

  /// Construct a queue that orders with the given comparator, for a
  /// comparator that carries state
  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare)
      : Compare(compare) {
    RequireAlignedStorage();
    array_.resize(initial_capacity);
    position_.resize(initial_capacity);
  }

  /// Construct a queue that orders with the given comparator and indexes with
  /// the given indexer, for a comparator or indexer that carries state
  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare,
                       const ItemIndexer& indexer)
      : Compare(compare), positions_(indexer) {
    RequireAlignedStorage();
    array_.resize(initial_capacity);
    position_.resize(initial_capacity);
  }

  /// Construct a queue with given elements. Where two elements have the
  /// same item index, the later one replaces the earlier, as with Push().
  DynamicPriorityQueue(const std::vector<T>& elements) {
    RequireAlignedStorage();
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
        Compare(other.Compare),
        positions_(other.positions_) {
    Rebind(array_, position_, positions_, element_num_);
  }

  /// Copies the elements and the store first, so a copy that runs out of
  /// memory there leaves this queue as it was. The comparator is then assigned, not made
  /// anew and moved in: a copy assignment asks the comparator type for its
  /// copy assignment only. If that assignment throws, this queue holds what
  /// it held. The store of the copy is taken over last, and the elements
  /// are bound to it where it then is: a store with no move of its own was
  /// copied, and holds the numbers at other addresses. If the store's move
  /// assignment or that binding throws, which with the default store only
  /// the indexer can make them do, this queue is left empty, as Clear()
  /// left it.
  DynamicPriorityQueue& operator=(const DynamicPriorityQueue& other) {
    if (this != &other) {
      std::vector<T> array(other.array_);
      std::vector<std::size_t*> position(other.position_.size());
      Positions positions(other.positions_);
      Rebind(array, position, positions, other.element_num_);
      Compare = other.Compare;
      Clear();
      positions_ = std::move(positions);
      Rebind(array, position, positions_, other.element_num_);
      element_num_ = other.element_num_;
      array_ = std::move(array);
      position_ = std::move(position);
    }
    return *this;
  }

  /// A moved-from queue is empty. The move of a store must keep the slot
  /// numbers where they are, so the pointers in position_ stay valid; the
  /// stores of the library do. The comparator and the store are moved
  /// before anything else, since only they can throw: the source then
  /// still holds its elements, and its comparator is what the move left of
  /// it.
  DynamicPriorityQueue(DynamicPriorityQueue&& other)
      : Compare(std::move(other.Compare)),
        positions_(std::move(other.positions_)) {
    element_num_ = other.element_num_;
    array_ = std::move(other.array_);
    position_ = std::move(other.position_);
    other.ForgetElements();
  }

  /// As the move constructor. If the assignment of the comparator throws,
  /// this queue holds what it held. If the assignment of the store throws,
  /// this queue is left empty. The source holds its elements in both cases.
  DynamicPriorityQueue& operator=(DynamicPriorityQueue&& other) {
    if (this != &other) {
      Compare = std::move(other.Compare);
      Clear();
      positions_ = std::move(other.positions_);
      element_num_ = other.element_num_;
      array_ = std::move(other.array_);
      position_ = std::move(other.position_);
      other.ForgetElements();
    }
    return *this;
  }

  /// The elements leave the queue, so a store that keeps the slot numbers
  /// outside the queue is left with none.
  ~DynamicPriorityQueue() { positions_.ReleaseAll(position_, element_num_); }

  /// Push new element to queue, update value if element already exists
  void Push(const T& element) {
    // Grow when there is no free slot after the last element. Position 0 is
    // not an element slot, and the array is empty after Clear() or when the
    // queue was built with no capacity.
    if (element_num_ + 1 >= array_.size()) {
      const std::size_t needed = element_num_ + 2;
      std::size_t size = std::max<std::size_t>(array_.size() * 2, needed);
      // Memory that both arrays hold already is used up before they get more
      const std::size_t held =
          std::min<std::size_t>(array_.capacity(), position_.capacity());
      if (held >= needed) size = std::min<std::size_t>(size, held);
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
  /// Pop makes the value it returns from the root first: a copy where the
  /// element can be copied and its move can throw, a move otherwise. If that
  /// throws, the queue holds its elements and its store knows them all; the
  /// root is unchanged after a copy, and as the move left it after a move.
  /// If the position store then throws when it is told that the root has
  /// left, a value that was moved out is put back by move assignment, and
  /// the queue holds the elements it held. If that assignment throws in its
  /// turn, its exception is the one that leaves Pop, and the root stays as
  /// the move left it. A throw after that, while the heap is put in order,
  /// leaves a queue that can only be destroyed. One of a copy or a move the
  /// compiler makes to return the value finds the root gone.
  /// A root that was copied is then moved out and destroyed, so the queue
  /// keeps nothing the element owned, as far as the move takes it.
  T Pop() {
    if (Empty()) ThrowEmpty("Pop");
    T min = static_cast<PoppedRoot>(array_[1]);
    // The store is told with the new value: it may not know a moved-from
    // element. If it throws, a value that was moved out goes back, so the
    // root is as it was. After a copy the root has kept its value.
    try {
      positions_.Release(min, position_[1]);
    } catch (...) {
      if (kPopMovesTheRoot) array_[1] = std::move(min);
      throw;
    }
    if (!kPopMovesTheRoot) DropRootValue();
    RemoveRoot();
    return min;
  }

  /// Update value of an existing element in queue, do nothing if the element
  /// not exists already
  void Update(const T& element) {
    // do nothing if element is not in queue
    const std::size_t* position = positions_.Find(element);
    if (position == nullptr || !Holds(position)) return;
    UpdateAt(*position, element);
  }

  /// Removes every element and keeps the memory. The time follows the size
  /// of that memory and not the number of elements: see "Operations" in
  /// docs/design/priority_queue.md.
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
  // Declared before the store: a move constructor moves the two in this
  // order, and a store that was moved cannot be given back
  queue_detail::Held<Comparator> Compare;
  /// Keeps the slot number of each element
  Positions positions_;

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

  /// Point each occupied slot of a queue at its entry in the queue's
  /// position store
  static void Rebind(const std::vector<T>& array,
                     std::vector<std::size_t*>& position, Positions& positions,
                     std::size_t element_num) {
    for (std::size_t i = 1; i <= element_num; ++i) {
      position[i] = positions.Obtain(array[i]);
      *position[i] = i;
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

  /// Whether std::move_if_noexcept moves an element: where its move cannot
  /// throw, and where it cannot be copied
  static constexpr bool kPopMovesTheRoot =
      std::is_nothrow_move_constructible<T>::value ||
      !std::is_copy_constructible<T>::value;

  /// What Pop() makes the value it returns from: what std::move_if_noexcept
  /// gives. That function does not take a slot of a std::vector<bool>,
  /// which is an object that stands for the bool; a cast to this type does.
  using PoppedRoot =
      typename std::conditional<kPopMovesTheRoot, T&&, const T&>::type;

  /// Moves the value of the root out and destroys it, after Pop() has copied
  /// it. Without this the value stays in a slot that holds no element: in
  /// the root if it was the only one, or in the last slot where the move
  /// assignment of T swaps.
  void DropRootValue() noexcept {
    try {
      T dropped = std::move(array_[1]);
      static_cast<void>(dropped);
    } catch (...) {
      // Pop() has its copy to return. What the move left stays in the slot
      // until another element takes it.
    }
  }

  /// Refuses an element type the arrays would store misaligned. Called by
  /// every constructor that makes the arrays: they hold elements from then
  /// on, also in a queue that is never destroyed.
  static void RequireAlignedStorage() {
    static_assert(storage_checks::IsAlignedWhenAllocated<T>::value,
                  "xmotion::DynamicPriorityQueue: an element aligned more "
                  "strictly than std::max_align_t needs aligned allocation, "
                  "which C++17 has: without it the object would be stored "
                  "misaligned. Define XMOTION_GRAPH_ALLOCATION_IS_ALIGNED if "
                  "the program's own operator new aligns for it");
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
