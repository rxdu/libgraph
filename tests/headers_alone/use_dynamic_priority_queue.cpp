// dynamic_priority_queue.hpp as the only include
#include "graph/impl/dynamic_priority_queue.hpp"

namespace {
struct Item {
  int id;
  double priority;
  bool operator<(const Item& other) const { return priority < other.priority; }
};
}  // namespace

int UseDynamicPriorityQueueAlone() {
  xmotion::DynamicPriorityQueue<Item> queue;
  queue.Push(Item{1, 2.0});
  queue.Push(Item{2, 1.0});
  queue.Update(Item{1, 0.5});
  return queue.Pop().id;
}
