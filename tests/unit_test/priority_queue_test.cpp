/*
 * priority_queue_test.cpp
 *
 * Created on: Jan 18, 2021 22:05
 * Description: DynamicPriorityQueue: its order against a linear scan under
 * random operations, priority updates in both directions, the position
 * store, copies and moves, an empty queue, and a Pop whose copy throws.
 *
 * Copyright (c) 2021 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <new>
#include <queue>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/impl/dynamic_priority_queue.hpp"
#include "support/test_seed.hpp"

using namespace xmotion;

namespace {

struct TestElement {
  TestElement() = default;
  TestElement(uint64_t _id, double _value) : id(_id), value(_value){};

  int64_t id = -1;
  double value = 0;
};

struct TEComparator {
  bool operator()(const TestElement& x, const TestElement& y) const {
    if (x.value < y.value) return true;
    return false;
  }

  bool operator()(TestElement* x, TestElement* y) const {
    if (x->value < y->value) return true;
    return false;
  }
};

}  // namespace

std::ostream& operator<<(std::ostream& os, const TestElement& e) {
  os << e.value;
  return os;
}

namespace {

struct DynamicPriorityQueueTest : testing::Test {
  DynamicPriorityQueueTest() {
    std::size_t i = 0;
    elements.push_back(TestElement(i++, 10));
    elements.push_back(TestElement(i++, 5));
    elements.push_back(TestElement(i++, 20));
    elements.push_back(TestElement(i++, 8));
    elements.push_back(TestElement(i++, 6));
    elements.push_back(TestElement(i++, 2));
    elements.push_back(TestElement(i++, 1));
    elements.push_back(TestElement(i++, 30));
  }

  std::vector<TestElement> elements;
};

}  // namespace

TEST_F(DynamicPriorityQueueTest, Constructor) {
  DynamicPriorityQueue<TestElement, TEComparator> queue1;
  ASSERT_TRUE(queue1.Empty());

  DynamicPriorityQueue<TestElement, TEComparator> queue2(50);
  queue2.Push(elements[0]);
  ASSERT_FALSE(queue2.Empty());

  DynamicPriorityQueue<TestElement, TEComparator> queue3(elements);
  ASSERT_FALSE(queue3.Empty());
  ASSERT_EQ(queue3.size(), elements.size());
}

TEST_F(DynamicPriorityQueueTest, PointerType) {
  std::vector<TestElement*> element_ptrs;
  for (std::size_t i = 0; i < elements.size(); ++i)
    element_ptrs.push_back(&elements[i]);
  DynamicPriorityQueue<TestElement*, TEComparator> queue(element_ptrs);
  ASSERT_EQ(queue.size(), elements.size());

  ASSERT_FLOAT_EQ(queue.Peek()->id, 6);
  ASSERT_FLOAT_EQ(queue.Peek()->value, 1);
}

TEST_F(DynamicPriorityQueueTest, PushPop) {
  DynamicPriorityQueue<TestElement, TEComparator> queue;
  queue.Push(elements[0]);
  ASSERT_FLOAT_EQ(queue.size(), 1);
  ASSERT_TRUE(queue.Contains(elements[0]));
  ASSERT_FALSE(queue.Contains(elements[1]));

  elements[0].value = 1.1;
  queue.Push(elements[0]);
  ASSERT_FLOAT_EQ(queue.Peek().value, 1.1);

  for (std::size_t i = 1; i < elements.size(); ++i) queue.Push(elements[i]);
  ASSERT_EQ(queue.size(), elements.size());
  ASSERT_TRUE(queue.Contains(elements[1]));

  queue.Peek();
  ASSERT_EQ(queue.size(), elements.size());

  queue.Pop();
  ASSERT_EQ(queue.size(), elements.size() - 1);

  queue.Clear();
  ASSERT_FLOAT_EQ(queue.size(), 0);

}

TEST_F(DynamicPriorityQueueTest, HeapProperty) {
  // 10, 5, 20, 8, 6, 2, 1, 30
  DynamicPriorityQueue<TestElement, TEComparator> queue;
  ASSERT_THROW(queue.Peek(), std::out_of_range);
  ASSERT_THROW(queue.Pop(), std::out_of_range);

  // add 10
  queue.Push(elements[0]);
  ASSERT_EQ(queue.Peek().id, 0);
  ASSERT_FLOAT_EQ(queue.Peek().value, 10);

  // add 5
  queue.Push(elements[1]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  // add 20
  queue.Push(elements[2]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  // add 8
  queue.Push(elements[3]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  // add 6
  queue.Push(elements[4]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  // add 2
  queue.Push(elements[5]);
  ASSERT_EQ(queue.Peek().id, 5);
  ASSERT_FLOAT_EQ(queue.Peek().value, 2);

  // add 1
  queue.Push(elements[6]);
  ASSERT_EQ(queue.Peek().id, 6);
  ASSERT_FLOAT_EQ(queue.Peek().value, 1);

  // add 30
  queue.Push(elements[7]);
  ASSERT_EQ(queue.Peek().id, 6);
  ASSERT_FLOAT_EQ(queue.Peek().value, 1);

  // now pop
  ASSERT_FLOAT_EQ(queue.Peek().value, 1);
  ASSERT_FLOAT_EQ(queue.Pop().value, 1);

  ASSERT_FLOAT_EQ(queue.Peek().value, 2);
  ASSERT_FLOAT_EQ(queue.Pop().value, 2);

  ASSERT_FLOAT_EQ(queue.Peek().value, 5);
  ASSERT_FLOAT_EQ(queue.Pop().value, 5);

  ASSERT_FLOAT_EQ(queue.Peek().value, 6);
  ASSERT_FLOAT_EQ(queue.Pop().value, 6);

  ASSERT_FLOAT_EQ(queue.Peek().value, 8);
  ASSERT_FLOAT_EQ(queue.Pop().value, 8);

  ASSERT_FLOAT_EQ(queue.Peek().value, 10);
  ASSERT_FLOAT_EQ(queue.Pop().value, 10);

  ASSERT_FLOAT_EQ(queue.Peek().value, 20);
  ASSERT_FLOAT_EQ(queue.Pop().value, 20);

  ASSERT_FLOAT_EQ(queue.Peek().value, 30);
  ASSERT_FLOAT_EQ(queue.Pop().value, 30);

}

TEST_F(DynamicPriorityQueueTest, Update) {
  // 10, 5, 20, 8, 6
  DynamicPriorityQueue<TestElement, TEComparator> queue;
  for (int i = 0; i < 5; ++i) queue.Push(elements[i]);

  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  elements[4].value = 5;
  queue.Update(elements[4]);

  ASSERT_FLOAT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  elements[4].value = 3;
  queue.Update(elements[4]);

  ASSERT_FLOAT_EQ(queue.Peek().id, 4);
  ASSERT_FLOAT_EQ(queue.Peek().value, 3);

  elements[4].value = 7;
  queue.Update(elements[4]);

  ASSERT_FLOAT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  elements[1].value = 9;
  elements[4].value = 15;
  queue.Update(elements[1]);
  queue.Update(elements[4]);

  ASSERT_FLOAT_EQ(queue.Peek().id, 3);
  ASSERT_FLOAT_EQ(queue.Peek().value, 8);
}

// ---------------------------------------------------------------------------
// Order after a priority change, checked against a linear scan for the minimum.
// ---------------------------------------------------------------------------

namespace {

// Priorities of the elements used by the outside-key tests, by id
std::map<int64_t, double> outside_keys;

// Orders ids by a priority that is not stored in the element. A search does
// this when it keeps costs in a side table and queues vertex handles.
struct OutsideKeyComparator {
  bool operator()(int64_t x, int64_t y) const {
    if (outside_keys[x] != outside_keys[y]) {
      return outside_keys[x] < outside_keys[y];
    }
    return x < y;
  }
};

struct IdentityIndexer {
  int64_t operator()(int64_t id) const { return id; }
};

struct KeyedElement {
  int64_t id = -1;
  double key = 0;
};

// Ids for random elements: ten in a row, and the same ten again with the
// upper 32 bits changed
int64_t RandomId(std::mt19937& rng, int64_t id_count) {
  const int64_t place = static_cast<int64_t>(rng() % id_count);
  return 1 + place % 10 + (place / 10) * (int64_t{1} << 32);
}

struct KeyedElementIndexer {
  int64_t operator()(const KeyedElement& e) const { return e.id; }
};

struct KeyLess {
  bool operator()(const KeyedElement& a, const KeyedElement& b) const {
    return a.key < b.key;
  }
};

// A comparator with state: one instance orders ascending, another descending.
struct DirectedComparator {
  bool descending;
  explicit DirectedComparator(bool d) : descending(d) {}
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    if (x.key != y.key) return descending ? x.key > y.key : x.key < y.key;
    return x.id < y.id;
  }
};

}  // namespace

// The sequence that returned a longer path from Dijkstra in v2.0.3: an element
// below the root has its priority lowered past the root, then is pushed again.
TEST(DynamicPriorityQueueOrderTest, LoweredOutsideKeyMovesUp) {
  outside_keys.clear();
  DynamicPriorityQueue<int64_t, OutsideKeyComparator, IdentityIndexer> queue;

  outside_keys[3] = 5;
  queue.Push(3);
  outside_keys[2] = 10;
  queue.Push(2);
  outside_keys[4] = 20;
  queue.Push(4);
  outside_keys[1] = 1;
  queue.Push(1);
  ASSERT_EQ(queue.Pop(), 1);

  outside_keys[2] = 2;
  queue.Push(2);

  EXPECT_EQ(queue.Pop(), 2);
  EXPECT_EQ(queue.Pop(), 3);
  EXPECT_EQ(queue.Pop(), 4);
  EXPECT_TRUE(queue.Empty());
}

TEST(DynamicPriorityQueueOrderTest, RaisedOutsideKeyMovesDown) {
  outside_keys.clear();
  DynamicPriorityQueue<int64_t, OutsideKeyComparator, IdentityIndexer> queue;
  for (int64_t id = 1; id <= 3; ++id) {
    outside_keys[id] = static_cast<double>(id);
    queue.Push(id);
  }

  outside_keys[1] = 10;
  queue.Update(1);

  EXPECT_EQ(queue.Pop(), 2);
  EXPECT_EQ(queue.Pop(), 3);
  EXPECT_EQ(queue.Pop(), 1);
}

// Random pushes, priority changes in both directions and pops. Every pop must
// return the element a linear scan finds. Priorities live outside the elements.
TEST(DynamicPriorityQueueOrderTest, RandomOperationsWithOutsideKeysMatchScan) {
  std::mt19937 rng(test_support::TestSeed(1u));
  const int64_t id_count = 40;
  long wrong_pops = 0;
  long pops = 0;

  for (int trial = 0; trial < 200; ++trial) {
    outside_keys.clear();
    DynamicPriorityQueue<int64_t, OutsideKeyComparator, IdentityIndexer> queue;
    std::set<int64_t> queued;

    for (int step = 0; step < 300; ++step) {
      const int64_t id = RandomId(rng, id_count);
      if (rng() % 2 == 0) {
        outside_keys[id] = static_cast<double>(rng() % 1000);
        queue.Push(id);  // inserts, or restores order after the change
        queued.insert(id);
      } else if (!queued.empty()) {
        int64_t expected = *queued.begin();
        for (int64_t candidate : queued) {
          if (OutsideKeyComparator()(candidate, expected)) expected = candidate;
        }
        const int64_t popped = queue.Pop();
        ++pops;
        if (popped != expected) ++wrong_pops;
        queued.erase(popped);
      }
    }
    ASSERT_EQ(queue.size(), queued.size());
  }
  EXPECT_EQ(wrong_pops, 0) << "of " << pops << " pops";
}

// The same, with the priority stored in each element, as the search's open
// list stores it.
TEST(DynamicPriorityQueueOrderTest, RandomOperationsWithKeyedElementsMatchScan) {
  std::mt19937 rng(test_support::TestSeed(2u));
  const int64_t id_count = 40;
  long wrong_pops = 0;
  long pops = 0;
  const DirectedComparator ascending(false);

  for (int trial = 0; trial < 200; ++trial) {
    DynamicPriorityQueue<KeyedElement, DirectedComparator, KeyedElementIndexer>
        queue(8, ascending);
    std::map<int64_t, double> queued;

    for (int step = 0; step < 300; ++step) {
      KeyedElement element;
      element.id = RandomId(rng, id_count);
      element.key = static_cast<double>(rng() % 1000);
      if (rng() % 2 == 0) {
        queue.Push(element);
        queued[element.id] = element.key;
      } else if (!queued.empty()) {
        KeyedElement expected;
        expected.id = queued.begin()->first;
        expected.key = queued.begin()->second;
        for (const auto& entry : queued) {
          KeyedElement candidate;
          candidate.id = entry.first;
          candidate.key = entry.second;
          if (ascending(candidate, expected)) expected = candidate;
        }
        const KeyedElement popped = queue.Pop();
        ++pops;
        if (popped.id != expected.id || popped.key != expected.key) ++wrong_pops;
        queued.erase(popped.id);
      }
    }
    ASSERT_EQ(queue.size(), queued.size());
  }
  EXPECT_EQ(wrong_pops, 0) << "of " << pops << " pops";
}

// The default store keeps a place for an element from Obtain() until the
// element is released, and none after that.
TEST(MapPositionsTest, AReleasedElementHasNoPlace) {
  MapPositions<KeyedElement, KeyedElementIndexer> store;
  KeyedElement first;
  first.id = 1;
  KeyedElement second;
  second.id = 2;
  EXPECT_EQ(store.Find(first), nullptr);

  std::size_t* place = store.Obtain(first);
  ASSERT_NE(place, nullptr);
  EXPECT_EQ(*place, 0u);
  *place = 7;
  EXPECT_EQ(store.Obtain(first), place);
  EXPECT_EQ(store.Find(first), place);
  EXPECT_EQ(store.Find(second), nullptr);

  store.Release(first, place);
  EXPECT_EQ(store.Find(first), nullptr);
  EXPECT_EQ(*store.Obtain(first), 0u);

  *store.Obtain(second) = 9;
  store.ReleaseAll(std::vector<std::size_t*>(), 0);
  EXPECT_EQ(store.Find(first), nullptr);
  EXPECT_EQ(store.Find(second), nullptr);
}

namespace {

// A position store that keeps each slot number outside the queue, in the
// object the element points to, as the search's open list keeps it in a
// vertex's search info.
struct Job {
  int64_t id = 0;
  std::size_t slot = 0;  // 0 while the job is in no queue
};

struct JobEntry {
  double cost = 0.0;
  Job* job = nullptr;
};

struct CheaperJobFirst {
  bool operator()(const JobEntry& x, const JobEntry& y) const {
    if (x.cost != y.cost) return x.cost < y.cost;
    return x.job->id < y.job->id;
  }
};

struct JobPositions {
  const std::size_t* Find(const JobEntry& entry) const {
    return entry.job->slot != 0 ? &entry.job->slot : nullptr;
  }
  std::size_t* Obtain(const JobEntry& entry) { return &entry.job->slot; }
  void Release(const JobEntry&, std::size_t* position) { *position = 0; }
  void ReleaseAll(const std::vector<std::size_t*>& positions,
                  std::size_t count) {
    for (std::size_t i = 1; i <= count; ++i) *positions[i] = 0;
  }
};

}  // namespace

using JobQueue = DynamicPriorityQueue<JobEntry, CheaperJobFirst,
                                      DefaultIndexer<JobEntry>, JobPositions>;

std::vector<Job> MakeJobs(int64_t count) {
  std::vector<Job> jobs(static_cast<std::size_t>(count));
  for (int64_t i = 0; i < count; ++i) jobs[static_cast<std::size_t>(i)].id = i;
  return jobs;
}

std::size_t JobsWithASlot(const std::vector<Job>& jobs) {
  std::size_t count = 0;
  for (const Job& job : jobs) {
    if (job.slot != 0) ++count;
  }
  return count;
}

// Random pushes, priority changes, updates and pops on a queue whose slot
// numbers live outside it. Every pop returns the element a linear scan
// finds, a job has a slot number exactly while it is in the queue, and the
// queue leaves none behind when it is destroyed.
TEST(DynamicPriorityQueuePositionsTest, RandomOperationsWithOutsidePositionsMatchScan) {
  std::mt19937 rng(test_support::TestSeed(3u));
  const int64_t job_count = 40;
  long wrong_pops = 0;
  long pops = 0;
  long wrong_membership = 0;

  for (int trial = 0; trial < 200; ++trial) {
    std::vector<Job> jobs = MakeJobs(job_count);
    {
      JobQueue queue(4);
      std::map<int64_t, double> queued;

      for (int step = 0; step < 300; ++step) {
        Job& job = jobs[rng() % job_count];
        const JobEntry entry{static_cast<double>(rng() % 1000), &job};
        const unsigned action = rng() % 4;
        if (action == 0 || action == 1) {
          queue.Push(entry);
          queued[job.id] = entry.cost;
        } else if (action == 2) {
          // Update changes a job that is in the queue and adds no other
          queue.Update(entry);
          if (queued.count(job.id) == 1) queued[job.id] = entry.cost;
        } else if (!queued.empty()) {
          auto expected = queued.begin();
          for (auto it = queued.begin(); it != queued.end(); ++it) {
            if (it->second < expected->second) expected = it;
          }
          const JobEntry popped = queue.Pop();
          ++pops;
          if (popped.job->id != expected->first ||
              popped.cost != expected->second) {
            ++wrong_pops;
          }
          queued.erase(popped.job->id);
        }
        for (const Job& each : jobs) {
          const bool in_queue = queued.count(each.id) == 1;
          if ((each.slot != 0) != in_queue ||
              queue.Contains(JobEntry{0.0, &jobs[each.id]}) != in_queue) {
            ++wrong_membership;
          }
        }
      }
      ASSERT_EQ(queue.size(), queued.size());
    }
    ASSERT_EQ(JobsWithASlot(jobs), 0u) << "after the queue was destroyed";
  }
  EXPECT_EQ(wrong_pops, 0) << "of " << pops << " pops";
  EXPECT_EQ(wrong_membership, 0);
}

TEST(DynamicPriorityQueuePositionsTest, ClearLeavesNoSlotNumberOutsideTheQueue) {
  std::vector<Job> jobs = MakeJobs(10);
  JobQueue queue;
  for (Job& job : jobs) queue.Push(JobEntry{static_cast<double>(10 - job.id), &job});
  ASSERT_EQ(JobsWithASlot(jobs), 10u);

  queue.Clear();
  EXPECT_TRUE(queue.Empty());
  EXPECT_EQ(JobsWithASlot(jobs), 0u);

  // The queue takes the same jobs again
  for (Job& job : jobs) queue.Push(JobEntry{static_cast<double>(job.id), &job});
  for (int64_t id = 0; id < 10; ++id) EXPECT_EQ(queue.Pop().job->id, id);
  EXPECT_EQ(JobsWithASlot(jobs), 0u);
}

// A number inside the queue's arrays, of a slot the queue has left: the
// queue's record still names the job that last held the slot. Nothing here
// reads outside an array, whatever the queue answers.
TEST(DynamicPriorityQueuePositionsTest, ASlotNumberOfASlotTheQueueHasLeftIsNotTrusted) {
  std::vector<Job> jobs = MakeJobs(2);
  JobQueue queue(100);
  queue.Push(JobEntry{1.0, &jobs[0]});  // slot 1
  queue.Push(JobEntry{2.0, &jobs[1]});  // slot 2
  queue.Pop();                          // job 0 leaves; job 1 moves to slot 1
  queue.Pop();                          // job 1 leaves; the queue is empty
  ASSERT_TRUE(queue.Empty());
  ASSERT_EQ(jobs[1].slot, 0u);

  jobs[1].slot = 2;
  EXPECT_FALSE(queue.Contains(JobEntry{0.0, &jobs[1]}));
  jobs[1].slot = 1;
  EXPECT_FALSE(queue.Contains(JobEntry{0.0, &jobs[1]}));
}

// The numbers are kept in memory the queue does not own. The queue uses one
// only after checking it against its own record, so a number that something
// else left there, such as a search that an exception ended, is ignored.
TEST(DynamicPriorityQueuePositionsTest, ASlotNumberTheQueueDidNotWriteIsNotTrusted) {
  std::vector<Job> jobs = MakeJobs(5);
  jobs[0].slot = 1;        // the slot the first job pushed will take
  jobs[1].slot = 3;        // a free slot of the heap
  jobs[2].slot = 99;       // the last slot of the heap
  jobs[3].slot = 100;      // one past it
  jobs[4].slot = 1000000;  // far outside it

  JobQueue queue(100);
  for (Job& job : jobs) {
    // ASSERT: Update() of a queue that trusts the number writes through it
    ASSERT_FALSE(queue.Contains(JobEntry{0.0, &job})) << "job " << job.id;
    queue.Update(JobEntry{0.0, &job});
  }
  ASSERT_TRUE(queue.Empty());

  queue.Push(JobEntry{9.0, &jobs[4]});
  EXPECT_EQ(queue.size(), 1u);
  EXPECT_TRUE(queue.Contains(JobEntry{0.0, &jobs[4]}));
  // Job 0 claims slot 1, which holds job 4
  EXPECT_FALSE(queue.Contains(JobEntry{0.0, &jobs[0]}));
  for (int64_t id = 0; id < 4; ++id) {
    queue.Push(JobEntry{static_cast<double>(id), &jobs[id]});
  }
  ASSERT_EQ(queue.size(), 5u);
  for (int64_t id = 0; id < 5; ++id) EXPECT_EQ(queue.Pop().job->id, id);
  EXPECT_EQ(JobsWithASlot(jobs), 0u);
}

// A moved queue keeps its elements and their slot numbers. The source is
// empty and writes no slot number when it is destroyed.
TEST(DynamicPriorityQueuePositionsTest, AMoveKeepsTheSlotNumbers) {
  std::vector<Job> jobs = MakeJobs(10);
  JobQueue target;
  {
    JobQueue source;
    for (Job& job : jobs) source.Push(JobEntry{static_cast<double>(job.id), &job});
    target = std::move(source);
    EXPECT_TRUE(source.Empty());
  }
  ASSERT_EQ(JobsWithASlot(jobs), 10u);

  JobQueue constructed(std::move(target));
  EXPECT_TRUE(target.Empty());
  ASSERT_EQ(JobsWithASlot(jobs), 10u);
  constructed.Push(JobEntry{-1.0, &jobs[7]});  // found through its slot number
  EXPECT_EQ(constructed.size(), 10u);
  EXPECT_EQ(constructed.Pop().job->id, 7);
  for (int64_t id = 0; id < 10; ++id) {
    if (id != 7) EXPECT_EQ(constructed.Pop().job->id, id);
  }
  EXPECT_EQ(JobsWithASlot(jobs), 0u);
}

// The elements a queue held before it was assigned to leave it.
TEST(DynamicPriorityQueuePositionsTest, AMoveAssignmentReleasesTheElementsItReplaces) {
  std::vector<Job> old_jobs = MakeJobs(6);
  std::vector<Job> new_jobs = MakeJobs(4);
  JobQueue target;
  for (Job& job : old_jobs) target.Push(JobEntry{static_cast<double>(job.id), &job});
  JobQueue source;
  for (Job& job : new_jobs) source.Push(JobEntry{static_cast<double>(job.id), &job});

  target = std::move(source);
  EXPECT_EQ(JobsWithASlot(old_jobs), 0u);
  EXPECT_EQ(JobsWithASlot(new_jobs), 4u);
  EXPECT_EQ(target.size(), 4u);
  for (int64_t id = 0; id < 4; ++id) EXPECT_EQ(target.Pop().job->id, id);
}

// The queue orders with the comparator instance it is given, not with a
// default-constructed one.
TEST(DynamicPriorityQueueOrderTest, UsesTheComparatorInstanceItIsGiven) {
  DynamicPriorityQueue<KeyedElement, DirectedComparator, KeyedElementIndexer>
      descending(4, DirectedComparator(true));
  for (int64_t id = 1; id <= 5; ++id) {
    KeyedElement element;
    element.id = id;
    element.key = static_cast<double>(id * 10);
    descending.Push(element);
  }

  for (int64_t id = 5; id >= 1; --id) {
    EXPECT_EQ(descending.Pop().id, id);
  }
}

// ---------------------------------------------------------------------------
// Storage: growth from an empty array, and the position map after Pop.
// ---------------------------------------------------------------------------

namespace {

// Pushes ids 1..count with descending keys, then expects them back ascending.
template <typename Queue>
void ExpectPushThenPopInOrder(Queue& queue, int64_t count) {
  for (int64_t id = 1; id <= count; ++id) {
    KeyedElement element;
    element.id = id;
    element.key = static_cast<double>(count - id);
    queue.Push(element);
  }
  ASSERT_EQ(queue.size(), static_cast<std::size_t>(count));
  for (int64_t id = count; id >= 1; --id) {
    ASSERT_EQ(queue.Pop().id, id);
  }
  EXPECT_TRUE(queue.Empty());
}

// An element whose id lives in a member that a move empties.
struct MovedFromLosesId {
  std::vector<int64_t> id;
  double key = 0;
};

struct MovedFromLosesIdIndexer {
  int64_t operator()(const MovedFromLosesId& e) const {
    return e.id.empty() ? -1 : e.id[0];
  }
};

struct MovedFromLosesIdComparator {
  bool operator()(const MovedFromLosesId& x, const MovedFromLosesId& y) const {
    return x.key < y.key;
  }
};

using KeyedQueue =
    DynamicPriorityQueue<KeyedElement, DirectedComparator, KeyedElementIndexer>;

}  // namespace

// Clear() empties the array. The next pushes must grow it again, past the
// capacity it had before.
TEST(DynamicPriorityQueueStorageTest, PushAfterClearGrowsTheArray) {
  KeyedQueue queue(4, DirectedComparator(false));
  ExpectPushThenPopInOrder(queue, 10);

  queue.Clear();

  ExpectPushThenPopInOrder(queue, 1000);
}

TEST(DynamicPriorityQueueStorageTest, ZeroInitialCapacityGrowsOnFirstPush) {
  KeyedQueue queue(0, DirectedComparator(false));
  ExpectPushThenPopInOrder(queue, 100);
}

TEST(DynamicPriorityQueueStorageTest, EmptyElementVectorGrowsOnFirstPush) {
  DynamicPriorityQueue<TestElement, TEComparator> queue(
      std::vector<TestElement>{});
  queue.Push(TestElement(7, 1.0));
  EXPECT_EQ(queue.Pop().id, 7);
}

// Pop must take the element out of the position map by the id it had in the
// queue, not by what is left of it after it is moved out.
TEST(DynamicPriorityQueueStorageTest, PopRemovesTheElementFromThePositionMap) {
  DynamicPriorityQueue<MovedFromLosesId, MovedFromLosesIdComparator,
                       MovedFromLosesIdIndexer>
      queue;
  for (int64_t id = 1; id <= 3; ++id) {
    MovedFromLosesId element;
    element.id.push_back(id);
    element.key = static_cast<double>(id);
    queue.Push(element);
  }

  MovedFromLosesId popped = queue.Pop();

  ASSERT_EQ(popped.id.size(), 1u);
  EXPECT_EQ(popped.id[0], 1);
  EXPECT_FALSE(queue.Contains(popped));
  EXPECT_EQ(queue.size(), 2u);

  // Pushing it again must insert it, not update a stale position.
  queue.Push(popped);
  EXPECT_EQ(queue.size(), 3u);
  EXPECT_EQ(queue.Pop().id[0], 1);
  EXPECT_EQ(queue.Pop().id[0], 2);
  EXPECT_EQ(queue.Pop().id[0], 3);
}

// The queue keeps, for each heap slot, a pointer into its own position map.
// A copy must point into the copy's map, and a move must leave the source
// empty. Each test changes priorities after the copy or move, which makes
// the queue look positions up, and compares every pop with a linear scan.

namespace {

using KeyedQueue =
    DynamicPriorityQueue<KeyedElement, DirectedComparator, KeyedElementIndexer>;
using KeyedModel = std::map<int64_t, double>;

// Pushes `count` elements with 40 different ids and new priorities, in the
// queue and in the model
void PushRandom(KeyedQueue& queue, KeyedModel& model, std::mt19937& rng,
                int count) {
  for (int i = 0; i < count; ++i) {
    KeyedElement element;
    element.id = RandomId(rng, 40);
    element.key = static_cast<double>(rng() % 1000);
    queue.Push(element);
    model[element.id] = element.key;
  }
}

// Pops `count` elements, or all of them if `count` is negative. Returns how
// many differ from what a scan of the model finds.
long WrongPops(KeyedQueue& queue, KeyedModel& model, int count) {
  const DirectedComparator ascending(false);
  long wrong = 0;
  while (count != 0 && !model.empty()) {
    KeyedElement expected;
    expected.id = model.begin()->first;
    expected.key = model.begin()->second;
    for (const auto& entry : model) {
      KeyedElement candidate;
      candidate.id = entry.first;
      candidate.key = entry.second;
      if (ascending(candidate, expected)) expected = candidate;
    }
    const KeyedElement popped = queue.Pop();
    if (popped.id != expected.id || popped.key != expected.key) ++wrong;
    model.erase(expected.id);
    --count;
  }
  return wrong;
}

}  // namespace

TEST(DynamicPriorityQueueCopyTest, ACopyAndItsSourceChangeIndependently) {
  const DirectedComparator ascending(false);
  for (unsigned seed = 1; seed <= 20; ++seed) {
    std::mt19937 rng(test_support::TestSeed(seed));
    KeyedQueue source(8, ascending);
    KeyedModel source_model;
    PushRandom(source, source_model, rng, 60);

    KeyedQueue copy(source);
    KeyedModel copy_model = source_model;

    // Each queue is changed while the other one is watched
    PushRandom(source, source_model, rng, 60);
    EXPECT_EQ(WrongPops(source, source_model, 10), 0) << "seed " << seed;
    PushRandom(copy, copy_model, rng, 60);
    EXPECT_EQ(WrongPops(copy, copy_model, 10), 0) << "seed " << seed;
    PushRandom(source, source_model, rng, 20);

    EXPECT_EQ(copy.size(), copy_model.size());
    EXPECT_EQ(source.size(), source_model.size());
    EXPECT_EQ(WrongPops(copy, copy_model, -1), 0) << "seed " << seed;
    EXPECT_EQ(WrongPops(source, source_model, -1), 0) << "seed " << seed;
    EXPECT_TRUE(copy.Empty());
    EXPECT_TRUE(source.Empty());
  }
}

TEST(DynamicPriorityQueueCopyTest, CopyAssignmentReplacesTheContents) {
  const DirectedComparator ascending(false);
  std::mt19937 rng(test_support::TestSeed(7u));
  KeyedQueue source(8, ascending);
  KeyedModel source_model;
  PushRandom(source, source_model, rng, 60);

  KeyedQueue target(8, ascending);
  KeyedModel target_model;
  PushRandom(target, target_model, rng, 30);

  target = source;
  target_model = source_model;
  source.Clear();  // the target must not depend on the source any more

  PushRandom(target, target_model, rng, 60);
  EXPECT_EQ(target.size(), target_model.size());
  EXPECT_EQ(WrongPops(target, target_model, -1), 0);
}

namespace {

// A comparator that can be assigned from another, and neither copied from a
// const one nor move assigned
struct AssignedComparator {
  static int assignments;
  static int copies;
  AssignedComparator() = default;
  AssignedComparator(AssignedComparator&) { ++copies; }
  AssignedComparator& operator=(const AssignedComparator&) {
    ++assignments;
    return *this;
  }
  AssignedComparator& operator=(AssignedComparator&&) = delete;
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    return x.key < y.key;
  }
};
int AssignedComparator::assignments = 0;
int AssignedComparator::copies = 0;

}  // namespace

// A copy assignment assigns the comparator once. It makes no comparator, so
// it asks the comparator type for its copy assignment only.
TEST(DynamicPriorityQueueCopyTest, CopyAssignmentAssignsTheComparator) {
  using Queue = DynamicPriorityQueue<KeyedElement, AssignedComparator,
                                     KeyedElementIndexer>;
  Queue source;
  source.Push(KeyedElement{1, 3.0});
  source.Push(KeyedElement{2, 1.0});
  source.Push(KeyedElement{3, 2.0});
  Queue target;
  target.Push(KeyedElement{9, 0.5});

  AssignedComparator::assignments = 0;
  AssignedComparator::copies = 0;
  target = source;
  EXPECT_EQ(AssignedComparator::assignments, 1);
  EXPECT_EQ(AssignedComparator::copies, 0);

  source.Clear();
  ASSERT_EQ(target.size(), 3u);
  EXPECT_EQ(target.Pop().id, 2);
  EXPECT_EQ(target.Pop().id, 3);
  EXPECT_EQ(target.Pop().id, 1);
}

namespace {

// An indexer that can be copied and whose move operations are deleted
struct IndexerThatIsNotMoved {
  IndexerThatIsNotMoved() = default;
  IndexerThatIsNotMoved(const IndexerThatIsNotMoved&) = default;
  IndexerThatIsNotMoved& operator=(const IndexerThatIsNotMoved&) = default;
  IndexerThatIsNotMoved(IndexerThatIsNotMoved&&) = delete;
  IndexerThatIsNotMoved& operator=(IndexerThatIsNotMoved&&) = delete;
  int64_t operator()(const KeyedElement& element) const { return element.id; }
};

struct LowerKeyFirst {
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    return x.key < y.key;
  }
};

// Gives every element of the queue a new key and pops them all. Returns how
// many pops were out of order or missing: a queue whose slot numbers are
// kept in a store it no longer owns takes each new key for a new element.
template <typename Queue>
int WrongPopsAfterNewKeys(Queue& queue, int count) {
  for (int id = 0; id < count; ++id) {
    queue.Push(KeyedElement{id, static_cast<double>((id * 7) % count)});
  }
  int wrong = queue.size() == static_cast<std::size_t>(count) ? 0 : 1;
  double last = -1.0;
  while (!queue.Empty()) {
    const KeyedElement element = queue.Pop();
    if (element.key < last) ++wrong;
    last = element.key;
  }
  return wrong;
}

template <typename Queue>
void PushDescending(Queue& queue, int count) {
  for (int id = 0; id < count; ++id) {
    queue.Push(KeyedElement{id, static_cast<double>(count - id)});
  }
}

}  // namespace

// A copy or a move of the queue moves the map of the default store, also
// for an indexer that cannot be moved. A map that was copied in its place
// would leave the queue's pointers in the map that goes away.
TEST(DynamicPriorityQueueCopyTest, AQueueWhoseIndexerIsNotMovedKeepsItsSlotNumbers) {
  using Queue = DynamicPriorityQueue<KeyedElement, LowerKeyFirst,
                                     IndexerThatIsNotMoved>;
  Queue source;
  PushDescending(source, 20);

  Queue assigned;
  assigned.Push(KeyedElement{99, 0.5});
  assigned = source;
  EXPECT_EQ(WrongPopsAfterNewKeys(assigned, 20), 0);

  Queue move_assigned;
  move_assigned.Push(KeyedElement{99, 0.5});
  move_assigned = std::move(source);
  EXPECT_TRUE(source.Empty());
  EXPECT_EQ(WrongPopsAfterNewKeys(move_assigned, 20), 0);

  PushDescending(source, 20);
  Queue moved(std::move(source));
  EXPECT_TRUE(source.Empty());
  EXPECT_EQ(WrongPopsAfterNewKeys(moved, 20), 0);
}

namespace {

// A comparator and an indexer with copy operations only, as a class that
// owns memory has them. Each operation throws when it is told to, so a
// "move" of one, which is a copy, can throw too.
struct ThrowsWhenTold {
  static bool assign_comparator;
  static bool copy_comparator;
  static bool assign_indexer;
  static bool copy_indexer;
  // The calls of the indexer that work before one throws; -1 for no limit
  static int indexer_calls_left;
  static void Reset() {
    assign_comparator = copy_comparator = false;
    assign_indexer = copy_indexer = false;
    indexer_calls_left = -1;
  }
};
bool ThrowsWhenTold::assign_comparator = false;
bool ThrowsWhenTold::copy_comparator = false;
bool ThrowsWhenTold::assign_indexer = false;
bool ThrowsWhenTold::copy_indexer = false;
int ThrowsWhenTold::indexer_calls_left = -1;

struct ComparatorThatThrows {
  ComparatorThatThrows() {}
  ComparatorThatThrows(const ComparatorThatThrows&) {
    if (ThrowsWhenTold::copy_comparator) throw std::bad_alloc();
  }
  ComparatorThatThrows& operator=(const ComparatorThatThrows&) {
    if (ThrowsWhenTold::assign_comparator) throw std::bad_alloc();
    return *this;
  }
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    return x.key < y.key;
  }
};

struct IndexerThatThrows {
  IndexerThatThrows() {}
  IndexerThatThrows(const IndexerThatThrows&) {
    if (ThrowsWhenTold::copy_indexer) throw std::bad_alloc();
  }
  IndexerThatThrows& operator=(const IndexerThatThrows&) {
    if (ThrowsWhenTold::assign_indexer) throw std::bad_alloc();
    return *this;
  }
  int64_t operator()(const KeyedElement& element) const {
    int& left = ThrowsWhenTold::indexer_calls_left;
    if (left == 0) throw std::bad_alloc();
    if (left > 0) --left;
    return element.id;
  }
};

using ThrowingQueue = DynamicPriorityQueue<KeyedElement, ComparatorThatThrows,
                                           IndexerThatThrows>;

// The ids a queue pops, in order
std::vector<int64_t> PoppedIds(ThrowingQueue& queue) {
  std::vector<int64_t> ids;
  while (!queue.Empty()) ids.push_back(queue.Pop().id);
  return ids;
}

struct DynamicPriorityQueueThrowTest : testing::Test {
  DynamicPriorityQueueThrowTest() {
    ThrowsWhenTold::Reset();
    source.Push(KeyedElement{1, 3.0});
    source.Push(KeyedElement{2, 1.0});
    source.Push(KeyedElement{3, 2.0});
    target.Push(KeyedElement{7, 5.0});
    target.Push(KeyedElement{8, 4.0});
  }
  ~DynamicPriorityQueueThrowTest() override { ThrowsWhenTold::Reset(); }

  // The queue is empty and works as a new one
  static void ExpectEmptyAndUsable(ThrowingQueue& queue) {
    EXPECT_TRUE(queue.Empty());
    EXPECT_EQ(queue.size(), 0u);
    queue.Push(KeyedElement{1, 2.0});
    queue.Push(KeyedElement{5, 1.0});
    queue.Push(KeyedElement{1, 0.5});
    EXPECT_EQ(PoppedIds(queue), (std::vector<int64_t>{1, 5}));
  }

  ThrowingQueue source;
  ThrowingQueue target;
  const std::vector<int64_t> of_source{2, 3, 1};
  const std::vector<int64_t> of_target{8, 7};
};

}  // namespace

// The comparator is assigned before the target changes, so an assignment of
// it that throws leaves the elements of the target.
TEST_F(DynamicPriorityQueueThrowTest, ACopyAssignmentWhoseComparatorThrowsLeavesTheElements) {
  ThrowsWhenTold::assign_comparator = true;
  EXPECT_THROW(target = source, std::bad_alloc);
  ThrowsWhenTold::Reset();
  EXPECT_EQ(target.size(), 2u);
  EXPECT_EQ(PoppedIds(target), of_target);
  EXPECT_EQ(PoppedIds(source), of_source);
}

// The store of the copy is taken over after the comparator. Its move
// assignment assigns the indexer, and one that throws cannot be undone: the
// target is left empty, not with elements whose slot numbers are in a map
// that is gone.
TEST_F(DynamicPriorityQueueThrowTest, ACopyAssignmentWhoseIndexerAssignmentThrowsLeavesTheQueueEmpty) {
  ThrowsWhenTold::assign_indexer = true;
  EXPECT_THROW(target = source, std::bad_alloc);
  ThrowsWhenTold::Reset();
  // A target that is not empty holds elements without their slot numbers
  ASSERT_TRUE(target.Empty());
  ExpectEmptyAndUsable(target);
  EXPECT_EQ(PoppedIds(source), of_source);
}

// A copy assignment calls the indexer once for each element before the
// target changes, and once more when the store is in place. A throw among
// the first calls leaves the target as it was, one among the second leaves
// it empty.
TEST_F(DynamicPriorityQueueThrowTest, ACopyAssignmentWhoseIndexerCallThrowsLeavesTheQueueAsItWasOrEmpty) {
  for (int calls = 0; calls < 3; ++calls) {
    SCOPED_TRACE(calls);
    ThrowingQueue queue(target);
    ThrowsWhenTold::indexer_calls_left = calls;
    EXPECT_THROW(queue = source, std::bad_alloc);
    ThrowsWhenTold::Reset();
    EXPECT_EQ(PoppedIds(queue), of_target);
  }
  for (int calls = 3; calls < 6; ++calls) {
    SCOPED_TRACE(calls);
    ThrowingQueue queue(target);
    ThrowsWhenTold::indexer_calls_left = calls;
    EXPECT_THROW(queue = source, std::bad_alloc);
    ThrowsWhenTold::Reset();
    ASSERT_TRUE(queue.Empty());
    ExpectEmptyAndUsable(queue);
  }
  EXPECT_EQ(PoppedIds(source), of_source);
}

// A copy of the indexer is made before the target changes.
TEST_F(DynamicPriorityQueueThrowTest, ACopyAssignmentWhoseIndexerCopyThrowsLeavesTheQueueAsItWas) {
  ThrowsWhenTold::copy_indexer = true;
  EXPECT_THROW(target = source, std::bad_alloc);
  ThrowsWhenTold::Reset();
  EXPECT_EQ(PoppedIds(target), of_target);
  EXPECT_EQ(PoppedIds(source), of_source);
}

TEST_F(DynamicPriorityQueueThrowTest, AMoveAssignmentWhoseComparatorThrowsLeavesBothQueues) {
  ThrowsWhenTold::assign_comparator = true;
  EXPECT_THROW(target = std::move(source), std::bad_alloc);
  ThrowsWhenTold::Reset();
  EXPECT_EQ(PoppedIds(target), of_target);
  EXPECT_EQ(PoppedIds(source), of_source);
}

TEST_F(DynamicPriorityQueueThrowTest, AMoveAssignmentWhoseIndexerThrowsLeavesTheSourceItsElements) {
  ThrowsWhenTold::assign_indexer = true;
  EXPECT_THROW(target = std::move(source), std::bad_alloc);
  ThrowsWhenTold::Reset();
  // A target that is not empty has taken the arrays of the source, and
  // neither queue can then be used
  ASSERT_TRUE(target.Empty());
  ExpectEmptyAndUsable(target);
  // The source still knows its elements: a new key is not a new element
  EXPECT_EQ(source.size(), 3u);
  source.Push(KeyedElement{1, 0.5});
  EXPECT_EQ(PoppedIds(source), (std::vector<int64_t>{1, 2, 3}));
}

// A move constructor moves the comparator and the store before the arrays,
// so one that throws has taken nothing from the source.
TEST_F(DynamicPriorityQueueThrowTest, AMoveConstructionThatThrowsLeavesTheSourceItsElements) {
  ThrowsWhenTold::copy_comparator = true;
  EXPECT_THROW(ThrowingQueue moved(std::move(source)), std::bad_alloc);
  ThrowsWhenTold::Reset();
  EXPECT_EQ(source.size(), 3u);

  ThrowsWhenTold::copy_indexer = true;
  EXPECT_THROW(ThrowingQueue moved(std::move(source)), std::bad_alloc);
  ThrowsWhenTold::Reset();
  EXPECT_EQ(source.size(), 3u);
  source.Push(KeyedElement{1, 0.5});
  EXPECT_EQ(PoppedIds(source), (std::vector<int64_t>{1, 2, 3}));
}

namespace {

// A position store of the caller's with copy operations and no move of its
// own, as a class written with a destructor or the copy operations has it.
// A move of such a store is a copy, and the numbers of the copy are at
// other addresses.
struct StoreThatIsCopied {
  StoreThatIsCopied() {}
  StoreThatIsCopied(const StoreThatIsCopied& other) : numbers(other.numbers) {}
  StoreThatIsCopied& operator=(const StoreThatIsCopied& other) {
    numbers = other.numbers;
    return *this;
  }
  const std::size_t* Find(const KeyedElement& element) const {
    auto entry = numbers.find(element.id);
    return entry == numbers.end() ? nullptr : &entry->second;
  }
  std::size_t* Obtain(const KeyedElement& element) {
    return &numbers[element.id];
  }
  void Release(const KeyedElement& element, std::size_t*) {
    numbers.erase(element.id);
  }
  void ReleaseAll(const std::vector<std::size_t*>&, std::size_t) {
    numbers.clear();
  }
  std::map<int64_t, std::size_t> numbers;
};

// A comparator and an indexer that count the copies made of them, and can
// be moved without one
template <typename Tag>
struct CountsItsCopies {
  static int copies;
  CountsItsCopies() {}
  CountsItsCopies(const CountsItsCopies&) { ++copies; }
  CountsItsCopies(CountsItsCopies&&) noexcept {}
  CountsItsCopies& operator=(const CountsItsCopies&) {
    ++copies;
    return *this;
  }
  CountsItsCopies& operator=(CountsItsCopies&&) noexcept { return *this; }
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    return x.key < y.key;
  }
  int64_t operator()(const KeyedElement& element) const { return element.id; }
};
template <typename Tag>
int CountsItsCopies<Tag>::copies = 0;
using CountedComparator = CountsItsCopies<struct ComparatorTag>;
using CountedIndexer = CountsItsCopies<struct IndexerTag>;

}  // namespace

// A copy assignment binds its elements to the store the queue ends with. It
// does not count on the store's move to keep the numbers where they are.
TEST(DynamicPriorityQueuePositionsTest, ACopyAssignmentBindsItsElementsToAStoreThatIsCopied) {
  using Queue = DynamicPriorityQueue<KeyedElement, LowerKeyFirst,
                                     KeyedElementIndexer, StoreThatIsCopied>;
  Queue source;
  PushDescending(source, 9);
  Queue target;
  target.Push(KeyedElement{99, 0.5});

  target = source;
  source.Clear();
  EXPECT_EQ(WrongPopsAfterNewKeys(target, 9), 0);

  Queue copy(target);
  PushDescending(copy, 9);
  EXPECT_EQ(WrongPopsAfterNewKeys(copy, 9), 0);
}

// A move of the default store throws only where its map or its indexer
// can, so a container of queues' stores moves them where the standard
// library's map lets it.
using StoreOfKeyedElements = MapPositions<KeyedElement, KeyedElementIndexer>;
using MapOfSlotNumbers = std::unordered_map<int64_t, std::size_t>;
static_assert(std::is_nothrow_move_constructible<StoreOfKeyedElements>::value ==
                  std::is_nothrow_move_constructible<MapOfSlotNumbers>::value,
              "the move constructor of MapPositions is noexcept where its "
              "map's is");
static_assert(std::is_nothrow_move_assignable<StoreOfKeyedElements>::value ==
                  std::is_nothrow_move_assignable<MapOfSlotNumbers>::value,
              "the move assignment of MapPositions is noexcept where its "
              "map's is");

// A move of a queue moves its comparator and its indexer.
TEST(DynamicPriorityQueueCopyTest, AMoveCopiesNeitherTheComparatorNorTheIndexer) {
  using Queue = DynamicPriorityQueue<KeyedElement, CountedComparator,
                                     CountedIndexer>;
  Queue source;
  PushDescending(source, 5);
  Queue target;
  target.Push(KeyedElement{99, 0.5});

  CountedComparator::copies = 0;
  CountedIndexer::copies = 0;
  Queue moved(std::move(source));
  EXPECT_EQ(CountedComparator::copies, 0);
  EXPECT_EQ(CountedIndexer::copies, 0);

  target = std::move(moved);
  EXPECT_EQ(CountedComparator::copies, 0);
  EXPECT_EQ(CountedIndexer::copies, 0);
  EXPECT_EQ(target.size(), 5u);
}

namespace {

// A comparator that orders ascending when it is made without a direction,
// so a queue that made its own in place of the one it was given would
// still compile
struct ComparatorWithADirection {
  bool descending;
  ComparatorWithADirection() : descending(false) {}
  explicit ComparatorWithADirection(bool d) : descending(d) {}
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    return descending ? x.key > y.key : x.key < y.key;
  }
};

}  // namespace

// The constructor that takes a comparator and an indexer uses both.
TEST(DynamicPriorityQueueOrderTest, TheConstructorWithAnIndexerUsesTheComparatorItIsGiven) {
  DynamicPriorityQueue<KeyedElement, ComparatorWithADirection, KeyedElementIndexer>
      queue(4, ComparatorWithADirection(true), KeyedElementIndexer());
  queue.Push(KeyedElement{1, 1.0});
  queue.Push(KeyedElement{2, 3.0});
  queue.Push(KeyedElement{3, 2.0});
  EXPECT_EQ(queue.Pop().id, 2);
  EXPECT_EQ(queue.Pop().id, 3);
  EXPECT_EQ(queue.Pop().id, 1);
}

// An indexer that is a pointer to a function is given to the constructor.
// A queue made without one holds a null pointer until it is assigned a
// queue that was given the indexer.
int64_t IdOfKeyedElement(const KeyedElement& element) { return element.id; }

TEST(DynamicPriorityQueueOrderTest, AnIndexerMayBeAPointerToAFunction) {
  using FunctionIndexer = int64_t (*)(const KeyedElement&);
  using Queue = DynamicPriorityQueue<KeyedElement, LowerKeyFirst, FunctionIndexer>;
  Queue queue(4, LowerKeyFirst(), &IdOfKeyedElement);
  PushDescending(queue, 6);
  Queue copy(queue);
  Queue assigned(4, LowerKeyFirst(), &IdOfKeyedElement);
  assigned = queue;
  Queue made_without;
  made_without = queue;
  Queue copy_of_one_made_without((Queue()));
  EXPECT_TRUE(copy_of_one_made_without.Empty());
  Queue moved(std::move(queue));
  EXPECT_EQ(WrongPopsAfterNewKeys(copy, 6), 0);
  EXPECT_EQ(WrongPopsAfterNewKeys(assigned, 6), 0);
  EXPECT_EQ(WrongPopsAfterNewKeys(made_without, 6), 0);
  EXPECT_EQ(WrongPopsAfterNewKeys(moved, 6), 0);
}

namespace {

// An indexer and a comparator that `T()` can make and `T{}` cannot, since
// they are aggregates: the base has a protected default constructor, as a
// mixin has it, and the member an explicit one.
template <typename Derived>
struct MixinBase {
 protected:
  MixinBase() {}
};
struct ExplicitlyMade {
  explicit ExplicitlyMade() {}
};
struct IndexerWithABase : MixinBase<IndexerWithABase> {
  int64_t operator()(const KeyedElement& element) const { return element.id; }
};
struct IndexerWithAMember {
  ExplicitlyMade member;
  int64_t operator()(const KeyedElement& element) const { return element.id; }
};
struct ComparatorWithABase : MixinBase<ComparatorWithABase> {
  bool operator()(const KeyedElement& x, const KeyedElement& y) const {
    return x.key < y.key;
  }
};

struct IndexerMadeFromANumber {
  explicit IndexerMadeFromANumber(int64_t n) : offset(n) {}
  int64_t operator()(const KeyedElement& element) const {
    return element.id + offset;
  }
  int64_t offset;
};

bool LowerKeyOfTwo(const KeyedElement& x, const KeyedElement& y) {
  return x.key < y.key;
}

// Makes a queue in memory that holds `fill` in each byte, and gives the
// bytes the memory holds then
template <typename Queue>
std::vector<unsigned char> BytesOfANewQueue(unsigned char fill) {
  alignas(Queue) unsigned char memory[sizeof(Queue)];
  // volatile, so that the compiler keeps the writes
  volatile unsigned char* bytes = memory;
  for (std::size_t i = 0; i < sizeof(Queue); ++i) bytes[i] = fill;
  Queue* queue = new (memory) Queue(0);
  std::vector<unsigned char> held(sizeof(Queue));
  for (std::size_t i = 0; i < sizeof(Queue); ++i) held[i] = bytes[i];
  queue->~Queue();
  return held;
}

}  // namespace

// The queue asks of an indexer and a comparator that they can be made
// without an argument, and not that an empty brace makes them.
TEST(DynamicPriorityQueueOrderTest, AnIndexerAndAComparatorNeedNotBeMadeFromAnEmptyBrace) {
  DynamicPriorityQueue<KeyedElement, ComparatorWithABase, IndexerWithABase> base;
  PushDescending(base, 6);
  EXPECT_EQ(WrongPopsAfterNewKeys(base, 6), 0);
  DynamicPriorityQueue<KeyedElement, LowerKeyFirst, IndexerWithAMember> member;
  PushDescending(member, 6);
  EXPECT_EQ(WrongPopsAfterNewKeys(member, 6), 0);
}

// An indexer that cannot be made without an argument is given to the
// queue. Its store then says that it cannot be made without one.
static_assert(!std::is_default_constructible<
                  MapPositions<KeyedElement, IndexerMadeFromANumber>>::value,
              "a store cannot make an indexer that needs an argument");

TEST(DynamicPriorityQueueOrderTest, AnIndexerThatNeedsAnArgumentIsGivenToTheQueue) {
  DynamicPriorityQueue<KeyedElement, LowerKeyFirst, IndexerMadeFromANumber>
      queue(4, LowerKeyFirst(), IndexerMadeFromANumber(100));
  PushDescending(queue, 6);
  EXPECT_EQ(WrongPopsAfterNewKeys(queue, 6), 0);
}

// A comparator that is a pointer to a function is given to the queue. A
// queue made without one can be copied, and assigned one that has it.
TEST(DynamicPriorityQueueOrderTest, AComparatorMayBeAPointerToAFunction) {
  using FunctionComparator = bool (*)(const KeyedElement&, const KeyedElement&);
  using Queue = DynamicPriorityQueue<KeyedElement, FunctionComparator,
                                     KeyedElementIndexer>;
  Queue queue(4, &LowerKeyOfTwo);
  PushDescending(queue, 6);
  Queue made_without;
  Queue copy_of_one_made_without(made_without);
  EXPECT_TRUE(copy_of_one_made_without.Empty());
  made_without = queue;
  Queue moved(std::move(queue));
  EXPECT_EQ(WrongPopsAfterNewKeys(made_without, 6), 0);
  EXPECT_EQ(WrongPopsAfterNewKeys(moved, 6), 0);
}

// The pointers of a queue made without them are null. A pointer that was
// not set leaves a word of the memory as it was before the queue was made.
TEST(DynamicPriorityQueueOrderTest, ANewQueueLeavesNoPointerUnset) {
  using Queue = DynamicPriorityQueue<
      KeyedElement, bool (*)(const KeyedElement&, const KeyedElement&),
      int64_t (*)(const KeyedElement&)>;
  const std::vector<unsigned char> a = BytesOfANewQueue<Queue>(0xAA);
  const std::vector<unsigned char> b = BytesOfANewQueue<Queue>(0x55);
  int words_not_set = 0;
  for (std::size_t word = 0; word < a.size(); word += sizeof(void*)) {
    std::size_t kept = 0;
    for (std::size_t i = word; i < word + sizeof(void*); ++i) {
      if (a[i] == 0xAA && b[i] == 0x55) ++kept;
    }
    if (kept == sizeof(void*)) ++words_not_set;
  }
  EXPECT_EQ(words_not_set, 0);
}

TEST(DynamicPriorityQueueCopyTest, AMovedQueueKeepsItsOrderAndTheSourceIsEmpty) {
  const DirectedComparator ascending(false);
  std::mt19937 rng(test_support::TestSeed(11u));
  KeyedQueue source(8, ascending);
  KeyedModel model;
  PushRandom(source, model, rng, 60);

  KeyedQueue moved(std::move(source));
  EXPECT_TRUE(source.Empty());
  EXPECT_EQ(source.size(), 0u);
  PushRandom(moved, model, rng, 60);
  EXPECT_EQ(WrongPops(moved, model, 10), 0);

  // The source works as a new queue
  KeyedModel source_model;
  PushRandom(source, source_model, rng, 40);
  EXPECT_EQ(WrongPops(source, source_model, 5), 0);

  // Move assignment, onto a queue that holds elements
  source = std::move(moved);
  EXPECT_TRUE(moved.Empty());
  PushRandom(source, model, rng, 40);
  EXPECT_EQ(source.size(), model.size());
  EXPECT_EQ(WrongPops(source, model, -1), 0);
}

// The vector constructor compares no priority to choose between two elements
// of one id
TEST(DynamicPriorityQueueCopyTest, TheLaterElementStaysAlsoAtTheSamePriority) {
  struct Job {
    int64_t id;
    double priority;
    int version;
  };
  struct ByPriority {
    bool operator()(const Job& x, const Job& y) const {
      return x.priority < y.priority;
    }
  };
  struct IdOfJob {
    int64_t operator()(const Job& job) const { return job.id; }
  };
  const std::vector<Job> jobs{Job{5, 1.0, 1}, Job{5, 1.0, 2}};
  const DynamicPriorityQueue<Job, ByPriority, IdOfJob> queue(jobs);
  EXPECT_EQ(queue.size(), 1u);
  EXPECT_EQ(queue.Peek().version, 2);
}

// The vector constructor takes the same id twice. The queue holds one
// element per id, so the later one replaces the earlier, as with Push. Two
// slots for one id would also share one position entry, and popping either
// would leave the other pointing at freed memory.
TEST(DynamicPriorityQueueCopyTest, VectorConstructorKeepsOneElementPerId) {
  std::vector<KeyedElement> elements;
  const int64_t ids[] = {1, 2, 1, 3, 2, 1};
  const double keys[] = {9.0, 5.0, 7.0, 6.0, 1.0, 4.0};
  for (int i = 0; i < 6; ++i) {
    KeyedElement element;
    element.id = ids[i];
    element.key = keys[i];
    elements.push_back(element);
  }

  struct ByKey {
    bool operator()(const KeyedElement& x, const KeyedElement& y) const {
      return x.key < y.key;
    }
  };
  DynamicPriorityQueue<KeyedElement, ByKey, KeyedElementIndexer> queue(elements);

  ASSERT_EQ(queue.size(), 3u);
  // Raising and lowering priorities makes the queue use every position entry
  KeyedElement raised;
  raised.id = 2;
  raised.key = 8.0;
  queue.Push(raised);
  EXPECT_EQ(queue.size(), 3u);

  KeyedElement popped = queue.Pop();
  EXPECT_EQ(popped.id, 1);
  EXPECT_EQ(popped.key, 4.0);
  popped = queue.Pop();
  EXPECT_EQ(popped.id, 3);
  EXPECT_EQ(popped.key, 6.0);
  popped = queue.Pop();
  EXPECT_EQ(popped.id, 2);
  EXPECT_EQ(popped.key, 8.0);
  EXPECT_TRUE(queue.Empty());
}

// ---------------------------------------------------------------------
// An empty queue, and the order of the queue
// ---------------------------------------------------------------------

namespace {

struct Ticket {
  int64_t id;
  int priority;
};

struct LowerPriorityFirst {
  bool operator()(const Ticket& a, const Ticket& b) const {
    return a.priority < b.priority;
  }
};

}  // namespace

using TicketQueue = DynamicPriorityQueue<Ticket, LowerPriorityFirst>;

void ExpectEmptyAndUsable(TicketQueue& queue, const char* state) {
  SCOPED_TRACE(state);
  EXPECT_THROW(queue.Pop(), std::out_of_range);
  EXPECT_THROW(queue.Peek(), std::out_of_range);
  EXPECT_TRUE(queue.Empty());
  EXPECT_EQ(queue.size(), 0u);

  // The throw left the queue as it was: it takes and gives an element
  queue.Push(Ticket{7, 3});
  EXPECT_EQ(queue.size(), 1u);
  EXPECT_EQ(queue.Peek().id, 7);
  EXPECT_EQ(queue.Pop().id, 7);
  EXPECT_TRUE(queue.Empty());
  EXPECT_FALSE(queue.Contains(Ticket{7, 3}));
}

TEST(DynamicPriorityQueueEmptyTest, PopAndPeekThrow) {
  TicketQueue fresh;
  ExpectEmptyAndUsable(fresh, "a new queue");

  TicketQueue drained;
  drained.Push(Ticket{1, 5});
  drained.Push(Ticket{2, 4});
  drained.Pop();
  drained.Pop();
  ExpectEmptyAndUsable(drained, "a queue every element has left");

  TicketQueue cleared;
  cleared.Push(Ticket{1, 5});
  cleared.Clear();
  ExpectEmptyAndUsable(cleared, "a cleared queue");

  TicketQueue source;
  source.Push(Ticket{1, 5});
  TicketQueue target(std::move(source));
  ExpectEmptyAndUsable(source, "a queue that was moved from");
  EXPECT_EQ(target.Pop().id, 1);
}

TEST(DynamicPriorityQueueEmptyTest, TheMessageNamesTheFunction) {
  TicketQueue queue;
  try {
    queue.Pop();
    FAIL() << "no exception";
  } catch (const std::out_of_range& error) {
    EXPECT_NE(std::string(error.what()).find("DynamicPriorityQueue::Pop"), std::string::npos);
  }
  try {
    queue.Peek();
    FAIL() << "no exception";
  } catch (const std::out_of_range& error) {
    EXPECT_NE(std::string(error.what()).find("DynamicPriorityQueue::Peek"), std::string::npos);
  }
}

namespace {

// An element whose copy can be made to throw: the copy that brings
// `copies_before_the_throw` to zero throws. It has no move constructor, so
// a move of it is a copy.
struct FragileTicket {
  int64_t id = 0;
  int priority = 0;
  static int copies_before_the_throw;

  FragileTicket() = default;
  FragileTicket(int64_t ticket_id, int ticket_priority)
      : id(ticket_id), priority(ticket_priority) {}
  FragileTicket(const FragileTicket& other)
      : id(other.id), priority(other.priority) {
    if (copies_before_the_throw > 0 && --copies_before_the_throw == 0) {
      throw std::runtime_error("the copy of a ticket failed");
    }
  }
  FragileTicket& operator=(const FragileTicket& other) noexcept {
    id = other.id;
    priority = other.priority;
    return *this;
  }
};

int FragileTicket::copies_before_the_throw = 0;

struct LowerFragilePriorityFirst {
  bool operator()(const FragileTicket& a, const FragileTicket& b) const {
    return a.priority < b.priority;
  }
};

}  // namespace

// Pop makes the value it returns from the root. If that copy throws, no
// element has left: the root is still in the queue, and the queue still
// gives its elements in order. A copy that throws later, while the queue
// restores its order, is another case: the root has left, and the queue is
// then fit only to be destroyed (docs/design/priority_queue.md).
TEST(DynamicPriorityQueueEmptyTest, APopWhoseCopyThrowsLeavesTheQueueAsItWas) {
  bool popped = false;
  int throws_that_left_the_queue_whole = 0;
  // The first copy of a Pop fails, then the second, until a Pop makes none
  // that fails
  for (int failing_copy = 1; failing_copy <= 8 && !popped; ++failing_copy) {
    SCOPED_TRACE("the copy that throws is number " +
                 std::to_string(failing_copy));
    DynamicPriorityQueue<FragileTicket, LowerFragilePriorityFirst> queue;
    queue.Push(FragileTicket(1, 5));
    queue.Push(FragileTicket(2, 3));
    queue.Push(FragileTicket(3, 8));
    queue.Push(FragileTicket(4, 6));

    FragileTicket::copies_before_the_throw = failing_copy;
    try {
      const FragileTicket first = queue.Pop();
      FragileTicket::copies_before_the_throw = 0;
      EXPECT_EQ(first.id, 2);
      EXPECT_EQ(queue.size(), 3u);
      EXPECT_FALSE(queue.Contains(FragileTicket(2, 3)));
      EXPECT_EQ(queue.Peek().id, 1);
      popped = true;
      continue;
    } catch (const std::runtime_error&) {
      FragileTicket::copies_before_the_throw = 0;
    }

    // The count went down: the throw came after the root had left
    if (queue.size() != 4u) continue;
    ++throws_that_left_the_queue_whole;
    ASSERT_TRUE(queue.Contains(FragileTicket(2, 3)));
    ASSERT_EQ(queue.Peek().id, 2);

    // The queue still takes an element and gives all five in order
    queue.Push(FragileTicket(9, 1));
    const int64_t in_order[] = {9, 2, 1, 4, 3};
    for (const int64_t id : in_order) {
      ASSERT_EQ(queue.Pop().id, id);
    }
    EXPECT_TRUE(queue.Empty());
  }
  EXPECT_TRUE(popped) << "every Pop threw, so the test saw no Pop succeed";
  EXPECT_GE(throws_that_left_the_queue_whole, 1);
}

namespace {

// An entry of the outside position store whose copy constructor is its own,
// so that its move is a copy that the compiler cannot call noexcept: Pop
// takes its path for an element whose move can throw.
struct CopiedJobEntry {
  double cost = 0.0;
  Job* job = nullptr;

  CopiedJobEntry() = default;
  CopiedJobEntry(double entry_cost, Job* entry_job)
      : cost(entry_cost), job(entry_job) {}
  CopiedJobEntry(const CopiedJobEntry& other)
      : cost(other.cost), job(other.job) {}
  CopiedJobEntry& operator=(const CopiedJobEntry& other) {
    cost = other.cost;
    job = other.job;
    return *this;
  }
};

struct CheaperCopiedJobFirst {
  bool operator()(const CopiedJobEntry& x, const CopiedJobEntry& y) const {
    return x.cost < y.cost;
  }
};

struct CopiedJobPositions {
  const std::size_t* Find(const CopiedJobEntry& entry) const {
    return entry.job->slot != 0 ? &entry.job->slot : nullptr;
  }
  std::size_t* Obtain(const CopiedJobEntry& entry) { return &entry.job->slot; }
  void Release(const CopiedJobEntry&, std::size_t* position) { *position = 0; }
  void ReleaseAll(const std::vector<std::size_t*>& positions,
                  std::size_t count) {
    for (std::size_t i = 1; i <= count; ++i) *positions[i] = 0;
  }
};

// An element that can be moved and assigned but not copied, with a move
// that is not noexcept. Its id lives outside it, so the indexer reads it
// through a reference.
struct MovedOnlyTicket {
  int64_t id = 0;
  int priority = 0;

  MovedOnlyTicket() = default;
  MovedOnlyTicket(int64_t ticket_id, int ticket_priority)
      : id(ticket_id), priority(ticket_priority) {}
  MovedOnlyTicket(const MovedOnlyTicket&) = delete;
  // Throws before it takes anything, so the source is as it was
  MovedOnlyTicket(MovedOnlyTicket&& other) noexcept(false)
      : id(other.id), priority(other.priority) {
    if (moves_before_the_throw > 0 && --moves_before_the_throw == 0) {
      throw std::runtime_error("the move of a MovedOnlyTicket");
    }
  }

  static int moves_before_the_throw;  // 0: no move throws
  MovedOnlyTicket& operator=(const MovedOnlyTicket& other) {
    id = other.id;
    priority = other.priority;
    return *this;
  }
};

int MovedOnlyTicket::moves_before_the_throw = 0;

struct MovedOnlyTicketId {
  int64_t operator()(const MovedOnlyTicket& ticket) const { return ticket.id; }
};

struct LowerMovedOnlyPriorityFirst {
  bool operator()(const MovedOnlyTicket& a, const MovedOnlyTicket& b) const {
    return a.priority < b.priority;
  }
};

}  // namespace

// Pop of an element whose move can throw copies the root, and then tells
// the store that the root has left, as it does for any other element.
TEST(DynamicPriorityQueuePositionsTest,
     PopOfAnElementWhoseMoveCanThrowReleasesItsSlotNumber) {
  ASSERT_FALSE(std::is_nothrow_move_constructible<CopiedJobEntry>::value);
  std::vector<Job> jobs = MakeJobs(3);
  DynamicPriorityQueue<CopiedJobEntry, CheaperCopiedJobFirst,
                       DefaultIndexer<CopiedJobEntry>, CopiedJobPositions>
      queue;
  queue.Push(CopiedJobEntry(2.0, &jobs[0]));
  queue.Push(CopiedJobEntry(1.0, &jobs[1]));
  queue.Push(CopiedJobEntry(3.0, &jobs[2]));
  ASSERT_EQ(JobsWithASlot(jobs), 3u);

  const CopiedJobEntry first = queue.Pop();

  EXPECT_EQ(first.job, &jobs[1]);
  EXPECT_EQ(jobs[1].slot, 0u);
  EXPECT_EQ(JobsWithASlot(jobs), 2u);
}

// An element that cannot be copied is moved out by Pop, whether or not its
// move is noexcept: there is no copy to make first.
TEST(DynamicPriorityQueueOrderTest, PopMovesAnElementThatCannotBeCopied) {
  ASSERT_FALSE(std::is_copy_constructible<MovedOnlyTicket>::value);
  ASSERT_FALSE(std::is_nothrow_move_constructible<MovedOnlyTicket>::value);
  DynamicPriorityQueue<MovedOnlyTicket, LowerMovedOnlyPriorityFirst,
                       MovedOnlyTicketId>
      queue;
  queue.Push(MovedOnlyTicket(1, 5));
  queue.Push(MovedOnlyTicket(2, 3));
  queue.Push(MovedOnlyTicket(3, 8));

  EXPECT_EQ(queue.Pop().id, 2);
  EXPECT_EQ(queue.Pop().id, 1);
  EXPECT_EQ(queue.Pop().id, 3);
  EXPECT_TRUE(queue.Empty());
}

// The move of the root is the first thing Pop does to such an element. If it
// throws, the store has not been told that the root left, so the queue and
// its store still agree, and the queue takes more elements.
TEST(DynamicPriorityQueueOrderTest,
     APopWhoseMoveThrowsLeavesTheStoreKnowingTheRoot) {
  DynamicPriorityQueue<MovedOnlyTicket, LowerMovedOnlyPriorityFirst,
                       MovedOnlyTicketId>
      queue;
  queue.Push(MovedOnlyTicket(1, 5));
  queue.Push(MovedOnlyTicket(2, 3));
  queue.Push(MovedOnlyTicket(3, 8));

  MovedOnlyTicket::moves_before_the_throw = 1;
  EXPECT_THROW(queue.Pop(), std::runtime_error);
  MovedOnlyTicket::moves_before_the_throw = 0;

  EXPECT_EQ(queue.size(), 3u);
  EXPECT_TRUE(queue.Contains(MovedOnlyTicket(2, 3)));
  // Each of these climbs to the root, over the slot of the failed Pop
  for (int64_t id = 10; id < 200; ++id) {
    queue.Push(MovedOnlyTicket(id, -static_cast<int>(id)));
  }
  EXPECT_EQ(queue.size(), 193u);
  EXPECT_EQ(queue.Pop().id, 199);
}

namespace {

// A position store that writes down the id of each element it is told has
// left. Its Release() reads the element, as a store keyed by id must.
struct RecordingPositions {
  static std::vector<int64_t>& Released() {
    static std::vector<int64_t> released;
    return released;
  }
  static int64_t IdOf(const MovedFromLosesId& element) {
    return MovedFromLosesIdIndexer()(element);
  }

  const std::size_t* Find(const MovedFromLosesId& element) const {
    const auto found = slots.find(IdOf(element));
    return found == slots.end() ? nullptr : &found->second;
  }
  std::size_t* Obtain(const MovedFromLosesId& element) {
    return &slots[IdOf(element)];
  }
  void Release(const MovedFromLosesId& element, std::size_t*) {
    Released().push_back(IdOf(element));
    slots.erase(IdOf(element));
  }
  void ReleaseAll(const std::vector<std::size_t*>&, std::size_t) {
    slots.clear();
  }

  std::unordered_map<int64_t, std::size_t> slots;
};

// An element that can be copied, and whose move takes the source's values
// before it throws. While `armed` is set, a move throws and a copy disarms:
// the test learns which of the two was made first.
struct TicketWhoseMoveDamages {
  int64_t id = 0;
  int priority = 0;
  static bool armed;

  TicketWhoseMoveDamages() = default;
  TicketWhoseMoveDamages(int64_t ticket_id, int ticket_priority)
      : id(ticket_id), priority(ticket_priority) {}
  TicketWhoseMoveDamages(const TicketWhoseMoveDamages& other)
      : id(other.id), priority(other.priority) {
    armed = false;
  }
  TicketWhoseMoveDamages(TicketWhoseMoveDamages&& other) noexcept(false)
      : id(other.id), priority(other.priority) {
    other.id = -1;
    other.priority = -1;
    if (armed) {
      armed = false;
      throw std::runtime_error("the move of a ticket failed");
    }
  }
  TicketWhoseMoveDamages& operator=(const TicketWhoseMoveDamages&) = default;
};

bool TicketWhoseMoveDamages::armed = false;

struct TicketWhoseMoveDamagesId {
  int64_t operator()(const TicketWhoseMoveDamages& ticket) const {
    return ticket.id;
  }
};

struct LowerDamagingPriorityFirst {
  bool operator()(const TicketWhoseMoveDamages& a,
                  const TicketWhoseMoveDamages& b) const {
    return a.priority < b.priority;
  }
};

}  // namespace

// Pop names the element to the store by the value it moved the root to: the
// root itself has lost its id by then.
TEST(DynamicPriorityQueuePositionsTest, PopNamesTheElementItMovedOutToTheStore) {
  RecordingPositions::Released().clear();
  DynamicPriorityQueue<MovedFromLosesId, MovedFromLosesIdComparator,
                       MovedFromLosesIdIndexer, RecordingPositions>
      queue;
  for (int64_t id = 1; id <= 3; ++id) {
    MovedFromLosesId element;
    element.id.push_back(id);
    element.key = static_cast<double>(id);
    queue.Push(element);
  }

  const MovedFromLosesId popped = queue.Pop();

  ASSERT_EQ(popped.id.size(), 1u);
  EXPECT_EQ(popped.id[0], 1);
  EXPECT_EQ(RecordingPositions::Released(), (std::vector<int64_t>{1}));
}

// An element that can be copied and whose move can throw is copied out of
// the root: the first thing Pop makes of it is a copy, so a move that
// throws cannot have taken anything from the root.
TEST(DynamicPriorityQueueEmptyTest, PopCopiesAnElementWhoseMoveCanThrow) {
  ASSERT_FALSE(
      std::is_nothrow_move_constructible<TicketWhoseMoveDamages>::value);
  DynamicPriorityQueue<TicketWhoseMoveDamages, LowerDamagingPriorityFirst,
                       TicketWhoseMoveDamagesId>
      queue;
  queue.Push(TicketWhoseMoveDamages(1, 5));
  queue.Push(TicketWhoseMoveDamages(2, 3));
  queue.Push(TicketWhoseMoveDamages(3, 8));

  TicketWhoseMoveDamages::armed = true;
  int64_t popped = 0;
  EXPECT_NO_THROW(popped = queue.Pop().id);
  TicketWhoseMoveDamages::armed = false;

  EXPECT_EQ(popped, 2);
  EXPECT_EQ(queue.size(), 2u);
  EXPECT_EQ(queue.Peek().id, 1);
  EXPECT_EQ(queue.Peek().priority, 5);
}

namespace {

// An element that owns something and whose move is not noexcept, so Pop()
// copies it. Its move assignment swaps in one of the two forms.
template <bool kSwaps>
struct Lease {
  int64_t id = 0;
  std::shared_ptr<int> held;

  Lease() = default;
  Lease(int64_t i, std::shared_ptr<int> h) : id(i), held(std::move(h)) {}
  Lease(const Lease&) = default;
  Lease& operator=(const Lease&) = default;
  Lease(Lease&& other) noexcept(false)
      : id(other.id), held(std::move(other.held)) {}
  Lease& operator=(Lease&& other) noexcept(false) {
    std::swap(id, other.id);
    held.swap(other.held);
    if (!kSwaps) other.held.reset();
    return *this;
  }
};

struct LowerLeaseFirst {
  template <typename L>
  bool operator()(const L& a, const L& b) const {
    return a.id < b.id;
  }
};

template <typename L>
void EveryPoppedLeaseIsGivenBack() {
  ASSERT_FALSE(std::is_nothrow_move_constructible<L>::value);
  for (int64_t count = 1; count <= 9; ++count) {
    DynamicPriorityQueue<L, LowerLeaseFirst> queue;
    std::vector<std::weak_ptr<int>> held;
    for (int64_t id = 0; id < count; ++id) {
      auto resource = std::make_shared<int>(0);
      held.push_back(resource);
      queue.Push(L(id, std::move(resource)));
    }
    for (int64_t id = 0; id < count; ++id) {
      {
        const L popped = queue.Pop();
        ASSERT_EQ(popped.id, id);
        EXPECT_EQ(popped.held.use_count(), 1) << id << " of " << count;
      }
      for (int64_t other = 0; other < count; ++other) {
        EXPECT_EQ(held[other].expired(), other <= id)
            << other << " after " << id << " of " << count;
      }
    }
  }
}

}  // namespace

// The queue keeps nothing of an element that Pop() returned: what the
// element owned is given back with the returned value.
TEST(DynamicPriorityQueueEmptyTest, APoppedElementLeavesNothingInTheQueue) {
  EveryPoppedLeaseIsGivenBack<Lease<false>>();
  EveryPoppedLeaseIsGivenBack<Lease<true>>();
}

namespace {

// An element whose next move throws while `next_move_throws` is set
struct StuckJob {
  static bool next_move_throws;
  static int throws;
  int64_t id = 0;

  StuckJob() = default;
  explicit StuckJob(int64_t i) : id(i) {}
  StuckJob(const StuckJob&) = default;
  StuckJob& operator=(const StuckJob&) = default;
  StuckJob(StuckJob&& other) noexcept(false) : id(other.id) {
    if (next_move_throws) {
      next_move_throws = false;
      ++throws;
      throw std::runtime_error("the move of a StuckJob");
    }
  }
};

bool StuckJob::next_move_throws = false;
int StuckJob::throws = 0;

}  // namespace

// After the copy the queue drops the root by a move. If that throws, the
// caller still gets the copy, and the queue goes on.
TEST(DynamicPriorityQueueEmptyTest, PopGivesTheCopyWhenTheRootCannotBeMoved) {
  DynamicPriorityQueue<StuckJob, LowerLeaseFirst> queue;
  queue.Push(StuckJob(4));
  StuckJob::throws = 0;
  StuckJob::next_move_throws = true;
  int64_t popped = 0;
  EXPECT_NO_THROW(popped = queue.Pop().id);
  StuckJob::next_move_throws = false;
  EXPECT_EQ(StuckJob::throws, 1);
  EXPECT_EQ(popped, 4);
  EXPECT_TRUE(queue.Empty());
  queue.Push(StuckJob(5));
  EXPECT_EQ(queue.Pop().id, 5);
}

namespace {

// An element whose value a move takes away, with an indexer that throws on
// request: the default store calls the indexer when it is told that an
// element has left.
struct NamedJob {
  std::string name;
  int priority = 0;
};

struct NamedJobIndexer {
  static bool the_next_call_throws;
  int64_t operator()(const NamedJob& job) const {
    if (the_next_call_throws) {
      the_next_call_throws = false;
      throw std::runtime_error("the indexer of a NamedJob");
    }
    return static_cast<int64_t>(job.name.size());
  }
};

bool NamedJobIndexer::the_next_call_throws = false;

struct LowerNamedPriorityFirst {
  bool operator()(const NamedJob& a, const NamedJob& b) const {
    return a.priority < b.priority;
  }
};

}  // namespace

// Pop has moved the root out when it tells the store. If the store throws,
// the value goes back into the root, and the queue is as it was.
TEST(DynamicPriorityQueueEmptyTest, APopWhoseStoreThrowsPutsTheValueBack) {
  // Longer than a string keeps inside itself, so that a move empties it
  const std::string first(40, 'a');
  const std::string second(50, 'b');
  DynamicPriorityQueue<NamedJob, LowerNamedPriorityFirst, NamedJobIndexer>
      queue;
  queue.Push(NamedJob{second, 2});
  queue.Push(NamedJob{first, 1});

  NamedJobIndexer::the_next_call_throws = true;
  EXPECT_THROW(queue.Pop(), std::runtime_error);
  NamedJobIndexer::the_next_call_throws = false;

  EXPECT_EQ(queue.size(), 2u);
  EXPECT_EQ(queue.Peek().name, first);
  EXPECT_TRUE(queue.Contains(NamedJob{first, 1}));
  EXPECT_EQ(queue.Pop().name, first);
  EXPECT_EQ(queue.Pop().name, second);
  EXPECT_TRUE(queue.Empty());
}

namespace {

// An element that Pop copies out of the root, because its move can throw.
// It counts its assignments.
struct CountedJob {
  int64_t id = 0;
  int priority = 0;
  static int assignments;

  CountedJob() = default;
  CountedJob(int64_t job_id, int job_priority)
      : id(job_id), priority(job_priority) {}
  CountedJob(const CountedJob&) = default;
  CountedJob(CountedJob&& other) noexcept(false)
      : id(other.id), priority(other.priority) {}
  CountedJob& operator=(const CountedJob& other) {
    id = other.id;
    priority = other.priority;
    ++assignments;
    return *this;
  }
};

int CountedJob::assignments = 0;

struct CountedJobIndexer {
  static bool the_next_call_throws;
  int64_t operator()(const CountedJob& job) const {
    if (the_next_call_throws) {
      the_next_call_throws = false;
      throw std::runtime_error("the indexer of a CountedJob");
    }
    return job.id;
  }
};

bool CountedJobIndexer::the_next_call_throws = false;

struct LowerCountedPriorityFirst {
  bool operator()(const CountedJob& a, const CountedJob& b) const {
    return a.priority < b.priority;
  }
};

}  // namespace

// After a copy the root still holds its value, so nothing is put back when
// the store throws: an assignment there could throw in its turn.
TEST(DynamicPriorityQueueEmptyTest, APopThatCopiedPutsNothingBack) {
  ASSERT_FALSE(std::is_nothrow_move_constructible<CountedJob>::value);
  DynamicPriorityQueue<CountedJob, LowerCountedPriorityFirst, CountedJobIndexer>
      queue;
  queue.Push(CountedJob(2, 2));
  queue.Push(CountedJob(1, 1));

  CountedJob::assignments = 0;
  CountedJobIndexer::the_next_call_throws = true;
  EXPECT_THROW(queue.Pop(), std::runtime_error);
  CountedJobIndexer::the_next_call_throws = false;

  EXPECT_EQ(CountedJob::assignments, 0);
  EXPECT_EQ(queue.size(), 2u);
  EXPECT_EQ(queue.Peek().id, 1);
  EXPECT_EQ(queue.Pop().id, 1);
  EXPECT_EQ(queue.Pop().id, 2);
}

// One element in the queue is the boundary: Pop gives it and does not throw
TEST(DynamicPriorityQueueEmptyTest, TheLastElementIsGiven) {
  TicketQueue queue;
  queue.Push(Ticket{4, 9});
  EXPECT_EQ(queue.Peek().id, 4);
  EXPECT_EQ(queue.Pop().id, 4);
  EXPECT_THROW(queue.Pop(), std::out_of_range);
}

// With a less-than comparator the queue gives the smallest element first.
// std::priority_queue gives the largest first with the same comparator.
TEST(DynamicPriorityQueueOrderTest, ALessThanComparatorGivesTheSmallestFirst) {
  TicketQueue queue;
  std::priority_queue<Ticket, std::vector<Ticket>, LowerPriorityFirst> standard;
  for (const Ticket& ticket : {Ticket{1, 5}, Ticket{2, 3}, Ticket{3, 8}}) {
    queue.Push(ticket);
    standard.push(ticket);
  }

  EXPECT_EQ(queue.Peek().priority, 3);
  std::vector<int> order;
  while (!queue.Empty()) order.push_back(queue.Pop().priority);
  EXPECT_EQ(order, (std::vector<int>{3, 5, 8}));

  EXPECT_EQ(standard.top().priority, 8);
}

TEST(DynamicPriorityQueueSelfAssignmentTest, AQueueAssignedToItselfKeepsItsElements) {
  DynamicPriorityQueue<TestElement, TEComparator> queue;
  queue.Push(TestElement(1, 5.0));
  queue.Push(TestElement(2, 3.0));
  DynamicPriorityQueue<TestElement, TEComparator>& same = queue;
  queue = same;
  ASSERT_EQ(queue.size(), 2u);
  queue = std::move(same);
  ASSERT_EQ(queue.size(), 2u);
  EXPECT_EQ(queue.Pop().id, 2);
  EXPECT_EQ(queue.Pop().id, 1);
}

TEST(QueueAssignmentTest, AnEmptyQueueAssignedEmptiesTheTarget) {
  DynamicPriorityQueue<int> target(4);
  target.Push(5);
  target.Push(3);
  const DynamicPriorityQueue<int> empty(4);
  target = empty;
  EXPECT_EQ(target.size(), 0u);
  target.Push(3);
  EXPECT_EQ(target.Peek(), 3);
}

// How a program gives back the memory of a queue
TEST(QueueAssignmentTest, ANewQueueAssignedEmptiesTheTarget) {
  DynamicPriorityQueue<int> target(4);
  target.Push(5);
  target.Push(3);
  target = DynamicPriorityQueue<int>();
  EXPECT_EQ(target.size(), 0u);
  EXPECT_TRUE(target.Empty());
  EXPECT_FALSE(target.Contains(5));
  target.Push(7);
  EXPECT_EQ(target.Pop(), 7);
  EXPECT_TRUE(target.Empty());
}

TEST(QueueContainsTest, AQueueThatWasMovedFromHoldsNothing) {
  DynamicPriorityQueue<int64_t> source;
  source.Push(1);
  DynamicPriorityQueue<int64_t> made(std::move(source));
  EXPECT_FALSE(source.Contains(1));
  DynamicPriorityQueue<int64_t> assigned;
  assigned = std::move(made);
  EXPECT_FALSE(made.Contains(1));
  EXPECT_TRUE(assigned.Contains(1));

  // One that never held an element
  DynamicPriorityQueue<int64_t> none{std::vector<int64_t>()};
  EXPECT_FALSE(none.Contains(1));
  const DynamicPriorityQueue<int64_t> empty(std::move(none));
  EXPECT_FALSE(none.Contains(1));
  EXPECT_FALSE(empty.Contains(1));
}

TEST(QueueContainsTest, AMovedFromQueueEmptiesTheOneItIsAssignedTo) {
  DynamicPriorityQueue<int64_t> source;
  source.Push(1);
  const DynamicPriorityQueue<int64_t> taken(std::move(source));
  DynamicPriorityQueue<int64_t> copied_to;
  copied_to.Push(2);
  copied_to = source;
  EXPECT_TRUE(copied_to.Empty());
  EXPECT_FALSE(copied_to.Contains(2));
  DynamicPriorityQueue<int64_t> moved_to;
  moved_to.Push(2);
  moved_to = std::move(source);
  EXPECT_TRUE(moved_to.Empty());
  EXPECT_FALSE(moved_to.Contains(2));

  // Each can be used again
  copied_to.Push(3);
  moved_to.Push(3);
  EXPECT_EQ(copied_to.Pop(), 3);
  EXPECT_EQ(moved_to.Pop(), 3);
}

TEST(QueueContainsTest, AnElementIsKnownByItsWholeId) {
  KeyedQueue queue(4, DirectedComparator(false));
  KeyedElement element;
  element.id = 1;
  queue.Push(element);
  EXPECT_TRUE(queue.Contains(element));
  element.id = 1 + (int64_t{1} << 32);
  EXPECT_FALSE(queue.Contains(element));
}

// The comparator goes with the elements, also where there are none
TEST(QueueAssignmentTest, AnEmptyQueueHandsItsComparatorOver) {
  const DirectedComparator ascending(false);
  const DirectedComparator descending(true);
  const auto first_id = [](KeyedQueue& queue) {
    for (int64_t id : {1, 2}) {
      KeyedElement element;
      element.id = id;
      element.key = static_cast<double>(id);
      queue.Push(element);
    }
    return queue.Peek().id;
  };
  const KeyedQueue source(4, descending);
  KeyedQueue copied_to(4, ascending);
  copied_to = source;
  EXPECT_EQ(first_id(copied_to), 2);
  KeyedQueue moved_to(4, ascending);
  moved_to = KeyedQueue(4, descending);
  EXPECT_EQ(first_id(moved_to), 2);
}

TEST(QueueClearTest, AQueueOfOneElementTellsTheStore) {
  Job job;
  JobQueue queue;
  queue.Push(JobEntry{5.0, &job});
  ASSERT_NE(job.slot, 0u);
  queue.Clear();
  EXPECT_EQ(job.slot, 0u);
}

// An element far down the heap is found again when its priority changes
TEST(LargeQueueTest, SlotNumbersGoBeyondSixteenBits) {
  const int64_t count = 70000;
  KeyedQueue queue(8, DirectedComparator(false));
  KeyedElement element;
  for (element.id = 0; element.id < count; ++element.id) {
    element.key = static_cast<double>(element.id);
    queue.Push(element);
  }
  for (element.id = count - 20; element.id < count; ++element.id) {
    element.key = static_cast<double>(element.id) - 0.5;
    queue.Push(element);
  }
  EXPECT_EQ(queue.size(), static_cast<std::size_t>(count));
}

// A queue made from a vector, a copy, an assigned copy and a queue that was
// filled hold and find every element of a long queue, and give them in order
TEST(LargeQueueTest, ALongQueueIsMadeCopiedAndAssignedInFull) {
  const int64_t count = 70000;
  std::vector<KeyedElement> elements;
  for (int64_t id = 0; id < count; ++id) {
    KeyedElement element;
    element.id = id;
    element.key = static_cast<double>(count - id);
    elements.push_back(element);
  }
  using Queue = DynamicPriorityQueue<KeyedElement, KeyLess, KeyedElementIndexer>;
  Queue made(elements);
  Queue copied(made);
  Queue assigned;
  assigned = made;
  Queue filled;
  for (const KeyedElement& element : elements) filled.Push(element);
  for (Queue* queue : {&made, &copied, &assigned, &filled}) {
    ASSERT_EQ(queue->size(), elements.size());
    for (const KeyedElement& element : elements) {
      ASSERT_TRUE(queue->Contains(element)) << element.id;
    }
    for (int64_t id = count - 1; id >= 0; --id) {
      ASSERT_EQ(queue->Pop().id, id);
    }
    EXPECT_TRUE(queue->Empty());
  }
}

// The default store serves an id of either sign, however many it holds
TEST(MapPositionsTest, EveryIdHasAPlaceUntilItIsReleased) {
  MapPositions<KeyedElement, KeyedElementIndexer> store;
  KeyedElement element;
  for (element.id = -1500; element.id <= 1500; ++element.id) {
    *store.Obtain(element) = static_cast<std::size_t>(element.id + 1501);
  }
  for (element.id = -1500; element.id <= 1500; ++element.id) {
    const std::size_t* place = store.Find(element);
    ASSERT_NE(place, nullptr) << element.id;
    ASSERT_EQ(*place, static_cast<std::size_t>(element.id + 1501));
  }
  for (element.id = -1500; element.id <= 1500; ++element.id) {
    store.Release(element, store.Obtain(element));
    ASSERT_EQ(store.Find(element), nullptr) << element.id;
  }
}

namespace {
// The default store, which also counts the places it is asked to make and the
// times it is told that every element has left
struct CountingPositions : MapPositions<KeyedElement, KeyedElementIndexer> {
  static int obtained;
  static int emptied;
  std::size_t* Obtain(const KeyedElement& element) {
    ++obtained;
    return MapPositions<KeyedElement, KeyedElementIndexer>::Obtain(element);
  }
  void ReleaseAll(const std::vector<std::size_t*>& positions,
                  std::size_t count) {
    ++emptied;
    MapPositions<KeyedElement, KeyedElementIndexer>::ReleaseAll(positions,
                                                                count);
  }
};
int CountingPositions::obtained = 0;
int CountingPositions::emptied = 0;
}  // namespace

TEST(DynamicPriorityQueuePositionsTest, AnUpdateOfAnAbsentElementMakesNoPlace) {
  DynamicPriorityQueue<KeyedElement, KeyLess, KeyedElementIndexer,
                       CountingPositions>
      queue;
  KeyedElement element;
  element.id = 1;
  queue.Push(element);
  CountingPositions::obtained = 0;
  element.id = 2;
  queue.Update(element);
  EXPECT_FALSE(queue.Contains(element));
  EXPECT_EQ(CountingPositions::obtained, 0);
  EXPECT_EQ(queue.size(), 1u);
}

// docs/design/priority_queue.md: a move tells the store of the queue that was
// moved from that its elements have left it
TEST(DynamicPriorityQueuePositionsTest, AMoveTellsTheStoreItLeavesBehind) {
  using Queue = DynamicPriorityQueue<KeyedElement, KeyLess, KeyedElementIndexer,
                                     CountingPositions>;
  Queue source;
  KeyedElement element;
  element.id = 1;
  source.Push(element);
  CountingPositions::emptied = 0;
  Queue made(std::move(source));
  EXPECT_EQ(CountingPositions::emptied, 1);

  // The target of an assignment also lets go of what it held
  Queue assigned;
  assigned.Push(element);
  CountingPositions::emptied = 0;
  assigned = std::move(made);
  EXPECT_EQ(CountingPositions::emptied, 2);
  EXPECT_EQ(assigned.size(), 1u);
}

namespace {
struct Holder {
  int64_t id;
  std::shared_ptr<int> held;
  bool operator<(const Holder& other) const { return id < other.id; }
};
}  // namespace

TEST(QueueClearTest, TheElementsAreDestroyed) {
  const auto owned = std::make_shared<int>(1);
  DynamicPriorityQueue<Holder> queue;
  queue.Push(Holder{1, owned});
  queue.Push(Holder{2, owned});
  ASSERT_GT(owned.use_count(), 1);
  queue.Clear();
  EXPECT_EQ(owned.use_count(), 1);
}

// A number that no queue took back can be the slot of another element
TEST(DynamicPriorityQueuePositionsTest, UpdatePassesOverANumberThatIsNotItsOwn) {
  std::vector<Job> jobs = MakeJobs(3);
  JobQueue queue;
  queue.Push(JobEntry{5.0, &jobs[0]});
  queue.Push(JobEntry{6.0, &jobs[1]});
  jobs[2].slot = 1;
  queue.Update(JobEntry{9.0, &jobs[2]});
  ASSERT_EQ(queue.size(), 2u);
  EXPECT_EQ(queue.Peek().job, &jobs[0]);
  jobs[2].slot = 0;
}

namespace {
struct BoolIndexer {
  int64_t operator()(bool value) const { return value ? 1 : 0; }
};
}  // namespace

// The slots of a std::vector<bool> are not objects of type bool
TEST(DynamicPriorityQueueElementTest, AQueueOfBoolGivesItsElementsInOrder) {
  DynamicPriorityQueue<bool, std::less<bool>, BoolIndexer> queue;
  queue.Push(true);
  queue.Push(false);
  EXPECT_FALSE(queue.Peek());
  EXPECT_FALSE(queue.Pop());
  EXPECT_TRUE(queue.Pop());
  EXPECT_TRUE(queue.Empty());
}

// Long enough for a sift down over more than ten levels
TEST(DynamicPriorityQueueOrderTest, ALongQueueWithNewKeysMatchesASortedSet) {
  std::mt19937 rng(test_support::TestSeed(7u));
  const int64_t count = 5000;
  outside_keys.clear();
  DynamicPriorityQueue<int64_t, OutsideKeyComparator, IdentityIndexer> queue;
  std::set<std::pair<double, int64_t>> sorted;
  for (int64_t id = 0; id < count; ++id) {
    outside_keys[id] = static_cast<double>(rng() % 100000);
    queue.Push(id);
    sorted.insert({outside_keys[id], id});
  }
  // Keys that rise and fall, some of them past every other
  for (int step = 0; step < 5000; ++step) {
    const int64_t id = static_cast<int64_t>(rng() % count);
    sorted.erase({outside_keys[id], id});
    outside_keys[id] = static_cast<double>(rng() % 200000) - 50000.0;
    queue.Push(id);
    sorted.insert({outside_keys[id], id});
  }
  ASSERT_EQ(queue.size(), sorted.size());
  long wrong_pops = 0;
  for (const auto& expected : sorted) {
    if (queue.Pop() != expected.second) ++wrong_pops;
  }
  EXPECT_EQ(wrong_pops, 0);
}

// Each element comes before all others and climbs from the end to the front
TEST(DynamicPriorityQueueOrderTest, AnElementClimbsToTheFrontOfALongQueue) {
  DynamicPriorityQueue<int64_t, std::less<int64_t>, IdentityIndexer> queue;
  for (int64_t id = 5000; id > 0; --id) {
    queue.Push(id);
    ASSERT_EQ(queue.Peek(), id);
  }
  for (int64_t id = 1; id <= 5000; ++id) {
    ASSERT_EQ(queue.Pop(), id);
  }
}

TEST(DynamicPriorityQueueOrderTest, AQueueMadeFromAVectorOfAnyLengthIsInOrder) {
  std::mt19937 rng(test_support::TestSeed(11u));
  for (std::size_t length = 0; length <= 70; ++length) {
    for (int trial = 0; trial < 10; ++trial) {
      std::vector<int64_t> elements;
      for (std::size_t i = 0; i < length; ++i) {
        elements.push_back(static_cast<int64_t>(i));
      }
      // Not std::shuffle, whose order differs between standard libraries
      for (std::size_t i = length; i > 1; --i) {
        std::swap(elements[i - 1], elements[rng() % i]);
      }
      DynamicPriorityQueue<int64_t, std::less<int64_t>, IdentityIndexer> queue(
          elements);
      ASSERT_EQ(queue.size(), length);
      for (std::size_t i = 0; i < length; ++i) {
        ASSERT_EQ(queue.Pop(), static_cast<int64_t>(i)) << "length " << length;
      }
    }
  }
}

namespace {

struct CopyCounted {
  static int copies;
  int64_t id = 0;
  CopyCounted() = default;
  explicit CopyCounted(int64_t number) : id(number) {}
  CopyCounted(const CopyCounted& other) : id(other.id) { ++copies; }
  CopyCounted& operator=(const CopyCounted& other) {
    id = other.id;
    ++copies;
    return *this;
  }
  bool operator<(const CopyCounted& other) const { return id < other.id; }
};
int CopyCounted::copies = 0;

}  // namespace

// A move takes the memory over, so it copies no element and cannot run out
// of memory for one
TEST(DynamicPriorityQueueCopyTest, AMoveCopiesNoElement) {
  using Queue = DynamicPriorityQueue<CopyCounted, std::less<CopyCounted>>;
  Queue source;
  for (int64_t i = 0; i < 100; ++i) source.Push(CopyCounted(i));
  Queue assigned;
  assigned.Push(CopyCounted(7));
  CopyCounted::copies = 0;
  Queue made(std::move(source));
  EXPECT_EQ(CopyCounted::copies, 0);
  assigned = std::move(made);
  EXPECT_EQ(CopyCounted::copies, 0);
  EXPECT_EQ(assigned.size(), 100u);
}

// The room the vector constructor makes is used up and grown from
TEST(DynamicPriorityQueueCopyTest, AQueueMadeFromAVectorGrows) {
  std::vector<int64_t> elements;
  for (int64_t i = 0; i < 100; ++i) elements.push_back(i);
  DynamicPriorityQueue<int64_t, std::less<int64_t>, IdentityIndexer> queue(
      elements);
  for (int64_t i = 100; i < 1000; ++i) queue.Push(i);
  for (int64_t i = 0; i < 1000; ++i) ASSERT_EQ(queue.Pop(), i);
  EXPECT_TRUE(queue.Empty());
}

namespace {

struct CountedLess {
  static std::size_t calls;
  bool operator()(int64_t a, int64_t b) const {
    ++calls;
    return a < b;
  }
};
std::size_t CountedLess::calls = 0;
struct ValueAsId {
  int64_t operator()(int64_t value) const { return value; }
};
using CountedQueue = DynamicPriorityQueue<int64_t, CountedLess, ValueAsId>;

template <typename Run>
std::size_t ComparisonsOf(Run run) {
  const std::size_t before = CountedLess::calls;
  run();
  return CountedLess::calls - before;
}

}  // namespace

// The number of comparisons follows the height of the heap, not its length.
// 1023 elements fill ten levels, and a step down compares twice.
TEST(QueueComparisonsTest, EachOperationComparesAlongOnePath) {
  std::vector<int64_t> elements;
  for (int64_t i = 1023; i > 0; --i) elements.push_back(i);
  EXPECT_LE(ComparisonsOf([&] { CountedQueue queue(elements); }),
            2 * elements.size());

  CountedQueue queue(elements);
  EXPECT_LE(ComparisonsOf([&] { queue.Pop(); }), 20u);
  EXPECT_LE(ComparisonsOf([&] { queue.Push(5000); }), 10u);
  EXPECT_LE(ComparisonsOf([&] { queue.Update(500); }), 21u);
  EXPECT_EQ(ComparisonsOf([&] { queue.Update(7000); }), 0u);
}
