/*
 * priority_queue_test.cpp
 *
 * Created on: Jan 18, 2021 22:05
 * Description:
 *
 * Copyright (c) 2021 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <vector>

#include "gtest/gtest.h"

#include "graph/impl/dynamic_priority_queue.hpp"

using namespace xmotion;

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

std::ostream& operator<<(std::ostream& os, const TestElement& e) {
  os << e.value;
  return os;
}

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

TEST_F(DynamicPriorityQueueTest, Constructor) {
  DynamicPriorityQueue<TestElement, TEComparator> queue1;
  ASSERT_TRUE(queue1.Empty());

  DynamicPriorityQueue<TestElement, TEComparator> queue2(50);
  queue2.Push(elements[0]);
  ASSERT_FALSE(queue2.Empty());

  DynamicPriorityQueue<TestElement, TEComparator> queue3(elements);
  ASSERT_FALSE(queue3.Empty());
  ASSERT_EQ(queue3.GetQueueElementNumber(), elements.size());
}

TEST_F(DynamicPriorityQueueTest, PointerType) {
  std::vector<TestElement*> element_ptrs;
  for (std::size_t i = 0; i < elements.size(); ++i)
    element_ptrs.push_back(&elements[i]);
  DynamicPriorityQueue<TestElement*, TEComparator> queue(element_ptrs);
  ASSERT_EQ(queue.GetQueueElementNumber(), elements.size());

  ASSERT_FLOAT_EQ(queue.Peek()->id, 6);
  ASSERT_FLOAT_EQ(queue.Peek()->value, 1);
}

TEST_F(DynamicPriorityQueueTest, PushPop) {
  DynamicPriorityQueue<TestElement, TEComparator> queue;
  queue.Push(elements[0]);
  ASSERT_FLOAT_EQ(queue.GetQueueElementNumber(), 1);
  ASSERT_TRUE(queue.Contains(elements[0]));
  ASSERT_FALSE(queue.Contains(elements[1]));

  elements[0].value = 1.1;
  queue.Push(elements[0]);
  ASSERT_FLOAT_EQ(queue.Peek().value, 1.1);

  for (std::size_t i = 1; i < elements.size(); ++i) queue.Push(elements[i]);
  ASSERT_EQ(queue.GetQueueElementNumber(), elements.size());
  ASSERT_TRUE(queue.Contains(elements[1]));

  queue.Peek();
  ASSERT_EQ(queue.GetQueueElementNumber(), elements.size());

  queue.Pop();
  ASSERT_EQ(queue.GetQueueElementNumber(), elements.size() - 1);

  queue.PrintQueue();

  queue.Clear();
  ASSERT_FLOAT_EQ(queue.GetQueueElementNumber(), 0);

  queue.PrintQueue();
}

TEST_F(DynamicPriorityQueueTest, HeapProperty) {
  // 10, 5, 20, 8, 6, 2, 1, 30
  DynamicPriorityQueue<TestElement, TEComparator> queue;
  ASSERT_EQ(queue.Peek().id, -1);
  ASSERT_EQ(queue.Pop().id, -1);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "\n");
  }

  // add 10
  queue.Push(elements[0]);
  ASSERT_EQ(queue.Peek().id, 0);
  ASSERT_FLOAT_EQ(queue.Peek().value, 10);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "10 \n");
  }

  // add 5
  queue.Push(elements[1]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "5 10 \n");
  }

  // add 20
  queue.Push(elements[2]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "5 10 20 \n");
  }

  // add 8
  queue.Push(elements[3]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "5 8 20 10 \n");
  }

  // add 6
  queue.Push(elements[4]);
  ASSERT_EQ(queue.Peek().id, 1);
  ASSERT_FLOAT_EQ(queue.Peek().value, 5);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "5 6 20 10 8 \n");
  }

  // add 2
  queue.Push(elements[5]);
  ASSERT_EQ(queue.Peek().id, 5);
  ASSERT_FLOAT_EQ(queue.Peek().value, 2);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "2 6 5 10 8 20 \n");
  }

  // add 1
  queue.Push(elements[6]);
  ASSERT_EQ(queue.Peek().id, 6);
  ASSERT_FLOAT_EQ(queue.Peek().value, 1);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "1 6 2 10 8 20 5 \n");
  }

  // add 30
  queue.Push(elements[7]);
  ASSERT_EQ(queue.Peek().id, 6);
  ASSERT_FLOAT_EQ(queue.Peek().value, 1);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "1 6 2 10 8 20 5 30 \n");
  }

  // now pop
  ASSERT_FLOAT_EQ(queue.Peek().value, 1);
  ASSERT_FLOAT_EQ(queue.Pop().value, 1);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "2 6 5 10 8 20 30 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 2);
  ASSERT_FLOAT_EQ(queue.Pop().value, 2);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "5 6 20 10 8 30 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 5);
  ASSERT_FLOAT_EQ(queue.Pop().value, 5);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "6 8 20 10 30 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 6);
  ASSERT_FLOAT_EQ(queue.Pop().value, 6);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "8 10 20 30 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 8);
  ASSERT_FLOAT_EQ(queue.Pop().value, 8);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "10 30 20 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 10);
  ASSERT_FLOAT_EQ(queue.Pop().value, 10);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "20 30 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 20);
  ASSERT_FLOAT_EQ(queue.Pop().value, 20);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "30 \n");
  }

  ASSERT_FLOAT_EQ(queue.Peek().value, 30);
  ASSERT_FLOAT_EQ(queue.Pop().value, 30);

  {
    testing::internal::CaptureStdout();
    queue.PrintQueue();
    std::string output = testing::internal::GetCapturedStdout();
    ASSERT_EQ(output, "\n");
  }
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

// Priorities of the elements used by the outside-key tests, indexed by id.
std::vector<double> outside_keys;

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

struct KeyedElementIndexer {
  int64_t operator()(const KeyedElement& e) const { return e.id; }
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
  outside_keys.assign(5, 0.0);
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
  outside_keys.assign(4, 0.0);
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
  std::mt19937 rng(1u);
  const int64_t id_count = 40;
  long wrong_pops = 0;
  long pops = 0;

  for (int trial = 0; trial < 200; ++trial) {
    outside_keys.assign(id_count + 1, 0.0);
    DynamicPriorityQueue<int64_t, OutsideKeyComparator, IdentityIndexer> queue;
    std::set<int64_t> queued;

    for (int step = 0; step < 300; ++step) {
      const int64_t id = 1 + static_cast<int64_t>(rng() % id_count);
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
  std::mt19937 rng(2u);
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
      element.id = 1 + static_cast<int64_t>(rng() % id_count);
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
  std::mt19937 rng(3u);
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
    EXPECT_FALSE(queue.Contains(JobEntry{0.0, &job})) << "job " << job.id;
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

// Pushes `count` elements with ids from 1 to 40 and new priorities, in the
// queue and in the model
void PushRandom(KeyedQueue& queue, KeyedModel& model, std::mt19937& rng,
                int count) {
  for (int i = 0; i < count; ++i) {
    KeyedElement element;
    element.id = 1 + static_cast<int64_t>(rng() % 40);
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
    std::mt19937 rng(seed);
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
  std::mt19937 rng(7u);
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

TEST(DynamicPriorityQueueCopyTest, AMovedQueueKeepsItsOrderAndTheSourceIsEmpty) {
  const DirectedComparator ascending(false);
  std::mt19937 rng(11u);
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
