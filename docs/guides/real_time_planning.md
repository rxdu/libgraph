# Real-Time Planning

This guide shows how a robot program plans paths under a deadline with release 4.0.0.

- **Run a search in a planning thread.** The four steps below keep the time short by which a call runs past its timeout.
- **Do not run a search inside a control loop that must never be late.** Every search allocates memory, and its look-ups have no time bound that holds for every graph.

[Real-time use of a search](../design/real_time.md) has the measurements behind this guide. [ADR 0030](../adr/0030-real-time-use-is-a-recipe-and-the-searches-stay-as-they-are.md) has the decision.

## The Four Steps

### 1. Warm the Context

A context is warm when it holds an entry for every vertex of the graph. A search on a warm context adds no entry, so the first search allocates no more than a later one.

1. Call `context.Reserve(graph.GetVertexCount())`.
2. Call `context.GetSearchInfo(it)` for each vertex of the graph, which makes its entry.
3. Call `context.Reset()`.

Do this before the robot moves. Do it again after vertices are added to the graph, and after `context.Clear()`.

### 2. Plan in a Thread of Its Own

1. Give the planning thread its own `SearchContext`.
2. Hand each finished path to the control loop.
3. Let the control loop take a path without waiting for the planning thread.

### 3. Set a Timeout Shorter Than the Deadline

1. Choose a margin, as [Choosing the Margin](#choosing-the-margin) says.
2. Call `SearchWithLimits()` with a timeout of the deadline less the margin.

The timeout is in whole milliseconds. Round the time left down, never up. [SearchLimits](../design/api.md#searchlimits) says what a time left of zero or less gives.

### 4. Reset the Context After Each Search

1. Read what you need from the context, such as `GetNodesExpanded()`.
2. Call `context.Reset()`, before the next deadline starts to run.

Every search resets its context before its timeout starts to count. That time grows with the vertices the search before it met. A program that has already called `Reset()` leaves the next search nothing to clear. The `PathResult` does not depend on the context, so it stays valid.

## A Complete Program

The planning thread makes a new plan every 100 ms and has 80 ms for it. The control loop runs every 10 ms. The times are examples, not recommendations.

```cpp
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <mutex>
#include <thread>
#include <utility>

#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;
using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

struct Cell {
    int64_t id;
};
using Map = Graph<Cell>;
using Context = SearchContext<Cell>;

const int64_t kWidth = 100;           // Cells along each side of the map
const milliseconds kPeriod(100);      // From the start of one plan to the next
const milliseconds kDeadline(80);     // From the start of a plan to its use
const milliseconds kMargin(20);       // For what the timeout does not cover
const milliseconds kLargestAge(250);  // An older plan is not followed

struct Plan {
    Path<Cell> path;
    Clock::time_point started;  // When the search for it started
};

// Hands the newest plan from the planning thread to the control loop
class PlanSlot {
public:
    // For the planning thread. The plan it replaces is freed in this thread,
    // after the mutex is released
    void Put(Plan plan) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::swap(plan_, plan);
        is_new_ = true;
    }

    // For the control loop. Does not wait, allocate or free: where the
    // planning thread holds the mutex, the next cycle takes the plan
    void TakeNewest(Plan& current) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock() || !is_new_) return;
        std::swap(plan_, current);
        is_new_ = false;
    }

private:
    std::mutex mutex_;
    Plan plan_;
    bool is_new_ = false;
};

// Step 1
void Warm(const Map& map, Context& context) {
    context.Reserve(map.GetVertexCount());
    for (auto it = map.vertex_begin(); it != map.vertex_end(); ++it) {
        context.GetSearchInfo(it);
    }
    context.Reset();
}

// Step 2: the function of the planning thread
void PlanPaths(const Map& map, Context& context, PlanSlot& slot,
               const std::atomic<bool>& running) {
    const Cell start{0};
    const Cell goal{kWidth * kWidth - 1};
    // Step 3
    const auto limits = SearchLimits::Timeout((kDeadline - kMargin).count());

    while (running) {
        const Clock::time_point started = Clock::now();
        try {
            auto result =
                Dijkstra::SearchWithLimits(map, context, start, goal, limits);
            if (result.found) {
                slot.Put(Plan{std::move(result.path), started});
            } else if (result.limit_reached) {
                std::cerr << "no path before the timeout\n";
            } else {
                std::cerr << "the goal cannot be reached\n";
            }
            if (Clock::now() - started > kDeadline) {
                std::cerr << "the plan missed its deadline\n";
            }
        } catch (const std::exception& e) {
            std::cerr << "the search failed: " << e.what() << "\n";
        }
        context.Reset();  // Step 4
        std::this_thread::sleep_until(started + kPeriod);
    }
}

// For the control loop: whether `current` holds a path the robot may follow
bool HasUsablePlan(PlanSlot& slot, Plan& current) {
    slot.TakeNewest(current);
    return !current.path.empty() &&
           Clock::now() - current.started <= kLargestAge;
}

int main() {
    Map map;
    for (int64_t y = 0; y < kWidth; ++y) {
        for (int64_t x = 0; x < kWidth; ++x) {
            const int64_t id = y * kWidth + x;
            if (x + 1 < kWidth) map.AddUndirectedEdge(Cell{id}, Cell{id + 1}, 1.0);
            if (y + 1 < kWidth) map.AddUndirectedEdge(Cell{id}, Cell{id + kWidth}, 1.0);
        }
    }

    Context context;
    Warm(map, context);
    const std::size_t entries = context.Size();

    PlanSlot slot;
    std::atomic<bool> running(true);
    std::thread planner([&] { PlanPaths(map, context, slot, running); });

    Plan current;
    for (int cycle = 0; cycle < 50; ++cycle) {  // The control loop
        if (HasUsablePlan(slot, current)) {
            // Follow current.path
        } else {
            // Bring the robot to its safe state
        }
        std::this_thread::sleep_for(milliseconds(10));
    }
    running = false;
    planner.join();

    std::cout << "entries after warming: " << entries << "\n";
    std::cout << "entries the searches added: " << context.Size() - entries
              << "\n";
    return 0;
}
```

**Expected Output:**
```
entries after warming: 10000
entries the searches added: 0
```

## Choosing the Margin

The timeout covers the steps of the search. The margin covers the rest of the call, such as the growth of the open list and the rebuilding of the path. [SearchLimits](../design/api.md#searchlimits) lists these parts and some measured times.

Measure the margin on the computer of the robot, while its other programs run:

1. Build the largest map the robot will use.
2. Follow the four steps, with the timeout you intend to use.
3. Search between vertices so far apart that the timeout passes.
4. Search between vertices whose path is found shortly before the timeout.
5. Record how long each whole call takes past its timeout.
6. Take a margin larger than the largest of these times.

The result is a measurement and not a bound. So the program also compares the clock with the deadline after every search, and reports each miss.

## When There Is No Path in Time

A search that reaches its timeout returns no path and sets `limit_reached`. It does not return the best path so far. The application decides what the robot does then.

- **Give each plan the time its search started.** The control loop can then tell a new plan from an old one.
- **Set the largest age at which the robot still follows a plan.** An old plan does not know of an obstacle that came later.
- **Define the safe state for a robot without a usable plan.** It has none before its first plan, and none once its last plan is too old.

`found` and `limit_reached` both `false` means that the goal cannot be reached. Searching again on the same graph gives the same answer.

## What to Avoid

| Avoid | Why | Instead |
|---|---|---|
| `SearchMultiGoal()` under a deadline | It takes no limits | Call `SearchWithLimits()` for one goal after another, each with the time left |
| `BFS` and `DFS` on a large graph | [Reserving](performance.md#reserving) says what each allocates on a warm context | `Dijkstra`. Where all edges have the same positive cost, its path also has the fewest edges |
| Ids that are multiples of one large number | They can share a bucket of the hash table, and each look-up then walks through them | Consecutive ids, such as `y * width + x` |
| A vertex with very many edges | Rebuilding a path looks through the edges of each vertex on it, after the last look at the clock | Measure the margin with such a vertex on the path |
| Changing the graph during a search | It is a data race | Change it between two searches in the planning thread, or replace it as [Thread Safety](../design/thread_safety.md#thread-safe-graph-wrapper-optional) says |
| New ids for as long as the program runs | The context grows without a bound | [Context Reuse](performance.md#context-reuse), then warm the context again |
| Edge costs from data that nothing has checked | `Dijkstra` and `AStar` throw at a cost they refuse, in the middle of a plan | Call `ValidateAllEdgeWeights()` after each change of the graph, outside the deadline |
| A state, a cost or a heuristic that allocates | Its allocations come on top of those of the search | Plain types of a fixed size |

## What the Recipe Does Not Give

- **No freedom from allocation.** `Dijkstra` and `AStar` still make some small allocations in each call, for the open list and the path. [The study](../design/real_time.md#allocations-of-one-call-on-a-warm-context) has the counts.
- **No guarantee.** The measurements come from a desktop computer with an ordinary kernel. None was made on the computer of a robot.
- **No setting of the operating system.** Thread priority, locked memory and a real-time kernel are for the program to set. The [guidance of ROS 2](https://docs.ros.org/en/jazzy/Tutorials/Demos/Real-Time-Programming.html) describes them.

## See Also

- [Thread Safety](../design/thread_safety.md) - What may run at the same time as a search
- [Performance](performance.md) - Context reuse, reserving and the programs that measure
- [Advanced Features](advanced_features.md#early-termination-with-searchlimits) - The limits of a search
