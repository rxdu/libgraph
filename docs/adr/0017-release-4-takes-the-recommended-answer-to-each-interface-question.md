# ADR 0017: Release 4.0.0 takes the recommended answer to each question about its interface

- **Status:** Accepted
- **Decided:** 2026-12-28, by the project owner. The owner told the agent to address the open decisions and named no option for any question, so each question has the answer the agent recommended. The owner named nothing in any trace: every trace was skipped.
- **Supersedes:** the sentence of [ADR 0006](0006-search-entry-points-take-the-graph-by-reference.md) that the pointer form returns an empty result for a null graph (Q7); the sentence of [ADR 0013](0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) that `nodes_expanded` never exceeds `SearchLimits::max_expansions`, and its retraction for `BFS`, since every search now expands its start whatever its limits (Q5); the name [ADR 0014](0014-every-search-loop-asks-one-limit-test.md) gives the test of a timeout that has passed, which is now `ATimeoutThatHasPassedStopsTheSearchAfterItsStart`, and its sentence that such a search stops with no expansion (Q5); the consequence of [ADR 0008](0008-search-fields-are-stored-in-place.md) that `SetGCost`, `SetHCost` and `SetFCost` keep a value of another type as an attribute (Q11); and the remark of [ADR 0010](0010-total-cost-is-summed-from-the-edges-of-the-path.md) that `GetEdgeWeight` returns `Transition{}` for a missing edge (Q6). [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) left these questions open.

## Decision

A review of the public headers for 4.0.0 found 24 defects whose fix changes what a caller's program does, or whether it compiles. Each became a question for the owner. The questions are below as they were asked, each with its options, the agent's recommendation and the answer.

Each answer that changes the library is one commit on the branch `release/4.0.0`, whose subject ends with the number of its question or names its subject. Reverting that commit strikes the answer. Q20 is void, and Q21 and Q22 change nothing.

[Migrating to 4.0.0](../guides/migrating_to_4.md) says what a caller changes for each answer.

## Where an answer holds more than its option says

- **Q6.** The lookup option A names, `FindVertex(a)->FindEdge(b)`, is not safe as written: `FindVertex()` gives `vertex_end()` for a vertex that is not there, which has no edge to ask for. The docs give the lookup in two steps, with a test of the vertex between them.
- **Q13.** The option names no exception. `Pop()` and `Peek()` throw `std::out_of_range`, as the attribute getters do for a name that is not set. The queue's header then needs none of the graph's exceptions.
- **Q14.** Only `AStar::SearchMultiGoal()` gives its strategy the goals. A strategy from `MakeAStarStrategy()` holds none, so `SearchAlgorithm::SearchMultiGoal()` with such a strategy still searches by cost alone. Its result is a shortest path either way.
- **Q15.** The search checks a sum when it relaxes an edge, so it throws for a sum that does not fit on a path the answer does not use. Rejected: to pass over such an edge and throw only if the goal is then not reached. That returns an answer in more cases and needs the search to remember what it passed over; it can replace the present rule in a 4.x release without breaking a caller that sees no exception today.
- **Q15.** Two sums the option does not name are covered. `AStar` adds a heuristic value to a path cost to order its open list; that sum stops at the largest value of the type, because a consistent heuristic may give any value for a vertex that cannot reach the goal. `SearchContext::ReconstructPath()` adds the edge costs of a path for the results of `BFS` and `DFS`; it throws `InvalidArgumentError` when the sum leaves the range of the type.
- **Q16.** The option gives the comparator to `Dijkstra::Search`. Every entry point of `Dijkstra` takes one, so that a cost type only a comparator orders can use each of them.
- **Q17.** A state that names a vertex with a parent is refused: a root has none.
- **Q24.** Any array of characters is stored as a `std::string`, up to its first `'\0'` and never past the array. A `const char*` is stored as the pointer it is, as before.

## How to read the questions

Each question was written before its answer, so its text describes the library as it was: "Found" lines give what a probe or a read showed then, and the present tense in them is the past.

- **Hard to reverse** meant: once 4.0.0 is released, taking another option needs another major version. Q1 to Q13 were of that kind, and Q14 to Q24 can be revisited in a 4.x release.
- **Recommendation** is the agent's.
- **Flips if** is the condition that would have changed the recommendation.
- **Trace** is one scenario in which the owner was to name what the library should do. The owner named nothing in any of them.
- **Finding** names the row of the review tables in `PLAN.md` at the root of the branch `release/4.0.0` that held the reviewer's evidence while the release was prepared. The last commit of that branch deletes the file, and `git log --all -- PLAN.md` finds it afterwards.

Background that every question shared:

- The library reports an error by throwing a class derived from `GraphException` (`include/graph/exceptions.hpp`). `InvalidArgumentError` and `ElementNotFoundError` are two of them. The attribute getters are the exception: they throw `std::out_of_range` for a name that is not set and `std::bad_cast` for a type that does not match (`include/graph/attributes.hpp`).
- Inferred: the agent knows of no program outside this repository that uses the library. Where a "Flips if" names an existing caller, only the owner can say whether one exists.
- Every option keeps the library on C++11.

How each "Found" line was checked:

- "probe" is a program built from this branch with g++ 13.3 at `-O1 -DNDEBUG` and run on 2026-12-28 by the agent, unless the line gives another date.
- "second probe" is a program that an independent reviewing agent built and ran on 2026-12-28 from the same branch. The agent that wrote this note has not rerun it.
- "read" names the file the claim was read from.

## Questions that were hard to reverse

### Q1: An edge cost that is negative or NaN

Status: **decided 2026-12-28 by the project owner**: options A and C. A search of Dijkstra or A* throws `InvalidArgumentError` when it looks at an edge whose cost is negative or NaN, and `Graph::ValidateAllEdgeWeights()` checks every edge of a graph at the caller's request. `ValidateEdgeWeight()` refuses a negative cost.

Finding R3. Dijkstra and A* return a shortest path only if no edge cost is negative or NaN. A release build checks nothing.

- **Found (probe):** With edges 0→1 of cost 1, 0→2 of cost 2 and 2→1 of cost −5, `Dijkstra::Search(0, 1)` returns the path 0, 1. The cheapest path is 0, 2, 1. No error is reported.
- **Found (probe):** With a NaN cost on the only edge to the goal, the search returns an empty path, as if no path existed.
- **Found (second probe):** A debug build returns the same path 0, 1 and no assertion fires. The search stops when it takes the goal from the open list, before it looks at any edge out of vertex 2.
- **Found (read, `include/graph/graph.hpp`):** `Graph::ValidateEdgeWeight()` refuses NaN and infinity. It accepts −5, although its comment names a negative cost as invalid.
- **Options:**
  - **A.** The search throws `InvalidArgumentError` when it looks at an edge whose cost is negative or NaN. It costs one comparison for each edge of each expanded vertex. It does not catch the case above, because a search that stops at its goal never looks at the rest of the graph.
  - **B.** `Graph::AddEdge` refuses such a cost for an arithmetic cost type. Every search is then safe, and a graph cannot hold a negative cost for any purpose. A caller can still write one through the public member `Edge::cost`, unless Q2 takes that away.
  - **C.** A function checks every edge of a graph once, and the caller runs it after building or changing the graph. `ValidateEdgeWeight()` is corrected to refuse a negative cost. The entry points state the precondition.
  - **D.** Keep the code and state the precondition.
- **Recommendation (the agent's):** A and C together. Only a check of the whole graph can promise a correct path, and only the caller knows when the graph has changed; C gives the caller that check. A adds a cheap alarm for the edges a search does see. B is the one option that needs no action from the caller, and it forbids negative costs to callers who run no shortest-path search.
- **Flips if:** the owner decides that a `Graph` never holds a negative cost; then B, which gives the guarantee at the moment the bad cost arrives.
- **Trace:** A map builder writes a cost of `distance − bonus`, and one bonus is larger than its distance. Name where the error should appear: when the edge is added, when the planner's start-up check runs, or never.

### Q2: What a caller can change through a const graph

Status: **decided 2026-12-28 by the project owner**: option C. A const `Graph` gives const edge iterators and a const `Tree` a const root iterator. `Vertex` and `Edge` gain accessors beside their public members; the docs name the accessors as the interface, and 5.0 is to remove the members.

Finding R12 and R13. `Vertex::state`, `edges_to`, `vertices_from` and `Edge::src`, `dst`, `cost` are public members.

- **Found (probe):** Through a `const Graph&`, the iterators that `GetAllEdges()` returns assign to `cost`, and `FindVertex(0)->edges_to.front().dst->state` can be assigned. The probe set a cost to 42 and the id inside a state to 77.
- **Found (second probe):** Through `tree.AsGraph()`, which returns a `const Graph&`, a caller gave a vertex two parents.
- **Found (read, `docs/design/thread_safety.md`):** Several threads may search one graph. That rests on no thread writing through such access.
- **Options:**
  - **A.** Keep the members public. A const `Graph` returns `const_edge_iterator` from `GetAllEdges()`, and `Tree::GetRootVertex() const` returns a const iterator. The first write of the probe stops compiling. The second still compiles, because `Edge::dst` stays a pointer to a mutable vertex.
  - **B.** Make the members private and add accessors: `vertex.State()`, `edge.Cost()`, `edge.Destination()`. A const graph then gives no write access, and only `Graph` and `Tree` can break an invariant. Every program that reads `edge.cost` or `vertex->state` must change.
  - **C.** A, and also add the accessors of B beside the public members. The docs name the accessors as the interface, and 5.0 removes the members.
  - **D.** Keep everything. `Graph::ValidateStructure()` reports the damage after the fact.
- **Recommendation (the agent's):** C. It gives callers the interface that B needs without breaking every program in one release. It leaves the invariants unenforced in 4.x, and the docs must say so.
- **Flips if:** the owner wants the invariants of `Graph` and `Tree` to hold against any caller in 4.0.0; then B.
- **Trace:** A planner thread searches a graph while a second thread, which holds only a `const Graph&`, sets an edge cost in place. Name whether the second thread's code should fail to compile in 4.0.0.

### Q3: A state that is an integer, with an indexer of the caller's

Status: **decided 2026-12-28 by the project owner**: option A. A `Graph` whose state is an integer compiles only with `DefaultIndexer`.

Finding R2b. For an integer `State`, every function that takes a state as a template argument is disabled, and the argument is taken as a vertex id. That is right only when the indexer returns the state itself.

- **Found (second probe):** With `Graph<int, double, Idx>` and `Idx(s) = 1000 + s`: `AddEdge(7, 8)`, `AddEdge(8, 9)` and `Dijkstra::Search(g, 1007, 1009)` work and return 7, 8, 9. `HasVertex(7)`, `HasEdge(7, 8)` and `GetEdgeWeight(7, 8)` give wrong answers, because they take 7 for a vertex id.
- **Found (read, `include/graph/impl/default_indexer.hpp`):** In this branch, `DefaultIndexer` returns an integer state as its own id.
- **Found (probe of the fourth review, 2026-12-28):** A vertex id given as an unscoped enum does not compile: `graph.HasVertex(NYC)` and `Dijkstra::Search(graph, NYC, LA)` on a `Graph<City>` take the enum for a state, because only integral types are taken for ids. `static_cast<int64_t>(NYC)` works. Option C would settle it too, since a by-id function would then have its own name.
- **Options:**
  - **A.** Refuse at compile time: a `Graph` whose state is an integer accepts only `DefaultIndexer`. A program with its own indexer for an integer state stops compiling, also when that indexer is the identity.
  - **B.** Refuse at run time: adding a vertex throws `InvalidArgumentError` when the indexer does not return the integer state. The program of the probe then fails when it builds its graph.
  - **C.** Rename the functions that take a vertex id (`FindVertexById`, `HasVertexById`, and so on) for every state type, so that an unnamed call always means the state. Every caller of a by-id function must change.
  - **D.** Keep it and state the rule in the comment of `Graph`.
- **Recommendation (the agent's):** A. The mistake is found by the compiler and not on the robot, and the identity is the only indexer that gives right answers for an integer state.
- **Flips if:** a program needs an integer state whose vertex id differs from it; then C.
- **Trace:** A grid cell is stored as `int cell`, and its indexer returns `cell + offset`. Name whether that program should compile.

### Q4: A vertex whose id is −1

Status: **decided 2026-12-28 by the project owner**: option A. A `SearchContext` keeps "no parent" and "no start" as flags, so a vertex may have the id −1. `GetParent()` returns −1 for "none", and `HasParent()` tells the two apart.

Finding R28. A `SearchContext` keeps −1 for "no parent" and "no start", and the four searches write it.

- **Found (probe, 2026-12-27):** With edges 0→−1, −1→1 and 0→1, `Dijkstra::Search(0, 1)`, `DFS::Search(0, 1)` and `BFS::Search(0, −1)` each return an empty path.
- **Found (second probe and read, `include/graph/search/search_context.hpp`):** `SearchVertexInfo` is 56 bytes and has two unused bits in its flags, so a "has a parent" flag adds no memory.
- **Options:**
  - **A.** The context keeps "no parent" and "no start" as flags, so any id is a vertex. `GetParent()` still returns −1 for "none", and a new `HasParent()` tells the two apart.
  - **B.** `Graph` refuses the id −1 with `InvalidArgumentError`, and the library names the value, as Boost Graph names `null_vertex()` (the agent's recollection, not checked).
- **Recommendation (the agent's):** A. `Graph<int>` compiles with the default indexer in this branch, and −1 is an ordinary integer state.
- **Flips if:** the owner prefers the smaller change. B can become A in a 4.x release without breaking a caller; A cannot become B.
- **Trace:** A grid uses signed cell numbers, and one cell is −1. Name whether the graph should hold that cell.

### Q5: A limit of zero

Status: **decided 2026-12-28 by the project owner**: option A. A limit of zero is a limit: the search stops after it has expanded its start. `SearchLimits::kNoLimit` means "no limit", and the two-argument constructor is removed.

Finding R24. In `SearchLimits`, zero means "no limit".

- **Found (probe):** With `max_expansions = 0` and `timeout_ms = 0`, a BFS over a chain of 101 vertices expanded all 101 and reported `limit_reached` false.
- **Found (read, `include/graph/search/search_context.hpp`):** Both fields are `size_t`. `SearchLimits(5, 0)`, `SearchLimits::MaxExpansions(n)` and `SearchLimits::Timeout(ms)` pass 0 for the limit they do not set.
- **Found (second probe):** A budget of −1 ms stored in the field is 18446744073709551615.
- **Found (read of the three loops, and a probe of the fifth review, 2026-12-28):** The loops differ on the start. `DFS` counts its start without asking its limits. `BFS` does so only when the start is a goal, and otherwise asks first. `Dijkstra` and `AStar` always ask first. With zero as "no limit", only a timeout that has already passed is true at a count of 0. An `AStar` search from a start that is its goal, with a timeout of 1 ms and a heuristic that takes 5 ms, returned no path and `limit_reached`; `BFS` and `DFS` returned the one-vertex path. This bullet replaces one that said every search counts its start before it asks; that was true of `DFS` only.
- **Options:**
  - **A.** Zero means zero. A named constant, `SearchLimits::kNoLimit`, is the largest `size_t` and means "no limit"; the default constructor and the three factories use it for a limit that is not set. The two-argument constructor is removed, so that `SearchLimits(5, 0)` stops compiling and does not change meaning in silence. `MaxExpansions(0)`, `Timeout(0)` and a field assigned 0 then stop the search at its start. Zero would make the difference between the loops visible to every caller, so A includes one rule for the three: a search expands its start before it first asks its limits, as `DFS` does today.
  - **B.** Keep zero as "no limit", stated in the comment.
  - **C.** The time limit becomes a `std::chrono` duration. Every caller that sets a time limit must change, and a negative remaining time can be told from a large one.
- **Recommendation (the agent's):** A. A caller that passes "the time I have left" gets an unbounded search at the moment the budget reaches zero, which is the opposite of a limit. C also closes the −1 ms case and breaks more callers.
- **Flips if:** the owner's callers compute a remaining time that can go below zero; then C.
- **Trace:** A control loop gives the planner `deadline − now` milliseconds, and the value reaches 0. Name what the search should do.

### Q6: `GetEdgeWeight` for an edge that is not there

Status: **decided 2026-12-28 by the project owner**: option A. `GetEdgeWeight()` throws `ElementNotFoundError` for an edge or a vertex the graph does not hold.

Finding R18.

- **Found (probe):** `GetEdgeWeight()` returns 0 for an edge of cost 0, for a missing edge and for a missing vertex.
- **Found (second probe and read):** No code in `include/` calls `GetEdgeWeight()`.
- **Options:**
  - **A.** It throws `ElementNotFoundError` for a missing edge or vertex. `HasEdge()` is the test, and `FindVertex(a)->FindEdge(b)` is the lookup that does not throw.
  - **B.** Keep the value and state it in the comment.
- **Recommendation (the agent's):** A. A cost of 0 for a missing edge is a wrong number that looks right.
- **Flips if:** a caller asks for missing edges in a loop where an exception is too slow; then A stays and a lookup that returns a pointer to the cost is added.
- **Trace:** A caller asks `GetEdgeWeight(a, b)` for two vertices that an obstacle update has just disconnected. Name what it should get.

### Q7: A null graph, and a start or goal that is not in the graph

Status: **decided 2026-12-28 by the project owner**: option A. Every pointer form of a search throws `InvalidArgumentError` for a null graph. A start or goal that is not in the graph gives an empty result.

Finding R20. Each search has a form that takes a graph pointer and a form that takes a reference.

- **Found (probe):** `Dijkstra::Search`, `Dijkstra::SearchMultiGoal` and `BFS::Search` return an empty result for a null graph pointer.
- **Found (read, `include/graph/search/search_algorithm.hpp`):** `SearchAlgorithm::Search` throws `InvalidArgumentError` for a null graph pointer.
- **Found (second probe):** A start that is not in the graph gives the same empty path as a goal that cannot be reached.
- **Found (read, ADR 0006):** Removing the pointer forms was rejected for a minor release, with the note "It can be reconsidered for a major release."
- **Options:**
  - **A.** Every pointer form throws `InvalidArgumentError` for a null graph. A start or goal that is not in the graph still gives an empty result.
  - **B.** Every pointer form returns an empty result for a null graph, `SearchAlgorithm::Search` included.
  - **C.** Remove the pointer forms. A null graph cannot be passed. Every caller that passes a pointer writes `*graph`.
  - **D.** A, and a start or goal that is not in the graph throws `ElementNotFoundError`.
- **Recommendation (the agent's):** A. On a robot, "no path" and "the planner was called without a map" lead to different actions. A vertex that is not in the graph has no path to it, and `HasVertex()` tells the two cases apart.
- **Flips if:** the owner wants one calling form for each search; then C, which also halves the number of entry points.
- **Trace:** The map has not loaded and the planner is called with a null graph. Name what the caller should see.

### Q8: `ReconstructPath` for a goal the search did not reach

Status: **decided 2026-12-28 by the project owner**: option A. `ReconstructPath()` returns an empty path for a vertex the last search did not reach, and scans nothing.

Finding R10.

- **Found (probe):** `SearchContext::ReconstructPath()` for a vertex the context holds nothing for throws `ElementNotFoundError` on a new context. On a context whose earlier search met that vertex, it returns an empty path.
- **Found (read, `include/graph/search/search_context.hpp`):** A context with no recorded start decides "not reached" by scanning for another vertex without a parent. The four searches always record a start.
- **Options:**
  - **A.** It returns an empty path whenever the last search did not reach the vertex, whatever the context held before. The scan for a context without a start is removed.
  - **B.** It throws `ElementNotFoundError` whenever the last search did not reach the vertex.
  - **C.** Keep it and state it.
- **Recommendation (the agent's):** A. "Not reached" then means one thing, and an empty path is what every search entry point returns for it.
- **Flips if:** a caller fills a context by hand, without a search, and relies on the scan.
- **Trace:** none needed; the first "Found" line is the scenario.

### Q9: What `AddEdgeWithResult` returns and does

Status: **decided 2026-12-28 by the project owner**: option A. `AddEdgeWithResult()` creates missing vertices and assigns the cost as `AddEdge()` does, and returns `true` only for an edge that is new.

Finding R11.

- **Found (read, `include/graph/graph.hpp` and `impl/graph_impl.hpp`):** `AddEdgeWithResult()` and `AddUndirectedEdgeWithResult()` are documented as returning `false` if the edge already exists. For such an edge they assign the new cost and return `true`.
- **Found (read):** `AddEdge()` creates missing vertices. `AddEdgeWithResult()` returns `false` when a vertex is missing and creates nothing. If the code followed the comment, `false` would mean either "the edge existed" or "a vertex is missing".
- **Options:**
  - **A.** As `std::map::insert_or_assign`: it creates missing vertices and assigns the cost as `AddEdge()` does, and returns `true` only for an edge that is new. Two things change for an existing caller: the return value for an edge that existed, and a missing vertex is created.
  - **B.** As `std::map::insert`: as A, and an edge that exists keeps its cost.
  - **C.** The comments follow the code.
  - **D.** Remove the two functions. `HasEdge()` before `AddEdge()` answers the question.
- **Recommendation (the agent's):** A. It then differs from `AddEdge()` only in reporting, which is what its name says.
- **Flips if:** a caller depends on `AddEdgeWithResult()` refusing to create vertices.
- **Trace:** A caller writes `if (!graph.AddEdgeWithResult(a, b, c)) log("duplicate edge")`, and `a` is not in the graph yet. Name what should happen.

`Tree::AddEdgeWithResult()` is not part of this question: its comment and its code agree (`include/graph/tree.hpp`).

### Q10: Public names that nothing in the library uses

Status: **decided 2026-12-28 by the project owner**: option A. `GetEdgeCountStd()`, `GetQueueElementNumber()`, three exception classes, two `GraphType` aliases and three print functions are removed. The context-level attributes stay.

Finding R26.

- **Found (read and `grep` of `include/`):** `Graph::GetEdgeCountStd()` returns `GetEdgeCount()`. `DynamicPriorityQueue::GetQueueElementNumber()` returns what `size()` returns. Nothing throws `SearchError`, `MemoryError` or `UnsupportedOperationError`. `Edge::GraphType` and `Vertex::GraphType` are used nowhere. No library code calls the context-level attribute functions of `SearchContext`, such as `IncrementContextCounter()`.
- **Found (read):** `Vertex::PrintVertex()`, `Edge::PrintEdge()` and `DynamicPriorityQueue::PrintQueue()` write to `std::cout`. `sample/graph_type_demo.cpp` and two programs in `tests/devel_test/` call `PrintEdge()`.
- **Options:**
  - **A.** Remove `GetEdgeCountStd()`, `GetQueueElementNumber()`, the three exception classes, the two `GraphType` aliases and the three print functions; the sample prints the fields itself. Keep the context-level attributes, which a caller's own algorithm may use.
  - **B.** Remove all of them, the context-level attributes included.
  - **C.** Keep all of them.
- **Recommendation (the agent's):** A. A major version is the one time these can go, and a library that a robot links should not write to standard output.
- **Flips if:** a program of the owner's calls one of them; that name stays.
- **Trace:** none. This is a list of names; the owner strikes any to keep.

### Q11: The cost type a caller must name to read a cost

Status: **decided 2026-12-28 by the project owner**: option B. `GetGCost()`, `GetHCost()` and `GetFCost()` without a template argument return the cost type of the context, and the setters take it. The template getters stay, without a default type.

Finding R9. `GetGCost()`, `GetHCost()` and `GetFCost()` take the cost type as a template argument that defaults to `double`.

- **Found (probe):** After a Dijkstra search on a `SearchContext<S, int>`, `info.GetGCost()` prints 1.79769e+308 and `info.GetGCost<int>()` prints 3.
- **Found (second probe):** `SearchContext::GetGCost(id)` has the same default. On a `double` context, `SetGCost(0)` stores an `int`, and the cost then reads back as the largest `double`.
- **Found (read, `include/graph/search/search_context.hpp`):** `SearchVertexInfo` is declared inside `SearchContext`, so it knows the context's cost type.
- **Options:**
  - **A.** Remove the default. `GetGCost()` without a type stops compiling.
  - **B.** Add accessors that are not templates: `GetGCost()` returns the context's cost type and `SetGCost()` takes it. `GetGCost()` and `SetGCost(0)` then compile for every caller and mean the right type. `GetGCost<T>()` stays, without a default.
  - **C.** Keep the default and state it.
- **Recommendation (the agent's):** B. It corrects both wrong numbers, and a caller that writes `GetGCost()` on a `double` context needs no edit.
- **Flips if:** the cost of a vertex is meant to be readable as a type other than the context's.
- **Trace:** none needed; the first "Found" line is the scenario.

### Q12: What `RemoveUndirectedEdge` returns

Status: **decided 2026-12-28 by the project owner**: option A. `RemoveUndirectedEdge()` returns the number of directed edges it removed: 0, 1 or 2.

Finding R11.

- **Found (read, `include/graph/impl/graph_impl.hpp`):** `RemoveUndirectedEdge(a, b)` removes whichever of the two directions the graph holds. It returns `true` only if it removed both, so it returns `false` after removing one.
- **Options:**
  - **A.** It returns the number of directed edges it removed, 0, 1 or 2, as `std::map::erase` returns a count. `if (graph.RemoveUndirectedEdge(a, b))` then means "something was removed".
  - **B.** It returns `true` if it removed anything.
  - **C.** Keep it; the comment states it.
- **Recommendation (the agent's):** A. A caller that tests the result learns that the graph changed, and one that needs "both" compares with 2.
- **Flips if:** a caller relies on `true` meaning both directions.
- **Trace:** none needed.

### Q13: `DynamicPriorityQueue::Pop` on an empty queue

Status: **decided 2026-12-28 by the project owner**: option A. `Pop()` and `Peek()` of `DynamicPriorityQueue` throw on an empty queue.

Finding R19.

- **Found (probe):** `Pop()` on an empty queue returns a default-constructed element.
- **Found (second probe and read):** In `include/`, every `Pop()` follows a test of `Empty()`.
- **Options:**
  - **A.** `Pop()` and `Peek()` throw on an empty queue.
  - **B.** An empty queue is a precondition, as for `std::priority_queue::pop` (the agent's recollection of the standard), checked by an assertion in a debug build.
  - **C.** Keep the value.
- **Recommendation (the agent's):** A. A caller's bug then stops at its source. The cost is one test for each `Pop()`.
- **Flips if:** `tests/benchmark/search_bench.cpp` shows the test slows a search; then B.
- **Trace:** none needed.

## Questions that were easy to change

Each of these adds something or changes one result under its recommended option, and can be revisited in a 4.x release.

### Q14: The heuristic of `AStar::SearchMultiGoal`

Status: **decided 2026-12-28 by the project owner**: option A. `AStar::SearchMultiGoal()` calls its heuristic: the estimate of a vertex is the smallest heuristic value over the goals.

Finding R6.

- **Found (probe):** `AStar::SearchMultiGoal` called its heuristic 0 times and found the goal. It runs as `Dijkstra::SearchMultiGoal` does.
- **Options:**
  - **A.** Call it: the estimate of a vertex is the smallest of `heuristic(v, goal)` over the goals. Inferred: the smallest of several consistent heuristics is consistent, which is what ADR 0002 requires of A*. It costs one heuristic call for each goal at each vertex.
  - **B.** Remove the parameter. Every caller must change, and this option is hard to reverse.
  - **C.** Keep the parameter unused, as its comment states.
- **Recommendation (the agent's):** A. A function named for A* should run A*, and A changes no signature.

### Q15: A sum of costs that overflows

Status: **decided 2026-12-28 by the project owner**: option A. For an integer cost type, a search of Dijkstra or A* throws `InvalidArgumentError` when a path cost would reach or pass the largest value of the type.

Finding R4.

- **Found (second probe, with UBSan):** With an `int` cost, the search reports "signed integer overflow: 2000000000 + 2000000000" at `include/graph/search/dijkstra.hpp:75` and `include/graph/search/astar.hpp:88`, on a branch the answer does not use. Signed overflow is undefined behaviour.
- **Found (second probe):** With an unsigned cost, the sum wraps and the search returns a wrong path.
- **Found (probe of the third review, 2026-12-28):** A path whose cost is exactly `CostTraits<T>::infinity()` is not found, with no overflow: one `uint8_t` edge of 255, or `int` edges that sum to the largest `int`. A build with assertions stops there (`include/graph/impl/debug_checks.hpp`, `AssertCostNotOverflowed`). The headers and the guide state the precondition that every path cost is smaller than `infinity()`. Option A would refuse a sum that reaches `infinity()` as it refuses one that passes it.
- **Found (probe of the fifth review, 2026-12-28, with UBSan):** `AStar` adds a heuristic value to a path cost at `include/graph/search/astar.hpp`, and that sum can pass the largest value while every path cost is in range. For a vertex that cannot reach the goal, a consistent heuristic may give any value: with an `int` cost the probe reports "signed integer overflow: 2000000000 + 2000000000", and with `uint8_t` the f cost wraps to 144. Both searches returned the right path. Inferred: no wrong path follows, since a vertex that reaches the goal has a sum no larger than a path cost. An option that speaks of path costs only does not cover this sum.
- **Options:**
  - **A.** For an integer cost type, the search throws `InvalidArgumentError` when a sum would pass the largest value. One comparison for each relaxed edge; a floating-point cost needs none.
  - **B.** Such a sum counts as "cannot be reached". A path that exists and is too long to represent is then reported as no path.
  - **C.** State the precondition: the cost of every path the search explores fits the cost type.
- **Recommendation (the agent's):** A. It removes the undefined behaviour and keeps "no path" for a path that does not exist.

### Q16: Entry points that Dijkstra and A* lack

Status: **decided 2026-12-28 by the project owner**: option A. `Dijkstra` and `AStar` have `SearchWithResult()` and `SearchWithLimits()`, and every entry point of `Dijkstra` takes a comparator of costs.

Finding R25. `BFS` and `DFS` have `SearchWithResult` and `SearchWithLimits`. `Dijkstra` and `AStar` have neither; a caller reaches them only through `SearchAlgorithm` and a strategy object. `AStar::Search` takes a comparator of costs and `Dijkstra::Search` does not.

- **Options:** **A.** Add the two entry points to both classes, and the comparator to `Dijkstra::Search`. **B.** Leave them.
- **Recommendation (the agent's):** A. The four search classes then offer the same calls, which is what ADR 0013 did for `BFS` and `DFS`.

### Q17: A tree that has lost its root

Status: **decided 2026-12-28 by the project owner**: option A. `Tree::AddRoot()` works whenever the tree has no root.

Finding R21.

- **Found (read, `include/graph/impl/tree_impl.hpp`):** `Tree::AddRoot()` returns `vertex_end()` unless the tree is empty. `RemoveVertex()` on the root leaves its children as detached branches. `AddEdge()` sets the root only for an empty tree or for an edge into the root. No function gives a tree that is not empty and has no root a root again.
- **Options:**
  - **A.** `AddRoot()` works whenever the tree has no root. A state that names the top of a detached branch makes that vertex the root. A new state becomes a root with no children, and the branches stay detached until `AddEdge()` attaches them.
  - **B.** Leave it and state it.
- **Recommendation (the agent's):** A. The function that names the root is the one that cannot be used when the root is missing.

### Q18: Iterator conventions

Status: **decided 2026-12-28 by the project owner**: option A. The four iterators follow the iterator requirements of the standard.

Finding R14.

- **Found (second probe):** `vertex_iterator::operator*` is not `const`. `g.vertex_begin() == cg.vertex_end()` does not compile. `const_vertex_iterator::value_type` is `const Vertex`. `vertex_iterator::operator->() const` returns `const Vertex*`.
- **Options:** **A.** Make the four follow the standard's iterator requirements. **B.** Leave them.
- **Recommendation (the agent's):** A. Generic code written for standard iterators then works with a graph's.

### Q19: The order of `DynamicPriorityQueue`

Status: **decided 2026-12-28 by the project owner**: option A. The header and the design note state the order of `DynamicPriorityQueue`. The order does not change.

Finding R19.

- **Found (probe):** With a less-than comparator, the queue gives the element with the smallest key first. `std::priority_queue` with the same comparator gives the largest.
- **Found (read):** `docs/design/priority_queue.md` and the header do not state the order.
- **Options:** **A.** State the order in the header and the design note. **B.** Reverse it to match `std::priority_queue`; every direct user's order then reverses without a compile error, and this option is hard to reverse.
- **Recommendation (the agent's):** A. The searches depend on the present order, and B changes results in silence.

### Q20: What `ValidateEdgeWeight` refuses

Status: **decided 2026-12-28 by the project owner**: void, since Q1 took option C, which corrects `ValidateEdgeWeight()`.

Finding R3. This question is void if Q1 takes option C, which corrects the function.

- **Found (read, `include/graph/graph.hpp`):** The comment of `Graph::ValidateEdgeWeight()` names a negative cost as invalid. The function accepts one.
- **Options:** **A.** The function refuses a negative cost. **B.** The comment is corrected.
- **Recommendation (the agent's):** A. The function exists for a caller to check a cost before a shortest-path search.

### Q21: An indexer that carries data

Status: **decided 2026-12-28 by the project owner**: option B. Nothing changes. A graph makes its indexer itself; a constructor that takes one can come in a 4.x release.

Finding R27.

- **Found (read, `include/graph/graph.hpp` and `vertex.hpp`):** No constructor of `Graph` takes an indexer object, so an indexer cannot carry data such as a grid width. Each `Vertex` holds its own copy of the indexer.
- **Options:** **A.** Add a constructor that takes an indexer, and keep one indexer in the graph. **B.** Leave it.
- **Recommendation (the agent's):** B. It can be added in a 4.x release when a caller needs it.

### Q22: A search that allocates nothing

Status: **decided 2026-12-28 by the project owner**: option B. Nothing changes in 4.0.0. A search that allocates nothing needs a design of its own.

- **Found (read, ADR 0012):** A Dijkstra search on a reused context over 22,500 vertices allocates 17 times: 6 for the growth of the open list and 11 for the path. (Corrected 2026-12-31: the 6 are the open list's two arrays and their growth.)
- **Options:** **A.** Add an entry point that writes the path into a vector the caller passes, and keep the open list's arrays in the context. **B.** Leave it for a 4.x release.
- **Recommendation (the agent's):** B. It is an addition and needs a design of its own. Inferred: if Q16 adds entry points that return a result by value, each would later need a second form for this.

### Q23: A comparator that reverses the order of costs

Status: **decided 2026-12-28 by the project owner**: option A. A search of Dijkstra or A* throws `InvalidArgumentError` at its start when its comparator orders `CostTraits<Cost>::infinity()` before the cost of an empty path.

Finding S4 of the table "Round 2" in `PLAN.md`.

- **Found (second probe):** `AStar::Search` with `std::greater<double>` returns no path where one exists, and so does a `DijkstraStrategy` made with it. An unreached vertex holds `CostTraits<Cost>::infinity()`, which is then the best cost, so no vertex is ever improved.
- **Found (read, `docs/guides/advanced_features.md`):** In this branch the guide states what a comparator must satisfy. Nothing checks it.
- **Options:**
  - **A.** A search throws `InvalidArgumentError` at its start when the comparator calls `infinity()` smaller than the cost of the empty path. One comparison for each search.
  - **B.** Keep the stated precondition.
- **Recommendation (the agent's):** A. A planner that is given the wrong comparator then says so, and does not report "no path".

### Q24: A string literal as an attribute value

Status: **decided 2026-12-28 by the project owner**: option B. A string literal given as an attribute value is stored as a `std::string`.

Finding S12 of the table "Round 2" in `PLAN.md`.

- **Found (read, `include/graph/attributes.hpp`):** `SetAttribute("name", "text")` does not compile, because the value type is deduced as an array of characters. A caller writes `std::string("text")`.
- **Options:**
  - **A.** Leave it. The comment says a literal is passed as a `std::string`.
  - **B.** Store a literal as a `std::string`. `GetAttribute<std::string>()` then reads it.
  - **C.** Store a literal as a `const char*`, as `std::any` decays its argument. A pointer to a buffer that goes away is then left in the map.
- **Recommendation (the agent's):** B. It is the type a caller reads back, and it keeps no pointer to memory the map does not own.

