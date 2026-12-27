# Decisions pending for 4.0.0

Status: **open**. Fourteen questions wait for the project owner. Nothing below is implemented.

Each question came from the review of the public headers for 4.0.0. Each changes what a caller's program does or whether it compiles, so the agent that prepares the release does not decide it. `PLAN.md` at the root of the branch `release/4.0.0` has the finding behind each question under the number given as "Finding".

"Hard to reverse" here means: once 4.0.0 is released, taking the other option needs another major version.

Checked: every "Found" line below is the output of one probe program, built from this branch with g++ 13.3 at `-O1 -DNDEBUG` and run on 2026-12-28, unless the line names another source.

## Questions that are hard to reverse

### Q1 (hard to reverse): A cost that Dijkstra and A* cannot handle

Finding R3 and R4. Dijkstra and A* need edge costs that are not negative and not NaN. Today nothing checks that in a release build.

- **Found:** With edges 0→1 of cost 1, 0→2 of cost 2 and 2→1 of cost −5, `Dijkstra::Search(0, 1)` returns the path 0, 1. The cheapest path is 0, 2, 1. No error is reported.
- **Found:** With a NaN cost on the only edge to the goal, the search returns an empty path, as if no path existed.
- **Found:** A debug build asserts on a negative or NaN cost, but only for an edge the search relaxes (`include/graph/impl/debug_checks.hpp`).
- **Inferred:** Boost Graph's Dijkstra throws `negative_edge` when it examines an edge of negative cost. This is the agent's recollection of `boost/graph/dijkstra_shortest_paths.hpp`; Boost is not installed on the machine that ran the probes, and the claim was not checked.
- **Inferred:** with a signed integer cost, `g + cost` can overflow, which is undefined behaviour. The reviewer reported it under UBSan; this round did not rerun that probe.
- **Options:**
  - **A.** The search throws `InvalidArgumentError` when it relaxes an edge whose cost is negative or NaN. It adds one comparison for each relaxed edge. An edge the search never relaxes is not checked.
  - **B.** `Graph::AddEdge` refuses such a cost. A graph then cannot hold a negative cost at all, which BFS, DFS and a caller's own algorithm have no reason to forbid.
  - **C.** Keep the release build as it is and state the precondition in the comments. `Graph::ValidateEdgeWeight()` stays as the caller's check.
- **Recommendation (the agent's):** A, for arithmetic cost types, and with it an addition that saturates: a sum that would pass the largest value of the cost type counts as unreachable. The deciding reason is that a planner on a robot must not return a wrong path as a good one, and a check at the edge is the convention the agent recalls from Boost Graph, not yet checked.
- **Flips if:** `tests/benchmark/search_bench.cpp` shows the check costs more than the owner accepts for a search; then C, with the check offered as a separate function.
- **Trace:** A map builder writes a cost of `distance − bonus`, and one bonus is larger than its distance. Name what the planner should do when the search reaches that edge: throw, or return a path.

### Q2 (hard to reverse): What a const graph lets a caller change

Finding R12, R13 and R14. `Vertex::state`, `edges_to`, `vertices_from` and `Edge::src`, `dst`, `cost` are public. A const `Graph` also hands out mutable access.

- **Found:** Through a `const Graph&`, `GetAllEdges()` returns iterators that assign to `cost`, and `FindVertex(0)->edges_to.front().dst->state` can be assigned. The probe changed a cost to 42 and a state's id to 77 through a const reference.
- **Found:** A search takes a `const Graph*` and several threads may search one graph (`docs/design/thread-safety.md`). That rests on nobody writing through such access.
- **Options:**
  - **A.** Keep the public members. Make the functions const-correct: a const `Graph` returns `const_edge_iterator` from `GetAllEdges()`, and `Tree::GetRootVertex() const` returns a const iterator. `Edge::dst` stays a mutable pointer, and the comment of `Edge` says a caller must not change the graph through it. Code that changes a cost through a const graph stops compiling.
  - **B.** Make the members private and add accessors: `vertex.State()`, `edge.Cost()`, `edge.Destination()`. Only `Graph` and `Tree` can then break an invariant. Every program that reads `edge.cost` or `vertex->state` must change.
  - **C.** Keep everything and document it. `Graph::ValidateStructure()` reports the damage after the fact.
- **Recommendation (the agent's):** A. It closes the access that a reader of a const graph gets by accident, and it keeps the member access that every example and every user program uses. B is the complete answer and costs every caller an edit.
- **Flips if:** the owner wants the invariants of `Graph` and `Tree` to hold against any caller code; then B.
- **Trace:** A planner thread searches a graph while a second thread, which holds only a `const Graph&`, updates an edge cost in place. Name whether the library should make that second thread's code fail to compile.

### Q3 (hard to reverse): A state that is an integer, with an indexer that is not the identity

Finding R2b and R27. For an integer `State`, every by-state function is disabled and the argument is taken as a vertex id. That is right only when the indexer returns the state itself.

- **Found (probe on the commit `f218091`, 2026-12-27):** `Graph<int, double, Idx>` with `Idx(s) = 1000 + s`: after `AddVertex(7)`, `HasVertex(7)` is false.
- **Found:** No constructor of `Graph` takes an indexer object, so an indexer cannot carry state.
- **Options:**
  - **A.** `Graph` refuses the combination: adding a vertex throws `InvalidArgumentError` when the state is an integer and the indexer does not return it. One comparison for each new vertex.
  - **B.** Rename the by-id functions (`FindVertexById`, `HasVertexById`, and so on), so that a by-state call always means the state. Every caller of a by-id function must change.
  - **C.** Keep it and state the rule in the comment of `Graph`.
- **Recommendation (the agent's):** A. The combination gives wrong answers today, so refusing it breaks no program that works. B is the cleaner interface and the largest break in this list.
- **Flips if:** the owner knows a user who needs an integer state with another indexer; then B.
- **Trace:** A grid cell is stored as `int cell` and its indexer returns `cell + offset`. Name what `graph.HasVertex(cell)` should answer.

### Q4 (hard to reverse): What a query returns for something that is not there

Finding R10, R18, R19 and R20. Four functions answer a question about a missing thing with a value that is also a valid answer.

- **Found:** `GetEdgeWeight()` returns 0 for an edge of cost 0, for a missing edge and for a missing vertex.
- **Found:** `DynamicPriorityQueue::Pop()` on an empty queue returns a default-constructed element.
- **Found:** `SearchContext::ReconstructPath()` for a vertex the context holds nothing for throws `ElementNotFoundError` on a new context, and returns an empty path on a context that an earlier search has used.
- **Found:** `Dijkstra::Search`, `Dijkstra::SearchMultiGoal` and `BFS::Search` return an empty result for a null graph pointer. `SearchAlgorithm::Search` throws `InvalidArgumentError` for one (`include/graph/search/search_algorithm.hpp`).
- **Options:**
  - **A.** Each reports the missing thing as an error. `GetEdgeWeight()` throws `ElementNotFoundError`; `HasEdge()` is the test. `Pop()` and `Peek()` on an empty queue throw. Every entry point that takes a graph pointer throws `InvalidArgumentError` for a null one. `ReconstructPath()` returns an empty path whenever the goal was not reached, whatever the context held before.
  - **B.** Keep the values and state each in its comment.
  - **C.** A only for `GetEdgeWeight()` and `ReconstructPath()`; a null graph and an empty queue stay as they are.
- **Recommendation (the agent's):** A. On a robot, "no path" and "the planner was called wrongly" lead to different actions, and a cost of 0 for a missing edge is a wrong number that looks right.
- **Flips if:** the benchmark shows that the test in `Pop()` slows a search; then `Pop()` keeps a stated precondition and a debug assertion.
- **Trace:** A caller asks `GetEdgeWeight(a, b)` for two vertices that an obstacle update has just disconnected. Name what it should get.

### Q5 (hard to reverse): A limit of zero

Finding R24. In `SearchLimits`, zero means "no limit".

- **Found:** With `max_expansions = 0` and `timeout_ms = 0`, a BFS over a chain of 101 vertices expanded all 101 and reported `limit_reached` false.
- **Options:**
  - **A.** Zero means zero: a search with a limit of zero expansions stops before it expands anything. "No limit" is a named value, and a default-constructed `SearchLimits` holds it, so a caller that sets nothing sees no change.
  - **B.** Keep zero as "no limit", stated in the comment.
- **Recommendation (the agent's):** A. A caller that passes "the time I have left" gets an unbounded search at the moment the budget runs out, which is the opposite of what a limit is for.
- **Flips if:** existing callers write `0` on purpose to mean "no limit" and the owner will not change them.
- **Trace:** A control loop gives the planner `deadline − now` milliseconds, and the value reaches 0. Name what the search should do.

### Q6 (hard to reverse): What the `...WithResult` functions and `RemoveUndirectedEdge` return

Finding R11.

- **Found (read, `include/graph/graph.hpp` and `impl/graph_impl.hpp`):** `AddEdgeWithResult()` is documented as "false if it already exists" and returns `true` for an edge that existed, after assigning the new cost. `AddUndirectedEdgeWithResult()` does the same.
- **Found (read):** `AddEdge()` creates missing vertices. `AddEdgeWithResult()` returns `false` when a vertex is missing and creates nothing.
- **Found (read):** `RemoveUndirectedEdge(a, b)` removes the one direction a graph holds and returns `false`.
- **Options:**
  - **A.** The code follows the comments and `std::map::insert`: `AddEdgeWithResult()` creates missing vertices as `AddEdge()` does, returns `true` for a new edge and `false` for one that existed, and leaves the existing cost alone. `RemoveUndirectedEdge()` returns `true` if it removed anything.
  - **B.** The comments follow the code.
  - **C.** Remove the `...WithResult` family; `HasEdge()` before `AddEdge()` answers the same question.
- **Recommendation (the agent's):** A. The owner's rule is that a public function means what convention says, and the comments already promise the convention.
- **Flips if:** a caller depends on `AddEdgeWithResult()` refusing to create vertices.
- **Trace:** A caller writes `if (!graph.AddEdgeWithResult(a, b, c)) log("duplicate edge")`, and `a` is not in the graph yet. Name what should happen.

### Q7 (hard to reverse): Public names that nothing uses

Finding R26.

- **Found (read and `grep` of `include/`):** `Graph::GetEdgeCountStd()` returns `GetEdgeCount()`. Nothing throws `SearchError`, `MemoryError` or `UnsupportedOperationError`. `Edge::GraphType` is used nowhere. No library code calls the context-level attribute functions of `SearchContext`, such as `IncrementContextCounter()`. `Vertex::PrintVertex()`, `Edge::PrintEdge()` and `DynamicPriorityQueue::PrintQueue()` write to `std::cout`. Each `Vertex` holds its own copy of the `StateIndexer`.
- **Options:**
  - **A.** Remove `GetEdgeCountStd()`, the three exception classes, `Edge::GraphType` and the three print functions (`PrintVertex`, `PrintEdge`, `PrintQueue`). Keep the context-level attributes, which a caller's own algorithm may use. Leave the per-vertex indexer to Q3.
  - **B.** Remove all of them, the context-level attributes included.
  - **C.** Keep all of them.
- **Recommendation (the agent's):** A. A major version is the one time these can go, and a library that a robot links should not write to standard output.
- **Flips if:** a user program calls one of them; that name stays.
- **Trace:** none. This is a list of names; the owner strikes any to keep.

### Q8 (hard to reverse): The cost type a caller must name to read a cost

Finding R9. `GetGCost()`, `GetHCost()` and `GetFCost()` of `SearchVertexInfo` take the cost type as a template argument that defaults to `double`.

- **Found:** After a Dijkstra search on a `SearchContext<S, int>`, `info.GetGCost()` prints 1.79769e+308 and `info.GetGCost<int>()` prints 3.
- **Options:**
  - **A.** Remove the default. `GetGCost()` without a type stops compiling; the caller writes `GetGCost<int>()`.
  - **B.** Keep the default and state it.
- **Recommendation (the agent's):** A. A compile error replaces a wrong number.
- **Flips if:** the owner prefers that existing `double` callers need no edit.
- **Trace:** none needed; the "Found" line is the scenario.

## Questions that are easy to change

Each of these adds something or changes one result, and can be revisited in a 4.x release.

### Q9 (easy to change): A vertex whose id is −1

Finding R28. A `SearchContext` keeps −1 for "no parent" and "no start".

- **Found (probe, 2026-12-27):** With edges 0→−1, −1→1 and 0→1, `Dijkstra::Search(0, 1)`, `DFS::Search(0, 1)` and `BFS::Search(0, −1)` each return an empty path.
- **Options:**
  - **A.** The context keeps "no parent" and "no start" as flags beside the id, so any id is a vertex. `GetParent()` still returns −1 for "none", and a new `HasParent()` tells the two apart.
  - **B.** `Graph` refuses the id −1 with `InvalidArgumentError`.
- **Recommendation (the agent's):** A. An indexer that hashes a state can return any value, and a graph should not refuse one.

### Q10 (easy to change): The heuristic of `AStar::SearchMultiGoal`

Finding R6.

- **Found:** `AStar::SearchMultiGoal` called its heuristic 0 times and found the goal; it runs as `Dijkstra::SearchMultiGoal` does. Its comment now says so.
- **Options:**
  - **A.** Call it: the estimate of a vertex is the smallest of `heuristic(v, goal)` over the goals. That is admissible when the heuristic is admissible for each goal. It costs one heuristic call for each goal at each vertex.
  - **B.** Remove the parameter.
  - **C.** Keep it unused and documented.
- **Recommendation (the agent's):** A. A function named for A* should run A*.

### Q11 (easy to change): Entry points that Dijkstra and A* lack

Finding R25. `BFS` and `DFS` have `SearchWithResult` and `SearchWithLimits`. `Dijkstra` and `AStar` have neither, although `SearchAlgorithm` implements both. `AStar::Search` takes a comparator and `Dijkstra::Search` does not.

- **Options:** **A.** Add the two entry points to both classes, and the comparator to `Dijkstra::Search`. **B.** Leave them.
- **Recommendation (the agent's):** A. A caller that wants the cost of a Dijkstra path, or a deadline on it, has no public way to ask today.

### Q12 (easy to change): A tree that has lost its root

Finding R21. `Tree::AddRoot()` returns `vertex_end()` unless the tree is empty (`include/graph/impl/tree_impl.hpp`). After the root is removed, the tree holds detached branches and can get no root.

- **Options:** **A.** `AddRoot()` works whenever the tree has no root. **B.** Removing the root removes the whole tree. **C.** Leave it and state it.
- **Recommendation (the agent's):** A.

### Q13 (easy to change): Iterator conventions

Finding R14.

- **Found (reviewer's probe, not rerun this round):** `vertex_iterator::operator*` is not `const`; `g.vertex_begin() == cg.vertex_end()` does not compile; `const_vertex_iterator::value_type` is `const Vertex`.
- **Options:** **A.** Make the three follow the standard's iterator requirements. **B.** Leave them.
- **Recommendation (the agent's):** A, after the agent reruns the probe.

### Q14 (easy to change): A search that allocates nothing

A search on a reused context still allocates for the growth of its open list and for the path it returns; [ADR 0012](../adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) has the counts.

- **Options:** **A.** Add an entry point that writes the path into a vector the caller passes, and keeps the open list's arrays in the context. **B.** Leave it for a 4.x release.
- **Recommendation (the agent's):** B. It is an addition, it needs a design of its own, and nothing in 4.0.0 blocks it.
