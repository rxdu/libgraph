# ADR 0006: Search entry points take the graph by reference

- **Status:** Accepted. [ADR 0015](0015-a-tree-is-built-on-a-graph-and-is-not-one.md) supersedes the consequence that a `Tree` is passed the same way. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) supersedes the sentence that the `std::shared_ptr` forms stay. [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) supersedes the sentence that the pointer form returns an empty result for a null graph (Q7): it throws.
- **Decided:** 2026-12-25, by the project owner, on the agent's recommendation.

## Decision

Every static entry point of `Dijkstra`, `AStar`, `BFS` and `DFS` has an overload that takes the graph as `const Graph<State, Transition, StateIndexer>&`. Each overload forwards to the form that takes a pointer. The pointer and `std::shared_ptr` forms stay.

The documentation calls the entry points with the reference form.

## Context

Through v3.3.0 the entry points took the graph as a pointer or a `std::shared_ptr`. The documentation called them with a graph object, as in `Dijkstra::Search(graph, start, goal)`, in 47 places counted on 2026-12-25. None of those calls compiled, and the first example of the README was one of them.

## Why this design

- The people who wrote the documentation reached for the reference form 47 times. A new reader will reach for it too.
- A reference cannot be null. The pointer form returns an empty result for a null graph, which a caller can mistake for "no path".
- An overload is one forwarding line. There is no second implementation to keep correct.
- A `Tree` is passed the same way, because it derives from `Graph`.

## Alternatives rejected

- **Change each call in the documentation to `&graph`.** It needs no library change, but the form that readers try first would still fail to compile.
- **Replace the pointer forms with the reference forms.** One calling form is simpler, but removing the pointer forms breaks every existing caller. It can be reconsidered for a major release.
- **Take the graph through a template parameter of any type.** One overload could accept a pointer, a smart pointer or a reference, but a wrong argument would fail deep inside the search with an error that does not name the mistake.

## Consequences

- Each entry point has two or three forms. `docs/design/api.md` lists which.
- A caller must keep the graph alive for the duration of the call, as with the pointer form. A context filled by `SearchAll` or `TraverseAll` is read against the same graph afterwards.

## Verification

`tests/unit_test/graph_reference_overload_test.cpp` calls every reference form on a directed graph whose answers differ when the start and the goal are exchanged or the comparator is dropped. Without the overloads the file gave 36 "no matching function" errors. Planted bugs `e1` to `e6` exchange or drop an argument in six of the overloads, and each is killed. `tests/docs/check_doc_snippets.py` compiles the documentation's complete examples, which use the reference form, as C++11.
