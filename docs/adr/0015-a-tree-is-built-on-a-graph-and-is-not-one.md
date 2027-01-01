# ADR 0015: A Tree is built on a Graph and is not one

- **Status:** Accepted
- **Decided:** 2026-12-27. The project owner decided that 4.0.0 ends `Tree`'s public inheritance from `Graph`. The agent chose the form below, the members a `Tree` offers and the alternatives; the owner confirmed the form on 2027-01-01.
- **Supersedes:** the consequence of [ADR 0006](0006-search-entry-points-take-the-graph-by-reference.md) that a `Tree` is passed to a search as a `Graph` is. The rest of ADR 0006 stands.

## Decision

`Tree` inherits from `Graph` privately. A `Tree` converts to no `Graph` reference or pointer.

A `Tree` offers, by name, the members of `Graph` that read and the members that remove. It offers no member of `Graph` that adds a vertex or an edge; `AddRoot()` and its own `AddEdge()` family add them and check the invariants.

`Tree::AsGraph()` returns the tree as a `const Graph&`. A search takes that: `Dijkstra::Search(tree.AsGraph(), context, start, goal)`.

`Tree::swap(Tree&)` exchanges the roots with the vertices.

## Context

`Tree` derived publicly from `Graph`, whose member functions are not virtual. `static_cast<Graph<...>&>(tree).AddEdge(...)` added any edge, a second parent or a cycle included, and a `Tree` handed to a function that takes `Graph&` could be changed the same way. `a.swap(b)` on two trees resolved to `Graph::swap`, which exchanged the vertices and left each tree with the other's root id. The header said so in a comment; nothing prevented it.

## Why this design

- The compiler now refuses the conversion that bypassed the checks. `TreeInvariantTest.ATreeIsNotAGraphThatCanBeChanged` asserts it at compile time.
- `Tree` needs `Graph`'s protected members: the vertex map, the indexer and the functions that add a vertex or an edge by its id, such as `ObtainVertexById`. (Corrected 2026-12-31: the sentence named `ObtainVertexFromVertexMap`, which `Tree` no longer calls.) Private inheritance gives it those without making them public or adding a `friend`.
- A `const Graph&` has no member function that adds or removes, and every search entry point already takes `const Graph&`. It is not a full guard: `Edge::dst` and `Vertex::vertices_from` are public and reach a mutable vertex, so a caller that writes through them can still break a tree. Question Q2 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) holds that decision.
- Each member of `Graph` that a `Tree` offers is named in one list in `tree.hpp`. A member added to `Graph` later is not offered by a `Tree` until someone adds it to that list and decides whether it keeps a tree a tree.

## Alternatives rejected

- **Hold a `Graph` as a member.** `Tree` would need `Graph` to declare it a `friend`, or `Graph`'s protected members made public, to reach the vertex map. Each offered member would be a forwarding function where a `using` declaration is one line.
- **Make `Graph`'s adding functions virtual and override them in `Tree`.** Every `Graph` would carry a virtual table pointer and every call a virtual dispatch, for the sake of a class most callers do not use. `Graph::swap` and the copy and move operations would still treat a `Tree` as a `Graph`.
- **Keep the public inheritance and document the hazard.** That is what 3.x did.
- **Search overloads that take a `Tree`.** Four classes with about ten entry points each would each gain a form. `AsGraph()` is one function.
- **A conversion operator to `const Graph&`.** The search entry points are templates, and template argument deduction does not apply a user-defined conversion, so `Dijkstra::Search(tree, ...)` would still not compile.

## Consequences

- A caller that passed a `Tree` to a search, or to a function of its own that takes a `Graph`, writes `tree.AsGraph()`. [Migrating to 4.0](../guides/migrating_to_4.md) lists this.
- A caller that changed a `Tree` through a `Graph` reference no longer compiles. There is no replacement: that change bypassed the invariants.
- The members `Tree` re-declared with the body `Graph` has (`ClearAll`, `HasEdge`, `GetEdgeWeight`, `GetEdgeCount`, `GetVertex`) are `using` declarations. `Graph::ClearAll()` is `noexcept`, as `Tree::ClearAll()` was.
- The aliases `Tree::BaseType`, `Tree::TreeType` and `Tree::VertexMapType` are gone. `Tree::GraphType` names the graph type.
- A `vertex_iterator` or a `Vertex*` still reaches the public edge lists of a vertex, on a `Tree` as on a `Graph`. A change made there is not checked. Whether `Vertex` and `Edge` keep public members is a separate question.
- `GraphReferenceOverloadTest.ATreeIsSearchedAsItsGraph` searches a tree through `AsGraph()`. `TreeRootTest.SwapExchangesTheRoots` fails with planted bug `t11`, which removes the exchange of the root.
