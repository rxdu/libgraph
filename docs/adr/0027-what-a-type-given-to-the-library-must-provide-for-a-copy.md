# ADR 0027: What a type given to the library must provide for a copy

- **Status:** Accepted
- **Decided:** 2026-12-29, by the project owner, on the agent's recommendation. Review rounds 30, 32 and 33 raised the question.

## Decision

A state, a cost, an indexer, a comparator and a queue element meet the C++ standard's *CopyConstructible* and *CopyAssignable* requirements, and whatever else the function called states. `docs/design/architecture.md` states the requirement.

1. A type outside these requirements is not promised to compile, in this release or a later one.
2. One kind outside them is named as working, because a test holds it: a cost that can be copied and has a deleted move constructor, from C++17.
3. A review reports a type outside the requirements as a defect only where a test or a doc promises it.

## Context

No record said which types the library promises to take. The review rounds applied one rule in its place: a program that compiled and worked with 3.7.0 compiles and works with 4.0.0, unless the migration guide lists it. Under that rule three rounds each found functions that no longer compiled for a kind of type that few programs have:

- round 30, a cost that can be copied and has a deleted move constructor, in `AStar`;
- round 32, the same cost in three functions that add an edge;
- round 33, a cost whose copy constructor takes a reference that is not const or is `explicit`, and a comparator whose move assignment is deleted: in the same three functions, in an explicit instantiation of `SearchContext`, and in the copy assignment of `DynamicPriorityQueue`.

Each was fixed in its round. Round 34 took one fix back: the one for an explicit instantiation of `SearchContext` had merged the getters of a cost into templates with a default type, against [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), Q11. Under this decision that instantiation is not promised for such a cost.

- Found: the type matrix of review round 33 compiled 6,120 cells, each a public call with one kind of type in one role. The cells that compiled with 3.7.0 and not with the branch were 276. Of these, 260 are the over-aligned kind before C++17, which [ADR 0024](0024-a-type-aligned-beyond-max-align-is-refused-before-cxx17.md) refuses and the migration guide lists. The other 16 were fixed in that round.
- A type with a deleted move constructor does not meet *CopyConstructible*, which includes *MoveConstructible*. Neither does a type whose copy constructor is `explicit` or takes a reference that is not const.
- The standard states what its containers ask of an element in the same terms, one operation at a time: a copy of a `std::vector` or a `std::list`, which hold the queue elements and the edges, asks for an element that can be copied into it. A reader who knows the standard library knows the terms.
- Inferred, not measured: no program outside the review probes is known to use a type outside the requirements with the library.

## Alternatives rejected

- **No stated requirement.** The rule of the review rounds would stay the only one: every kind of type that compiled with 3.7.0 is kept compiling, and each one a review finds is a defect to fix. It has no end: the matrix crossed 360 calls with 17 kinds of type, and a reviewer can always add an eighteenth.
- **A list of the library's own.** The docs would name each kind of type the library takes beyond the standard's requirements, and a test would hold each. It promises more than any program is known to need, and costs a test for each kind.

## Consequences

- The fixes of rounds 30, 32 and 33 stay, with their tests, but for the getters named above. A type outside the requirements that compiles today is likely to go on compiling; the library does not promise it.
- A queue whose indexer has a copy constructor that takes a reference that is not const cannot be copy assigned, which 3.7.0 allowed. Review round 34 found it, and under this decision it stays.
- The decision is easy to change: the requirement can be widened later without breaking a program. Narrowing a wider promise would need a major release.

## Verification

- `tests/unit_test/graph_mod_test.cpp`, `CostThatIsCopiedOnlyTest`, and `tests/unit_test/astar_heuristic_value_test.cpp`, `ACostWithADeletedMoveConstructorIsEstimated`, hold the kind named in point 2.
- The requirement itself is a statement of the docs. No test refuses a type outside it.
