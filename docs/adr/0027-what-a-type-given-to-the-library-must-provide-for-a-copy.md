# ADR 0027: What a type given to the library must provide for a copy

- **Status:** Proposed
- **Raised:** 2026-12-29, by the agent, from review rounds 30, 32 and 33. The project owner has not decided it.

## Question (easy to change): which types does release 4 promise to take as a state, a cost, an indexer, a comparator and a queue element?

No record states it. The review rounds have applied one rule in its place: a program that compiled and worked with 3.7.0 compiles and works with 4.0.0, unless the migration guide lists it. Under that rule three rounds each found functions that no longer compiled for a kind of type that few programs have:

- round 30, a cost that can be copied and has a deleted move constructor, in `AStar`;
- round 32, the same cost in three functions that add an edge;
- round 33, a cost whose copy constructor takes a reference that is not const or is `explicit`, and a comparator whose move assignment is deleted: in the same three functions, in an explicit instantiation of `SearchContext`, and in the copy assignment of `DynamicPriorityQueue`.

Each was fixed, so no decision is needed for what the code does today. The question is what the library promises from here on, and what a later review counts as a defect.

- **Options:**
  - **A. The standard's requirements.** A state, a cost, an indexer, a comparator and a queue element meet the C++ standard's *CopyConstructible* and *CopyAssignable* requirements, and whatever else the function called states. A type outside them is not promised to compile, in this release or a later one. The docs say so in `docs/design/architecture.md`. The kinds the tests hold today stay tested and are named as working: a cost that can be copied and has a deleted move constructor, from C++17.
  - **B. No stated requirement.** The rule of the review rounds stays the only one. Every kind of type that compiled with 3.7.0 is kept compiling, whatever the kind, and each one a review finds is a defect to fix.
  - **C. A list of the library's own.** The docs name each kind of type the library takes beyond the standard's requirements, and a test holds each.
- **Recommendation (the agent's): A.** The standard's named requirements are what a C++ library is expected to state, and the containers the library is built on already ask for them: `std::vector`, `std::list` and `std::unordered_map` hold the states, the costs and the queue elements. Option B has no end: the type matrix of round 33 crossed 360 calls with 17 kinds of type, and a reviewer can always add an eighteenth. Option C promises more than any program is known to need and costs a test for each kind.

## Context

- Found: the type matrix of review round 33 compiled 6,120 cells, each a public call with one kind of type in one role. The cells that compiled with 3.7.0 and not with the branch were 276. Of these, 260 are the over-aligned kind before C++17, which [ADR 0024](0024-a-type-aligned-beyond-max-align-is-refused-before-cxx17.md) refuses and the migration guide lists. The other 16 were fixed in that round; `PLAN.md`, "Round 33", lists them.
- A type with a deleted move constructor does not meet *CopyConstructible*, which includes *MoveConstructible*. Neither does a type whose copy constructor is `explicit` or takes a reference that is not const.
- Inferred, not measured: no program outside the review probes is known to use such a type with the library.

## Consequences

- Under A, `docs/design/architecture.md` gains the requirement, and the sentence it has on a cost with a deleted move constructor stays. A later review reports a type outside the requirements only where a test holds it.
- Under B and C nothing changes in the code. Under C the docs and the tests grow by one entry for each kind.
- The choice is easy to change: A can be widened later without breaking a program, and B or C can be narrowed to A only in a major release.
