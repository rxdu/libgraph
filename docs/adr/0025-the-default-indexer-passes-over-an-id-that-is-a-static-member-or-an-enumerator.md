# ADR 0025: The default indexer passes over an `id` that is a static member or an enumerator

- **Status:** Accepted
- **Decided:** 2026-12-29, by the agent, as the fix of a defect review round 22 found. The project owner confirmed it on 2026-12-29.

## Decision

`DefaultIndexer` reads `id` or `id_` only where the name is a data member of each object. A static data member or an enumerator of that name is passed over, as a function or a type of that name is.

1. Beside a member of each object, the other member is read: a state with a static `id` and a member `id_` is indexed by `id_`.
2. A state whose only `id` or `id_` is a static member or an enumerator does not compile with `DefaultIndexer`. Such a state gets an id of its own, or the graph gets an indexer of the caller's.

## Context

A vertex id tells one state from another. A static member or an enumerator has one value for every object of the type, so it cannot.

- In 3.7.0 a state whose only `id` was a static member or an enumerator compiled, and every state was the same vertex. The graph held one vertex and reported nothing.
- 3.7.0 did not compile a state with a static `id` beside a member `id_`. The rule of this release, "`id` before `id_`", made it compile and read the static member: the probe of review round 22 printed "vertices 1, first id 5".

## Alternatives rejected

- **Read a static member or an enumerator as the id, as 3.7.0 did.** Every state is one vertex. No program can want that from a graph, and the library gave no message.
- **Pass such a name over only beside another member, and read it where it is the only one.** One rule would then read the same declaration in two ways, and the case with the silent wrong result would stay.
- **Refuse every state that has a static `id`.** A state with a member `id_` and a constant named `id` is a correct program, and it has one reading.

## Consequences

- A program whose state has only a static `id` or `id_`, or only an enumerator of that name, no longer compiles with the default indexer. It held one vertex before. `docs/guides/migrating_to_4.md` and `CHANGELOG.md` list the change.
- The decision is easy to reverse: reading such a name again refuses no program.

## Verification

- `tests/compile_fail/cases.cpp`, cases 17 to 20: a state whose only `id` or `id_` is a static member or an enumerator does not compile.
- `tests/unit_test/state_indexer_test.cpp`: a static member or an enumerator beside a member of each object is passed over and the member is read.
- A corpus of 5,313 programs, each a shape of state with a shape of call, built against 3.7.0 and against this branch on 2026-12-29. Of the cases that gave an id at 3.7.0, 105 no longer compile and 2,576 give the same id. 104 of the 105 are a state whose only `id` is a static member or an enumerator. The other is a state with `GetId()` and a static `id`, indexed through a pointer to a `volatile` object: `GetId()` cannot be called there, and 3.7.0 returned the static member, 20 where `GetId()` gives 100. This line said 104 until review round 29 counted again.
