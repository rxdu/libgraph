# ADR 0030: Real-time use is a recipe, and the searches stay as they are

- **Status:** Accepted on 2027-01-01 by the project owner: option A.
- **Proposed:** 2027-01-01, by the agent, from the study [Real-time use of a search](../design/real_time.md).

## Decision

The library gets a guide, [Real-Time Planning](../guides/real_time_planning.md), that says how a program plans under a deadline with release 4.0.0. The searches and the public interface do not change.

## Context

- A program that plans in a thread of its own can keep the time past a timeout short with the public interface of 4.0.0. The study has the measurements.
- A search cannot run where it must never be late. It allocates, its look-ups have no bound that holds for every graph, and part of each call is outside the timeout.

## Options

- **A (recommended by the agent, and chosen).** Document the recipe. It costs nothing in the library. A call still makes some small allocations, and its look-ups stay without a bound.
- **B.** Repair the four present searches: the context keeps the open list, the caller gives the memory of the path, and the reset counts against the timeout. A call then allocates nothing. The work touches code that has just been released, and the look-ups stay without a bound. So B does not reach what C does.
- **C.** Add a search of its own for real-time use, on a read-only flat copy of a graph with a workspace made before the first search. It allocates nothing, and each look-up is an array index. It adds public types to keep, and the copy has to be made again when vertices or edges are added.

**Why A:** it serves a planning thread today. C only adds to the interface, so a later 4.x release can have it, and A takes nothing away from it.

**Flips if:** a search has to run where it must never be late, or a planning thread needs more speed than the present searches give. Then C.

## Consequences

- The program carries the four steps itself. Nothing in the library reports a step that was left out.
- Q40, Q41 and Q42 of the study stay open. Their answers are needed before work on C starts.
