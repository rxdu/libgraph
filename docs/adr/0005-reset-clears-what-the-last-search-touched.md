# ADR 0005: Reset clears what the last search touched

- **Status:** Accepted
- **Decided:** 2026-12-25, by the agent, under the project owner's instruction to fix the open findings. The owner had been told that both candidate designs carry the limitation under "Consequences".

## Decision

`SearchContext` keeps a list of the entries it has handed out through the non-const `GetSearchInfo()` since the last `Reset()`. `Reset()` clears those entries and no others.

Each map entry carries a mark that says whether the list holds it, so an entry is listed once however often it is requested.

## Context

Through v3.3.0, `Reset()` visited every entry of the context's map. The map keeps an entry for every vertex the context has ever met, so that a reused context allocates no map nodes. A context that once searched a large graph therefore paid for that graph at the start of every later search.

Measured on 2026-12-25 with g++ 13.3 at `-O2`, on a 150 by 150 grid, as the median of 301 Dijkstra searches that each expand 145 vertices:

| Context | v3.3.0 | After the change |
|---|---|---|
| New for each search | 0.08 ms | 0.08 ms |
| Reused, after one search of all 22,500 vertices | 0.43 ms | 0.08 ms |

A search of all 22,500 vertices took 18 ms with a new context and 22 ms with a reused one before the change, and 17 ms and 21 ms after it.

## Why this design

- Every write to an entry goes through a reference that the non-const `GetSearchInfo()` returned. Listing the entry at that point lists every entry that can hold a value.
- After `Reset()` every entry really is clear. A reader of the context, including the const `GetSearchInfo()` and `ReconstructPath()`, needs no extra check.
- The mark lives beside the entry in the map, not inside `SearchVertexInfo`. Copying or assigning a `SearchVertexInfo` cannot change it.

## Alternatives rejected

- **A generation number.** Each entry would record the number of the search that last wrote it, and `Reset()` would only add one to the context's number. `Reset()` becomes constant-time, but an entry from an earlier search keeps its old values until someone asks for it. Every read path, including the const ones and the loop in `ReconstructPath()`, would have to compare numbers, and a missed comparison returns another search's data without any error.
- **`Clear()` in place of `Reset()`.** Removing the entries frees their map nodes, and the next search allocates them again. Avoiding that allocation is the reason a context is reused.
- **A mark inside `SearchVertexInfo`.** The struct is public and has its own copy and move operations, so an assignment to an entry could carry another entry's mark with it.

## Consequences

- **A reference from `GetSearchInfo()` is for use until the next `Reset()` or `Clear()`.** A value written through such a reference after a `Reset()` is not listed, and later `Reset()` calls do not clear it. Through v3.3.0 it was cleared. The library's own searches request an entry each time they need it. The generation design has the same limitation.
- `SearchContext` has explicit move operations, and a moved-from context is empty. The list holds pointers into the map, and the standard leaves a moved-from map unspecified.
- `Reserve(n)` also reserves the list, so a search that stays within `n` vertices allocates nothing for it.

## Verification

- `ResetClearsWhatEachRoundWrote`, `ResetWithoutAWriteInBetweenIsHarmless`, `ResetAfterClearTouchesNoRemovedEntry` and `MovedContextResetsItsEntries` in `tests/unit_test/search_context_comprehensive_test.cpp`.
- The reference tests run every search on one reused context per graph.
- Planted bugs `c2`, `c4` and `c5` in `tests/mutation/mutation_check.py` remove the clearing, the listing, and the unmarking. The suite notices each.
