# ADR 0008: A vertex's search fields are stored in place

- **Status:** Accepted. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) supersedes the sentence that the field-like members still work. [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) supersedes the consequence that a cost set with a type other than `Transition` is kept as an attribute (Q11): the value is converted to `Transition` and stored in the field. [ADR 0012](0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) supersedes the count of allocations on a reused context.
- **Decided:** 2026-12-25. The project owner approved plain members for the search fields, with the attribute map kept for a caller's own data, after seeing that reading a field by its name would otherwise break. The agent decided the rule for names under "Decision" and the alternatives below.

## Decision

`SearchContext::SearchVertexInfo` keeps the six fields every search writes as members: checked, in open list, parent, and the g, h and f cost. The costs have the context's `Transition` type. A mask records which fields hold a value; a field without one is unset and reads as `false`, `-1` or `CostTraits<T>::infinity()`.

The attribute map holds only what a caller sets under a name of its own. It is not created until then.

The six fields stay reachable through the attribute functions under the names `is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost` and `f_cost`:

- A set field is listed by `GetAttributeKeys()`, found by `HasAttribute()` and read by `GetAttribute<T>()` when `T` is the field's type.
- `SetAttribute()` with the field's type writes the field. `RemoveAttribute()` unsets it.
- A value of another type set under one of the names is kept in the map, and the field becomes unset. Setting the field afterwards removes that value. A name therefore has one value at a time.

The search loops call the `Get` and `Set` functions. The field-like members (`info.g_cost`, `info.is_checked`, ...) still work and go through the attribute functions.

## Context

Through v3.3.0 the six fields were entries of an `AttributeMap`, a `std::unordered_map<std::string, std::unique_ptr<AttributeBase>>` that each vertex's info allocated on first use. Every read built a `std::string`, hashed it and cast the entry to its type. Every write allocated a new holder for the value.

After the open list was made faster, it took 1.5 ms of a 27 ms search ([Priority Queue](../design/priority_queue.md#cost-in-a-search)), and a whole-graph search was slower on a reused context than on a new one. Both pointed at the per-vertex storage.

## Measurements

Taken on 2026-12-25 with `tests/benchmark/search_bench.cpp`, built with g++ 13.3 at `-O2`, on one idle x86-64 Linux machine (Intel Core Ultra 5 235HX). One search runs corner to corner on a 150 by 150 4-connected grid with random edge costs, 22,500 vertices. Each time is the median of 31 searches. "Before" is the commit this change was made on.

| Search | Time before | Time after | Allocations before | Allocations after | Bytes allocated before | Bytes allocated after |
|---|---|---|---|---|---|---|
| Dijkstra, new context | 21.5 ms | 4.4 ms | 408,757 | 49,405 | 18.7 MB | 5.6 MB |
| Dijkstra, reused context | 25.4 ms | 3.8 ms | 341,245 | 26,893 | 11.1 MB | 0.7 MB |
| A*, new context | 21.6 ms | 5.0 ms | 413,022 | 50,119 | 18.8 MB | 5.6 MB |
| BFS, new context | 8.7 ms | 1.7 ms | 202,877 | 22,877 | 12.6 MB | 5.1 MB |

The allocation figures do not vary between runs. The times before the change varied between runs of the program: an earlier run gave 31 ms for Dijkstra with a new context. The times after it stayed within 0.5 ms.

On a 300 by 300 grid, Dijkstra with a new context went from 138 ms to 27 ms.

A prototype was measured before the design was written: it gave 4.9 ms for Dijkstra with a new context and returned a path of the same length.

## Why this design

- A read or a write of a field touches memory the search already has. It allocates nothing and looks nothing up. (Corrected 2027-01-01: a write removes a value of another type that the caller has stored under the name of the field, which it looks up; and a cost type adds what it allocates itself.)
- The costs keep the context's `Transition` type, so a cost type that is not arithmetic works as before.
- Name access is kept, so a caller that reads `"g_cost"` through `GetVertexAttribute` keeps working. No document described that access, but it was observable, and this is a minor release.
- A reused context is now the faster one, which is what a context is reused for.

## Alternatives rejected

- **Keep the map and make its keys cheaper**, for example with an enum key. A write still allocates a holder and a read still hashes.
- **Drop name access to the six fields.** The code is shorter by the name functions, but a caller that reads a field by name gets an exception in a minor release.
- **Store the costs as `double`.** It breaks every cost type that is not a `double`.
- **Remove the field-like members.** They take 96 of the 144 bytes of a `SearchVertexInfo`. Removing them breaks `info.g_cost = x`, so it waits for a major release; `TODO.md` holds it.

## Consequences

- `Transition` must be default-constructible and copy-assignable for a `SearchContext` to be instantiated. Every search already needed `Transition{}`.
- `sizeof(SearchVertexInfo)` goes from 104 to 144 bytes with `double` costs on x86-64 with g++ 13.3. The separately allocated map with its entries is gone, which is the drop in bytes allocated above.
- The move operations of `SearchVertexInfo` are no longer `noexcept`, because they copy the costs. A moved-from info has every field unset, as before.
- `SetGCost`, `SetHCost` and `SetFCost` with a type other than `Transition`, such as an `int` literal in a context of `double`, keep the value as an attribute of that type, and the field reads as unset. That was so before.
- A search on a reused context still allocates 26,893 times for 22,500 vertices. `TODO.md` holds the finding.

## Verification

`tests/unit_test/search_vertex_info_test.cpp` had 14 tests at this decision. Three failed before the change: writing the six fields, and each of the four searches, must leave `attributes` null. Ten pin the behaviour of the fields by name and passed before and after. One covers a caller that resets the public `attributes` member. The search reference tests compare every search with an independent reference and pass unchanged. Planted bugs `i1` to `i9` are killed, and `s3`, `c3` and `k1` were moved to the new code and are killed.
