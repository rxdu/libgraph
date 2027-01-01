# ADR 0029: `RemoveUndirectedEdge()` keeps its count

- **Status:** Accepted on 2026-12-30 by the project owner: option A.
- **Proposed:** 2026-12-30, by the agent, from review round 61.
- **Confirms:** the answer to Q12 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), with an effect that its text does not name.

## Decision

`RemoveUndirectedEdge()` of `Graph` and `Tree` returns the number of directed edges it removed, as a `std::size_t`. The [migration guide](../guides/migrating_to_4.md) and the changelog warn of the programs whose meaning changes.

## Context

- **Found (probe):** `ok &= graph.RemoveUndirectedEdge(a, b)` with a `bool ok` compiles with 3.7.0 and with 4.0.0. With both directions removed `ok` stays `true` with 3.7.0 and becomes `false` with 4.0.0, because the count is 2 and its lowest bit is clear. g++ 13.3 gives no warning with `-Wall -Wextra`.
- **Found (probe):** a comparison of the result with `true` changes in the same way.

## Options

- **A (recommended by the agent, and chosen).** Keep the count, and warn in the guide and the changelog. The function follows `std::map::erase`, and a caller can tell one direction from two.
- **B.** Return a `bool` again, `true` when both directions were removed, as 3.7.0 did. `ok &= ...` keeps its meaning. The result is then `false` after one direction was removed, although the graph changed, which is the finding that Q12 answered.

**Why A:** the result says what happened, by the convention of the standard library. A major release is the place for such a change, and the guide names it. Q12 would have flipped for a caller that relies on `true` meaning both directions; the owner kept the count knowing of this one.
