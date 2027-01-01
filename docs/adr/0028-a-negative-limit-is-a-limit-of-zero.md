# ADR 0028: A negative limit is a limit of zero

- **Status:** Accepted on 2026-12-30 by the project owner: option A.
- **Proposed:** 2026-12-30, by the agent, from review round 50.
- **Extends:** the answer to Q5 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), which stays: zero is a limit, and `kNoLimit` means "no limit".

## Decision

`SearchLimits::Timeout()` and `SearchLimits::MaxExpansions()` have a form for a signed integer type, as `std::is_integral` and `std::is_signed` tell it, beside the one for a `size_t`. A negative number of such a type is a limit of 0, so the search expands its start and stops. A number that is not negative is the limit it is today, `kNoLimit` included.

## Context

The factories took a `size_t` only. A control loop that gives the planner `deadline - now` passes a negative number when it is late. The conversion made it a number near the largest `size_t`, and the search ran without a limit in effect.

- **Found (probe):** on a chain of 300,001 vertices each of `Dijkstra`, `AStar`, `BFS` and `DFS` expanded one vertex for a time left of 0, and all 300,001 for -1 and for -5. For -1 `HasLimits()` was false, since that is `kNoLimit`.
- **Found (probe by the reviewer):** g++ says nothing with `-Wall -Wextra`, and 3.7.0 does the same.
- **Read:** Q5 lists the case of -1 ms among its facts, and its recommendation says that a caller whose time left can go below zero is the reason to choose option C, a `std::chrono` duration. The option proposed here was not among those of Q5.

- **Found (probe):** with unsigned time stamps `deadline - now` wraps around before the library sees it, so the number is large and not negative. No option below that takes a number can tell it from a large limit.

The header, the API reference and the guides tell a caller to compare the two stamps before the subtraction, which covers signed and unsigned ones.

## Options

- **A (recommended by the agent, and chosen).** Each factory gets a template over the integer types beside the `size_t` form it has, and the template takes a negative number as 0. Of 16 forms of the call that compile today, tried on a patch, two stop: those that take the address of the function without naming its type. A negative number changes meaning, from "no limit in effect" to "nothing left". It does not cover a field assigned a negative number, because the fields stay `size_t`; unsigned stamps; and any argument that goes to the `size_t` form: an enumerator, a floating-point number, a class that converts to an integer, such as `std::atomic<int>`, an integer in braces, and an `__int128` under a strict `-std`. When the owner chose this option, the text named the field, the enumerator, the floating-point number and the unsigned stamps only. This option first said that the templates replace the `size_t` form and that no call stops compiling. That was not tried, and it is wrong: ten of the 16 forms stop, `Timeout(SearchLimits::kNoLimit)` among them.
- **B.** The factories throw `InvalidArgumentError` for a negative number. The mistake is seen, and a control loop that is late gets an exception where it needs an answer.
- **C.** The time limit is a `std::chrono` duration. It also covers the field, and unsigned stamps for a caller who takes them from a `std::chrono` clock. Every caller that sets a time limit has to change.
- **D.** The docs state it, and the library stays as it was.

**Why A:** a limit that vanishes when the caller is late fails in the unsafe direction, at the moment the limit matters. A corrects the common case, the difference of two signed numbers, and leaves nearly every caller as it is.

**Flips if:** the owner wants the field covered as well; then C.
