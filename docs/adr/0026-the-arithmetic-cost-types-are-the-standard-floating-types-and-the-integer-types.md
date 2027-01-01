# ADR 0026: The arithmetic cost types are `float`, `double`, `long double` and the integer types

- **Status:** Accepted
- **Decided:** 2026-12-29, by the agent, as the fix of defects review rounds 29 and 30 found. The project owner has not read it. It can be reversed before 4.0.0 is released by changing one trait.

## Decision

The library takes a type as a number if it is `float`, `double`, `long double`, or an integer type that `std::numeric_limits` describes. The trait is `cost_checks::IsCheckedNumber`. The comments and docs call such a type an arithmetic cost type.

1. For an arithmetic cost type `Dijkstra` and `AStar` check each edge cost, path cost and heuristic value they meet, and `CostTraits` has a default.
2. Any other type is a custom cost type: a class, and also a type of the compiler's own beyond those, such as `__float128` and `_Float128` of GCC, whatever `std::is_arithmetic` says of it. Nothing is checked for it, and the program specializes `CostTraits`.
3. A heuristic may return a type that is not a number over an arithmetic cost type. Its value is assigned to a cost, as 3.x did, and checked there ([ADR 0023](0023-a-heuristic-value-that-is-nan-negative-or-infinite-gets-one-rule-in-every-build.md), point 3).
4. `__int128` is an integer type to GCC in its GNU dialect and not under a strict `-std`. The library follows the compiler there: `std::is_integral` is the only way to ask.

## Why

The checks used the compiler's `std::is_arithmetic`, `std::is_floating_point` and `std::is_integral`. For the types of the standard the three agree with `std::numeric_limits`, `std::isinf()` and `std::ldexp()`, which the checks call. For a type of the compiler's own they need not, and the answer changes with the dialect.

- In GCC's GNU dialect `__float128` is a floating-point type. Below C++23 `std::isinf()` does not take it, and `std::numeric_limits` does not describe it in g++ 13. Under a strict `-std` the same type is not arithmetic at all.
- A cost type of `__float128` compiled with 3.7.0 in the GNU dialect in a build with `NDEBUG`. Without a `CostTraits` of the program the cost of a vertex not reached was 0, and a search returned no path. With one, `Dijkstra` and `AStar` returned the shortest path. On this branch neither compiled, since the commit that made an infinite edge cost an error ([ADR 0019](0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md)).
- In C++23 the traits, `std::numeric_limits` and `std::isinf()` do agree for `_Float16`, `_Float32`, `_Float64`, `_Float128` and `__bf16`, which `<stdfloat>` names: probe of 2026-12-29, g++ 13.3 with `-std=c++23`. With `-std=c++17` and `-std=gnu++17` g++ 13.3 has the same types, and neither the traits nor `std::numeric_limits` knows one of them.
- A heuristic that returns `__float128`, `_Float128`, `_Float64x`, `_Float64` or `_Float32x` over `float` or `double` costs compiled with 3.7.0 and stopped compiling when the heuristic value got its check.

Probes of 2026-12-29, g++ 13.3 on x86-64, are in `PLAN.md`, rounds 29 and 30; `git show 8c57991:PLAN.md` prints that file.

## Alternatives rejected

- **Keep the compiler's traits and refuse what the checks cannot take.** Round 29 did this for a `__float128` cost type with a `static_assert`. It refused a program that worked with 3.7.0, the one with a `CostTraits` of its own, and refused it in one dialect only.
- **Take a type as a number if `std::numeric_limits` describes it.** Round 29 did this for a heuristic value. Whether `std::numeric_limits` describes `__float128` is the choice of the standard library and its version, and `std::isinf()` may still not take the type. A class of the program's with a specialization of `std::numeric_limits`, such as a fixed-point number, would count as well.
- **Take the types `<stdfloat>` names as numbers in C++23**, where the standard library knows them. Before round 30 a cost type of `std::float64_t` compiled as C++23 and was checked; 3.7.0 did not compile as C++20 or C++23 at all, so no released version took one. The same type would be a number in one dialect and the program's own in another, and no CTest program is built as C++23. The types can be added later; a program that specialized `CostTraits` for one would then get the checks.
- **Check what the language alone can check for every floating-point type of the compiler**, a comparison with zero and with itself, and leave out infinity and the range. A cost type would then be half checked, and the docs would need a third kind of cost type.

## Consequences

- A `__float128` cost type behaves in the GNU dialect as it does under a strict `-std`, and as a class does.
- `Graph::ValidateEdgeWeight()` no longer throws for a `__float128` weight that is NaN or infinite in the GNU dialect. 3.7.0 converted the weight to `double` and tested that; under a strict `-std` it never threw. The migration guide lists the change.
- A `__float128` cost type without a `CostTraits` of the program does not compile, in either dialect. In the GNU dialect it compiled with 3.7.0 and found no path. The migration guide lists it.
- A cost type that `<stdfloat>` of C++23 names, such as `std::float64_t`, is the program's own as well: it needs a `CostTraits` of the program and is not checked. Probe of 2026-12-29, g++ 13.3 with `-std=c++23`: at the commit `2c4ef35` such a cost type compiled without one, and a negative or NaN cost was refused.
- The result does not depend on which version of the standard library is installed.

## Verification

- `tests/x87/heuristic_value_test.cpp`, which is built in the GNU dialect: a heuristic that returns `__float128`, and a search over `__float128` costs with a `CostTraits` of the program.
- `tests/x87/extended_float_value_test.cpp`: a heuristic that returns `_Float128`, `_Float64x`, `_Float64` or `_Float32x` over `float` or `double` costs.
- `tests/compile_fail/cases.cpp`, case 24: `CostTraits<__float128>::infinity()` without a specialization does not compile. CTest runs the case as C++11, as C++17 and, as `compile_fail_gnu`, in the GNU dialect, the one in which 3.7.0 compiled it.
- `tests/unit_test/astar_heuristic_value_test.cpp`: a class that `std::numeric_limits` describes is checked once it is a cost.
- Planted bugs `w213` and `w215` of `tests/mutation/mutation_check.py` widen the trait, and `w218` passes such a value as a function argument; the tests notice each.
