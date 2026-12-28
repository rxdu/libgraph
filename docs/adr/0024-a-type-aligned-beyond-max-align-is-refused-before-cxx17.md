# ADR 0024: A type aligned beyond `std::max_align_t` is refused before C++17

- **Status:** Accepted
- **Decided:** 2026-12-29, by the agent, as the fix of a defect a review found. The owner has not confirmed it. Taking the check out again refuses no program, so the decision is easy to reverse.

## Decision

Where the compiler has no aligned allocation, a use of the library that would store an object of a type aligned more strictly than `std::max_align_t` does not compile. The check is `storage_checks::IsAlignedWhenAllocated<T>` in `include/graph/impl/storage_checks.hpp`, asked by a `static_assert` in each function that allocates, or that makes the container which later does:

- a `State` and a `StateIndexer`, where a graph or a tree adds a vertex: a vertex holds both;
- a `Transition`, where a graph adds an edge, and where a `SearchContext` makes the search information of a vertex;
- an attribute value, in `AttributeMap`;
- an element, in each constructor of `DynamicPriorityQueue` that makes its arrays.

A compiler has aligned allocation where it defines `__cpp_aligned_new`. GCC and Clang define it as C++17 unless `-fno-aligned-new` takes it away, and as C++11 or C++14 with `-faligned-new`. The same uses compile there, and the objects are stored aligned.

A program whose own `operator new` aligns for the type defines `XMOTION_GRAPH_ALLOCATION_IS_ALIGNED` in every translation unit that includes the library. The library then takes the program's word and the uses compile.

Microsoft's compiler is not judged.

## Context

The library is C++11. Before C++17, the `operator new` and the `std::allocator` a compiler provides return memory aligned for `std::max_align_t` and no more. The library allocates a vertex with `new`, and keeps edges, search information, attribute values and queue elements in standard containers. An object of a type declared with a larger `alignas` was therefore made at an address its type does not allow, which is undefined behaviour.

Found on 2026-12-29, with GCC 13.3 on x86-64, where `alignof(std::max_align_t)` is 16:

- A state `struct alignas(32) Pose { double q[4]; int64_t id; }` in a `Graph<Pose>`, built with `-O2 -mavx` as C++11 and as C++14, stopped with a segmentation fault in the first `AddEdge`. As C++17 the same program ran and no state was misaligned.
- A state, a cost and an attribute value declared `alignas(64)`, built as C++11 with the undefined-behaviour sanitizer, gave more than 200 reports of a misaligned object. As C++17 it gave none.
- With `-Wall`, GCC gave one warning for the first program, `-Waligned-new` at the `new` of the vertex. It gave none for the containers.
- A C++14 program that replaced `operator new` with one that aligns to 64 bytes stored the same state aligned, and ran. The first form of this check refused it, and the second review of the check found that; the definition above is for such a program.

Types of this kind are common where the library is used: a pose or a transform that holds a fixed-size vector type of a linear-algebra library built for AVX is aligned to 32 bytes.

## Alternatives rejected

- **State the requirement in the documentation only.** The program then still compiles and stops in the field, on the builds that use wider instructions, and not on the developer's. A requirement the compiler can check is checked.
- **Allocate aligned memory in the library.** A vertex and an attribute holder could be allocated by hand. The edges, the search information and the queue elements live in `std::list`, `std::unordered_map` and `std::vector`, so each would need an allocator of the library's own, as would every path a search returns, whose type `std::vector<State>` is part of the interface. That is a change to the interface for a case C++17 solves.
- **Require C++17 of every caller.** It would end the problem and the library's C++11 support with it. No record decides that.
- **Put the check at class scope, in `Graph` and `SearchContext`.** A class-scope check needs the complete type when the class is named, and refuses a graph that is declared before its state is complete. In the functions that allocate, the type is complete already.
- **Refuse without a way for the program to say otherwise.** The library cannot see what a program's own `operator new` does. A check that cannot be answered refuses a program that is correct.
- **Judge Microsoft's compiler by the same rule.** Inferred, not measured: its `std::max_align_t` is aligned to 8 bytes on x64 while its allocation aligns to 16, so the rule would refuse a state aligned to 16 bytes that is stored correctly. No machine here runs that compiler. Not judging it leaves the defect there as it was.

## Consequences

- A program that stores such a type and is built without aligned allocation stops compiling, unless it makes the definition. Its message names the type's role, C++17 and the definition. With the compiler's own `operator new` it was undefined behaviour before.
- A program that makes the definition and whose `operator new` does not align for the type has the defect as before. GCC still warns of the `new` of a vertex in such a program, with `-Waligned-new`, where the library's headers are not system headers. A program that uses the installed package through CMake includes them as system headers and gets no warning.
- A state that is a pointer or a `std::shared_ptr` to such a type is not refused: the graph stores the pointer, and the caller allocates the object.
- A program whose translation units are built with different language standards must build every unit that uses the library with such a type with aligned allocation, or make the definition in each.
- The library does not check the caller's own containers. A `std::vector<State>` a caller fills before C++17 has the same defect, and a path a search returns is one; a graph that could return it has been refused already.

## Verification

- `tests/compile_fail/cases.cpp`, cases 11 to 16 and 21: each use does not compile as C++11, and compiles as C++17. Case 21 is a queue the program never destroys. Their types are aligned to twice the alignment of `std::max_align_t`, the least alignment the check refuses, and the control holds a state at the alignment of `std::max_align_t`, the greatest it takes. CTest runs both standards, as `compile_fail` and `compile_fail_cxx17`.
- The check with its limit moved up by a factor of two, and with `<` for `<=`, each in a copy of the headers: the must-not-compile check fails for both.
- `tests/unit_test/over_aligned_test.cpp`, which compiles as C++17: the states, the edge costs, the search information, the attribute values and the states of a returned path are at addresses their types allow.
- `tests/cxx11/aligned_by_the_program.cpp`, a C++11 program with an `operator new` that aligns to 64 bytes and the definition: it compiles, and its states, its path and its attribute value are aligned. Without the definition it does not compile.
- The programs of "Found", rebuilt: as C++11 and C++14 the first two do not compile; as C++17 both run without a report.
- A planted bug cannot cover a `static_assert`: `docs/design/testing.md` says why.
