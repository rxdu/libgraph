# ADR 0018: A project that adds the library gets its target and nothing else

- **Status:** Accepted
- **Decided:** 2026-12-28. The project owner told the agent to address the build items of `TODO.md` that waited for the owner, and named no option; the agent's recommendation was taken, which is the first two points of the decision. The option `GRAPH_INSTALL` and the third to fifth points were the agent's; the owner confirmed them on 2026-12-28.
- **Supersedes:** nothing.

## Decision

When another project adds the library with `add_subdirectory`:

1. The library builds no samples, whatever `BUILD_SAMPLES` says in that project.
2. The library adds no install rule. The project's install then holds the project's files only.
3. The option `GRAPH_INSTALL` turns the install rules on. It is on by default when the library is the project being built, and off otherwise. A project sets it with `set(GRAPH_INSTALL ON)` before the `add_subdirectory` line.
4. The options of the library's own build are declared only when the library is the project being built: `BUILD_TESTING`, `BUILD_SAMPLES`, `STATIC_CHECK`, `COVERAGE_CHECK`, `ENABLE_ASAN`, `ENABLE_UBSAN` and `ENABLE_TSAN`. So are the settings they make.

5. The library's project states C++ as its only language, so a project written in C++ alone is not made to look for a C compiler.

The library built by itself builds, tests and installs as before, and `CMakeLists.txt` still states CMake 3.10.2.

## Context

The library is one `INTERFACE` target, `xmotion::graph`. Until 4.0.0 a project that added it also got the library's six samples built, the library's headers and package files in its own install, and the seven options of point 4 in its cache. A project that declared an option of one of those names after `add_subdirectory` got the library's `OFF` in place of its own default, or its `ON` for `BUILD_SAMPLES`. (Corrected on 2026-12-31: this record said that five options went into the cache.) Earlier commits of the release stopped the library from setting the project's build type, `BUILD_TESTING` and CPack settings.

## Why this design

A project that embeds a header-only library wants the headers on its include path, which the target gives. Everything else the library's build file does is for the library's own development.

`GRAPH_INSTALL` exists because one kind of project needs the install rules: a project that exports a target that links `xmotion::graph` must have that target in an export set, or CMake refuses the project's own `install(EXPORT)`.

`option()` is passed over when `GRAPH_INSTALL` is already set. The file states a CMake older than policy CMP0077, and under the old behaviour `option()` discards a value the project set with `set()`. The plain form is what a reader of the README writes.

## Alternatives rejected

- **Give every option of the library the prefix `GRAPH_`.** It is the usual rule for a library's options, and it would let the options be declared in every build. Rejected for 4.0.0: it renames options that the CI workflow, the docs and every developer's command line use, and guarding the declarations gives an embedding project the same result. It stays open for a later release.
- **Keep the install rules on in an embedded build, with an option to turn them off.** Rejected: a project would install files it did not ask for until it found the option.
- **Set policy CMP0077 to `NEW` and keep `option()` unguarded.** Rejected: CMake 3.10 to 3.12 do not know the policy, and the file states 3.10.2.
- **Raise the stated CMake version to one that has the policy.** Rejected with the owner's item on the CMake minimum: the stated version stays, and the file was made to work with it.

## Consequences

- A project that relied on the library's install rules in an embedded build sets `GRAPH_INSTALL`. [Migrating to 4.0.0](../guides/migrating_to_4.md) says so.
- A project that read `ENABLE_ASAN` or another of those options from its cache after adding the library declares the option itself.
- `tests/package` holds the decision: it fails if the library adds its samples, puts one of those options into the project's cache, enables a language besides C++, or installs a file without `GRAPH_INSTALL`, and if `set(GRAPH_INSTALL ON)` does not bring the library's files into the install. The checks ran with CMake 3.28.3, and by hand with CMake 3.10.3, on 2026-12-28.
- The library's options still have no prefix when it is the project being built, and its target is named `graph`, with the alias `xmotion::graph`. A project that has a target named `graph` cannot add the library.
- The project's cache still gains `GRAPH_INSTALL`, the three `graph_*` entries CMake writes for each `project()` call, and the `CMAKE_INSTALL_*` entries of the module `GNUInstallDirs`, with the defaults the project would get by including that module itself (read from the cache of `tests/package`, 2026-12-28).
