# ADR 0007: The unused search strategies are deprecated

- **Status:** Accepted. [ADR 0013](0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) supersedes the consequence that the strategies go with nothing in their place: `BFS` and `DFS` now offer the three searches only the strategies ran in their orders. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) removed the two strategies in 4.0.0, with the planted bugs `f3` and `f4`.
- **Decided:** 2026-12-25, by the project owner, on the agent's recommendation.

## Decision

`DfsStrategy` and `BfsStrategy` are deprecated. They stay in every 3.x release and go in the next major release.

Their doc comments carry `@deprecated`. They carry no `[[deprecated]]` attribute.

## Context

`DFS` and `BFS` run their own loops and do not use the two strategies ([ADR 0004](0004-dfs-runs-on-its-own-stack.md)). Nothing else in the library uses them. Both are public, so a caller can pass one to `SearchAlgorithm`.

## Why this design

- Removing a public class is an API break, and the owner ruled out a major release for now.
- Keeping them costs little. `DfsStrategy` is compared with a reference: the search reference tests run it, and planted bugs `f3` and `f4` in it are killed. `BfsStrategy` has one test, in `header_warnings_test.cpp`, which checks the length of one path.
- An attribute would warn in every build that names them, and would fail a build that uses `-Werror`. A doc comment tells a reader without breaking a build.

## Alternatives rejected

- **Remove them now.** It breaks any caller that uses one, in a minor release.
- **Keep them without a notice.** A reader would take them for the way `DFS` and `BFS` work, which they are not.

## Consequences

- The next major release removes both classes, `MakeDfsStrategy` and `MakeBfsStrategy`, and their tests and planted bugs.
