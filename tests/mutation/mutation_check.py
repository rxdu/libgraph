#!/usr/bin/env python3
"""Mutation check: plant one known bug at a time and see whether a test fails.

A test suite can pass on correct code and still be unable to notice a wrong
answer. This script measures that. For each entry in MUTANTS it changes one
expression in a copy of the headers, rebuilds the test programs and runs them:
utests; allocation_tests, which counts and fails allocations; fenv_tests,
which reads the floating-point environment; and x87_tests, which only GCC for
x86 builds.

    killed    at least one test failed, crashed or hung: the suite sees the bug
    SURVIVED  every test passed: nothing checks the behaviour that changed

The working tree is never modified. The check copies the repository's files to
a temporary directory and works there.

Usage, from anywhere inside the repository:

    python3 tests/mutation/mutation_check.py            # every mutant
    python3 tests/mutation/mutation_check.py --list     # show them, run nothing
    python3 tests/mutation/mutation_check.py --only a1 s3

Needs cmake, a C++ compiler and the tests/googletest submodule checked out.
Exit status: 0 when every mutant is killed or listed as a known survivor,
1 when one survives or no longer applies, 2 when the unchanged suite fails
or two mutants have one id.

To add a mutant, append an entry to MUTANTS. `old` must occur exactly `count`
times in the file, so a mutant that the code has moved away from is reported,
not skipped.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

# The programs a planted bug must make fail, in the order they are run
TEST_PROGRAMS = ["utests", "allocation_tests", "fenv_tests"]
# Built only by GCC for x86, see tests/CMakeLists.txt. Run where it is built.
X87_PROGRAM = "x87_tests"

TEST_TIMEOUT_S = 180
# A mutant can turn a loop into an endless one that allocates as it goes. The
# limit is on resident memory: a limit on address space stops the thread tests,
# which reserve far more than they use.
TEST_MEMORY_LIMIT_KB = 4 << 20

BFS_VISIT_OLD = """                if (neighbor_info.GetChecked()) {
                    continue;
                }
"""

BFS_VISIT_NEW = """                neighbor_info.SetParent(current->vertex_id);
                if (neighbor_info.GetChecked()) {
                    continue;
                }
"""

# The loops of BFS and DFS and the limit loop of SearchAlgorithm ask the
# budget in the same words.
ASK_BUDGET = ("            if (budget.Exhausted(context.GetNodesExpanded())) {\n"
              "                limit_reached = true;\n"
              "                break;\n"
              "            }\n\n")

# Dijkstra::SearchMultiGoal and AStar::SearchMultiGoal turn the caller's goals
# into iterators in the same words.
KEEP_GOAL = "            goal_iters.push_back(graph->FindVertex(g));\n"

DROP_GOAL = ("            auto it = graph->FindVertex(g);\n"
             "            if (it != graph->vertex_end()) goal_iters.push_back(it);\n")

LIMITS_PATH = ("            result.path = context.template "
               "ReconstructPath<State>(\n"
               "                graph, reached->vertex_id%s);\n"
               "            result.found = true;")

MULTI_GOAL_PATH = ("        result.path = context.template "
                   "ReconstructPath<State>(\n"
                   "            graph, reached->vertex_id%s);\n"
                   "        for (")

LIMITS_COUNT = ("        result.nodes_expanded = context.GetNodesExpanded();\n"
                "        if (reached != graph->vertex_end()) {")

MULTI_GOAL_COUNT = ("        result.nodes_expanded = context.GetNodesExpanded();\n"
                    "        if (reached == graph->vertex_end()) return result;")

GOAL_INDEX = ("                result.goal_index = i;\n"
              "                break;\n")

REFERENCE_LIMITS = ("return SearchWithLimits(&graph, context, start, goal, "
                    "%s);")

COMPARATOR_ONLY_COST = ("a test searches with a cost type that has a "
                        "comparator and no operator<")
NO_LESS_THAN = r"no match for .operator<."
FLOAT128_VALUE = ("a test in the GNU dialect searches with a heuristic that "
                  "returns __float128, which std::isinf() does not take")
EXTENDED_FLOAT_VALUE = ("a test searches with a heuristic that returns "
                        "_Float128, which GCC does not narrow for a "
                        "function argument")
DESCRIBED_CLASS_VALUE = ("a test searches with a heuristic that returns a "
                         "class std::numeric_limits describes, which the "
                         "checks of a number do not take")
DELETED_MOVE_EDGE = ("a test adds edges whose cost type has a deleted move "
                     "constructor")
DELETED_MOVE = ("a test searches with a cost type whose move constructor is "
                "deleted")

# Members that replace an indexer by a default one. An indexer that has no
# default constructor is kept, so that the tests that use one compile.
DROP_INDEXER = (
    "  template <typename I>\n"
    "  using HasDefault = std::integral_constant<\n"
    "      bool, std::is_class<I>::value &&\n"
    "                std::is_default_constructible<I>::value>;\n"
    "  template <typename I>\n"
    "  static I Drop(const I&, std::true_type) { return I(); }\n"
    "  template <typename I>\n"
    "  static I Drop(const I& indexer, std::false_type) { return indexer; }\n")

# Nothing is read after id_, so a state whose id_ is passed over has no id
ONLY_AN_ID_UNDERSCORE = (
    "state_indexer_test.cpp calls the indexer with a state that has only an "
    "id_ of that kind")

# file: relative to include/graph. survives: why no test is expected to fail.
# refused: why the tests are expected not to compile with the planted bug.
# refused_error: a regular expression that the compiler's output must then
# match, so that another error, such as a mistyped replacement, is not taken
# for the refusal. Such a bug counts as noticed when the build fails with
# that error. It no longer applies when the build fails without it or the
# entry gives no pattern, and it survives when it compiles after all and
# every test passes.
MUTANTS = [
    # --- DynamicPriorityQueue
    dict(id="q1", what="queue: percolate-up stops one level early",
         file="impl/dynamic_priority_queue.hpp",
         old="while (index > 1 && Compare(element, array_[index / 2]))",
         new="while (index > 2 && Compare(element, array_[index / 2]))"),
    dict(id="q6", what="queue: a sift does not record the slot an element "
                       "moves to",
         file="impl/dynamic_priority_queue.hpp",
         old="      position_[index] = position_[index / 2];\n"
             "      *position_[index] = index;\n",
         new="      position_[index] = position_[index / 2];\n"),
    dict(id="q8", what="queue: the vector constructor gives a repeated id "
                       "a second slot",
         file="impl/dynamic_priority_queue.hpp",
         old="      if (!Holds(position)) {\n"
             "        array_[element_num_ + 1] = element;\n"
             "        position_[element_num_ + 1] = position;\n"
             "        ++element_num_;\n"
             "        *position = element_num_;\n",
         new="      if (true) {\n"
             "        array_[element_num_ + 1] = element;\n"
             "        position_[element_num_ + 1] = position;\n"
             "        ++element_num_;\n"
             "        *position = element_num_;\n"),
    dict(id="q7", what="queue: a copy keeps the source's position map",
         file="impl/dynamic_priority_queue.hpp",
         old="        positions_(other.positions_) {\n"
             "    Rebind(array_, position_, positions_, element_num_);\n",
         new="        positions_(other.positions_) {\n    position_ = other.position_;\n"),
    dict(id="q2", what="queue: Update never percolates down",
         file="impl/dynamic_priority_queue.hpp",
         old="    PercolateDown(PercolateUp(index));\n",
         new="    PercolateUp(index);\n"),
    dict(id="q3", what="queue: Update never percolates up",
         file="impl/dynamic_priority_queue.hpp",
         old="    PercolateDown(PercolateUp(index));\n",
         new="    PercolateDown(index);\n"),
    dict(id="q4", what="queue: percolate-down picks the larger child",
         file="impl/dynamic_priority_queue.hpp",
         old="Compare(array_[child + 1], array_[child])",
         new="Compare(array_[child], array_[child + 1])"),
    dict(id="q5", what="queue: Pop leaves the element in the position store",
         file="impl/dynamic_priority_queue.hpp",
         old="    positions_.Release(min, position_[1]);\n",
         new=""),
    dict(id="h1", what="queue: the map store keeps a popped element",
         file="impl/dynamic_priority_queue.hpp",
         old="    map_.erase(GetItemIndex(element));\n",
         new="    (void)element;\n"),
    dict(id="h2", what="queue: a destroyed queue leaves its slot numbers in "
                       "the position store",
         file="impl/dynamic_priority_queue.hpp",
         old="  ~DynamicPriorityQueue() { positions_.ReleaseAll(position_, element_num_); }",
         new="  ~DynamicPriorityQueue() {}"),
    dict(id="h3", what="queue: a move assignment keeps the elements it "
                       "replaces in the position store",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = std::move(other.Compare);\n      Clear();\n",
         new="      Compare = std::move(other.Compare);\n"),
    dict(id="h4", what="queue: Clear leaves the slot numbers in the position "
                       "store",
         file="impl/dynamic_priority_queue.hpp",
         old="  void Clear() {\n"
             "    positions_.ReleaseAll(position_, element_num_);\n",
         new="  void Clear() {\n"),
    dict(id="h8", what="queue: a slot number in the store is used without "
                       "checking it against the queue's own record",
         file="impl/dynamic_priority_queue.hpp",
         old="    return slot != 0 && slot <= element_num_ && "
             "position_[slot] == position;\n",
         new="    return slot != 0 && (true || (slot <= element_num_ && "
             "position_[slot] == position));\n"),
    dict(id="h9", what="queue: a slot number past the last element is "
                       "looked up",
         file="impl/dynamic_priority_queue.hpp",
         old="    return slot != 0 && slot <= element_num_ && "
             "position_[slot] == position;\n",
         new="    return slot != 0 && (true || slot <= element_num_) && "
             "position_[slot] == position;\n"),
    dict(id="h5", what="open list: a popped vertex keeps its slot number",
         file="search/search_algorithm.hpp",
         old="        void Release(const OpenListEntry&, std::size_t* position) {\n"
             "            *position = 0;\n",
         new="        void Release(const OpenListEntry&, std::size_t* position) {\n"
             "            (void)position;\n"),
    dict(id="h6", what="open list: a search that stops with vertices waiting "
                       "leaves their slot numbers",
         file="search/search_algorithm.hpp",
         old="            for (std::size_t i = 1; i <= count; ++i) {\n"
             "                *positions[i] = 0;\n",
         new="            for (std::size_t i = 1; i <= count; ++i) {\n"
             "                (void)positions;\n"),
    dict(id="h7", what="search info: a copy takes the open-list slot number "
                       "of its source",
         file="search/search_context.hpp",
         old="      parent_ = other.parent_;\n",
         new="      parent_ = other.parent_;\n"
             "      open_list_slot_ = other.open_list_slot_;\n"),
    # --- search framework
    dict(id="s5", what="search: the limit is not asked",
         file="search/search_algorithm.hpp", old=ASK_BUDGET,
         new="            (void)budget;\n\n"),
    dict(id="s6", what="search: the timeout is not passed to the budget",
         file="search/search_algorithm.hpp",
         old="const traversal::SearchBudget<> budget(limits);",
         new="const traversal::SearchBudget<> budget(\n"
             "            SearchLimits::MaxExpansions(limits.max_expansions));"),
    dict(id="s4", what="search: a limit stop is not reported",
         file="search/search_algorithm.hpp",
         old="                limit_reached = true;\n",
         new="                limit_reached = false;\n"),
    dict(id="s2", what="search: equal priorities ordered by higher vertex id",
         file="search/search_algorithm.hpp",
         old="return x.vertex->vertex_id < y.vertex->vertex_id;",
         new="return x.vertex->vertex_id > y.vertex->vertex_id;",
         survives="which of two entries of equal priority comes first is "
                  "not part of the interface (ADR 0003); either order "
                  "gives a shortest path"),
    dict(id="s3", what="search: parent kept from first discovery, not best",
         file="search/search_algorithm.hpp",
         old="successor_info.SetParent(current->vertex_id);",
         new="if (successor_info.GetParent() == -1) "
             "successor_info.SetParent(current->vertex_id);"),
    dict(id="r1", what="search: context not reset before a search",
         file="search/search_algorithm.hpp",
         old="        context.Reset();  // also when the search cannot start\n", new="", count=3),
    dict(id="r2", what="BFS: context not reset before a search",
         file="search/bfs.hpp", old="        context.Reset();  // also when the search cannot start\n", new="", count=3),
    dict(id="r11", what="DFS: context not reset before a search",
         file="search/dfs.hpp", old="        context.Reset();  // also when the search cannot start\n", new="", count=3),
    dict(id="r12", what="SearchAlgorithm::Search does not reset the context",
         file="search/search_algorithm.hpp", old="        // Reset first, so that a search that cannot start leaves nothing of\n"
             "        // the search before it in the context\n"
             "        context.Reset();\n", new=""),
    dict(id="r13", what="BFS::Search does not reset the context",
         file="search/bfs.hpp", old="        // Reset first, so that a search that cannot start leaves nothing of\n"
             "        // the search before it in the context\n"
             "        context.Reset();\n", new=""),
    dict(id="r14", what="DFS::Search does not reset the context",
         file="search/dfs.hpp", old="        // Reset first, so that a search that cannot start leaves nothing of\n"
             "        // the search before it in the context\n"
             "        context.Reset();\n", new=""),
    dict(id="r15", what="Dijkstra::Search does not reset the context when "
                       "the search cannot start",
         file="search/dijkstra.hpp", old="        // Reset first, so that a search that cannot start leaves nothing of\n"
             "        // the search before it in the context\n"
             "        context.Reset();\n", new=""),
    dict(id="r16", what="Dijkstra::SearchWithLimits, SearchAll and "
                       "SearchMultiGoal do not reset the context when the "
                       "search cannot start",
         file="search/dijkstra.hpp", old="        context.Reset();  // also when the search cannot start\n", new="", count=3),
    dict(id="r17", what="AStar::Search does not reset the context when the "
                       "search cannot start",
         file="search/astar.hpp", old="        // Reset first, so that a search that cannot start leaves nothing of\n"
             "        // the search before it in the context\n"
             "        context.Reset();\n", new=""),
    dict(id="r18", what="AStar::SearchWithLimits and SearchMultiGoal do not "
                        "reset the context when the search cannot start",
         file="search/astar.hpp", old="        context.Reset();  // also when the search cannot start\n", new="", count=2),
    dict(id="c2", what="context: Reset leaves each vertex's search data",
         file="search/search_context.hpp",
         old="      slot->info.Reset();\n", new=""),
    dict(id="c4", what="context: an entry handed out for writing is not listed "
                       "for Reset",
         file="search/search_context.hpp",
         old="      touched_.push_back(&slot);\n",
         new=""),
    dict(id="c5", what="context: Reset leaves an entry marked as listed",
         file="search/search_context.hpp",
         old="      slot->listed = false;\n",
         new=""),
    dict(id="c3", what="context: the move constructor of a vertex info is the default one, which leaves the source's fields set and copies its slot number",
         file="search/search_context.hpp",
         old="    SearchVertexInfo(SearchVertexInfo&& other) { MoveFrom(other); }\n",
         new="    SearchVertexInfo(SearchVertexInfo&& other) = default;\n"),
    dict(id="c1", what="context: Reset keeps nodes_expanded",
         file="search/search_context.hpp",
         old="    // Reset nodes expanded counter\n    nodes_expanded_ = 0;\n",
         new="    // Reset nodes expanded counter\n"),
    # --- strategies
    dict(id="d1", what="Dijkstra: relaxes on edge cost alone",
         file="search/dijkstra.hpp",
         old="Transition new_cost = Base::ExtendedPathCost(\n            current_g_cost, edge_cost, successor_vertex->vertex_id);",
         new="Transition none{}; Transition new_cost = Base::ExtendedPathCost(\n            none, edge_cost, successor_vertex->vertex_id); (void)current_g_cost;"),
    dict(id="a1", what="A*: heuristic counted twice in f",
         file="search/astar.hpp",
         old="cost_checks::SaturatingSum(new_g_cost, h_cost);",
         new="cost_checks::SaturatingSum(new_g_cost, h_cost) + h_cost;"),
    dict(id="a2", what="A*: f ignores g (greedy best-first)",
         file="search/astar.hpp",
         old="cost_checks::SaturatingSum(new_g_cost, h_cost);",
         new="h_cost;"),
    dict(id="b1", what="BFS: parent overwritten by later discoverers",
         file="search/bfs.hpp", old=BFS_VISIT_OLD, new=BFS_VISIT_NEW),
    dict(id="b2", what="BFS: a vertex taken from the queue is not counted",
         file="search/bfs.hpp",
         old="            queue.pop();\n            context.IncrementNodesExpanded();\n",
         new="            queue.pop();\n"),
    dict(id="b3", what="BFS: the goal is not counted as expanded",
         file="search/bfs.hpp",
         old="                if (goal_reached) {\n"
             "                    context.IncrementNodesExpanded();\n",
         new="                if (goal_reached) {\n"),
    dict(id="r3", what="context: path reconstruction follows a parent cycle "
                       "without end",
         file="search/search_context.hpp",
         old="if (vertex_path.size() > search_data_.size()) {",
         new="if (false) {"),
    dict(id="f1", what="DFS: a new vertex waits behind the branch that reached it",
         file="search/dfs.hpp",
         old="stack.emplace_back(next, next->edges_to.begin());",
         new="stack.insert(stack.begin(), "
             "std::make_pair(next, next->edges_to.begin()));"),
    dict(id="f2", what="DFS: tries only the first edge of each vertex",
         file="search/dfs.hpp",
         old="            ++frame.second;\n",
         new="            frame.second = frame.first->edges_to.end();\n"),
    # --- total_cost
    dict(id="y1", what="SearchWithResult reports no cost",
         file="search/search_algorithm.hpp",
         old="start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, "
             "result.total_cost);",
         new="start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id);"),
    dict(id="y2", what="SearchWithLimits reports no cost",
         file="search/search_algorithm.hpp",
         old="result.limit_reached);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, "
             "result.total_cost);",
         new="result.limit_reached);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id);"),
    dict(id="y3", what="SearchMultiGoal reports no cost",
         file="search/search_algorithm.hpp",
         old="            result.goal_vertex_id = reached->vertex_id;\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, "
             "result.total_cost);",
         new="            result.goal_vertex_id = reached->vertex_id;\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id);"),
    dict(id="y7", what="Search rebuilds the path to the goal it was given, "
                       "not to the vertex at which the strategy stopped",
         file="search/search_algorithm.hpp",
         old="        return ReconstructPath(graph, context, reached->vertex_id);",
         new="        return ReconstructPath(graph, context, goal->vertex_id);"),
    dict(id="y8", what="SearchWithResult rebuilds the path to the goal it "
                       "was given",
         file="search/search_algorithm.hpp",
         old="start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, "
             "result.total_cost);",
         new="start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          goal->vertex_id, "
             "result.total_cost);"),
    dict(id="y9", what="SearchWithLimits rebuilds the path to the goal it "
                       "was given",
         file="search/search_algorithm.hpp",
         old="result.limit_reached);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, "
             "result.total_cost);",
         new="result.limit_reached);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          goal->vertex_id, "
             "result.total_cost);"),
    dict(id="y4", what="path cost: adds the cost of a vertex's first edge",
         file="search/search_context.hpp",
         old="const auto edge = previous->FindEdge(*it);",
         new="const auto edge = previous->edge_begin();"),
    dict(id="y5", what="path cost: is the cost of the path's last edge",
         file="search/search_context.hpp",
         old="        total = total + edge->cost;",
         new="        total = edge->cost;"),
    dict(id="y6", what="path cost: adds nothing for a pair of vertices that "
                       "no edge joins",
         file="search/search_context.hpp",
         old="        if (edge == previous->edge_end()) {\n"
             "          throw DataCorruptionError(\n"
             "              \"path without an edge\",",
         new="        if (edge == previous->edge_end()) {\n"
             "          path.push_back(vertex_it->state);\n"
             "          previous = vertex_it;\n"
             "          continue;\n"
             "        }\n"
             "        if (false) {\n"
             "          throw DataCorruptionError(\n"
             "              \"path without an edge\","),
    # --- BFS and DFS leave no costs
    dict(id="z1", what="BFS: leaves a g cost on a vertex it reaches",
         file="search/bfs.hpp",
         old="                neighbor_info.SetParent(current->vertex_id);\n",
         new="                neighbor_info.SetParent(current->vertex_id);\n"
             "                neighbor_info.SetGCost(Transition{});\n"),
    dict(id="z2", what="DFS: leaves a g cost on a vertex it reaches",
         file="search/dfs.hpp",
         old="            next_info.SetParent(frame.first->vertex_id);\n",
         new="            next_info.SetParent(frame.first->vertex_id);\n"
             "            next_info.SetGCost(Transition{});\n"),
    # --- BFS and DFS: result, limit and multi-goal searches
    dict(id="l1", what="BFS: a search at its limit still counts the goal",
         file="search/bfs.hpp",
         old="                if (goal_reached &&\n"
             "                    budget.Exhausted(context.GetNodesExpanded())) {",
         new="                if (false) {"),
    dict(id="l2", what="BFS: the limit is not asked before a vertex leaves "
                       "the queue",
         file="search/bfs.hpp",
         old=ASK_BUDGET + "            vertex_iterator current = queue.front();",
         new="            vertex_iterator current = queue.front();"),
    dict(id="l3", what="BFS: a limit stop at the queue is not reported",
         file="search/bfs.hpp",
         old="                limit_reached = true;\n                break;\n",
         new="                limit_reached = false;\n                break;\n"),
    dict(id="l4", what="BFS: a limit stop at the goal is not reported",
         file="search/bfs.hpp",
         old="                    budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                    limit_reached = true;\n"
             "                    return graph->vertex_end();",
         new="                    budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                    limit_reached = false;\n"
             "                    return graph->vertex_end();"),
    dict(id="l5", what="BFS: a search stopped at the goal leaves it reached",
         file="search/bfs.hpp",
         old="                    budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                    limit_reached = true;\n"
             "                    return graph->vertex_end();",
         new="                    budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                    neighbor_info.SetChecked(true);\n"
             "                    limit_reached = true;\n"
             "                    return graph->vertex_end();"),
    dict(id="l6", what="DFS: the limit is not asked",
         file="search/dfs.hpp", old=ASK_BUDGET,
         new="            (void)budget;\n\n"),
    dict(id="l7", what="DFS: a limit stop is not reported",
         file="search/dfs.hpp",
         old="            if (budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                limit_reached = true;\n",
         new="            if (budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                limit_reached = false;\n"),
    dict(id="l8", what="DFS: a search stopped at a vertex leaves it reached",
         file="search/dfs.hpp",
         old="                limit_reached = true;\n                break;\n",
         new="                next_info.SetChecked(true);\n"
             "                limit_reached = true;\n                break;\n"),
    dict(id="l9", what="budget: one expansion more than the maximum",
         file="search/traversal_support.hpp",
         old="nodes_expanded >= max_expansions_",
         new="nodes_expanded > max_expansions_"),
    dict(id="l10", what="budget: the timeout is ignored",
         file="search/traversal_support.hpp",
         old="timeout_ms_(limits.timeout_ms)",
         new="timeout_ms_(SearchLimits::kNoLimit)"),
    dict(id="l11", what="budget: the clock is read at every expansion",
         file="search/traversal_support.hpp",
         old="(nodes_expanded % kClockPeriod == 1 && TimedOut());",
         new="TimedOut();"),
    dict(id="l12", what="budget: the timeout counts from the clock's epoch",
         file="search/traversal_support.hpp",
         old="start_(Clock::now())", new="start_()"),
    dict(id="l13", what="budget: the timeout stops one tick late",
         file="search/traversal_support.hpp",
         old="static_cast<std::uintmax_t>(elapsed_ms) >= timeout_ms_",
         new="static_cast<std::uintmax_t>(elapsed_ms) > timeout_ms_"),
    dict(id="l28", what="budget: a timeout above the largest signed count "
                        "has passed at once",
         file="search/traversal_support.hpp",
         old="static_cast<std::uintmax_t>(elapsed_ms) >= timeout_ms_",
         new="elapsed_ms >= static_cast<std::chrono::milliseconds::rep>(\n"
             "                                 timeout_ms_)"),
    dict(id="l29", what="budget: the timeout is turned into a duration of "
                        "the clock, which cannot hold every one",
         file="search/traversal_support.hpp",
         old="        const std::chrono::milliseconds::rep elapsed_ms =\n"
             "            std::chrono::duration_cast<std::chrono::milliseconds>(\n"
             "                Clock::now() - start_)\n"
             "                .count();\n"
             "        return elapsed_ms >= 0 &&\n"
             "               static_cast<std::uintmax_t>(elapsed_ms) >= "
             "timeout_ms_;",
         new="        typedef std::chrono::milliseconds::rep Rep;\n"
             "        if (timeout_ms_ > static_cast<std::uintmax_t>(INT64_MAX)) {\n"
             "            return false;\n"
             "        }\n"
             "        return Clock::now() - start_ >=\n"
             "               std::chrono::milliseconds(static_cast<Rep>("
             "timeout_ms_));"),
    dict(id="l30", what="budget: a time before the budget was made is past "
                        "the timeout",
         file="search/traversal_support.hpp",
         old="        return elapsed_ms >= 0 &&\n",
         new="        return (elapsed_ms >= 0 || true) &&\n"),
    dict(id="l14", what="BFS::SearchWithLimits reports no cost",
         file="search/bfs.hpp",
         old=LIMITS_PATH % ", result.total_cost", new=LIMITS_PATH % ""),
    dict(id="l15", what="BFS::SearchMultiGoal reports no cost",
         file="search/bfs.hpp",
         old=MULTI_GOAL_PATH % ", result.total_cost",
         new=MULTI_GOAL_PATH % ""),
    dict(id="l16", what="DFS::SearchWithLimits reports no cost",
         file="search/dfs.hpp",
         old=LIMITS_PATH % ", result.total_cost", new=LIMITS_PATH % ""),
    dict(id="l17", what="DFS::SearchMultiGoal reports no cost",
         file="search/dfs.hpp",
         old=MULTI_GOAL_PATH % ", result.total_cost",
         new=MULTI_GOAL_PATH % ""),
    dict(id="l18", what="BFS::SearchMultiGoal: goal_index is the last place "
                        "that names the goal",
         file="search/bfs.hpp", old=GOAL_INDEX,
         new="                result.goal_index = i;\n"),
    dict(id="l19", what="DFS::SearchMultiGoal: goal_index is the last place "
                        "that names the goal",
         file="search/dfs.hpp", old=GOAL_INDEX,
         new="                result.goal_index = i;\n"),
    dict(id="l20", what="BFS::SearchWithLimits reports no expansions",
         file="search/bfs.hpp", old=LIMITS_COUNT,
         new="        if (reached != graph->vertex_end()) {"),
    dict(id="l21", what="DFS::SearchWithLimits reports no expansions",
         file="search/dfs.hpp", old=LIMITS_COUNT,
         new="        if (reached != graph->vertex_end()) {"),
    dict(id="l22", what="BFS::SearchMultiGoal reports no expansions",
         file="search/bfs.hpp", old=MULTI_GOAL_COUNT,
         new="        if (reached == graph->vertex_end()) return result;"),
    dict(id="l23", what="DFS::SearchMultiGoal reports no expansions",
         file="search/dfs.hpp", old=MULTI_GOAL_COUNT,
         new="        if (reached == graph->vertex_end()) return result;"),
    dict(id="l24", what="reference form: BFS::SearchWithLimits drops the "
                        "limits",
         file="search/bfs.hpp", old=REFERENCE_LIMITS % "limits",
         new="(void)limits; "
             + REFERENCE_LIMITS % "SearchLimits::Unlimited()"),
    dict(id="l25", what="reference form: DFS::SearchWithLimits drops the "
                        "limits",
         file="search/dfs.hpp", old=REFERENCE_LIMITS % "limits",
         new="(void)limits; "
             + REFERENCE_LIMITS % "SearchLimits::Unlimited()"),
    dict(id="l26", what="BFS: a start that is a goal is not found",
         file="search/bfs.hpp",
         old="        if (is_goal(start_it)) {", new="        if (false) {"),
    dict(id="l27", what="DFS: a start that is a goal is not found",
         file="search/dfs.hpp",
         old="        if (is_goal(start_it)) return start_it;\n", new=""),
    # --- The reference forms of the searches, and the vertex info
    dict(id="e1", what="reference form: Dijkstra with a context searches "
                       "from the goal to the start",
         file="search/dijkstra.hpp",
         old="return Search(&graph, context, start, goal, comp);",
         new="return Search(&graph, context, goal, start, comp);"),
    dict(id="e2", what="reference form: Dijkstra without a context searches "
                       "from the goal to the start",
         file="search/dijkstra.hpp",
         old="return Search(&graph, start, goal, comp);",
         new="return Search(&graph, goal, start, comp);"),
    dict(id="e3", what="reference form: A* with a context drops the "
                       "comparator",
         file="search/astar.hpp",
         old="return Search(&graph, context, start, goal, "
             "std::move(heuristic), comp);",
         new="(void)comp; return Search(&graph, context, start, goal, "
             "std::move(heuristic));",
         refused=COMPARATOR_ONLY_COST, refused_error=NO_LESS_THAN),
    dict(id="e4", what="reference form: A* multi-goal drops the comparator",
         file="search/astar.hpp",
         old="return SearchMultiGoal(&graph, context, start, goals, "
             "std::move(heuristic), comp);",
         new="(void)comp; return SearchMultiGoal(&graph, context, start, "
             "goals, std::move(heuristic));",
         refused=COMPARATOR_ONLY_COST, refused_error=NO_LESS_THAN),
    dict(id="e5", what="reference form: BFS::IsReachable asks the reverse "
                       "question",
         file="search/bfs.hpp",
         old="return IsReachable(&graph, start, target);",
         new="return IsReachable(&graph, target, start);"),
    dict(id="e6", what="reference form: DFS without a context searches from "
                       "the goal to the start",
         file="search/dfs.hpp",
         old="return Search(&graph, start, goal);",
         new="return Search(&graph, goal, start);"),
    dict(id="i1", what="vertex info: Reset leaves a vertex checked",
         file="search/search_context.hpp",
         old="      in_map_ = 0;\n      checked_ = false;\n",
         new="      in_map_ = 0;\n"),
    dict(id="i2", what="vertex info: Reset leaves the fields set",
         file="search/search_context.hpp",
         old="      set_ = 0;\n      in_map_ = 0;\n",
         new="      in_map_ = 0;\n"),
    dict(id="i3", what="vertex info: a copy leaves out the g cost",
         file="search/search_context.hpp",
         old="      g_cost_ = other.g_cost_;\n",
         new=""),
    dict(id="i4", what="vertex info: an unset cost reads as its stored value",
         file="search/search_context.hpp",
         old="      if ((set_ & field) != 0) {\n        return member;",
         new="      if ((set_ & field) != 0 || true) {\n        return member;"),
    dict(id="i5", what="vertex info: HasAttribute does not see a set field",
         file="search/search_context.hpp",
         old="      if ((set_ & FieldOf(key)) != 0) {\n        return true;",
         new="      if ((set_ & FieldOf(key)) != 0 && false) {\n"
             "        return true;"),
    dict(id="i6", what="vertex info: another type under a field's name "
                       "leaves the field set",
         file="search/search_context.hpp",
         old="        Unset(field);\n        in_map_ |= field;\n",
         new="        in_map_ |= field;\n"),
    dict(id="i7", what="vertex info: setting a field keeps the value of "
                       "another type under its name",
         file="search/search_context.hpp",
         old="          attributes->RemoveAttribute(NameOf(field));\n",
         new="          (void)0;\n"),
    dict(id="i8", what="vertex info: writing the parent creates an "
                       "attribute map",
         file="search/search_context.hpp",
         old="      parent_ = parent;\n      MarkSet(kParent);\n",
         new="      parent_ = parent;\n      MarkSet(kParent);\n"
             "      if (!attributes) attributes.reset(new AttributeMap());\n"),
    dict(id="i9", what="vertex info: a moved-from info keeps its fields",
         file="search/search_context.hpp",
         old="      attributes = std::move(other.attributes);\n"
             "      other.Reset();\n",
         new="      attributes = std::move(other.attributes);\n"),
    dict(id="g1", what="graph: RemoveVertex leaves incoming edges",
         file="impl/graph_impl.hpp",
         old="return edge.dst->vertex_id == vtx_id;",
         new="return edge.dst->vertex_id == vtx_id && false;"),
    dict(id="g2", what="graph: RemoveEdge leaves the reverse link",
         file="impl/graph_impl.hpp",
         old="      dst_vertex->vertices_from.remove(src_vertex);\n",
         new="      (void)dst_vertex;\n"),
    dict(id="g3", what="graph: AddUndirectedEdge adds one direction",
         file="impl/graph_impl.hpp",
         old="      AppendEdge(dstate, dst_id, sstate, src_id, trans);\n"
             "    }\n"
             "  } catch",
         new="      AppendEdge(sstate, src_id, dstate, dst_id, trans);\n"
             "    }\n"
             "  } catch"),
    dict(id="g4", what="graph: RemoveVertex stays in successors' incoming lists",
         file="impl/graph_impl.hpp",
         old="      target_vertex->vertices_from.remove(vtx_ptr);\n",
         new="      (void)target_vertex;\n"),
    dict(id="g5", what="graph: AddEdge keeps the old cost of an existing edge",
         file="impl/graph_impl.hpp",
         old="    existing->cost = trans;\n"
             "    return false;",
         new="    (void)existing;\n"
             "    return false;"),
    # --- Graph copy and move
    dict(id="p1", what="graph: copy drops vertices that have no edge",
         file="impl/graph_impl.hpp",
         old="    State state = pair.second->state;\n",
         new="    if (pair.second->edges_to.empty() &&\n"
             "        pair.second->vertices_from.empty()) continue;\n"
             "    State state = pair.second->state;\n"),
    dict(id="p2", what="graph: copy reverses every edge",
         file="impl/graph_impl.hpp",
         old="LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);",
         new="LinkVertices(vertex_map_.at(edge.dst->vertex_id).get(), src, edge.cost);"),
    dict(id="p3", what="graph: move assignment takes nothing",
         file="impl/graph_impl.hpp",
         old="  std::swap(vertex_map_, other.vertex_map_);\n  return *this;",
         new="  (void)other;\n  return *this;"),
    # --- multi-goal search
    dict(id="m1", what="multi-goal: only the first goal counts",
         file="search/search_algorithm.hpp",
         old="goal_ids.insert(goals[i]->vertex_id);",
         new="if (i == 0) goal_ids.insert(goals[i]->vertex_id);"),
    dict(id="m2", what="multi-goal: goal_index is always 0",
         file="search/search_algorithm.hpp",
         old="result.goal_index = i;", new="result.goal_index = 0;"),
    dict(id="m3", what="Dijkstra::SearchMultiGoal drops a goal that is not in "
                       "the graph, and goal_index counts without it",
         file="search/dijkstra.hpp", old=KEEP_GOAL, new=DROP_GOAL),
    dict(id="m4", what="AStar::SearchMultiGoal drops a goal that is not in "
                       "the graph, and goal_index counts without it",
         file="search/astar.hpp", old=KEEP_GOAL, new=DROP_GOAL),
    # --- cost traits
    dict(id="k1", what="context: an unvisited vertex's cost ignores CostTraits",
         file="search/search_context.hpp",
         old="        return member;\n      }\n"
             "      return CostTraits<Transition>::infinity();",
         new="        return member;\n      }\n"
             "      return (std::numeric_limits<Transition>::max)();"),
    dict(id="k2", what="context: the g cost of a vertex it holds nothing for "
                       "ignores CostTraits",
         file="search/search_context.hpp",
         old="    return CostTraits<T>::infinity();\n  }\n\n"
             "  /// Set the parent a search keeps for a vertex",
         new="    return (std::numeric_limits<T>::max)();\n  }\n\n"
             "  /// Set the parent a search keeps for a vertex"),
    dict(id="n1", what="search: a function that copies a cost is noexcept, so "
                       "a copy that throws ends the program",
         file="search/search_strategy.hpp",
         old="    inline Transition GetPriority(const SearchInfo& info) const {",
         new="    inline Transition GetPriority(const SearchInfo& info) const "
             "noexcept {"),
    dict(id="n2", what="multi-goal: a start that is a goal is returned before "
                       "it is taken from the open list",
         file="search/search_algorithm.hpp",
         old="        // Main search loop. A start that is itself a goal is the first\n",
         new="        if (goal_ids.count(start->vertex_id) > 0) {\n"
             "            context.IncrementNodesExpanded();\n"
             "            return start;\n"
             "        }\n"
             "        // Main search loop. A start that is itself a goal is the first\n"),
    dict(id="u1", what="attributes: the name gets its place in the map "
                       "before its value is made",
         file="attributes.hpp",
         old="        Store(key, std::unique_ptr<AttributeBase>(\n"
             "            new AttributeHolder<typename std::remove_cv<T>::type>(\n"
             "                std::move(value))));",
         new="        std::unique_ptr<AttributeBase>& place = attributes_[key];\n"
             "        place = std::unique_ptr<AttributeBase>(\n"
             "            new AttributeHolder<typename std::remove_cv<T>::type>(\n"
             "                std::move(value)));"),
    dict(id="u3", what="attributes: a const temporary is stored under its "
                       "const type",
         file="attributes.hpp",
         old="            new AttributeHolder<typename std::remove_cv<T>::type>(\n"
             "                std::move(value))));",
         new="            new AttributeHolder<T>(\n"
             "                std::move(value))));"),
    dict(id="u2", what="attributes: copy assignment empties the target "
                       "before the copy is complete",
         file="attributes.hpp",
         old="            AttributeMap copy(other);\n"
             "            attributes_.swap(copy.attributes_);",
         new="            attributes_.clear();\n"
             "            for (const auto& pair : other.attributes_) {\n"
             "                Store(pair.first, pair.second->clone());\n"
             "            }"),
    dict(id="q13", what="queue: Push grows the element array before the "
                        "array of positions, so a failed second growth "
                        "leaves the first one longer",
         file="impl/dynamic_priority_queue.hpp",
         old="      position_.resize(size);\n      array_.resize(size);",
         new="      array_.resize(size);\n      position_.resize(size);"),
    dict(id="q14", what="queue: copy assignment changes the target before "
                        "the copy is complete",
         file="impl/dynamic_priority_queue.hpp",
         old="      std::vector<T> array(other.array_);\n"
             "      std::vector<std::size_t*> position(other.position_.size());\n"
             "      Positions positions(other.positions_);\n"
             "      Rebind(array, position, positions, other.element_num_);\n"
             "      Compare = other.Compare;\n"
             "      Clear();\n"
             "      positions_ = std::move(positions);\n"
             "      Rebind(array, position, positions_, other.element_num_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = std::move(array);\n"
             "      position_ = std::move(position);",
         new="      positions_.ReleaseAll(position_, element_num_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = other.array_;\n"
             "      position_.assign(other.position_.size(), nullptr);\n"
             "      positions_ = other.positions_;\n"
             "      Compare = other.Compare;\n"
             "      Rebind(array_, position_, positions_, element_num_);"),
    dict(id="a9", what="A*: the f cost of a successor is the plain sum, "
                       "which does not stop at the largest value of an "
                       "integer cost type",
         file="search/astar.hpp",
         old="            successor_info.SetFCost(f_cost);",
         new="            successor_info.SetFCost(new_g_cost + h_cost);\n"
             "            (void)f_cost;"),
    dict(id="k4", what="context: Clear() drops the entries and keeps the "
                       "start, the counter and the attributes of the "
                       "last search",
         file="search/search_context.hpp",
         old="    Reset();\n    search_data_.clear();",
         new="    touched_.clear();\n    search_data_.clear();"),
    dict(id="k3", what="context: a slot is flagged as listed before it is "
                       "listed, so a failed listing hides it from Reset()",
         file="search/search_context.hpp",
         old="      touched_.push_back(&slot);\n      slot.listed = true;",
         new="      slot.listed = true;\n      touched_.push_back(&slot);"),
    dict(id="t19", what="IsValidTree: a vertex the root does not reach is "
                        "not looked for",
         file="impl/tree_impl.hpp",
         old="  return LevelsBelowRoot() >= 0 && IsConnected();",
         new="  return LevelsBelowRoot() >= 0;"),
    dict(id="t18", what="tree: move assignment exchanges the vertices and "
                        "not the root",
         file="tree.hpp",
         old="    if (this != &other) swap(other);",
         new="    if (this != &other) GraphType::swap(other);"),
    dict(id="t17", what="RemoveSubtree: the edges a parent keeps are assigned",
         file="impl/tree_impl.hpp",
         old="    parent_vertex->edges_to.remove_if([top_id](const Edge& edge) {\n"
             "      return edge.dst->vertex_id == top_id;\n"
             "    });",
         new="    parent_vertex->edges_to.erase(\n"
             "        std::remove_if(parent_vertex->edges_to.begin(),\n"
             "                       parent_vertex->edges_to.end(),\n"
             "                       [top_id](const Edge& edge) {\n"
             "                         return edge.dst->vertex_id == top_id;\n"
             "                       }),\n"
             "        parent_vertex->edges_to.end());"),
    dict(id="g6", what="RemoveUndirectedEdge: an edge from a vertex to itself "
                       "is removed and reported as not removed",
         file="impl/graph_impl.hpp",
         old="  if (src_id == dst_id) return RemoveEdgeById(src_id, dst_id) ? 1 : 0;",
         new="  if (src_id == dst_id) return RemoveEdgeById(src_id, dst_id) ? 0 : 0;"),
    dict(id="w5", what="RemoveUndirectedEdge: one direction removed is "
                       "reported as none",
         file="impl/graph_impl.hpp",
         old="  return forward + backward;",
         new="  return forward + backward == 2 ? 2 : 0;"),
    dict(id="w6", what="tree: RemoveUndirectedEdge reports a removal as none",
         file="tree.hpp",
         old="    return GraphType::RemoveEdge(sstate, dstate) ? 1 : 0;",
         new="    return GraphType::RemoveEdge(sstate, dstate) ? 0 : 0;"),
    # --- What a function of Graph leaves behind when it fails
    dict(id="x1", what="graph: a failed AddEdge leaves the edge without the "
                       "entry in its destination",
         file="impl/graph_impl.hpp",
         old="    src->edges_to.pop_back();\n", new=""),
    dict(id="x2", what="graph: a failed AddEdge leaves the vertex it added",
         file="impl/graph_impl.hpp",
         old="  } catch (...) {\n"
             "    if (dst_is_new) vertex_map_.erase(dst_id);\n"
             "    if (src_is_new) vertex_map_.erase(src_id);\n",
         new="  } catch (...) {\n"
             "    if (dst_is_new) vertex_map_.erase(dst_id);\n"
             "    (void)src_is_new;\n"),
    dict(id="x3", what="graph: AddUndirectedEdge overwrites the cost of the "
                       "direction that exists before it adds the other",
         file="impl/graph_impl.hpp",
         old="    if (backward == nullptr) AppendEdge(",
         new="    forward->cost = trans;\n"
             "    if (backward == nullptr) AppendEdge("),
    dict(id="x4", what="graph: a failed AddUndirectedEdge leaves its first edge",
         file="impl/graph_impl.hpp",
         old="    RemoveEdgeById(src_id, dst_id);\n"
             "    if (dst_is_new)",
         new="    if (dst_is_new)"),
    dict(id="x5", what="graph: AddEdgeWithResult reports a failure as false",
         file="impl/graph_impl.hpp",
         old="  return InsertEdge(from, from_id, to, to_id, trans);\n",
         new="  try {\n"
             "    return InsertEdge(from, from_id, to, to_id, trans);\n"
             "  } catch (...) {\n"
             "    return false;\n"
             "  }\n"),
    dict(id="x6", what="tree: AddEdgeWithResult reports a failure as a "
                       "refused edge",
         file="impl/tree_impl.hpp",
         old="  } catch (const StructureViolationError&) {",
         new="  } catch (...) {"),
    dict(id="x7", what="graph: ValidateStructure accepts a source listed "
                       "by a vertex it has no edge to",
         file="graph.hpp",
         old="        if (!has_edge) {",
         new="        if (((void)has_edge, false)) {"),
    dict(id="x8", what="graph: ValidateStructure accepts two edges from one "
                       "vertex to another",
         file="graph.hpp",
         old="        if (edges_to_dst != 1) {", new="        if (false) {"),
    dict(id="x9", what="graph: ValidateStructure accepts a source listed twice",
         file="graph.hpp",
         old="        if (listed != 1) {", new="        if (listed == 0) {"),
    dict(id="x10", what="graph: ValidateStructure accepts an edge that names "
                        "another vertex as its source",
         file="graph.hpp",
         old="        if (edge.src != vertex) {", new="        if (false) {"),
    # --- Tree
    dict(id="t1", what="tree: GetVertexDepth off by one",
         file="impl/tree_impl.hpp",
         old="  int32_t depth = 0;\n  while (!current->vertices_from.empty()) {",
         new="  int32_t depth = 1;\n  while (!current->vertices_from.empty()) {"),
    dict(id="t2", what="tree: GetTreeHeight does not count a level",
         file="impl/tree_impl.hpp",
         old="std::make_pair(static_cast<const Vertex*>(edge.dst), depth + 1)",
         new="std::make_pair(static_cast<const Vertex*>(edge.dst), depth)"),
    dict(id="t3", what="tree: a removed root comes back with its id",
         file="impl/tree_impl.hpp",
         old="  if (RootVertexPtr() == nullptr) has_root_ = false;\n",
         new=""),
    dict(id="t4", what="tree: an edge into the root does not move the root",
         file="impl/tree_impl.hpp",
         old="if (tree_empty || dst_is_root) {",
         new="if (tree_empty || (dst_is_root && false)) {"),
    dict(id="t5", what="tree: GetSubtreeSize leaves out the vertex itself",
         file="impl/tree_impl.hpp",
         old="  size_t count = 1; // Count the root of the subtree",
         new="  size_t count = 0; // Count the root of the subtree"),
    dict(id="t6", what="tree: a second parent is accepted",
         file="impl/tree_impl.hpp",
         old="    if (!dst->vertices_from.empty()) {",
         new="    if (false) {"),
    dict(id="t7", what="tree: an edge that closes a cycle is accepted",
         file="impl/tree_impl.hpp",
         old="if (v == dst || ++steps > GraphType::vertex_map_.size()) {",
         new="if (++steps > GraphType::vertex_map_.size()) {"),
    dict(id="t8", what="tree: the root moves to the edge's source, not the top "
                       "of its branch",
         file="impl/tree_impl.hpp",
         old="root_id_ = (src_top != nullptr) ? src_top->vertex_id : src_id;",
         new="root_id_ = (src_top != nullptr && false) ? src_top->vertex_id "
             ": src_id;"),
    dict(id="t9", what="tree: the batch form adds edges unchecked",
         file="impl/tree_impl.hpp",
         old="    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));",
         new="    GraphType::AddEdge(std::get<0>(edge), std::get<1>(edge), "
             "std::get<2>(edge));"),
    dict(id="t10", what="tree: the depth query follows a parent cycle without end",
         file="impl/tree_impl.hpp",
         old="    if (depth >= vertex_count) return -1;",
         new="    if (depth >= vertex_count && false) return -1;"),
    dict(id="t11", what="tree: swap exchanges the vertices and leaves the roots",
         file="tree.hpp",
         old="    std::swap(root_id_, other.root_id_);\n", new=""),
    # The replacement gives a wrong vertex, not a read of the empty list: that
    # read is undefined, and with libstdc++ it gives a null pointer, which is
    # the right answer (docs/LESSONS.md).
    dict(id="t12", what="tree: the top of a detached branch is given as its "
                        "own parent",
         file="impl/tree_impl.hpp",
         old="  if (&(*vtx) == RootVertexPtr() || vtx->vertices_from.empty()) {\n"
             "    return nullptr;\n  }\n"
             "  return vtx->vertices_from.front();",
         new="  if (&(*vtx) == RootVertexPtr()) {\n"
             "    return nullptr;\n  }\n"
             "  return vtx->vertices_from.empty() ? &(*vtx)\n"
             "                                    : vtx->vertices_from.front();"),
    dict(id="t13", what="tree: a vertex of a detached branch reports a depth",
         file="impl/tree_impl.hpp",
         old="  return current == root ? depth : -1;",
         new="  return depth;"),
    dict(id="t14", what="tree: a vertex met twice from the root is not reported",
         file="impl/tree_impl.hpp",
         old="      if (!met.insert(edge.dst).second) return -1;",
         new="      if (!met.insert(edge.dst).second) continue;"),
    dict(id="t16", what="tree: RemoveSubtree removes the edge above the "
                        "subtree before it has listed the subtree",
         file="impl/tree_impl.hpp",
         old="  Vertex* top = &(*vtx);\n",
         new="  Vertex* top = &(*vtx);\n"
             "  for (auto* above : top->vertices_from) {\n"
             "    above->edges_to.remove_if([top](const Edge& edge) {\n"
             "      return edge.dst == top;\n"
             "    });\n"
             "  }\n"),
    dict(id="t15", what="tree: the height query calls itself once for each level",
         file="impl/tree_impl.hpp",
         old="  return LevelsBelowRoot();\n}",
         new="  struct Walk {\n"
             "    static int32_t Below(const Vertex* v) {\n"
             "      int32_t most = 0;\n"
             "      for (const auto& edge : v->edges_to) {\n"
             "        most = (std::max)(most, Below(edge.dst) + 1);\n"
             "      }\n"
             "      return most;\n"
             "    }\n"
             "  };\n"
             "  const Vertex* top = RootVertexPtr();\n"
             "  return top == nullptr ? 0 : Walk::Below(top);\n}"),
    # --- The interface of 4.0.0 (docs/adr/0017)
    dict(id="w1", what="graph: GetEdgeWeight gives a cost of zero for an "
                       "edge that is not there",
         file="impl/graph_impl.hpp",
         old="  // A cost of Transition{} here would read as an edge of cost 0\n"
             "  throw ElementNotFoundError(",
         new="  if (true) return Transition{};\n"
             "  throw ElementNotFoundError("),
    dict(id="w2", what="graph: AddEdgeWithResult calls an edge that was "
                       "there new",
         file="impl/graph_impl.hpp",
         old="  return InsertEdge(from, from_id, to, to_id, trans);\n",
         new="  return InsertEdge(from, from_id, to, to_id, trans) || true;\n"),
    dict(id="w3", what="graph: AddUndirectedEdgeWithResult calls an edge new "
                       "when one direction was there",
         file="impl/graph_impl.hpp",
         old="    return false;\n"
             "  }\n"
             "\n"
             "  // The first of the two edges",
         new="    return backward == nullptr;\n"
             "  }\n"
             "\n"
             "  // The first of the two edges"),
    dict(id="w4", what="graph: AddUndirectedEdgeWithResult does not look at "
                       "the direction back",
         file="impl/graph_impl.hpp",
         old="  return backward == nullptr;\n",
         new="  return true;\n"),
    dict(id="w7", what="graph: a const vertex iterator never equals another",
         file="graph.hpp",
         old="      return a.iter_ == b.iter_;",
         new="      return a.iter_ == b.iter_ && false;"),
    dict(id="w8", what="edge: the destination of a const edge is its source",
         file="edge.hpp",
         old="  const VertexType* GetDestination() const noexcept { return dst; }",
         new="  const VertexType* GetDestination() const noexcept { return src; }"),
    dict(id="w9", what="edge: SetCost sets nothing",
         file="edge.hpp",
         old="  void SetCost(Transition new_cost) { cost = std::move(new_cost); }",
         new="  void SetCost(Transition new_cost) { (void)new_cost; }"),
    dict(id="w10", what="tree: a const tree that has a root reports none",
         file="tree.hpp",
         old="    return const_vertex_iterator(has_root_ ? map.find(root_id_) : map.end());",
         new="    return const_vertex_iterator(has_root_ && map.empty() ? map.find(root_id_) : map.end());"),
    dict(id="w11", what="cost checks: NaN does not count as a cost a search refuses",
         file="impl/cost_checks.hpp",
         old="  return !(cost >= T(0));  // a comparison with NaN is false",
         new="  return cost < T(0);"),
    dict(id="w12", what="cost checks: a negative integer cost is accepted",
         file="impl/cost_checks.hpp",
         old="  return cost < T(0);\n",
         new="  (void)cost;\n  return false;\n"),
    dict(id="w13", what="dijkstra: the strategy accepts every edge cost",
         file="search/dijkstra.hpp",
         old="        return cost_checks::IsUsableEdgeCost(edge_cost);",
         new="        return cost_checks::IsUsableEdgeCost(edge_cost) || true;"),
    dict(id="w14", what="astar: the strategy accepts every edge cost",
         file="search/astar.hpp",
         old="        return cost_checks::IsUsableEdgeCost(edge_cost);",
         new="        return cost_checks::IsUsableEdgeCost(edge_cost) || true;"),
    dict(id="w15", what="search: an edge to a finished vertex is not checked",
         file="search/search_algorithm.hpp",
         old="            if (!strategy.AcceptsEdgeCost(edge.cost)) {",
         new="            if (!context.GetSearchInfo(edge.dst->vertex_id).GetChecked() && !strategy.AcceptsEdgeCost(edge.cost)) {"),
    dict(id="w16", what="graph: ValidateEdgeWeight accepts a negative weight",
         file="graph.hpp",
         old='    if (cost_checks::IsNegativeOrNaN(weight)) return "negative";',
         new='    if (false && cost_checks::IsNegativeOrNaN(weight)) return "negative";'),
    dict(id="w17", what="graph: the check of all edges looks at the first edge of a vertex only",
         file="graph.hpp",
         old="        if (const char* defect = EdgeWeightDefect(edge.cost)) {",
         new="        if (const char* defect = EdgeWeightDefect(vertex_pair.second->edges_to.front().cost)) {"),
    dict(id="w18", what="search context: a parent of id -1 reads as no parent",
         file="search/search_context.hpp",
         old="    bool HasParent() const noexcept { return (set_ & kParent) != 0; }",
         new="    bool HasParent() const noexcept { return (set_ & kParent) != 0 && parent_ != -1; }"),
    dict(id="w19", what="search context: a start of id -1 reads as no start",
         file="search/search_context.hpp",
         old="    return has_start_vertex_;",
         new="    return has_start_vertex_ && start_vertex_id_ != -1;"),
    dict(id="w20", what="search context: ClearParent leaves the parent",
         file="search/search_context.hpp",
         old="    void ClearParent() noexcept { Unset(kParent); }",
         new="    void ClearParent() noexcept {}"),
    dict(id="w21", what="search context: Reset keeps the start vertex",
         file="search/search_context.hpp",
         old="    start_vertex_id_ = -1;\n    has_start_vertex_ = false;\n    // Reset nodes expanded counter",
         new="    start_vertex_id_ = -1;\n    // Reset nodes expanded counter"),
    dict(id="w22", what="search context: a moved context does not take the start vertex",
         file="search/search_context.hpp",
         old="        has_start_vertex_(other.has_start_vertex_),",
         new="        has_start_vertex_(false),"),
    dict(id="w23", what="search context: a move-assigned context does not take the start vertex",
         file="search/search_context.hpp",
         old="      has_start_vertex_ = other.has_start_vertex_;",
         new="      has_start_vertex_ = false;"),
    dict(id="w24", what="search context: a moved-from context keeps its start vertex",
         file="search/search_context.hpp",
         old="    context_attributes_.reset();\n    start_vertex_id_ = -1;\n    has_start_vertex_ = false;",
         new="    context_attributes_.reset();\n    start_vertex_id_ = -1;"),
    dict(id="w25", what="search: the start keeps the parent its strategy wrote",
         file="search/search_algorithm.hpp",
         old="        start_info.ClearParent();  // whatever the strategy wrote",
         new="", count=3),
    dict(id="w26", what="search context: the walk back to the start stops at a vertex of id -1",
         file="search/search_context.hpp",
         old="          !found->second.info.HasParent()) {\n        break;",
         new="          !found->second.info.HasParent() ||\n          found->second.info.GetParent() == -1) {\n        break;"),
    dict(id="w27", what="search context: a vertex without a parent counts as reached when no start is set",
         file="search/search_context.hpp",
         old="    if (!IsStartVertex(goal_id) && !HasParent(goal_id)) {",
         new="    if (has_start_vertex_ && !IsStartVertex(goal_id) && !HasParent(goal_id)) {"),
    dict(id="w28", what="search context: the start is not reached unless it has a parent",
         file="search/search_context.hpp",
         old="    if (!IsStartVertex(goal_id) && !HasParent(goal_id)) {",
         new="    if (!HasParent(goal_id)) {"),
    dict(id="w29", what="search context: the path to a vertex the context holds nothing for throws",
         file="search/search_context.hpp",
         old="    if (!IsStartVertex(goal_id) && !HasParent(goal_id)) {",
         new="    if (!IsStartVertex(goal_id) && !GetSearchInfo(goal_id).HasParent()) {"),
    dict(id="w30", what="vertex info: GetHCost() without a type reads the g cost",
         file="search/search_context.hpp",
         old="    Transition GetHCost() const { return GetCost(kHCost, h_cost_); }",
         new="    Transition GetHCost() const { return GetCost(kGCost, g_cost_); }"),
    dict(id="w31", what="vertex info: SetFCost stores the cost and does not mark it set",
         file="search/search_context.hpp",
         old="    void SetFCost(const Transition& cost) { SetCost(kFCost, f_cost_, cost); }",
         new="    void SetFCost(const Transition& cost) { f_cost_ = cost; }"),
    dict(id="w32", what="search context: GetGCost(id) without a type reads as a cost of zero",
         file="search/search_context.hpp",
         old="    return GetGCost<Transition>(vertex_id);",
         new="    return HasSearchInfo(vertex_id) ? Transition{} : GetGCost<Transition>(vertex_id);"),
    dict(id="w33", what="limits: a limit of zero means no limit",
         file="search/search_context.hpp",
         old="        return max_expansions != kNoLimit || timeout_ms != kNoLimit;",
         new="        return (max_expansions != kNoLimit && max_expansions != 0) || (timeout_ms != kNoLimit && timeout_ms != 0);"),
    dict(id="w34", what="budget: a search is stopped before it expands its start",
         file="search/traversal_support.hpp",
         old="        if (nodes_expanded == 0) {\n            return false;  // no limit keeps the start from expansion\n        }\n",
         new=""),
    dict(id="w35", what="budget: a timeout of zero waits for the clock",
         file="search/traversal_support.hpp",
         old="        return timeout_ms_ == 0 ||\n               (nodes_expanded",
         new="        return (nodes_expanded"),
    dict(id="w36", what="budget: the first question does not read the clock",
         file="search/traversal_support.hpp",
         old="(nodes_expanded % kClockPeriod == 1 && TimedOut());",
         new="(nodes_expanded % kClockPeriod == 0 && TimedOut());"),
    dict(id="w37", what="limits: MaxExpansions leaves a timeout of zero",
         file="search/search_context.hpp",
         old="        SearchLimits limits;\n        limits.max_expansions = n;",
         new="        SearchLimits limits;\n        limits.timeout_ms = 0;\n        limits.max_expansions = n;"),
    dict(id="w38", what="limits: Timeout leaves a maximum of zero expansions",
         file="search/search_context.hpp",
         old="        SearchLimits limits;\n        limits.timeout_ms = ms;",
         new="        SearchLimits limits;\n        limits.max_expansions = 0;\n        limits.timeout_ms = ms;"),
    dict(id="w39", what="search: a null graph pointer is not refused",
         file="search/search_context.hpp",
         old="    if (graph == nullptr) {\n        throw InvalidArgumentError(\"Graph pointer cannot be null\");\n    }",
         new="    (void)graph;"),
    dict(id="w40", what="Dijkstra::SearchWithLimits does not reset the context when the search cannot start",
         file="search/dijkstra.hpp",
         old="        context.Reset();  // also when the search cannot start\n\n        traversal::RequireGraph(graph);\n\n        auto start_it = graph->FindVertex(start);\n        auto goal_it",
         new="        traversal::RequireGraph(graph);\n\n        auto start_it = graph->FindVertex(start);\n        auto goal_it"),
    dict(id="w41", what="AStar::SearchWithLimits does not reset the context when the search cannot start",
         file="search/astar.hpp",
         old="        context.Reset();  // also when the search cannot start\n\n        traversal::RequireGraph(graph);\n\n        auto start_it = graph->FindVertex(start);\n        auto goal_it",
         new="        traversal::RequireGraph(graph);\n\n        auto start_it = graph->FindVertex(start);\n        auto goal_it"),
    dict(id="w42", what="reference form: Dijkstra::SearchWithResult searches from the goal to the start",
         file="search/dijkstra.hpp",
         old="        return SearchWithResult(&graph, context, start, goal, comp);",
         new="        return SearchWithResult(&graph, context, goal, start, comp);"),
    dict(id="w43", what="reference form: Dijkstra::SearchWithLimits drops the limits",
         file="search/dijkstra.hpp",
         old="        return SearchWithLimits(&graph, context, start, goal, limits, comp);",
         new="        (void)limits; return SearchWithLimits(&graph, context, start, goal, SearchLimits::Unlimited(), comp);"),
    dict(id="w44", what="reference form: AStar::SearchWithLimits drops the limits",
         file="search/astar.hpp",
         old="                                std::move(heuristic), limits, comp);",
         new="                                std::move(heuristic), ((void)limits, SearchLimits::Unlimited()), comp);"),
    dict(id="w45", what="Dijkstra::SearchWithLimits drops the limits",
         file="search/dijkstra.hpp",
         old="            ::SearchWithLimits(graph, context, start_it, goal_it, strategy,\n                               limits);",
         new="            ::SearchWithLimits(graph, context, start_it, goal_it, strategy,\n                               ((void)limits, SearchLimits::Unlimited()));"),
    dict(id="w46", what="AStar::SearchWithLimits drops the limits",
         file="search/astar.hpp",
         old="            ::SearchWithLimits(graph, context, start_it, goal_it, strategy,\n                               limits);",
         new="            ::SearchWithLimits(graph, context, start_it, goal_it, strategy,\n                               ((void)limits, SearchLimits::Unlimited()));"),
    dict(id="w47", what="Dijkstra::SearchWithResult searches from the goal to the start",
         file="search/dijkstra.hpp",
         old="        return SearchWithLimits(graph, context, start, goal,\n                                SearchLimits::Unlimited(), comp);",
         new="        return SearchWithLimits(graph, context, goal, start,\n                                SearchLimits::Unlimited(), comp);"),
    dict(id="w48", what="AStar::SearchWithResult searches from the goal to the start",
         file="search/astar.hpp",
         old="        return SearchWithLimits(graph, context, start, goal,\n                                std::move(heuristic),\n                                SearchLimits::Unlimited(), comp);",
         new="        return SearchWithLimits(graph, context, goal, start,\n                                std::move(heuristic),\n                                SearchLimits::Unlimited(), comp);"),
    dict(id="w49", what="reference form: AStar::SearchWithResult searches from the goal to the start",
         file="search/astar.hpp",
         old="        return SearchWithResult(&graph, context, start, goal,\n                                std::move(heuristic), comp);",
         new="        return SearchWithResult(&graph, context, goal, start,\n                                std::move(heuristic), comp);"),
    dict(id="w51", what="Dijkstra accepts a comparator that orders infinity first",
         file="search/dijkstra.hpp",
         old="        this->RequireInfinityComesLast();\n",
         new=""),
    dict(id="w52", what="A* accepts a comparator that orders infinity first",
         file="search/astar.hpp",
         old="        this->RequireInfinityComesLast();\n",
         new=""),
    dict(id="w53", what="the comparator check compares the cost of the empty path with infinity, and refuses every comparator",
         file="search/search_strategy.hpp",
         old="if (cost_comparator_(infinity, no_cost)) {",
         new="if (cost_comparator_(no_cost, infinity)) {"),
    dict(id="w54", what="path cost: a sum that reaches the largest value is accepted",
         file="impl/cost_checks.hpp",
         old="  return edge_cost >= limit - path_cost;",
         new="  return edge_cost > limit - path_cost;"),
    dict(id="w55", what="path cost: no sum of costs is refused",
         file="search/search_strategy.hpp",
         old="        if (ReachesInfinity(path_cost, edge_cost,",
         new="        if (false && ReachesInfinity(path_cost, edge_cost,"),
    dict(id="w56", what="path cost: a sum one below the largest value is refused",
         file="impl/cost_checks.hpp",
         old="  return edge_cost >= limit - path_cost;",
         new="  return edge_cost >= limit - path_cost - 1;"),
    dict(id="w57", what="path cost: the message names the vertex whose id is one below that of the vertex the edge leads to",
         file="search/dijkstra.hpp",
         old="            current_g_cost, edge_cost, successor_vertex->vertex_id);",
         new="            current_g_cost, edge_cost, successor_vertex->vertex_id - 1);"),
    dict(id="w58", what="A*: the estimate of an integer cost type is added without a limit",
         file="impl/cost_checks.hpp",
         old="  if (estimate > T(0) &&\n      path_cost > (std::numeric_limits<T>::max)() - estimate) {",
         new="  if (false && estimate > T(0) &&\n      path_cost > (std::numeric_limits<T>::max)() - estimate) {"),
    dict(id="w59", what="A*: an estimate that passes the largest value stops one below it",
         file="impl/cost_checks.hpp",
         old="      path_cost > (std::numeric_limits<T>::max)() - estimate) {\n    return (std::numeric_limits<T>::max)();",
         new="      path_cost > (std::numeric_limits<T>::max)() - estimate) {\n    return (std::numeric_limits<T>::max)() - 1;"),
    dict(id="w60", what="path sum: a sum above the range of a signed type is returned",
         file="impl/cost_checks.hpp",
         old="  return b > T(0) ? a > (std::numeric_limits<T>::max)() - b\n",
         new="  return b > T(0) ? false\n"),
    dict(id="w61", what="path sum: a sum below the range of a signed type is returned",
         file="impl/cost_checks.hpp",
         old="                  : a < (std::numeric_limits<T>::min)() - b;",
         new="                  : false;"),
    dict(id="w62", what="path sum: a sum above the range of an unsigned type is returned",
         file="impl/cost_checks.hpp",
         old="  return a > (std::numeric_limits<T>::max)() - b;\n}\n\ntemplate <typename T>\ninline typename std::enable_if<!IsCheckedInteger<T>::value, bool>::type\nSumOutOfRange",
         new="  return a > (std::numeric_limits<T>::max)() - b && false;\n}\n\ntemplate <typename T>\ninline typename std::enable_if<!IsCheckedInteger<T>::value, bool>::type\nSumOutOfRange"),
    dict(id="w63", what="path sum: a sum that equals the largest value is refused",
         file="impl/cost_checks.hpp",
         old="  return b > T(0) ? a > (std::numeric_limits<T>::max)() - b\n",
         new="  return b > T(0) ? a >= (std::numeric_limits<T>::max)() - b\n"),
    dict(id="w64", what="path sum: a sum that equals the smallest value is refused",
         file="impl/cost_checks.hpp",
         old="                  : a < (std::numeric_limits<T>::min)() - b;",
         new="                  : a <= (std::numeric_limits<T>::min)() - b;"),
    dict(id="w65", what="path sum: the cost of a path is added without a check",
         file="search/search_context.hpp",
         old="        if (cost_checks::SumOutOfRange(total, edge->cost)) {",
         new="        if (cost_checks::SumOutOfRange(total, edge->cost) && false) {"),
    dict(id="w66", what="A* multi-goal: the estimate is the largest over the goals",
         file="search/astar.hpp",
         old="if (first || this->cost_comparator_(estimate, smallest)) {",
         new="if (first || this->cost_comparator_(smallest, estimate)) {"),
    dict(id="w67", what="A* multi-goal: the estimate is that of the first goal",
         file="search/astar.hpp",
         old="if (first || this->cost_comparator_(estimate, smallest)) {",
         new="if (first) {"),
    dict(id="w68", what="A* multi-goal: the estimate is that of the last goal",
         file="search/astar.hpp",
         old="if (first || this->cost_comparator_(estimate, smallest)) {",
         new="if (true || first) {"),
    dict(id="w69", what="A* multi-goal: a goal outside the graph is estimated",
         file="search/astar.hpp",
         old="            if (goal == no_vertex_) continue;\n",
         new=""),
    dict(id="w70", what="AStar::SearchMultiGoal gives its strategy no goals",
         file="search/astar.hpp",
         old="            strategy(std::move(heuristic), comp, &goal_iters,",
         new="            strategy(std::move(heuristic), comp, static_cast<const std::vector<vertex_iterator>*>(nullptr),"),
    dict(id="w71", what="queue: Pop on an empty queue returns a default-constructed element",
         file="impl/dynamic_priority_queue.hpp",
         old='    if (Empty()) ThrowEmpty("Pop");',
         new="    if (Empty()) return T();"),
    dict(id="w72", what="queue: Peek on an empty queue returns a default-constructed element",
         file="impl/dynamic_priority_queue.hpp",
         old='    if (Empty()) ThrowEmpty("Peek");',
         new="    if (Empty()) return T();"),
    dict(id="w73", what="queue: Pop throws for a queue that holds one element",
         file="impl/dynamic_priority_queue.hpp",
         old='    if (Empty()) ThrowEmpty("Pop");',
         new='    if (element_num_ <= 1) ThrowEmpty("Pop");'),
    dict(id="w74", what="queue: Peek throws for a queue that holds one element",
         file="impl/dynamic_priority_queue.hpp",
         old='    if (Empty()) ThrowEmpty("Peek");',
         new='    if (element_num_ <= 1) ThrowEmpty("Peek");'),
    dict(id="w75", what="queue: the message of Peek names Pop",
         file="impl/dynamic_priority_queue.hpp",
         old='    if (Empty()) ThrowEmpty("Peek");',
         new='    if (Empty()) ThrowEmpty("Pop");'),
    dict(id="w76", what="tree: AddRoot refuses every tree that is not empty",
         file="impl/tree_impl.hpp",
         old="  if (RootVertexPtr() != nullptr) return GraphType::vertex_end();\n\n  const int64_t state_id =",
         new="  if (!GraphType::vertex_map_.empty()) return GraphType::vertex_end();\n\n  const int64_t state_id ="),
    dict(id="w77", what="tree: AddRoot makes a vertex that has a parent the root",
         file="impl/tree_impl.hpp",
         old="  } else if (!root->vertices_from.empty()) {\n    // A vertex of a detached branch that has a parent: a root has none\n    return GraphType::vertex_end();\n  }",
         new="  }"),
    dict(id="w78", what="tree: AddRoot replaces the root of a tree that has one",
         file="impl/tree_impl.hpp",
         old="  if (RootVertexPtr() != nullptr) return GraphType::vertex_end();\n\n  const int64_t state_id =",
         new="  const int64_t state_id ="),
    dict(id="w79", what="tree: AddRoot refuses the top of a detached branch",
         file="impl/tree_impl.hpp",
         old="  } else if (!root->vertices_from.empty()) {",
         new="  } else {"),
    dict(id="w80", what="attributes: an array of characters is stored with its '\\0' and what follows",
         file="attributes.hpp",
         old="        SetAttribute(key, std::string(value, std::find(value, value + N, '\\0')));",
         new="        SetAttribute(key, std::string(value, value + N));"),
    dict(id="w81", what="attributes: an array of characters is read past its end",
         file="attributes.hpp",
         old="        SetAttribute(key, std::string(value, std::find(value, value + N, '\\0')));",
         new="        SetAttribute(key, std::string(value));"),
    # --- Review round 7
    dict(id="w82", what="search_algorithm: a search with nothing left to expand reports its limit",
         file="search/search_algorithm.hpp",
         old="        // The open list ran empty, or a limit stopped the search\n"
             "        return graph->vertex_end();",
         new="        limit_reached = budget.Exhausted(context.GetNodesExpanded());\n"
             "        return graph->vertex_end();"),
    dict(id="w83", what="bfs: a search with nothing left to expand reports its limit",
         file="search/bfs.hpp",
         old="        // No goal reached\n"
             "        return graph->vertex_end();",
         new="        limit_reached = budget.Exhausted(context.GetNodesExpanded());\n"
             "        return graph->vertex_end();"),
    dict(id="w84", what="dfs: a search with nothing left to expand reports its limit",
         file="search/dfs.hpp",
         old="            stack.emplace_back(next, next->edges_to.begin());\n"
             "        }\n"
             "        return graph->vertex_end();",
         new="            stack.emplace_back(next, next->edges_to.begin());\n"
             "        }\n"
             "        limit_reached = budget.Exhausted(context.GetNodesExpanded());\n"
             "        return graph->vertex_end();"),
    # --- Review round 8
    dict(id="w85", what="tree: the parent a const tree gives is the vertex itself",
         file="impl/tree_impl.hpp",
         old="GetParentVertex(int64_t state_id) const {\n"
             "  const Vertex* parent = ParentVertexPtr(state_id);\n"
             "  return parent == nullptr ? GraphType::vertex_end()\n"
             "                           : GraphType::FindVertex(parent->vertex_id);",
         new="GetParentVertex(int64_t state_id) const {\n"
             "  const Vertex* parent = ParentVertexPtr(state_id);\n"
             "  return parent == nullptr ? GraphType::vertex_end()\n"
             "                           : GraphType::FindVertex(state_id);"),
    dict(id="w86", what="vertex: a const vertex lists the sources of its edges as neighbours",
         file="impl/vertex_impl.hpp",
         old="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n"
             "    nbs.push_back(it->dst);",
         new="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n"
             "    nbs.push_back(it->src);"),
    dict(id="w87", what="search_context: a cost field is unset before the map has taken the attribute of its name",
         file="search/search_context.hpp",
         old="      if (!attributes) {\n"
             "        attributes.reset(new AttributeMap());\n"
             "      }\n"
             "      attributes->SetAttribute(key, value);\n"
             "      if (field != 0) {",
         new="      if (field != 0) Unset(field);\n"
             "      if (!attributes) {\n"
             "        attributes.reset(new AttributeMap());\n"
             "      }\n"
             "      attributes->SetAttribute(key, value);\n"
             "      if (field != 0) {"),
    # --- Review round 9
    dict(id="w88", what="budget: the clock is read every fiftieth expansion",
         file="search/traversal_support.hpp",
         old="kClockPeriod = 100", new="kClockPeriod = 50"),
    dict(id="w89", what="graph: ValidateStructure accepts an edge to a vertex the graph does not hold",
         file="graph.hpp",
         old="        if (destination == neighbours.end()) {",
         new="        if (destination == neighbours.end() && edge.dst != nullptr) {\n"
             "          continue;\n        }\n"
             "        if (destination == neighbours.end()) {"),
    dict(id="w90", what="graph: ValidateStructure takes a vertex of another graph for its own of the same id",
         file="graph.hpp",
         old="        if (destination == neighbours.end()) {",
         new="        if (destination == neighbours.end() && edge.dst != nullptr &&\n"
             "            vertex_map_.count(edge.dst->vertex_id) != 0) {\n"
             "          continue;\n        }\n"
             "        if (destination == neighbours.end()) {"),
    # --- Review round 10
    dict(id="w91", what="context counter: a value of another type is read as no counter and overwritten",
         file="search/search_context.hpp",
         old="        HasContextAttribute(key) ? GetContextAttribute<int64_t>(key) : 0;",
         new="        GetContextAttributeOr<int64_t>(key, 0);"),
    dict(id="w92", what="context counter: a counter at the largest value is added to",
         file="search/search_context.hpp",
         old="    if (current == (std::numeric_limits<int64_t>::max)()) {\n      throw std::overflow_error(",
         new="    if (false && current == (std::numeric_limits<int64_t>::max)()) {\n      throw std::overflow_error("),
    dict(id="w93", what="context: Reserve does not reserve the table",
         file="search/search_context.hpp",
         old="    search_data_.reserve(n);\n    touched_.reserve(n);",
         new="    touched_.reserve(n);"),
    dict(id="w94", what="context: Reserve does not reserve the list of touched entries",
         file="search/search_context.hpp",
         old="    search_data_.reserve(n);\n    touched_.reserve(n);",
         new="    search_data_.reserve(n);"),
    dict(id="w95", what="graph: reserve does nothing",
         file="graph.hpp",
         old="  void reserve(size_t n) { vertex_map_.reserve(n); }",
         new="  void reserve(size_t n) { (void)n; }"),
    dict(id="w96", what="context: ResetNodesExpanded leaves the count",
         file="search/search_context.hpp",
         old="  void ResetNodesExpanded() noexcept {\n    nodes_expanded_ = 0;",
         new="  void ResetNodesExpanded() noexcept {"),
    dict(id="w97", what="graph: GetVertexSafe returns some vertex, not the one of the id",
         file="graph.hpp",
         old="  Vertex& GetVertexSafe(int64_t vertex_id) {\n"
             "    auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", vertex_id);\n"
             "    }\n"
             "    return *vertex;",
         new="  Vertex& GetVertexSafe(int64_t vertex_id) {\n"
             "    auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", vertex_id);\n"
             "    }\n"
             "    return *vertex_map_.begin()->second;"),
    dict(id="w98", what="graph: GetVertexSafe of a const graph returns some vertex, not the one of the id",
         file="graph.hpp",
         old="    const auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", vertex_id);\n"
             "    }\n"
             "    return *vertex;",
         new="    const auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", vertex_id);\n"
             "    }\n"
             "    return *vertex_map_.begin()->second;"),
    dict(id="w99", what="attributes: IsEmpty is true for a map that holds an attribute",
         file="attributes.hpp",
         old="        return attributes_.empty();",
         new="        return true || attributes_.empty();"),
    dict(id="w100", what="vertex info: a copy assignment copies the fields before the allocation that can fail",
         file="search/search_context.hpp",
         old="      std::unique_ptr<AttributeMap> copy;\n"
             "      if (other.attributes) {\n"
             "        copy.reset(new AttributeMap(*other.attributes));\n"
             "      }\n"
             "      CopyFieldsFrom(other);",
         new="      CopyFieldsFrom(other);\n"
             "      std::unique_ptr<AttributeMap> copy;\n"
             "      if (other.attributes) {\n"
             "        copy.reset(new AttributeMap(*other.attributes));\n"
             "      }"),
    dict(id="w101", what="search: equal priorities ordered by the addresses of the vertices, which differ from one build of a graph to the next",
         file="search/search_algorithm.hpp",
         old="return x.vertex->vertex_id < y.vertex->vertex_id;",
         new="return std::less<const void*>()(&*x.vertex, &*y.vertex);"),
    # --- An infinite edge cost (ADR 0019)
    dict(id="w102", what="cost checks: Dijkstra and A* take an edge of infinite cost for one they can use",
         file="impl/cost_checks.hpp",
         old="  return !cost_checks::IsNegativeOrNaN(cost) && !cost_checks::IsInfinite(cost);",
         new="  return !cost_checks::IsNegativeOrNaN(cost);"),
    dict(id="w103", what="cost checks: Dijkstra and A* take an edge of negative or NaN cost for one they can use",
         file="impl/cost_checks.hpp",
         old="  return !cost_checks::IsNegativeOrNaN(cost) && !cost_checks::IsInfinite(cost);",
         new="  return !cost_checks::IsInfinite(cost);"),
    # --- The timeout of a depth-first search between two expansions (ADR 0020)
    dict(id="w104", what="dfs: the timeout is not asked at an edge the search passes over",
         file="search/dfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++steps_between_expansions)) {",
         new="                if (false && budget.TimedOutBetweenExpansions(++steps_between_expansions)) {"),
    dict(id="w152", what="dfs: the timeout is not asked at a step back to the parent",
         file="search/dfs.hpp",
         old="                if (!stack.empty() &&\n"
             "                    budget.TimedOutBetweenExpansions(++steps_between_expansions)) {",
         new="                if (false) {"),
    dict(id="w153", what="dfs: the timeout is asked at the last step back, which ends the search",
         file="search/dfs.hpp",
         old="                if (!stack.empty() &&\n"
             "                    budget.TimedOutBetweenExpansions(++steps_between_expansions)) {",
         new="                if (budget.TimedOutBetweenExpansions(++steps_between_expansions)) {"),
    dict(id="w154", what="dfs: a stop at a step back to the parent is not reported",
         file="search/dfs.hpp",
         old="++steps_between_expansions)) {\n"
             "                    limit_reached = true;\n"
             "                    break;\n"
             "                }\n"
             "                continue;\n"
             "            }\n"
             "            const auto& edge",
         new="++steps_between_expansions)) {\n"
             "                    limit_reached = false;\n"
             "                    break;\n"
             "                }\n"
             "                continue;\n"
             "            }\n"
             "            const auto& edge"),
    dict(id="w108", what="dfs: a stop at an edge the search passes over is not reported",
         file="search/dfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++steps_between_expansions)) {\n"
             "                    limit_reached = true;\n",
         new="                if (budget.TimedOutBetweenExpansions(++steps_between_expansions)) {\n"
             "                    limit_reached = false;\n"),
    dict(id="w105", what="budget: between two expansions the timeout never counts as passed",
         file="search/traversal_support.hpp",
         old="               steps % kClockPeriod == 0 && TimedOut();",
         new="               steps % kClockPeriod == 0 && TimedOut() && false;"),
    dict(id="w106", what="budget: between two expansions the clock is read at every step",
         file="search/traversal_support.hpp",
         old="               steps % kClockPeriod == 0 && TimedOut();",
         new="               ((void)steps, TimedOut());"),
    dict(id="w107", what="budget: between two expansions the clock is read when there is no timeout",
         file="search/traversal_support.hpp",
         old="        return timeout_ms_ != SearchLimits::kNoLimit &&\n               steps",
         new="        return steps"),
    # --- Small public functions: an iterator, an equality, a form that takes a
    # state, an accessor, and what a search leaves in its context
    dict(id="w109", what='graph: the post-increment of a const vertex iterator returns the advanced iterator',
         file="graph.hpp",
         old="const_vertex_iterator operator++(int) { const_vertex_iterator tmp(*this); ++iter_; return tmp; }",
         new="const_vertex_iterator operator++(int) { ++iter_; return *this; }"),
    dict(id="w110", what='graph: the post-increment of a vertex iterator returns the advanced iterator',
         file="graph.hpp",
         old="    vertex_iterator operator++(int) { vertex_iterator tmp(*this); ++iter_; return tmp; }",
         new="    vertex_iterator operator++(int) { ++iter_; return *this; }"),
    dict(id="w111", what='graph: swap of a const vertex iterator does nothing',
         file="graph.hpp",
         old='void swap(const_vertex_iterator& other) noexcept {\n'
             '      std::swap(iter_, other.iter_);',
         new='void swap(const_vertex_iterator& other) noexcept {\n'
             '      (void)other;'),
    dict(id="w112", what='graph: swap of a vertex iterator does nothing',
         file="graph.hpp",
         old='void swap(vertex_iterator& other) noexcept {\n'
             '      std::swap(iter_, other.iter_);',
         new='void swap(vertex_iterator& other) noexcept {\n'
             '      (void)other;'),
    dict(id="w113", what='graph: vertex_iterator::Equal is true for any two iterators',
         file="impl/graph_impl.hpp",
         old="  return a->vertex_id == b->vertex_id;",
         new="  (void)a; (void)b; return true;"),
    dict(id="w114", what='graph: vertex_iterator::Hash hashes the address of the iterator object',
         file="impl/graph_impl.hpp",
         old="  return std::hash<int64_t>()(iter->vertex_id);",
         new="  return std::hash<const void*>()(&iter);"),
    dict(id="w115", what='graph: GetVertex by state returns null',
         file="graph.hpp",
         old='  Vertex* GetVertex(T state) {\n'
             '    return GetVertex(GetStateIndex(state));',
         new='  Vertex* GetVertex(T state) {\n'
             '    (void)state; return nullptr;'),
    dict(id="w116", what='graph: GetVertex by state of a const graph returns null',
         file="graph.hpp",
         old='  const Vertex* GetVertex(T state) const {\n'
             '    return GetVertex(GetStateIndex(state));',
         new='  const Vertex* GetVertex(T state) const {\n'
             '    (void)state; return nullptr;'),
    dict(id="w117", what='vertex: any two vertices are equal',
         file="impl/vertex_impl.hpp",
         old="  return vertex_id == other.vertex_id;",
         new="  (void)other; return true;"),
    dict(id="w118", what='vertex: no two vertices are equal',
         file="impl/vertex_impl.hpp",
         old="  return vertex_id == other.vertex_id;",
         new="  (void)other; return false;"),
    dict(id="w119", what='edge: two edges with different sources are equal',
         file="impl/edge_impl.hpp",
         old="  if (src == other.src && dst == other.dst && cost == other.cost) return true;",
         new="  if (dst == other.dst && cost == other.cost) return true;"),
    dict(id="w120", what='tree: AddEdgeWithResult adds the vertices that are missing',
         file="impl/tree_impl.hpp",
         old='  if (GraphType::FindVertex(from) == GraphType::vertex_end() ||\n'
             '      GraphType::FindVertex(to) == GraphType::vertex_end()) {\n'
             '    return false;\n'
             '  }\n',
         new=""),
    dict(id="w121", what='tree: IsValidTree accepts a vertex with two parents',
         file="impl/tree_impl.hpp",
         old="      if (it->vertices_from.size() != 1) return false;",
         new="      if (it->vertices_from.empty()) return false;"),
    dict(id="w122", what='tree: IsValidTree accepts a root that has a parent',
         file="impl/tree_impl.hpp",
         old="      if (!it->vertices_from.empty()) return false;",
         new=""),
    dict(id="w123", what='tree: GetChildren by state returns no child',
         file="tree.hpp",
         old="    return GetChildren(GraphType::GetStateIndex(state));",
         new="    (void)state; return std::vector<const_vertex_iterator>();"),
    dict(id="w124", what='tree: GetSubtreeSize by state returns 0',
         file="tree.hpp",
         old="    return GetSubtreeSize(GraphType::GetStateIndex(state));",
         new="    (void)state; return 0;"),
    dict(id="w125", what='exceptions: GetCorruptionType returns an empty string',
         file="exceptions.hpp",
         old="    const std::string& GetCorruptionType() const noexcept { return corruption_type_; }",
         new="    const std::string& GetCorruptionType() const noexcept { static const std::string none; return none; }"),
    dict(id="w126", what='exceptions: an ElementNotFoundError made with a message has the id 0',
         file="exceptions.hpp",
         old="          element_id_(-1), element_type_(element_type) {}",
         new="          element_id_(0), element_type_(element_type) {}"),
    dict(id="w127", what='result: PathResult::empty is false for an empty path',
         file="search/search_context.hpp",
         old='    bool empty() const noexcept { return path.empty(); }\n'
             '\n'
             '    /// Get path length (number of waypoints)',
         new='    bool empty() const noexcept { return false; }\n'
             '\n'
             '    /// Get path length (number of waypoints)'),
    dict(id="w128", what='result: PathResult::size is 0',
         file="search/search_context.hpp",
         old='    /// Get path length (number of waypoints)\n'
             '    size_t size() const noexcept { return path.size(); }',
         new='    /// Get path length (number of waypoints)\n'
             '    size_t size() const noexcept { return 0; }'),
    dict(id="w129", what='result: MultiGoalResult::empty is false for an empty path',
         file="search/search_context.hpp",
         old='    /// Check if path is empty\n'
             '    bool empty() const noexcept { return path.empty(); }',
         new='    /// Check if path is empty\n'
             '    bool empty() const noexcept { return false; }'),
    dict(id="w130", what='result: MultiGoalResult::size is 0',
         file="search/search_context.hpp",
         old='    /// Get path length\n'
             '    size_t size() const noexcept { return path.size(); }',
         new='    /// Get path length\n'
             '    size_t size() const noexcept { return 0; }'),
    dict(id="w131", what="vertex info: a copy from an info without attributes keeps the target's attributes",
         file="search/search_context.hpp",
         old='      std::unique_ptr<AttributeMap> copy;\n'
             '      if (other.attributes) {\n'
             '        copy.reset(new AttributeMap(*other.attributes));\n'
             '      }\n'
             '      CopyFieldsFrom(other);\n'
             '      attributes = std::move(copy);',
         new='      if (other.attributes) {\n'
             '        std::unique_ptr<AttributeMap> copy(new AttributeMap(*other.attributes));\n'
             '        CopyFieldsFrom(other);\n'
             '        attributes = std::move(copy);\n'
             '      } else {\n'
             '        CopyFieldsFrom(other);\n'
             '      }'),
    dict(id="w132", what='context: move assignment leaves the context attributes behind',
         file="search/search_context.hpp",
         old='      context_attributes_ = std::move(other.context_attributes_);\n',
         new=""),
    dict(id="w133", what='context: move assignment leaves the multi-goal flag behind',
         file="search/search_context.hpp",
         old='      nodes_expanded_ = other.nodes_expanded_;\n'
             '      is_multi_goal_search_ = other.is_multi_goal_search_;\n'
             '      other.ClearAfterMove();',
         new='      nodes_expanded_ = other.nodes_expanded_;\n'
             '      other.ClearAfterMove();'),
    dict(id="w134", what='context: move construction leaves the context attributes behind',
         file="search/search_context.hpp",
         old='        context_attributes_(std::move(other.context_attributes_)),\n'
             '        start_vertex_id_(other.start_vertex_id_),',
         new='        context_attributes_(),\n'
             '        start_vertex_id_(other.start_vertex_id_),'),
    dict(id="w135", what='context: move construction leaves the multi-goal flag behind',
         file="search/search_context.hpp",
         old='        nodes_expanded_(other.nodes_expanded_),\n'
             '        is_multi_goal_search_(other.is_multi_goal_search_) {',
         new='        nodes_expanded_(other.nodes_expanded_),\n'
             '        is_multi_goal_search_(false) {'),
    dict(id="w136", what='context: a moved-from context keeps its count of expansions',
         file="search/search_context.hpp",
         old='    has_start_vertex_ = false;\n'
             '    nodes_expanded_ = 0;\n'
             '    is_multi_goal_search_ = false;\n'
             '  }',
         new='    has_start_vertex_ = false;\n'
             '    is_multi_goal_search_ = false;\n'
             '  }'),
    dict(id="w137", what='context: a moved-from context keeps its multi-goal flag',
         file="search/search_context.hpp",
         old='    has_start_vertex_ = false;\n'
             '    nodes_expanded_ = 0;\n'
             '    is_multi_goal_search_ = false;\n'
             '  }',
         new='    has_start_vertex_ = false;\n'
             '    nodes_expanded_ = 0;\n'
             '  }'),
    dict(id="w138", what='context: the const GetSearchInfo of a vertex_iterator reads the entry of the next id',
         file="search/search_context.hpp",
         old='  const SearchVertexInfo& GetSearchInfo(vertex_iterator vertex_it) const {\n'
             '    return GetSearchInfo(vertex_it->vertex_id);',
         new='  const SearchVertexInfo& GetSearchInfo(vertex_iterator vertex_it) const {\n'
             '    return GetSearchInfo(vertex_it->vertex_id + 1);'),
    dict(id="w139", what='context: the const GetSearchInfo of a const_vertex_iterator reads the entry of the next id',
         file="search/search_context.hpp",
         old='  const SearchVertexInfo& GetSearchInfo(const_vertex_iterator vertex_it) const {\n'
             '    return GetSearchInfo(vertex_it->vertex_id);',
         new='  const SearchVertexInfo& GetSearchInfo(const_vertex_iterator vertex_it) const {\n'
             '    return GetSearchInfo(vertex_it->vertex_id + 1);'),
    dict(id="w140", what='context: ReconstructPath gives the part of the path before a vertex the graph no longer has',
         file="search/search_context.hpp",
         old='        // If vertex not found, path reconstruction failed\n'
             '        return std::vector<PathState>(); // Return empty path on failure\n'
             '      }\n'
             '    }\n'
             '\n'
             '    return path;',
         new='        break;\n'
             '      }\n'
             '    }\n'
             '\n'
             '    return path;'),
    dict(id="w141", what='context: ReconstructPath with a cost gives the part of the path before a vertex the graph no longer has',
         file="search/search_context.hpp",
         old='      if (vertex_it == graph->vertex_end()) {\n'
             '        // If vertex not found, path reconstruction failed\n'
             '        return std::vector<PathState>(); // Return empty path on failure\n'
             '      }',
         new='      if (vertex_it == graph->vertex_end()) {\n'
             '        break;\n'
             '      }'),
    dict(id="w142", what='context: ReconstructPath with a cost leaves the cost untouched when it gives no path',
         file="search/search_context.hpp",
         old='    path_cost = Transition{};\n'
             '    std::vector<PathState> path;',
         new="    std::vector<PathState> path;"),
    dict(id="w143", what='dijkstra: the start gets no h cost and no f cost',
         file="search/dijkstra.hpp",
         old="        info.SetHCost(Transition{});  // Dijkstra doesn't use heuristic\n"
             '        info.SetFCost(Transition{});  // Same as g_cost for Dijkstra\n',
         new=""),
    dict(id="w144", what='astar: the start gets no h cost',
         file="search/astar.hpp",
         old='        info.SetHCost(h_cost);\n',
         new=""),
    dict(id="w145", what='search: a vertex pushed to the open list is not flagged as in it',
         file="search/search_algorithm.hpp",
         old='        info.SetInOpenList(true);\n',
         new='        (void)info;\n'),
    dict(id="w146", what='queue: the constructor with an indexer drops the indexer',
         file="impl/dynamic_priority_queue.hpp",
         old="  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare,\n"
             "                       const ItemIndexer& indexer)\n"
             "      : Compare(compare), positions_(indexer) {",
         new=DROP_INDEXER +
             "  DynamicPriorityQueue(std::size_t initial_capacity, const Comparator& compare,\n"
             "                       const ItemIndexer& indexer)\n"
             "      : Compare(compare),\n"
             "        positions_(Drop(indexer, HasDefault<ItemIndexer>())) {"),
    dict(id="w147", what='queue: the position store made with an indexer drops the indexer',
         file="impl/dynamic_priority_queue.hpp",
         old="  MapPositions(const ItemIndexer& indexer) : GetItemIndex(indexer) {}",
         new=DROP_INDEXER +
             "  MapPositions(const ItemIndexer& indexer)\n"
             "      : GetItemIndex(Drop(indexer, HasDefault<ItemIndexer>())) {}"),
    dict(id="w148", what='context: the default constructor reserves nothing',
         file="search/search_context.hpp",
         old='  SearchContext() {\n'
             '    Reserve(DEFAULT_RESERVE_SIZE);',
         new="  SearchContext() {"),
    dict(id="w149", what='queue: the default constructor ignores its capacity',
         file="impl/dynamic_priority_queue.hpp",
         old='  DynamicPriorityQueue(std::size_t initial_capacity = 100) {\n'
             '    RequireAlignedStorage();\n'
             '    array_.resize(initial_capacity);\n'
             '    position_.resize(initial_capacity);',
         new='  DynamicPriorityQueue(std::size_t initial_capacity = 100) {\n'
             '    (void)initial_capacity;'),
    dict(id="w150", what='search: a vertex taken from the open list stays flagged as in it',
         file="search/search_algorithm.hpp",
         old='        // Main search loop\n'
             '        while (!openlist.Empty()) {\n'
             '            vertex_iterator current = openlist.Pop().vertex;\n'
             '\n'
             '            auto& current_info = context.GetSearchInfo(current);\n'
             '            current_info.SetInOpenList(false);\n',
         new='        // Main search loop\n'
             '        while (!openlist.Empty()) {\n'
             '            vertex_iterator current = openlist.Pop().vertex;\n'
             '\n'
             '            auto& current_info = context.GetSearchInfo(current);\n'),
    dict(id="w151", what='search with limits: a vertex taken from the open list stays flagged as in it',
         file="search/search_algorithm.hpp",
         old='            }\n'
             '\n'
             '            vertex_iterator current = openlist.Pop().vertex;\n'
             '\n'
             '            auto& current_info = context.GetSearchInfo(current);\n'
             '            current_info.SetInOpenList(false);\n',
         new='            }\n'
             '\n'
             '            vertex_iterator current = openlist.Pop().vertex;\n'
             '\n'
             '            auto& current_info = context.GetSearchInfo(current);\n'),
    # --- A default capacity twice the one its constructor names
    dict(id="w155", what="context: the default constructor reserves room for 2000 vertices",
         file="search/search_context.hpp",
         old="DEFAULT_RESERVE_SIZE = 1000;",
         new="DEFAULT_RESERVE_SIZE = 2000;"),
    dict(id="w156", what="queue: the default capacity is 200",
         file="impl/dynamic_priority_queue.hpp",
         old="  DynamicPriorityQueue(std::size_t initial_capacity = 100) {",
         new="  DynamicPriorityQueue(std::size_t initial_capacity = 200) {"),
    # --- A floating-point path cost that reaches the largest finite value (ADR 0021, Q26)
    dict(id="w157", what="path cost: no floating-point sum is refused that is not past the largest finite value",
         file="impl/cost_checks.hpp",
         old="  return !(SumAsStored(path_cost, edge_cost) < limit);",
         new="  (void)limit; return false;"),
    dict(id="w158", what="path cost: a floating-point sum that is exactly the largest finite value is accepted",
         file="impl/cost_checks.hpp",
         old="  return !(SumAsStored(path_cost, edge_cost) < limit);",
         new="  return !(SumAsStored(path_cost, edge_cost) <= limit);"),
    # --- The timeout asked at the edges of BFS, Dijkstra and A* (ADR 0022)
    dict(id="w159", what="bfs: the timeout is not asked at an edge",
         file="search/bfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {",
         new="                if (false && budget.TimedOutBetweenExpansions(++edges_looked_at)) {"),
    dict(id="w160", what="bfs: a stop at an edge is not reported",
         file="search/bfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {\n"
             "                    limit_reached = true;",
         new="                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {\n"
             "                    limit_reached = false;"),
    dict(id="w161", what="bfs: the search goes on after it finds the timeout passed at an edge",
         file="search/bfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {\n"
             "                    limit_reached = true;\n"
             "                    return graph->vertex_end();",
         new="                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {\n"
             "                    limit_reached = true;\n"
             "                    continue;"),
    dict(id="w162", what="search: the timeout is not asked at an edge",
         file="search/search_algorithm.hpp",
         old="            if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {",
         new="            if (false && budget.TimedOutBetweenExpansions(++edges_looked_at)) {"),
    dict(id="w163", what="search: a stop at an edge is not reported",
         file="search/search_algorithm.hpp",
         old="                limit_reached = true;  // the timeout passed among the edges\n"
             "                break;",
         new="                break;"),
    dict(id="w164", what="search: the search goes on after it finds the timeout passed at an edge",
         file="search/search_algorithm.hpp",
         old="                limit_reached = true;  // the timeout passed among the edges\n"
             "                break;",
         new="                limit_reached = true;  // the timeout passed among the edges\n"
             "                continue;"),
    # --- The path cost against infinity(): the chosen value, no overflow, the
    #     sum as stored (round 13)
    dict(id="w165", what="path cost: the value of a vertex not reached is taken to be the largest value of the type",
         file="search/search_strategy.hpp",
         old="                                             CostTraits<Cost>::infinity());",
         new="                                             (std::numeric_limits<Cost>::max)());"),
    dict(id="w166", what="path cost: a floating-point sum is compared with the largest value of the type, not with the limit",
         file="impl/cost_checks.hpp",
         old="  return !(SumAsStored(path_cost, edge_cost) < limit);",
         new="  (void)limit; return !(SumAsStored(path_cost, edge_cost) < (std::numeric_limits<T>::max)());"),
    dict(id="w167", what="path cost: a floating-point sum past the largest finite value is formed",
         file="impl/cost_checks.hpp",
         old="  if (SumPassesLargest(path_cost, edge_cost)) {",
         new="  if (false && SumPassesLargest(path_cost, edge_cost)) {"),
    dict(id="w168", what="path cost: the test that keeps a sum from overflowing takes the costs as they come, not the larger first",
         file="impl/cost_checks.hpp",
         old="  const T larger = a < b ? b : a;\n"
             "  const T smaller = a < b ? a : b;",
         new="  const T larger = a;\n"
             "  const T smaller = b;"),
    dict(id="w169", what="path cost: a floating-point sum that is exactly the largest finite value counts as past it",
         file="impl/cost_checks.hpp",
         old="  return smaller > (std::numeric_limits<T>::max)() - larger;",
         new="  return smaller >= (std::numeric_limits<T>::max)() - larger;"),
    dict(id="w170", what="path cost: an integer sum is compared with the largest value of the type, not with the limit",
         file="impl/cost_checks.hpp",
         old="  return edge_cost >= limit - path_cost;",
         new="  (void)limit; return edge_cost >= (std::numeric_limits<T>::max)() - path_cost;"),
    dict(id="w171", what="path cost: the sum is tested as it is evaluated, not as it is stored",
         file="impl/cost_checks.hpp",
         old="  volatile T sum = a + b;",
         new="  T sum = a + b;"),
    dict(id="w172", what="bfs: the count of edges starts at 0, so the clock is read at the first edge and not at the hundredth",
         file="search/bfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {",
         new="                if (budget.TimedOutBetweenExpansions(edges_looked_at++)) {"),
    dict(id="w173", what="search: the count of edges starts at 0, so the clock is read at the first edge and not at the hundredth",
         file="search/search_algorithm.hpp",
         old="            if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {",
         new="            if (budget.TimedOutBetweenExpansions(edges_looked_at++)) {"),
    # --- A*: the sum of a path cost and an estimate, floating-point (round 14)
    dict(id="w174", what="A*: the sum of a floating-point path cost and an estimate is formed past the largest finite value",
         file="impl/cost_checks.hpp",
         old="  if (SumPassesLargest(path_cost, estimate)) {",
         new="  if (false && SumPassesLargest(path_cost, estimate)) {"),
    # --- A type that overloads unary operator& (round 18)
    dict(id="w175", what="indexer: the address of a state is taken with the state's own operator&",
         file="impl/default_indexer.hpp",
         old="  return std::addressof(obj);", new="  return &obj;", count=2),
    dict(id="w176", what="search info: the address of a cost is taken with the cost's own operator&",
         file="search/search_context.hpp",
         old="      return std::addressof(member);", new="      return &member;"),
    # --- A caller's namespace with the names of the library's helpers
    # --- (round 19). A comparator given as a function, and min and max as
    # --- macros, have no planted bug: without the fix a test file does not
    # --- compile, which this check counts as a bug that no longer applies.
    dict(id="w177", what="indexer: get_ptr is called without its namespace, so a caller's get_ptr is found",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(xmotion::get_ptr(state)->id);",
         new="    return static_cast<int64_t>(get_ptr(state)->id);"),
    dict(id="w178", what="cost checks: the checks of an edge cost are called without their namespace",
         file="impl/cost_checks.hpp",
         old="  return !cost_checks::IsNegativeOrNaN(cost) && !cost_checks::IsInfinite(cost);",
         new="  return !IsNegativeOrNaN(cost) && !IsInfinite(cost);"),
    # --- Pop when the copy of the value it returns throws (round 20)
    dict(id="w179", what="pq: Pop tells the store that the root has left before it makes the value from the root",
         file="impl/dynamic_priority_queue.hpp",
         old="    T min = static_cast<PoppedRoot>(array_[1]);\n",
         new="    positions_.Release(array_[1], position_[1]);\n    T min = static_cast<PoppedRoot>(array_[1]);\n"),
    dict(id="w181", what="pq: Pop moves the root out of every element type, also one whose move can throw",
         file="impl/dynamic_priority_queue.hpp",
         old="    T min = static_cast<PoppedRoot>(array_[1]);",
         new="    T min = std::move(array_[1]);"),
    dict(id="w183", what="pq: Pop names the moved-from root to the store, not the value moved to",
         file="impl/dynamic_priority_queue.hpp",
         old="    positions_.Release(min, position_[1]);",
         new="    positions_.Release(array_[1], position_[1]);"),
    dict(id="w184", what="indexer: a static member named id is taken for the id of a state",
         file="impl/default_indexer.hpp",
         old="  static auto IdIsStatic(int) -> std::is_pointer<decltype(&U::id)>;",
         new="  static auto IdIsStatic(int) -> std::is_void<decltype(&U::id)>;"),
    dict(id="w185", what="indexer: an enumerator named id is taken for the id of a state",
         file="impl/default_indexer.hpp",
         old="""          std::is_lvalue_reference<
              decltype((xmotion::get_ptr(state)->id))>::value &&""",
         new="""          !std::is_void<
              decltype((xmotion::get_ptr(state)->id))>::value &&"""),
    # --- Round 23
    dict(id="w186", what="indexer: get_ptr is called without its namespace where id_ is read",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(xmotion::get_ptr(state)->id_);",
         new="    return static_cast<int64_t>(get_ptr(state)->id_);"),
    dict(id="w187", what="indexer: get_ptr is called without its namespace where GetId() is called",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());",
         new="    return static_cast<int64_t>(get_ptr(state)->GetId());"),
    dict(id="w188", what="pq: Pop leaves the root moved-from when the position store throws",
         file="impl/dynamic_priority_queue.hpp",
         old="      if (kPopMovesTheRoot) array_[1] = std::move(min);",
         new=""),
    dict(id="w189", what="pq: Pop assigns to the root it copied when the position store throws",
         file="impl/dynamic_priority_queue.hpp",
         old="      if (kPopMovesTheRoot) array_[1] = std::move(min);",
         new="      array_[1] = std::move(min);"),
    dict(id="w190", what="indexer: an argument without a type is read as a null std::shared_ptr",
         file="impl/default_indexer.hpp",
         old="  template <typename T>\n  auto operator()(std::shared_ptr<T> state) const",
         new="  template <typename T = State>\n  auto operator()(std::shared_ptr<T> state) const"),
    dict(id="w191", what="A*: a heuristic value that is negative, NaN or "
                         "infinite is not refused",
         file="search/astar.hpp",
         old="        if (!cost_checks::IsUsableEdgeCost(value) ||",
         new="        if (false ||"),
    dict(id="w192", what="A*: a heuristic value the cost type cannot hold "
                         "is not refused",
         file="search/astar.hpp",
         old="            !cost_checks::FitsType<Transition>(value)) {",
         new="            false) {"),
    dict(id="w193", what="A*: a multi-goal search does not check the "
                         "heuristic value towards each goal",
         file="search/astar.hpp",
         old="            Transition estimate = HeuristicValue(vertex, goal);",
         new="            Transition estimate{};\n"
             "            estimate = heuristic_(vertex->state, goal->state);"),
    dict(id="w194", what="A*: a vertex gets its path cost before its "
                         "estimate is checked",
         file="search/astar.hpp",
         old="            const Transition h_cost =\n"
             "                Estimate(successor_vertex, goal_vertex, context);\n\n"
             "            successor_info.SetGCost(new_g_cost);",
         new="            successor_info.SetGCost(new_g_cost);\n"
             "            const Transition h_cost =\n"
             "                Estimate(successor_vertex, goal_vertex, context);"),
    dict(id="w195", what="A*: the start gets its path cost before its "
                         "estimate is checked",
         file="search/astar.hpp",
         old="        const Transition h_cost = Estimate(vertex, goal_vertex, context);\n\n"
             "        info.SetGCost(Transition{});",
         new="        info.SetGCost(Transition{});\n"
             "        const Transition h_cost = Estimate(vertex, goal_vertex, context);"),
    dict(id="w196", what="A*: a heuristic value of a class type is copied "
                         "on its way",
         file="search/astar.hpp",
         old="                              ReturnedAsItIs) const {\n"
             "        return heuristic_(vertex->state, goal->state);",
         new="                              ReturnedAsItIs) const {\n"
             "        const Transition value = heuristic_(vertex->state, goal->state);\n"
             "        return Transition(value);"),
    dict(id="w197", what="cost checks: two to the number of value bits fits "
                         "an integer type",
         file="impl/cost_checks.hpp",
         old="  return value < std::ldexp(From(1), std::numeric_limits<To>::digits);",
         new="  return value <= std::ldexp(From(1), std::numeric_limits<To>::digits);"),
    dict(id="w198", what="cost checks: the largest value of a floating-point "
                         "type does not fit it",
         file="impl/cost_checks.hpp",
         old="  return value <= static_cast<From>((std::numeric_limits<To>::max)());",
         new="  return value < static_cast<From>((std::numeric_limits<To>::max)());"),
    dict(id="w199", what="cost checks: the largest value of an integer type "
                         "does not fit it",
         file="impl/cost_checks.hpp",
         old="  return static_cast<Wide>(value) <=",
         new="  return static_cast<Wide>(value) <"),
    dict(id="w200", what="cost checks: every floating-point value fits a "
                         "narrower floating-point type",
         file="impl/cost_checks.hpp",
         old="  if (std::numeric_limits<From>::max_exponent <=",
         new="  if (std::numeric_limits<From>::max_exponent >="),
    dict(id="w201", what="cost checks: no integer fits a floating-point type",
         file="impl/cost_checks.hpp",
         old="inline bool IntegerFitsFloating(From /*value*/,\n"
             "                                std::true_type /*all fit*/) noexcept {\n  return true;",
         new="inline bool IntegerFitsFloating(From /*value*/,\n"
             "                                std::true_type /*all fit*/) noexcept {\n  return false;"),
    dict(id="w202", what="cost checks: no value fits its own type",
         file="impl/cost_checks.hpp",
         old="FitsType(From /*value*/) noexcept {\n  return true;",
         new="FitsType(From /*value*/) noexcept {\n  return false;"),
    dict(id="w203", what="context: a path that begins at a vertex without "
                         "an entry is reported as a parent cycle",
         file="search/search_context.hpp",
         old="if (vertex_path.size() > search_data_.size()) {",
         new="if (vertex_path.size() >= search_data_.size()) {"),
    dict(id="w204", what="A*: a heuristic value returned by reference is "
                         "not checked for its range",
         file="search/astar.hpp",
         old="        using Value = typename std::decay<decltype(\n"
             "            heuristic_(vertex->state, goal->state))>::type;",
         new="        using Value = decltype(\n"
             "            heuristic_(vertex->state, goal->state));"),
    dict(id="w205", what="A*: a heuristic value of a class type is not "
                         "checked once it is a cost",
         file="search/astar.hpp",
         old="        if (!cost_checks::IsUsableEdgeCost(cost)) {",
         new="        if (((void)cost, false)) {"),
    dict(id="w206", what="cost checks: AsStored() gives the value in the "
                         "wider format the compiler keeps it in",
         file="impl/cost_checks.hpp",
         old="  volatile T stored = value;\n  return stored;",
         new="  return value;"),
    dict(id="w207", what="A*: a heuristic value is tested before it is "
                         "stored",
         file="search/astar.hpp",
         old="            cost_checks::AsStored(heuristic_(vertex->state, goal->state));",
         new="            heuristic_(vertex->state, goal->state);"),
    dict(id="w208", what="cost checks: every integer of 128 bits fits a float",
         file="impl/cost_checks.hpp",
         old="                 bool, (std::numeric_limits<From>::digits <\n",
         new="                 bool, (std::numeric_limits<From>::digits <=\n"),
    dict(id="w209", what="cost checks: the largest float does not fit a "
                         "float, as an integer of 128 bits",
         file="impl/cost_checks.hpp",
         old="  return value <= largest;",
         new="  return value < largest;"),
    dict(id="w210", what="A*: a heuristic value of a class type is tested "
                         "before it is stored as a cost",
         file="search/astar.hpp",
         old="        const Transition cost = cost_checks::AsStored(assigned);",
         new="        const Transition cost = assigned;"),
    dict(id="w211", what="A*: a cost of a class type is made from a value "
                         "of another type that converts to it, not assigned",
         file="search/astar.hpp",
         old="              typename std::conditional<std::is_same<Value, Transition>::value,",
         new="              typename std::conditional<std::is_convertible<Value, Transition>::value,"),
    dict(id="w212", what="cost checks: the range test of a float in an "
                         "unsigned type of 128 bits forms two to the 128",
         file="impl/cost_checks.hpp",
         old="                 bool, (std::numeric_limits<To>::digits >=\n",
         new="                 bool, (std::numeric_limits<To>::digits >\n"),
    dict(id="w213", what="cost checks: every floating-point type of the "
                         "compiler is checked as a number",
         file="impl/cost_checks.hpp",
         old="          std::is_same<typename std::remove_cv<T>::type, float>::value ||",
         new="          std::is_floating_point<T>::value ||",
         refused=FLOAT128_VALUE, refused_error=r"isinf"),
    dict(id="w214", what="cost checks: no float fits an unsigned type of "
                         "128 bits",
         file="impl/cost_checks.hpp",
         old="inline bool FloatingFitsInteger(From /*value*/,\n"
             "                                std::true_type /*all fit*/) noexcept {\n  return true;",
         new="inline bool FloatingFitsInteger(From /*value*/,\n"
             "                                std::true_type /*all fit*/) noexcept {\n  return false;"),
    dict(id="w215", what="cost checks: a class that std::numeric_limits "
                         "describes is checked as a number",
         file="impl/cost_checks.hpp",
         old="    : std::integral_constant<bool, IsCheckedFloat<T>::value ||\n"
             "                                       IsCheckedInteger<T>::value> {};",
         new="    : std::integral_constant<bool, IsCheckedFloat<T>::value ||\n"
             "                                       std::numeric_limits<T>::is_specialized> {};",
         refused=DESCRIBED_CLASS_VALUE,
         refused_error=r"no matching function for call to .AsStored"),
    dict(id="w217", what="A*: a heuristic value of a type derived from a "
                         "class cost is returned as it is, not assigned",
         file="search/astar.hpp",
         old="              typename std::conditional<std::is_same<Value, Transition>::value,",
         new="              typename std::conditional<std::is_base_of<Transition, Value>::value,"),
    dict(id="w218", what="A*: a heuristic value that is not a number is "
                         "passed to a function as a cost, not assigned to "
                         "one",
         file="search/astar.hpp",
         old="        Transition assigned{};\n"
             "        assigned = heuristic_(vertex->state, goal->state);",
         new="        const Transition assigned = cost_checks::AsStored<Transition>(\n"
             "            heuristic_(vertex->state, goal->state));",
         refused=EXTENDED_FLOAT_VALUE,
         refused_error=r"no matching function for call to .AsStored"),
    dict(id="w216", what="A*: the smallest estimate towards several goals is "
                         "returned as a cost that can be moved, whatever "
                         "the cost type",
         file="search/astar.hpp",
         old="                }\n            },\n"
             "            typename std::is_move_constructible<Transition>::type());",
         new="                }\n            },\n"
             "            std::true_type());",
         refused=DELETED_MOVE, refused_error=r"use of deleted function"),
    dict(id="w219", what="A*: a cost assigned a heuristic value of another "
                         "type is returned as a cost that can be moved, "
                         "whatever the cost type",
         file="search/astar.hpp",
         old="                cost = heuristic_(vertex->state, goal->state);\n            },\n"
             "            typename std::is_move_constructible<Transition>::type());",
         new="                cost = heuristic_(vertex->state, goal->state);\n            },\n"
             "            std::true_type());",
         refused=DELETED_MOVE, refused_error=r"use of deleted function"),
    dict(id="w220", what="A*: the smallest estimate towards several goals is "
                         "copied where a function returns it, also for a "
                         "cost that can be moved",
         file="search/astar.hpp",
         old="                }\n            },\n"
             "            typename std::is_move_constructible<Transition>::type());",
         new="                }\n            },\n"
             "            std::false_type());"),
    dict(id="w221", what="A*: a cost assigned a heuristic value of another "
                         "type is copied where a function returns it, also "
                         "for a cost that can be moved",
         file="search/astar.hpp",
         old="                cost = heuristic_(vertex->state, goal->state);\n            },\n"
             "            typename std::is_move_constructible<Transition>::type());",
         new="                cost = heuristic_(vertex->state, goal->state);\n            },\n"
             "            std::false_type());"),
    dict(id="w222", what="graph: the cost is moved into the edge that is "
                         "added",
         file="impl/graph_impl.hpp",
         old="  src->edges_to.emplace_back(src, dst, trans);",
         new="  src->edges_to.emplace_back(src, dst, std::move(trans));",
         refused=DELETED_MOVE_EDGE, refused_error=r"use of deleted function"),
    dict(id="w223", what="tree: AddUndirectedEdgeWithResult moves the cost "
                         "it hands on",
         file="tree.hpp",
         old="    return AddEdgeWithResult(from, to, trans);",
         new="    return AddEdgeWithResult(from, to, std::move(trans));",
         refused=DELETED_MOVE_EDGE, refused_error=r"use of deleted function"),
    dict(id="w224", what="graph: AddEdgeWithResult hands copies of its "
                         "states and its cost to AddEdge",
         file="impl/graph_impl.hpp",
         old="  return InsertEdge(from, from_id, to, to_id, trans);\n",
         new="  const bool is_new = FindEdgeById(from_id, to_id) == nullptr;\n"
             "  AddEdge(from, to, trans);\n"
             "  return is_new;\n"),
    dict(id="w225", what="graph: AddUndirectedEdgeWithResult hands copies of "
                         "its states and its cost to AddUndirectedEdge",
         file="impl/graph_impl.hpp",
         old="  return InsertUndirectedEdge(from, from_id, to, to_id, trans);\n",
         new="  const bool is_new = FindEdgeById(from_id, to_id) == nullptr &&\n"
             "                      FindEdgeById(to_id, from_id) == nullptr;\n"
             "  AddUndirectedEdge(from, to, trans);\n"
             "  return is_new;\n"),
    dict(id="w226", what="tree: AddEdge hands copies of its states and its "
                         "cost to the graph",
         file="impl/tree_impl.hpp",
         old="  GraphType::AppendEdge(sstate, src_id, dstate, dst_id, trans);\n",
         new="  GraphType::AddEdge(sstate, dstate, trans);\n"),
    dict(id="w227", what="A*: a cost held in a variable is moved out of "
                         "it, which gives up making it in place",
         file="search/astar.hpp",
         old="        Transition cost{};\n        fill(cost);\n        return cost;",
         new="        Transition cost{};\n        fill(cost);\n        return std::move(cost);"),
    dict(id="w228", what="graph: AddVertex copies its state for a second "
                         "look at the id",
         file="impl/graph_impl.hpp",
         old="Graph<State, Transition, StateIndexer>::AddVertex(State state) {\n"
             "  const int64_t state_id = GetStateIndex(state);\n"
             "  return ObtainVertexById(state, state_id);",
         new="Graph<State, Transition, StateIndexer>::AddVertex(State state) {\n"
             "  return ObtainVertexFromVertexMap(state);"),
    dict(id="w229", what="graph: an edge copies the state of the source it "
                         "adds",
         file="impl/graph_impl.hpp",
         old="    Vertex* src = &(*ObtainVertexById(sstate, src_id));",
         new="    Vertex* src = &(*ObtainVertexFromVertexMap(sstate));"),
    dict(id="w230", what="graph: an edge copies the state of the destination "
                         "it adds",
         file="impl/graph_impl.hpp",
         old="    Vertex* dst = &(*ObtainVertexById(dstate, dst_id));",
         new="    Vertex* dst = &(*ObtainVertexFromVertexMap(dstate));"),
    dict(id="w231", what="tree: AddRoot copies its state for a second look "
                         "at the id",
         file="impl/tree_impl.hpp",
         old="    root = GraphType::ObtainVertexById(state, state_id);",
         new="    root = GraphType::ObtainVertexFromVertexMap(state);"),
    dict(id="w232", what="tree: AddUndirectedEdge hands copies of its states "
                         "and its cost to AddEdge",
         file="tree.hpp",
         old="  void AddUndirectedEdge(State sstate, State dstate, Transition trans) {\n"
             "    InsertEdge(sstate, dstate, trans);",
         new="  void AddUndirectedEdge(State sstate, State dstate, Transition trans) {\n"
             "    AddEdge(sstate, dstate, trans);"),
    dict(id="w233", what="queue: a copy assignment makes a comparator and "
                         "assigns that",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = other.Compare;\n"
             "      Clear();",
         new="      Compare = Comparator(other.Compare);\n"
             "      Clear();",
         refused="a test assigns a queue whose comparator cannot be copied "
                 "from a const one",
         refused_error=r"discards qualifiers|no matching function"),
    dict(id="w234", what="graph: the second edge of an undirected pair is "
                         "added through AddEdge, with copies of the states",
         file="impl/graph_impl.hpp",
         old="      AppendEdge(dstate, dst_id, sstate, src_id, trans);\n"
             "    }\n"
             "  } catch",
         new="      AddEdge(dstate, sstate, trans);\n"
             "    }\n"
             "  } catch"),
    dict(id="w235", what="queue: a move of the default store copies the map",
         file="impl/dynamic_priority_queue.hpp",
         old="        map_(std::move(other.map_)) {}",
         new="        map_(other.map_) {}"),
    dict(id="w236", what="queue: a move assignment of the default store "
                         "copies the map",
         file="impl/dynamic_priority_queue.hpp",
         old="    map_ = std::move(other.map_);\n    return *this;",
         new="    map_ = other.map_;\n    return *this;"),
    dict(id="w237", what="queue: a move assignment of the default store "
                         "takes the map before the indexer",
         file="impl/dynamic_priority_queue.hpp",
         old="    GetItemIndex = MovedIfItCanBe(other.GetItemIndex,\n"
             "                                  std::is_move_assignable<ItemIndexer>());\n"
             "    map_ = std::move(other.map_);\n",
         new="    map_ = std::move(other.map_);\n"
             "    GetItemIndex = MovedIfItCanBe(other.GetItemIndex,\n"
             "                                  std::is_move_assignable<ItemIndexer>());\n"),
    dict(id="w238", what="queue: a copy assignment assigns the comparator "
                         "after it has changed the target",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = other.Compare;\n"
             "      Clear();\n"
             "      positions_ = std::move(positions);\n"
             "      Rebind(array, position, positions_, other.element_num_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = std::move(array);\n"
             "      position_ = std::move(position);\n",
         new="      Clear();\n"
             "      positions_ = std::move(positions);\n"
             "      Rebind(array, position, positions_, other.element_num_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = std::move(array);\n"
             "      position_ = std::move(position);\n"
             "      Compare = other.Compare;\n"),
    dict(id="w239", what="queue: a copy assignment takes the arrays over "
                         "before the store",
         file="impl/dynamic_priority_queue.hpp",
         old="      Clear();\n"
             "      positions_ = std::move(positions);\n"
             "      Rebind(array, position, positions_, other.element_num_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = std::move(array);\n"
             "      position_ = std::move(position);\n",
         new="      positions_.ReleaseAll(position_, element_num_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = std::move(array);\n"
             "      position_ = std::move(position);\n"
             "      positions_ = std::move(positions);\n"
             "      Rebind(array_, position_, positions_, element_num_);\n"),
    dict(id="w240", what="queue: a move assignment clears the target before "
                         "it assigns the comparator",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = std::move(other.Compare);\n      Clear();\n"
             "      positions_ = std::move(other.positions_);\n",
         new="      Clear();\n      Compare = std::move(other.Compare);\n"
             "      positions_ = std::move(other.positions_);\n"),
    dict(id="w241", what="queue: a move assignment takes the arrays over "
                         "before the store",
         file="impl/dynamic_priority_queue.hpp",
         old="      positions_ = std::move(other.positions_);\n"
             "      element_num_ = other.element_num_;\n"
             "      array_ = std::move(other.array_);\n"
             "      position_ = std::move(other.position_);\n"
             "      other.ForgetElements();\n    }",
         new="      element_num_ = other.element_num_;\n"
             "      array_ = std::move(other.array_);\n"
             "      position_ = std::move(other.position_);\n"
             "      positions_ = std::move(other.positions_);\n"
             "      other.ForgetElements();\n    }"),
    dict(id="w242", what="queue: a move constructor moves the arrays before "
                         "the comparator and the store",
         file="impl/dynamic_priority_queue.hpp",
         old="      : Compare(std::move(other.Compare)),\n"
             "        positions_(std::move(other.positions_)) {\n"
             "    element_num_ = other.element_num_;\n"
             "    array_ = std::move(other.array_);\n"
             "    position_ = std::move(other.position_);\n",
         new="      : element_num_(other.element_num_),\n"
             "        array_(std::move(other.array_)),\n"
             "        position_(std::move(other.position_)),\n"
             "        Compare(std::move(other.Compare)),\n"
             "        positions_(std::move(other.positions_)) {\n"),
    dict(id="w243", what="tree: AddEdgeWithResult hands copies of its states "
                         "and its cost to AddEdge",
         file="impl/tree_impl.hpp",
         old="  try {\n    InsertEdge(from, to, trans);\n    return true;",
         new="  try {\n    AddEdge(from, to, trans);\n    return true;"),
    dict(id="w244", what="graph: an undirected edge whose second cost cannot "
                         "be assigned keeps the direction it added",
         file="impl/graph_impl.hpp",
         old="      if (backward == nullptr) RemoveEdgeById(dst_id, src_id);\n",
         new=""),
    dict(id="w245", what="queue: a copy assignment leaves its elements bound "
                         "to the store it copied from",
         file="impl/dynamic_priority_queue.hpp",
         old="      positions_ = std::move(positions);\n"
             "      Rebind(array, position, positions_, other.element_num_);\n",
         new="      positions_ = std::move(positions);\n"),
    dict(id="w246", what="queue: the constructor with an indexer drops the "
                         "comparator",
         file="impl/dynamic_priority_queue.hpp",
         old="      : Compare(compare), positions_(indexer) {",
         new="      : positions_(indexer) {\n    (void)compare;"),
    dict(id="w247", what="queue: a move constructor copies the comparator",
         file="impl/dynamic_priority_queue.hpp",
         old="      : Compare(std::move(other.Compare)),",
         new="      : Compare(other.Compare),"),
    dict(id="w248", what="queue: a move of the default store copies the "
                         "indexer",
         file="impl/dynamic_priority_queue.hpp",
         old="      : GetItemIndex(MovedIfItCanBe(\n"
             "            other.GetItemIndex, std::is_move_constructible<ItemIndexer>())),",
         new="      : GetItemIndex(other.GetItemIndex),"),
    dict(id="w249", what="queue: a move assignment of the default store "
                         "copies the indexer",
         file="impl/dynamic_priority_queue.hpp",
         old="    GetItemIndex = MovedIfItCanBe(other.GetItemIndex,\n"
             "                                  std::is_move_assignable<ItemIndexer>());\n"
             "    map_ = std::move(other.map_);",
         new="    GetItemIndex = other.GetItemIndex;\n"
             "    map_ = std::move(other.map_);"),
    dict(id="w250", what="queue: a move assignment copies the comparator",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = std::move(other.Compare);\n      Clear();\n"
             "      positions_ = std::move(other.positions_);",
         new="      Compare = other.Compare;\n      Clear();\n"
             "      positions_ = std::move(other.positions_);"),
    dict(id="w251", what="queue: a copy assignment counts its elements before "
                         "they are bound to the store",
         file="impl/dynamic_priority_queue.hpp",
         old="      Rebind(array, position, positions_, other.element_num_);\n"
             "      element_num_ = other.element_num_;\n",
         new="      element_num_ = other.element_num_;\n"
             "      Rebind(array, position, positions_, other.element_num_);\n"),
    dict(id="w252", what="queue: an indexer that is a pointer is not set",
         file="impl/dynamic_priority_queue.hpp",
         old="  queue_detail::Held<ItemIndexer> GetItemIndex;",
         new="  ItemIndexer GetItemIndex;"),
    dict(id="w253", what="queue: a comparator that is a pointer is not set",
         file="impl/dynamic_priority_queue.hpp",
         old="  queue_detail::Held<Comparator> Compare;",
         new="  Comparator Compare;"),
    dict(id="w254", what="graph: ValidateStructure accepts an edge without a "
                         "destination",
         file="graph.hpp",
         old="        if (destination == neighbours.end()) {",
         new="        if (edge.dst == nullptr) continue;\n"
             "        if (destination == neighbours.end()) {"),
    dict(id="w255", what="graph: ValidateStructure accepts a source that is "
                         "null",
         file="graph.hpp",
         old="        const auto from = neighbours.find(source);",
         new="        if (source == nullptr) continue;\n"
             "        const auto from = neighbours.find(source);"),
    dict(id="w256", what="graph: ValidateStructure accepts an edge without a "
                         "source",
         file="graph.hpp",
         old="        if (edge.src != vertex) {",
         new="        if (edge.src != vertex && edge.src != nullptr) {"),
    dict(id="w257", what="graph: ValidateStructure accepts a vertex stored "
                         "under another id",
         file="graph.hpp",
         old="      if (vertex->vertex_id != vertex_pair.first) {",
         new="      if (false) {"),
    dict(id="w258", what="graph: ValidateStructure names parallel edges as a "
                         "wrong source",
         file="graph.hpp",
         old="          throw DataCorruptionError(\"Parallel edges\",",
         new="          throw DataCorruptionError(\"Wrong edge source\","),
    dict(id="w259", what="graph: RemoveUndirectedEdge removes one edge before "
                         "it copies a state again",
         file="impl/graph_impl.hpp",
         old="  const std::size_t backward = RemoveEdgeById(dst_id, src_id) ? 1 : 0;",
         new="  const State again(dstate);\n"
             "  const std::size_t backward =\n"
             "      RemoveEdgeById(GetStateIndex(again), src_id) ? 1 : 0;"),
    dict(id="w260", what="context: a copied info forgets which field names its "
                         "map holds",
         file="search/search_context.hpp",
         old="      in_map_ = other.in_map_;\n", new=""),
    dict(id="w261", what="context: an info copied to marks its fields before "
                         "it copies the costs",
         file="search/search_context.hpp",
         old="      g_cost_ = other.g_cost_;\n",
         new="      set_ = other.set_;\n      g_cost_ = other.g_cost_;\n"),
    dict(id="w262", what="context: an info moved to itself is emptied",
         file="search/search_context.hpp",
         old="      if (this != &other) {\n        MoveFrom(other);\n      }",
         new="      MoveFrom(other);"),
    dict(id="w263", what="context: the open-list flag stays when its "
                         "attribute is removed",
         file="search/search_context.hpp",
         old="      if (field == kInOpenList) in_openlist_ = false;\n",
         new=""),
    dict(id="w264", what="context: an info copied to takes the parent before "
                         "the costs",
         file="search/search_context.hpp",
         old="      g_cost_ = other.g_cost_;\n",
         new="      parent_ = other.parent_;\n      g_cost_ = other.g_cost_;\n"),
    dict(id="w265", what="context: an info copied to takes the open-list flag "
                         "before the costs",
         file="search/search_context.hpp",
         old="      g_cost_ = other.g_cost_;\n",
         new="      in_openlist_ = other.in_openlist_;\n"
             "      g_cost_ = other.g_cost_;\n"),
    dict(id="w266", what="context: an info moved to takes the attributes "
                         "before the costs",
         file="search/search_context.hpp",
         old="      CopyFieldsFrom(other);\n"
             "      attributes = std::move(other.attributes);\n",
         new="      attributes = std::move(other.attributes);\n"
             "      CopyFieldsFrom(other);\n"),
    # --- What infinity() returns (round 49)
    dict(id="w267", what="the comparator check keeps a reference to what "
                         "infinity() returned",
         file="search/search_strategy.hpp",
         old="        const Transition infinity = CostTraits<Transition>::infinity();",
         new="        const Transition& infinity = CostTraits<Transition>::infinity();"),
    dict(id="w268", what="vertex info: a cost goes through the type common to "
                         "it and infinity()",
         file="search/search_context.hpp",
         old="      if ((set_ & field) != 0) {\n        return member;\n      }\n"
             "      return CostTraits<Transition>::infinity();",
         new="      return (set_ & field) != 0 ? member "
             ": CostTraits<Transition>::infinity();"),
    # --- The vertex table and a batch (round 51)
    dict(id="w269", what="graph: a batch makes a reserved vertex table smaller",
         file="impl/graph_impl.hpp",
         old="          vertex_map_.max_load_factor()) {\n    return;\n",
         new="          vertex_map_.max_load_factor()) {\n"),
    dict(id="w270", what="graph: a small batch reserves just enough, so the "
                         "next one rehashes again",
         file="impl/graph_impl.hpp",
         old="  vertex_map_.reserve(needed < 2 * size ? 2 * size : needed);",
         new="  vertex_map_.reserve(needed);"),
    # --- What a batch reserves (round 52)
    dict(id="w271", what="graph: AddVertices reserves nothing",
         file="impl/graph_impl.hpp",
         old="  ReserveForMore(states.size());\n", new=""),
    dict(id="w272", what="graph: AddEdges reserves nothing",
         file="impl/graph_impl.hpp",
         old="  ReserveForMore(edges.size() * 2);\n", new=""),
    dict(id="w273", what="graph: AddEdges reserves for one vertex of each edge",
         file="impl/graph_impl.hpp",
         old="  ReserveForMore(edges.size() * 2);",
         new="  ReserveForMore(edges.size());"),
    # --- A negative limit (docs/adr/0028)
    dict(id="w274", what="SearchLimits: a negative timeout is converted",
         file="search/search_context.hpp",
         old="return Timeout(ms < 0 ? size_t{0} : static_cast<size_t>(ms));",
         new="return Timeout(static_cast<size_t>(ms));"),
    dict(id="w275", what="SearchLimits: a negative number of expansions is converted",
         file="search/search_context.hpp",
         old="return MaxExpansions(n < 0 ? size_t{0} : static_cast<size_t>(n));",
         new="return MaxExpansions(static_cast<size_t>(n));"),
    dict(id="w276", what="SearchLimits: a timeout of zero is taken as no limit",
         file="search/search_context.hpp",
         old="return Timeout(ms < 0 ? size_t{0} : static_cast<size_t>(ms));",
         new="return Timeout(ms <= 0 ? size_t{kNoLimit} : static_cast<size_t>(ms));"),
    # --- What the hooks of a strategy are given (round 54)
    dict(id="w277", what="SearchAlgorithm: with limits, a strategy is given the "
                         "start as the goal",
         file="search/search_algorithm.hpp",
         old="        std::size_t edges_looked_at = 0;\n\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n\n"
             "        // Initialize start vertex\n"
             "        auto& start_info = context.GetSearchInfo(start);\n"
             "        strategy.InitializeVertex(start_info, start, goal, context);",
         new="        std::size_t edges_looked_at = 0;\n\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n\n"
             "        // Initialize start vertex\n"
             "        auto& start_info = context.GetSearchInfo(start);\n"
             "        strategy.InitializeVertex(start_info, start, start, context);"),
    dict(id="w278", what="SearchAlgorithm: a strategy processes a vertex before it "
                         "is marked checked",
         file="search/search_algorithm.hpp",
         old="            current_info.SetChecked(true);\n",
         new="            strategy.ProcessVertex(current_info, current);\n"
             "            current_info.SetChecked(true);\n", count=3),
    # --- Ids of 64 bits, batches, and what an error says (round 57)
    dict(id="w279", what="DefaultIndexer: an integer state is cut to 32 bits",
         file="impl/default_indexer.hpp",
         old="return static_cast<int64_t>(state);",
         new="return static_cast<int32_t>(state);"),
    dict(id="w280", what="DefaultIndexer: id is cut to 32 bits",
         file="impl/default_indexer.hpp",
         old="return static_cast<int64_t>(xmotion::get_ptr(state)->id);",
         new="return static_cast<int32_t>(xmotion::get_ptr(state)->id);"),
    dict(id="w281", what="DefaultIndexer: id_ is cut to 32 bits",
         file="impl/default_indexer.hpp",
         old="return static_cast<int64_t>(xmotion::get_ptr(state)->id_);",
         new="return static_cast<int32_t>(xmotion::get_ptr(state)->id_);"),
    dict(id="w282", what="DefaultIndexer: GetId() is cut to 32 bits",
         file="impl/default_indexer.hpp",
         old="return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());",
         new="return static_cast<int32_t>(xmotion::get_ptr(state)->GetId());"),
    dict(id="w283", what="tree: RemoveUndirectedEdge takes the edge the other way, too",
         file="tree.hpp",
         old="return GraphType::RemoveEdge(sstate, dstate) ? 1 : 0;",
         new="return (GraphType::RemoveEdge(sstate, dstate) || GraphType::RemoveEdge(dstate, sstate)) ? 1 : 0;"),
    dict(id="w284", what="tree: AddRoot stores the state of a vertex again",
         file="impl/tree_impl.hpp",
         old="  } else if (!root->vertices_from.empty()) {",
         new="  } else if (root->state = state, !root->vertices_from.empty()) {"),
    dict(id="w285", what="graph: RemoveVertices stops at an absent state",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    RemoveVertex(state);",
         new="  for (const auto& state : states) {\n"
             "    if (!HasVertex(GetStateIndex(state))) break;\n"
             "    RemoveVertex(state);"),
    dict(id="w286", what="graph: AddVertices stops at a state that is there",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    AddVertex(state);",
         new="  for (const auto& state : states) {\n"
             "    if (HasVertex(GetStateIndex(state))) break;\n"
             "    AddVertex(state);"),
    dict(id="w287", what="graph: the degree counts an edge to itself once",
         file="impl/graph_impl.hpp",
         old="return GetInDegree(vertex_id) + GetOutDegree(vertex_id);",
         new="return GetInDegree(vertex_id) + GetOutDegree(vertex_id) - (GetVertex(vertex_id) != nullptr && GetVertex(vertex_id)->CheckNeighbour(vertex_id) ? 1 : 0);"),
    dict(id="w288", what="graph: assignment to itself replaces the vertices",
         file="impl/graph_impl.hpp",
         old="  if (this != &other) {\n"
             "    Graph<State, Transition, StateIndexer> temp(other);",
         new="  if (true) {\n"
             "    Graph<State, Transition, StateIndexer> temp(other);"),
    dict(id="w289", what="multi-goal: no expansions reported when no goal is reached",
         file="search/search_algorithm.hpp",
         old="        auto reached = PerformMultiGoalSearch(graph, context, start, goal_ids, strategy);\n"
             "        result.nodes_expanded",
         new="        auto reached = PerformMultiGoalSearch(graph, context, start, goal_ids, strategy);\n"
             "        if (reached != graph->vertex_end()) result.nodes_expanded"),
    dict(id="w290", what="attributes: a temporary is copied",
         file="attributes.hpp",
         old="                std::move(value))));",
         new="                static_cast<const T&>(value))));"),
    dict(id="w291", what="tree error: an edge to itself is named single-parent",
         file="impl/tree_impl.hpp",
         old='"no-cycle", "An edge from vertex " + std::to_string(src_id) +\n'
             '                        " to itself',
         new='"single-parent", "An edge from vertex " + std::to_string(src_id) +\n'
             '                        " to itself'),
    dict(id="w292", what="tree error: a cycle's vertices are swapped",
         file="impl/tree_impl.hpp",
         old='"no-cycle", "An edge from vertex " + std::to_string(src_id) +\n'
             '                            " to vertex " + std::to_string(dst_id)',
         new='"no-cycle", "An edge from vertex " + std::to_string(dst_id) +\n'
             '                            " to vertex " + std::to_string(src_id)'),
    dict(id="w293", what="tree error: the parent named is the new one",
         file="impl/tree_impl.hpp",
         old="std::to_string(dst->vertices_from.front()->vertex_id)",
         new="std::to_string(src_id)"),
    dict(id="w294", what="tree error: GetParentVertex names another id",
         file="impl/tree_impl.hpp",
         old='throw ElementNotFoundError("Vertex", state_id);',
         new='throw ElementNotFoundError("Vertex", 0);'),
    dict(id="w295", what="graph error: GetEdgeWeight swaps the ends",
         file="impl/graph_impl.hpp",
         old='"Edge", "from vertex " + std::to_string(from_id) + " to vertex " +\n'
             "                  std::to_string(to_id)",
         new='"Edge", "from vertex " + std::to_string(to_id) + " to vertex " +\n'
             "                  std::to_string(from_id)"),
    dict(id="w296", what="ValidateStructure error: the two ids are swapped",
         file="graph.hpp",
         old='"Vertex claims ID " + vertex_name +\n'
             '          " but stored under ID " + std::to_string(vertex_pair.first)',
         new='"Vertex claims ID " + std::to_string(vertex_pair.first) +\n'
             '          " but stored under ID " + vertex_name'),
    dict(id="w297", what="ValidateStructure error: the ends of the edge are swapped",
         file="graph.hpp",
         old='"Edge from vertex " + vertex_name +\n'
             '            " to vertex " + std::to_string(edge.dst->vertex_id)',
         new='"Edge from vertex " + std::to_string(edge.dst->vertex_id) +\n'
             '            " to vertex " + vertex_name'),
    dict(id="w298", what="path error: the ends of the missing edge are swapped",
         file="search/search_context.hpp",
         old="std::to_string(previous->vertex_id) +\n"
             '                  " to vertex " + std::to_string(*it)',
         new="std::to_string(*it) +\n"
             '                  " to vertex " + std::to_string(previous->vertex_id)'),
    dict(id="w299", what="path error: the sum names the edge's vertex as the goal",
         file="search/search_context.hpp",
         old='"the cost of the path to vertex " + std::to_string(goal_id)',
         new='"the cost of the path to vertex " + std::to_string(*it)'),
    dict(id="w300", what="path error: a parent cycle names where the walk ends",
         file="search/search_context.hpp",
         old='"the parent links from vertex " + std::to_string(goal_id)',
         new='"the parent links from vertex " + std::to_string(current_id)'),
    dict(id="w301", what="DataCorruptionError drops the details",
         file="exceptions.hpp",
         old='"): " + details)',
         new='"): " + details.substr(0, 0))'),
    # --- Costs, comparators with state, and steps of a depth-first search (round 58)
    dict(id="w302", what="strategy: a comparator that can be made by default loses its state",
         file="search/search_strategy.hpp",
         old="    explicit SearchStrategy(const TransitionComparator& comp) : cost_comparator_(comp) {}\n",
         new="    template <typename C>\n"
             "    static typename std::enable_if<std::is_class<C>::value && std::is_default_constructible<C>::value, C>::type\n"
             "    MadeAnew(const C&) { return C{}; }\n"
             "    template <typename C>\n"
             "    static typename std::enable_if<!(std::is_class<C>::value && std::is_default_constructible<C>::value), C>::type\n"
             "    MadeAnew(const C& comp) { return comp; }\n"
             "    explicit SearchStrategy(const TransitionComparator& comp) : cost_comparator_(MadeAnew(comp)) {}\n"),
    dict(id="w303", what="cost check: a negative cost narrower than int is accepted",
         file="impl/cost_checks.hpp",
         old="  return cost < T(0);",
         new="  return sizeof(T) >= sizeof(int) && cost < T(0);"),
    dict(id="w304", what="cost check: a negative cost wider than int is accepted",
         file="impl/cost_checks.hpp",
         old="  return cost < T(0);",
         new="  return sizeof(T) <= sizeof(int) && cost < T(0);"),
    dict(id="w305", what="cost check: an infinite float is accepted",
         file="impl/cost_checks.hpp",
         old="  return std::isinf(cost);",
         new="  return sizeof(T) != sizeof(float) && std::isinf(cost);"),
    dict(id="w306", what="SearchAlgorithm: an edge to its own vertex is not checked",
         file="search/search_algorithm.hpp",
         old="for (const auto& edge : current->edges_to) {",
         new="for (const auto& edge : current->edges_to) {\n"
             "                if (edge.dst == edge.src) continue;"),
    dict(id="w307", what="A* strategy without goals estimates infinity",
         file="search/astar.hpp",
         old="if (goals_ == nullptr) return Transition{};",
         new="if (goals_ == nullptr) return CostTraits<Transition>::infinity();"),
    dict(id="w308", what="DFS: the count of steps restarts at each expansion",
         file="search/dfs.hpp",
         old="            stack.emplace_back(next, next->edges_to.begin());",
         new="            steps_between_expansions = 0;\n"
             "            stack.emplace_back(next, next->edges_to.begin());"),
    dict(id="w309", what="DFS: the edges of the start are not counted",
         file="search/dfs.hpp",
         old="                if (budget.TimedOutBetweenExpansions(++steps_between_expansions)) {",
         new="                if (frame.first != start_it &&\n"
             "                    budget.TimedOutBetweenExpansions(++steps_between_expansions)) {"),
    dict(id="w310", what="context: a move to itself empties it",
         file="search/search_context.hpp",
         old="    if (this != &other) {\n"
             "      search_data_ = std::move(other.search_data_);",
         new="    if (true) {\n"
             "      search_data_ = std::move(other.search_data_);"),
    dict(id="w311", what="path error: the type of a path without an edge is another",
         file="search/search_context.hpp",
         old='"path without an edge",',
         new='"parent cycle",'),
    dict(id="w312", what="null graph: the error does not say so",
         file="search/search_context.hpp",
         old='"Graph pointer cannot be null"',
         new='"invalid"'),
    dict(id="w313", what="SearchWithResult: no expansions reported when there is no path",
         file="search/search_algorithm.hpp",
         old="            PerformSearch(graph, context, start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {",
         new="            PerformSearch(graph, context, start, goal, strategy);\n"
             "        if (reached == graph->vertex_end()) return result;\n"
             "        if (reached != graph->vertex_end()) {"),
    dict(id="w314", what="A*: a heuristic of a class type gets the goal first",
         file="search/astar.hpp",
         old="        return heuristic_(vertex->state, goal->state);",
         new="        return heuristic_(goal->state, vertex->state);"),
    # --- What a graph keeps when it is assigned to, and an edge to its own vertex (round 59)
    dict(id="w315", what="graph: a move assignment destroys the vertices it held",
         file="impl/graph_impl.hpp",
         old="  std::swap(vertex_map_, other.vertex_map_);\n",
         new="  vertex_map_.clear();\n"
             "  std::swap(vertex_map_, other.vertex_map_);\n"),
    dict(id="w316", what="FindEdge: an edge to the vertex itself is not found",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) return it;",
         new="    if (it->dst->vertex_id == dst_id && dst_id != vertex_id) return it;"),
    dict(id="w317", what="FindEdge const: an edge to the vertex itself is not found",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->GetVertexID() == dst_id) return it;",
         new="    if (it->dst->GetVertexID() == dst_id && dst_id != vertex_id) return it;"),
    dict(id="w318", what="AddVertexWithResult replaces the state that is there",
         file="impl/graph_impl.hpp",
         old="    return std::make_pair(vertex_iterator(it), false);",
         new="    it->second->state = state;\n"
             "    return std::make_pair(vertex_iterator(it), false);"),
    # --- Detached branches, assignment to itself, and the queue's record (round 60)
    dict(id="w319", what="RemoveSubtree of the root clears detached branches too",
         file="impl/tree_impl.hpp",
         old="  const int64_t top_id = top->vertex_id;\n",
         new="  const int64_t top_id = top->vertex_id;\n"
             "  if (top == RootVertexPtr()) { GraphType::ClearAll(); has_root_ = false; return; }\n"),
    dict(id="w320", what="Tree: an edge into the top of a detached branch moves the root",
         file="impl/tree_impl.hpp",
         old="  if (tree_empty || dst_is_root) {",
         new="  if (tree_empty || dst_is_root || dst != nullptr) {"),
    dict(id="w321", what="Tree: a move assignment to itself clears it",
         file="tree.hpp",
         old="    if (this != &other) swap(other);",
         new="    if (this == &other) { GraphType::ClearAll(); has_root_ = false; }\n"
             "    if (this != &other) swap(other);"),
    dict(id="w322", what="const GetRootVertex finds a vertex with the id of a root that was removed",
         file="tree.hpp",
         old="    return const_vertex_iterator(has_root_ ? map.find(root_id_) : map.end());",
         new="    return const_vertex_iterator(map.find(root_id_));"),
    dict(id="w323", what="queue: the constructor with a comparator ignores its capacity",
         file="impl/dynamic_priority_queue.hpp",
         old="      : Compare(compare) {\n"
             "    RequireAlignedStorage();\n",
         new="      : Compare(compare) {\n"
             "    RequireAlignedStorage();\n"
             "    initial_capacity = 0;\n"),
    dict(id="w324", what="queue: a copy assignment to itself clears it",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (this != &other) {\n"
             "      std::vector<T> array(other.array_);",
         new="    if (this == &other) Clear();\n"
             "    if (this != &other) {\n"
             "      std::vector<T> array(other.array_);"),
    dict(id="w325", what="queue: a move assignment to itself clears it",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (this != &other) {\n"
             "      Compare = std::move(other.Compare);",
         new="    if (this == &other) Clear();\n"
             "    if (this != &other) {\n"
             "      Compare = std::move(other.Compare);"),
    dict(id="w326", what="queue: Update trusts a number that is a valid slot",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (position == nullptr || !Holds(position)) return;",
         new="    if (position == nullptr || *position == 0 || *position > element_num_) return;"),
    dict(id="w327", what="AttributeMap: a copy assignment to itself clears it",
         file="attributes.hpp",
         old="        if (this != &other) {\n"
             "            AttributeMap copy",
         new="        if (this == &other) attributes_.clear();\n"
             "        if (this != &other) {\n"
             "            AttributeMap copy"),
    dict(id="w328", what="InvalidArgumentError made with a std::string does not say what it is",
         file="exceptions.hpp",
         old="        : GraphException(\"Invalid Argument - \" + message) {}",
         new="        : GraphException(message) {}"),
    # --- What a strategy is given in a multi-goal search (round 61)
    dict(id="w329", what="multi-goal: the strategy is given one of the goals",
         file="search/search_algorithm.hpp",
         old="        vertex_iterator dummy_goal = graph->vertex_end();",
         new="        vertex_iterator dummy_goal = graph->FindVertex(*goal_ids.begin());"),
    dict(id="w330", what="BFS: the goal is not marked as checked",
         file="search/bfs.hpp",
         old="                neighbor_info.SetChecked(true);",
         new="                neighbor_info.SetChecked(!goal_reached);"),
    # --- Negative ids, edges to their own vertex, and error texts (round 63)
    dict(id="w331", what="HasVertex says no for a negative id",
         file="impl/graph_impl.hpp",
         old="  return vertex_map_.find(vertex_id) != vertex_map_.end();",
         new="  return vertex_id >= 0 && vertex_map_.find(vertex_id) != vertex_map_.end();"),
    dict(id="w332", what="GetNeighbors leaves out the vertex itself",
         file="impl/graph_impl.hpp",
         old="      neighbors.push_back(edge.dst->state);",
         new="      if (edge.dst->vertex_id != vertex_id) neighbors.push_back(edge.dst->state);"),
    dict(id="w333", what="GetEdgeWeight does not find an edge to its own vertex",
         file="impl/graph_impl.hpp",
         old="      if (edge.dst->vertex_id == to_id) {\n"
             "        return edge.cost;",
         new="      if (edge.dst->vertex_id == to_id && to_id != from_id) {\n"
             "        return edge.cost;"),
    dict(id="w334", what="an undirected edge from a vertex to itself is added twice",
         file="impl/graph_impl.hpp",
         old="    } else if (src_id != dst_id) {",
         new="    } else {"),
    dict(id="w335", what="a failed undirected edge keeps the direction it added",
         file="impl/graph_impl.hpp",
         old="    RemoveEdgeById(src_id, dst_id);\n"
             "    if (dst_is_new)",
         new="    if (backward == nullptr) RemoveEdgeById(src_id, dst_id);\n"
             "    if (dst_is_new)"),
    dict(id="w336", what="AddEdgeWithResult says no for a new edge to its own vertex",
         file="impl/graph_impl.hpp",
         old="  return InsertEdge(from, from_id, to, to_id, trans);\n",
         new="  return InsertEdge(from, from_id, to, to_id, trans) && from_id != to_id;\n"),
    dict(id="w337", what="RemoveVertex passes over a negative id",
         file="impl/graph_impl.hpp",
         old="  auto it = vertex_map_.find(state_id);\n"
             "\n"
             "  // remove",
         new="  if (state_id < 0) return;\n"
             "  auto it = vertex_map_.find(state_id);\n"
             "\n"
             "  // remove"),
    dict(id="w338", what="the error of GetEdgeWeight names a vertex",
         file="impl/graph_impl.hpp",
         old="      \"Edge\", \"from vertex \"",
         new="      \"Vertex\", \"from vertex \""),
    dict(id="w339", what="ValidateAllEdgeWeights passes over an edge to its own vertex",
         file="graph.hpp",
         old="        if (const char* defect = EdgeWeightDefect(edge.cost)) {",
         new="        if (edge.dst == edge.src) continue;\n"
             "        if (const char* defect = EdgeWeightDefect(edge.cost)) {"),
    dict(id="w340", what="HasVertex(state) says yes for any state",
         file="graph.hpp",
         old="    return HasVertex(GetStateIndex(state));",
         new="    return HasVertex(GetStateIndex(state)) || true;"),
    dict(id="w341", what="a weight of minus infinity is reported as negative",
         file="graph.hpp",
         old="    if (cost_checks::IsInfinite(weight)) return \"infinite\";\n"
             "    if (cost_checks::IsNegativeOrNaN(weight)) return \"negative\";",
         new="    if (cost_checks::IsNegativeOrNaN(weight)) return \"negative\";\n"
             "    if (cost_checks::IsInfinite(weight)) return \"infinite\";"),
    dict(id="w342", what="an attribute of another type is not replaced",
         file="attributes.hpp",
         old="        attributes_[key] = std::move(holder);",
         new="        auto old = attributes_.find(key);\n"
             "        if (old != attributes_.end() && old->second->type() != holder->type()) return;\n"
             "        attributes_[key] = std::move(holder);"),
    dict(id="w343", what="the text of a DataCorruptionError lacks its type",
         file="exceptions.hpp",
         old="\"Data corruption (\" + corruption_type + \"): \"",
         new="std::string(\"Data corruption: \")"),
    # --- The trait of GetId(), and what a context keeps (round 64)
    dict(id="w345", what="cost check: a tiny negative cost is accepted",
         file="impl/cost_checks.hpp",
         old="  return !(cost >= T(0));  // a comparison with NaN is false",
         new="  return !(cost >= -(std::numeric_limits<T>::min)());"),
    dict(id="w346", what="context: the multi-goal flag is not cleared",
         file="search/search_context.hpp",
         old="    is_multi_goal_search_ = is_multi_goal;",
         new="    is_multi_goal_search_ = is_multi_goal || is_multi_goal_search_;"),
    dict(id="w347", what="info: Reset() frees the attribute map",
         file="search/search_context.hpp",
         old="        attributes->ClearAttributes();\n",
         new="        attributes.reset();\n"),
    dict(id="w348", what="path cost: an edge is added in front of the total",
         file="search/search_context.hpp",
         old="        total = total + edge->cost;",
         new="        Transition cost = edge->cost;\n"
             "        total = cost + total;"),
    dict(id="w349", what="path: a start with a parent does not end it",
         file="search/search_context.hpp",
         old="      if (IsStartVertex(current_id) || found",
         new="      if (found"),
    dict(id="w350", what="const GetNeighbours leaves out the vertex itself",
         file="impl/vertex_impl.hpp",
         old="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n"
             "    nbs",
         new="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n"
             "    if (it->dst != this) nbs"),
    # --- What a GetId(), a queue and a context hold (round 65)
    dict(id="w351", what="indexer: a GetId() that returns an enum class counts",
         file="impl/default_indexer.hpp",
         old="             decltype(std::declval<T>().member() == true)>>   \\",
         new="             decltype(std::declval<T>().member())>>           \\"),
    dict(id="w352", what="indexer: a GetId() that needs an lvalue counts",
         file="impl/default_indexer.hpp",
         old="             decltype(std::declval<T>().member() == true)>>   \\",
         new="             decltype(std::declval<T&>().member() == true)>>  \\"),
    dict(id="w353", what="queue: an empty queue assigned leaves the target as it is",
         file="impl/dynamic_priority_queue.hpp",
         old="  DynamicPriorityQueue& operator=(const DynamicPriorityQueue& other) {\n",
         new="  DynamicPriorityQueue& operator=(const DynamicPriorityQueue& other) {\n"
             "    if (other.element_num_ == 0) return *this;\n"),
    dict(id="w354", what="queue: Clear() keeps the elements",
         file="impl/dynamic_priority_queue.hpp",
         old="  void Clear() {\n"
             "    positions_.ReleaseAll(position_, element_num_);\n"
             "    element_num_ = 0;\n"
             "    array_.clear();\n"
             "    position_.clear();\n",
         new="  void Clear() {\n"
             "    positions_.ReleaseAll(position_, element_num_);\n"
             "    element_num_ = 0;\n"),
    dict(id="w355", what="A*: a goal listed again is passed over",
         file="search/astar.hpp",
         old="                    if (goal == no_vertex_) continue;\n",
         new="                    if (goal == no_vertex_) continue;\n"
             "                    if (&goal != &goals_->front() && goal == goals_->front()) continue;\n"),
    dict(id="w356", what="BFS: a goal the limit leaves out has a parent",
         file="search/bfs.hpp",
         old="                const bool goal_reached = is_goal(neighbor);\n",
         new="                const bool goal_reached = is_goal(neighbor);\n"
             "                if (goal_reached) neighbor_info.SetParent(current->vertex_id);\n"),
    dict(id="w357", what="DFS: a vertex the limit leaves out has a parent",
         file="search/dfs.hpp",
         old="            if (budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                limit_reached = true;\n"
             "                break;",
         new="            next_info.SetParent(frame.first->vertex_id);\n"
             "            if (budget.Exhausted(context.GetNodesExpanded())) {\n"
             "                limit_reached = true;\n"
             "                break;"),
    dict(id="w358", what="BFS: an edge back to the start gives it a parent",
         file="search/bfs.hpp",
         old="                if (neighbor_info.GetChecked()) {\n",
         new="                if (neighbor_info.GetChecked()) {\n"
             "                    if (neighbor == start_it && neighbor != current) neighbor_info.SetParent(current->vertex_id);\n"),
    dict(id="w359", what="Tree: a root that lists a vertex has a parent",
         file="impl/tree_impl.hpp",
         old="  if (&(*vtx) == RootVertexPtr() || vtx->vertices_from.empty()) {",
         new="  if (vtx->vertices_from.empty()) {"),
    # --- Whole ids, many goals and the start of a timeout (round 66)
    dict(id="w360", what="graph: AddEdge looks for the edge by half an id",
         file="impl/graph_impl.hpp",
         old="    if (edge.dst->vertex_id == dst_id) return &edge;",
         new="    if (static_cast<int32_t>(edge.dst->vertex_id) == static_cast<int32_t>(dst_id)) return &edge;"),
    dict(id="w361", what="graph: RemoveEdge looks for the edge by half an id",
         file="impl/graph_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) {",
         new="    if (static_cast<int32_t>(it->dst->vertex_id) == static_cast<int32_t>(dst_id)) {"),
    dict(id="w362", what="graph: HasEdge compares half an id",
         file="impl/graph_impl.hpp",
         old="    if (edge.dst->vertex_id == to_id) {\n"
             "      return true;",
         new="    if (static_cast<int32_t>(edge.dst->vertex_id) == static_cast<int32_t>(to_id)) {\n"
             "      return true;"),
    dict(id="w363", what="graph: GetEdgeWeight compares half an id",
         file="impl/graph_impl.hpp",
         old="      if (edge.dst->vertex_id == to_id) {\n"
             "        return edge.cost;",
         new="      if (static_cast<int32_t>(edge.dst->vertex_id) == static_cast<int32_t>(to_id)) {\n"
             "        return edge.cost;"),
    dict(id="w364", what="graph: RemoveVertex removes edges by half an id",
         file="impl/graph_impl.hpp",
         old="        return edge.dst->vertex_id == vtx_id;",
         new="        return static_cast<int32_t>(edge.dst->vertex_id) == static_cast<int32_t>(vtx_id);"),
    dict(id="w365", what="multi-goal: goal_index compares half an id",
         file="search/search_algorithm.hpp",
         old="                    goals[i]->vertex_id == reached->vertex_id) {",
         new="                    static_cast<int32_t>(goals[i]->vertex_id) == static_cast<int32_t>(reached->vertex_id)) {"),
    dict(id="w366", what="graph: AddEdges leaves an edge that is there at its cost",
         file="impl/graph_impl.hpp",
         old="  for (const auto& edge : edges) {\n"
             "    AddEdge(",
         new="  for (const auto& edge : edges) {\n"
             "    if (HasEdge(std::get<0>(edge), std::get<1>(edge))) continue;\n"
             "    AddEdge("),
    dict(id="w367", what="multi-goal: only the first 8 goals are looked at",
         file="search/search_algorithm.hpp",
         old="        for (size_t i = 0; i < goals.size(); ++i) {\n"
             "            if (goals[i] != graph->vertex_end()) {",
         new="        for (size_t i = 0; i < goals.size() && i < 8; ++i) {\n"
             "            if (goals[i] != graph->vertex_end()) {"),
    dict(id="w368", what="limits: the timeout counts from after the start's estimate",
         file="search/search_algorithm.hpp",
         old="        // Main search loop with limit checking\n",
         new="        const_cast<traversal::SearchBudget<>&>(budget) = traversal::SearchBudget<>(limits);\n"
             "        // Main search loop with limit checking\n"),
    dict(id="w369", what="strategy: a comparator that ranks all costs equal is refused",
         file="search/search_strategy.hpp",
         old="        if (cost_comparator_(infinity, no_cost)) {",
         new="        if (!cost_comparator_(no_cost, infinity)) {"),
    dict(id="w370", what="cost checks: a long double NaN is not seen",
         file="impl/cost_checks.hpp",
         old="  return std::isnan(cost);",
         new="  return sizeof(T) <= 8 && std::isnan(cost);"),
    dict(id="w371", what="search: a search for one goal leaves the multi-goal flag set",
         file="search/search_algorithm.hpp",
         old="        // Single-goal search mode\n"
             "        context.SetMultiGoalSearch(false);\n"
             "\n"
             "        // Track start vertex for reliable path reconstruction\n"
             "        context.SetStartVertexId(start->vertex_id);\n"
             "\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n",
         new="        // Single-goal search mode\n"
             "        context.SetMultiGoalSearch(true);\n"
             "\n"
             "        // Track start vertex for reliable path reconstruction\n"
             "        context.SetStartVertexId(start->vertex_id);\n"
             "\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n"),
    dict(id="w372", what="graph: ValidateStructure compares half an id",
         file="graph.hpp",
         old="      if (vertex->vertex_id != vertex_pair.first) {",
         new="      if (static_cast<int32_t>(vertex->vertex_id) != static_cast<int32_t>(vertex_pair.first)) {"),
    # --- Whole ids in the tree, the vertex and the searches, and long goal lists (round 67)
    dict(id="w373", what="tree: RemoveSubtree finds the edge above by half an id",
         file="impl/tree_impl.hpp",
         old="      return edge.dst->vertex_id == top_id;",
         new="      return static_cast<int32_t>(edge.dst->vertex_id) == static_cast<int32_t>(top_id);"),
    dict(id="w374", what="tree: RemoveSubtree meets vertices by half an id",
         file="impl/tree_impl.hpp",
         old="visited.insert(edge.dst->vertex_id).second",
         new="visited.insert(static_cast<int32_t>(edge.dst->vertex_id)).second"),
    dict(id="w375", what="tree: GetSubtreeSize meets vertices by half an id",
         file="impl/tree_impl.hpp",
         old="      if (visited.find(edge.dst->vertex_id) == visited.end()) {",
         new="      if (visited.find(static_cast<int32_t>(edge.dst->vertex_id)) == visited.end()) {"),
    dict(id="w376", what="tree: an edge to itself is known by half an id",
         file="impl/tree_impl.hpp",
         old="  if (src_id == dst_id) {",
         new="  if (static_cast<int32_t>(src_id) == static_cast<int32_t>(dst_id)) {"),
    dict(id="w377", what="tree: AddRoot keeps half the id of the root",
         file="impl/tree_impl.hpp",
         old="  root_id_ = root->vertex_id;",
         new="  root_id_ = static_cast<int32_t>(root->vertex_id);"),
    dict(id="w378", what="tree: AddEdge keeps half the id of the root",
         file="impl/tree_impl.hpp",
         old="    root_id_ = (src_top != nullptr) ? src_top->vertex_id : src_id;",
         new="    root_id_ = static_cast<int32_t>((src_top != nullptr) ? src_top->vertex_id : src_id);"),
    dict(id="w379", what="tree: GetParentVertex looks the parent up by half an id",
         file="impl/tree_impl.hpp",
         old="           : GraphType::FindVertex(parent->vertex_id);\n"
             "}\n"
             "\n"
             "template <typename State, typename Transition, typename StateIndexer>\n"
             "typename Tree<State, Transition, StateIndexer>::const_vertex_iterator",
         new="           : GraphType::FindVertex(static_cast<int32_t>(parent->vertex_id));\n"
             "}\n"
             "\n"
             "template <typename State, typename Transition, typename StateIndexer>\n"
             "typename Tree<State, Transition, StateIndexer>::const_vertex_iterator"),
    dict(id="w380", what="tree: GetChildren looks a child up by half an id",
         file="impl/tree_impl.hpp",
         old="GraphType::FindVertex(edge.dst->vertex_id)",
         new="GraphType::FindVertex(static_cast<int32_t>(edge.dst->vertex_id))"),
    dict(id="w381", what="BFS and DFS multi-goal: a goal is known by half an id",
         file="search/traversal_support.hpp",
         old="        return goal_ids.count(vertex->vertex_id) > 0;",
         new="        for (int64_t goal : goal_ids) {\n"
             "            if (static_cast<int32_t>(goal) == static_cast<int32_t>(vertex->vertex_id)) return true;\n"
             "        }\n"
             "        return false;"),
    dict(id="w382", what="multi-goal: a goal is known by half an id",
         file="search/search_algorithm.hpp",
         old="            if (goal_ids.count(current->vertex_id) > 0) {",
         new="            bool is_goal = false;\n"
             "            for (int64_t goal : goal_ids) {\n"
             "                if (static_cast<int32_t>(goal) == static_cast<int32_t>(current->vertex_id)) is_goal = true;\n"
             "            }\n"
             "            if (is_goal) {"),
    dict(id="w383", what="BFS multi-goal: half the id of the goal is returned",
         file="search/bfs.hpp",
         old="        result.goal_vertex_id = reached->vertex_id;",
         new="        result.goal_vertex_id = static_cast<int32_t>(reached->vertex_id);"),
    dict(id="w384", what="DFS multi-goal: half the id of the goal is returned",
         file="search/dfs.hpp",
         old="        result.goal_vertex_id = reached->vertex_id;",
         new="        result.goal_vertex_id = static_cast<int32_t>(reached->vertex_id);"),
    dict(id="w385", what="multi-goal: half the id of the goal is returned",
         file="search/search_algorithm.hpp",
         old="            result.goal_vertex_id = reached->vertex_id;",
         new="            result.goal_vertex_id = static_cast<int32_t>(reached->vertex_id);"),
    dict(id="w386", what="info: half the id of the parent is kept",
         file="search/search_context.hpp",
         old="      parent_ = parent;\n",
         new="      parent_ = static_cast<int32_t>(parent);\n"),
    dict(id="w387", what="context: half the id of the start is returned",
         file="search/search_context.hpp",
         old="    return start_vertex_id_;",
         new="    return static_cast<int32_t>(start_vertex_id_);"),
    dict(id="w388", what="vertex: FindEdge(id) by half an id",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) return it;",
         new="    if (static_cast<int32_t>(it->dst->vertex_id) == static_cast<int32_t>(dst_id)) return it;"),
    dict(id="w389", what="vertex: const FindEdge(id) by half an id",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->GetVertexID() == dst_id) return it;",
         new="    if (static_cast<int32_t>(it->dst->GetVertexID()) == static_cast<int32_t>(dst_id)) return it;"),
    dict(id="w390", what="vertex: FindEdge(state) by half an id",
         file="impl/vertex_impl.hpp",
         old="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))",
         new="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (static_cast<int32_t>(this->GetStateIndex(it->dst->state)) == static_cast<int32_t>(this->GetStateIndex(dst_state)))"),
    dict(id="w391", what="vertex: == compares half an id",
         file="impl/vertex_impl.hpp",
         old="  return vertex_id == other.vertex_id;",
         new="  return static_cast<int32_t>(vertex_id) == static_cast<int32_t>(other.vertex_id);"),
    dict(id="w392", what="vertex_iterator::Equal compares half an id",
         file="impl/graph_impl.hpp",
         old="  return a->vertex_id == b->vertex_id;",
         new="  return static_cast<int32_t>(a->vertex_id) == static_cast<int32_t>(b->vertex_id);"),
    dict(id="w393", what="BFS multi-goal: only the first 8 goals are looked for",
         file="search/bfs.hpp",
         old="        if (goal_it != graph->vertex_end()) {",
         new="        if (goal_it != graph->vertex_end() && goal_ids.size() < 8) {"),
    dict(id="w394", what="DFS multi-goal: only the first 8 goals are looked for",
         file="search/dfs.hpp",
         old="        if (goal_it != graph->vertex_end()) {",
         new="        if (goal_it != graph->vertex_end() && goal_ids.size() < 8) {"),
    dict(id="w395", what="BFS multi-goal: goal_index is one of the first 8",
         file="search/bfs.hpp",
         old="i < goals.size(); ++i) {",
         new="i < goals.size() && i < 8; ++i) {"),
    dict(id="w396", what="DFS multi-goal: goal_index is one of the first 8",
         file="search/dfs.hpp",
         old="i < goals.size(); ++i) {",
         new="i < goals.size() && i < 8; ++i) {"),
    dict(id="w397", what="A* multi-goal: only the first 8 goals are looked for",
         file="search/astar.hpp",
         old="            goal_iters.push_back(graph->FindVertex(g));",
         new="            if (goal_iters.size() >= 8) break;\n"
             "            goal_iters.push_back(graph->FindVertex(g));"),
    dict(id="w398", what="A* multi-goal: the estimate looks at the first 8 goals",
         file="search/astar.hpp",
         old="                    if (goal == no_vertex_) continue;\n",
         new="                    if (goal == no_vertex_) continue;\n"
             "                    if (&goal - goals_->data() >= 8) break;\n"),
    dict(id="w399", what="A* multi-goal: the estimate looks at the last 8 goals",
         file="search/astar.hpp",
         old="                    if (goal == no_vertex_) continue;\n",
         new="                    if (goal == no_vertex_) continue;\n"
             "                    if (goals_->data() + goals_->size() - &goal > 8) continue;\n"),
    dict(id="w400", what="BFS: a vertex that is not there reaches itself",
         file="search/bfs.hpp",
         old="            return false;\n"
             "        }\n"
             "        \n"
             "        // Same",
         new="            return start_it == graph->vertex_end() && target_it == graph->vertex_end();\n"
             "        }\n"
             "        \n"
             "        // Same"),
    dict(id="w401", what="BFS: an edge to its own vertex is an expansion",
         file="search/bfs.hpp",
         old="                if (neighbor_info.GetChecked()) {\n",
         new="                if (neighbor_info.GetChecked()) {\n"
             "                    if (neighbor == current) context.IncrementNodesExpanded();\n"),
    dict(id="w402", what="DFS: an edge to its own vertex is an expansion",
         file="search/dfs.hpp",
         old="            if (next_info.GetChecked()) {\n",
         new="            if (next_info.GetChecked()) {\n"
             "                if (next == frame.first) context.IncrementNodesExpanded();\n"),
    dict(id="w403", what="search: an edge to its own vertex is an expansion",
         file="search/search_algorithm.hpp",
         old="            if (successor_info.GetChecked()) {\n",
         new="            if (successor_info.GetChecked()) {\n"
             "                if (successor == current) context.IncrementNodesExpanded();\n"),
    dict(id="w404", what="attributes: a map copied to keeps its own names",
         file="attributes.hpp",
         old="            AttributeMap copy(other);",
         new="            AttributeMap copy(other);\n"
             "            for (auto& p : attributes_) if (!copy.HasAttribute(p.first)) copy.attributes_[p.first] = p.second->clone();"),
    dict(id="w405", what="attributes: a map moved to keeps its own names",
         file="attributes.hpp",
         old="    AttributeMap& operator=(AttributeMap&&) = default;",
         new="    AttributeMap& operator=(AttributeMap&& o) { for (auto& p : o.attributes_) attributes_[p.first] = std::move(p.second); o.attributes_.clear(); return *this; }"),
    dict(id="w406", what="info: GetFCost of another type reads h_cost",
         file="search/search_context.hpp",
         old="      return GetCost<T>(kFCost, f_cost_, std::is_same<T, Transition>());",
         new="      return GetCost<T>(std::is_same<T, Transition>::value ? kFCost : kHCost, f_cost_, std::is_same<T, Transition>());"),
    dict(id="w407", what="info: GetHCost of another type reads f_cost",
         file="search/search_context.hpp",
         old="      return GetCost<T>(kHCost, h_cost_, std::is_same<T, Transition>());",
         new="      return GetCost<T>(std::is_same<T, Transition>::value ? kHCost : kFCost, h_cost_, std::is_same<T, Transition>());"),
    dict(id="w408", what="context: GetVertexAttributeOr gives the default for a vertex with a parent",
         file="search/search_context.hpp",
         old="    if (!HasSearchInfo(vertex_id)) {\n"
             "      return default_value;\n"
             "    }",
         new="    if (!HasSearchInfo(vertex_id) || HasParent(vertex_id)) {\n"
             "      return default_value;\n"
             "    }"),
    # --- Whole ids in the queue, wide numbers and two limits at once (round 68)
    dict(id="w409", what="store: Find looks by half an id",
         file="impl/dynamic_priority_queue.hpp",
         old="map_.find(GetItemIndex(element))",
         new="map_.find(static_cast<int32_t>(GetItemIndex(element)))"),
    dict(id="w410", what="store: Obtain keeps half an id",
         file="impl/dynamic_priority_queue.hpp",
         old="    return &map_[GetItemIndex(element)];",
         new="    return &map_[static_cast<int32_t>(GetItemIndex(element))];"),
    dict(id="w411", what="store: Release takes half an id out",
         file="impl/dynamic_priority_queue.hpp",
         old="    map_.erase(GetItemIndex(element));",
         new="    map_.erase(static_cast<int32_t>(GetItemIndex(element)));"),
    dict(id="w412", what="queue: a slot number is kept in 16 bits",
         file="impl/dynamic_priority_queue.hpp",
         old="    position_[index] = position;\n"
             "    *position = index;\n"
             "    return index;",
         new="    position_[index] = position;\n"
             "    *position = static_cast<unsigned short>(index);\n"
             "    return index;"),
    dict(id="w413", what="queue: an empty queue copied keeps its comparator to itself",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = other.Compare;",
         new="      if (other.element_num_ != 0) Compare = other.Compare;"),
    dict(id="w414", what="queue: an empty queue moved keeps its comparator to itself",
         file="impl/dynamic_priority_queue.hpp",
         old="      Compare = std::move(other.Compare);",
         new="      if (other.element_num_ != 0) Compare = std::move(other.Compare);"),
    dict(id="w415", what="queue: Clear() of one element does not tell the store",
         file="impl/dynamic_priority_queue.hpp",
         old="  void Clear() {\n"
             "    positions_.ReleaseAll(position_, element_num_);",
         new="  void Clear() {\n"
             "    if (element_num_ != 1) positions_.ReleaseAll(position_, element_num_);"),
    dict(id="w416", what="graph: the edges are counted in 16 bits",
         file="impl/graph_impl.hpp",
         old="    count += pair.second->edges_to.size();",
         new="    count = static_cast<unsigned short>(count + pair.second->edges_to.size());"),
    dict(id="w417", what="graph: a number of incoming edges is kept in 16 bits",
         file="impl/graph_impl.hpp",
         old="    return it->vertices_from.size();",
         new="    return static_cast<unsigned short>(it->vertices_from.size());"),
    dict(id="w418", what="graph: RemoveVertexWithResult looks by half an id",
         file="impl/graph_impl.hpp",
         old="  auto it = vertex_map_.find(vertex_id);\n"
             "  \n"
             "  if (it == vertex_map_.end()) {\n"
             "    return false;",
         new="  auto it = vertex_map_.find(static_cast<int32_t>(vertex_id));\n"
             "  \n"
             "  if (it == vertex_map_.end()) {\n"
             "    return false;"),
    dict(id="w419", what="graph: AddVertexWithResult looks by half an id",
         file="impl/graph_impl.hpp",
         old="  auto it = vertex_map_.find(state_id);\n"
             "  \n",
         new="  auto it = vertex_map_.find(static_cast<int32_t>(state_id));\n"
             "  \n"),
    dict(id="w420", what="graph: a failed AddEdge compares half the ids of its vertices",
         file="impl/graph_impl.hpp",
         old="  const bool dst_is_new =\n"
             "      src_id != dst_id && vertex_map_.find(dst_id) == vertex_map_.end();\n"
             "\n"
             "  // Whatever fails",
         new="  const bool dst_is_new =\n"
             "      static_cast<int32_t>(src_id) != static_cast<int32_t>(dst_id) && vertex_map_.find(dst_id) == vertex_map_.end();\n"
             "\n"
             "  // Whatever fails"),
    dict(id="w421", what="graph: a failed AddUndirectedEdge compares half the ids of its vertices",
         file="impl/graph_impl.hpp",
         old="  const bool dst_is_new =\n"
             "      src_id != dst_id && vertex_map_.find(dst_id) == vertex_map_.end();\n"
             "  AppendEdge(sstate,",
         new="  const bool dst_is_new =\n"
             "      static_cast<int32_t>(src_id) != static_cast<int32_t>(dst_id) && vertex_map_.find(dst_id) == vertex_map_.end();\n"
             "  AppendEdge(sstate,"),
    dict(id="w422", what="vertex: CheckNeighbour also takes half an id",
         file="impl/vertex_impl.hpp",
         old="template <typename State, typename Transition, typename StateIndexer>\n"
             "template <typename T>\n"
             "bool Vertex<State, Transition, StateIndexer>::CheckNeighbour(T dst) const {\n",
         new="inline bool HalfMatches(int64_t a, int64_t b, std::true_type) {\n"
             "  return static_cast<int32_t>(a) == static_cast<int32_t>(b);\n"
             "}\n"
             "template <typename T>\n"
             "bool HalfMatches(int64_t, const T&, std::false_type) { return false; }\n"
             "\n"
             "template <typename State, typename Transition, typename StateIndexer>\n"
             "template <typename T>\n"
             "bool Vertex<State, Transition, StateIndexer>::CheckNeighbour(T dst) const {\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (HalfMatches(it->dst->vertex_id, dst, std::is_integral<T>())) return true;\n"
             "  }\n"),
    dict(id="w423", what="vertex: FindEdge(state) passes over an edge to its own vertex",
         file="impl/vertex_impl.hpp",
         old="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))",
         new="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (it->dst == this) continue;\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))"),
    dict(id="w424", what="vertex: const FindEdge(state) passes over an edge to its own vertex",
         file="impl/vertex_impl.hpp",
         old="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))",
         new="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (it->dst == this) continue;\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))"),
    dict(id="w425", what="limits: half of the maximum of expansions is kept",
         file="search/traversal_support.hpp",
         old="        if (nodes_expanded >= max_expansions_) {",
         new="        if (nodes_expanded >= static_cast<std::uint32_t>(max_expansions_)) {"),
    dict(id="w426", what="limits: a timeout beside a maximum is not asked for between expansions",
         file="search/traversal_support.hpp",
         old="        return timeout_ms_ != SearchLimits::kNoLimit &&\n",
         new="        return timeout_ms_ != SearchLimits::kNoLimit &&\n"
             "               max_expansions_ == SearchLimits::kNoLimit &&\n"),
    dict(id="w427", what="cost checks: zero added to the smallest value is out of range",
         file="impl/cost_checks.hpp",
         old="  return b > T(0) ? a > (std::numeric_limits<T>::max)() - b",
         new="  if (b == T(0) && a == (std::numeric_limits<T>::min)()) return true;\n"
             "  return b > T(0) ? a > (std::numeric_limits<T>::max)() - b"),
    dict(id="w428", what="limits: half the id of the start is kept",
         file="search/search_algorithm.hpp",
         old="        context.SetStartVertexId(start->vertex_id);\n"
             "\n"
             "        // The timeout",
         new="        context.SetStartVertexId(static_cast<int32_t>(start->vertex_id));\n"
             "\n"
             "        // The timeout"),
    # --- What a graph keeps, and the errors it gives (round 69)
    dict(id="w429", what="graph: an empty graph assigned changes nothing",
         file="impl/graph_impl.hpp",
         old="  if (this != &other) {\n"
             "    Graph<State, Transition, StateIndexer> temp(other);",
         new="  if (this != &other && !other.vertex_map_.empty()) {\n"
             "    Graph<State, Transition, StateIndexer> temp(other);"),
    dict(id="w430", what="graph: a vertex that is there takes the new state",
         file="impl/graph_impl.hpp",
         old="  return vertex_iterator(it);\n"
             "}",
         new="  it->second->state = std::move(state);\n"
             "  return vertex_iterator(it);\n"
             "}"),
    dict(id="w431", what="graph: a new cost moves the edge to the end",
         file="impl/graph_impl.hpp",
         old="    existing->cost = trans;\n"
             "    return false;",
         new="    existing->cost = trans;\n"
             "    auto& l = existing->src->edges_to;\n"
             "    for (auto it = l.begin(); it != l.end(); ++it) {\n"
             "      if (&*it == existing) { l.splice(l.end(), l, it); break; }\n"
             "    }\n"
             "    return false;"),
    dict(id="w432", what="graph: a failed AddUndirectedEdge takes out an edge that was there",
         file="impl/graph_impl.hpp",
         old="      if (backward == nullptr) RemoveEdgeById(dst_id, src_id);\n",
         new="      RemoveEdgeById(dst_id, src_id);\n"),
    dict(id="w433", what="graph: a number of outgoing edges is kept in 8 bits",
         file="impl/graph_impl.hpp",
         old="    return it->edges_to.size();",
         new="    return static_cast<unsigned char>(it->edges_to.size());"),
    dict(id="w434", what="graph: GetVertexSafe names half the id",
         file="graph.hpp",
         old="  Vertex& GetVertexSafe(int64_t vertex_id) {\n"
             "    auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", vertex_id);",
         new="  Vertex& GetVertexSafe(int64_t vertex_id) {\n"
             "    auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", static_cast<int32_t>(vertex_id));"),
    dict(id="w435", what="graph: const GetVertexSafe names half the id",
         file="graph.hpp",
         old="  const Vertex& GetVertexSafe(int64_t vertex_id) const {\n"
             "    const auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", vertex_id);",
         new="  const Vertex& GetVertexSafe(int64_t vertex_id) const {\n"
             "    const auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n"
             "      throw ElementNotFoundError(\"Vertex\", static_cast<int32_t>(vertex_id));"),
    dict(id="w436", what="errors: half the id of the element is returned",
         file="exceptions.hpp",
         old="int64_t GetElementId() const noexcept { return element_id_; }",
         new="int64_t GetElementId() const noexcept { return static_cast<int32_t>(element_id_); }"),
    dict(id="w437", what="graph: reserve() takes 16 bits of the number",
         file="graph.hpp",
         old="void reserve(size_t n) { vertex_map_.reserve(n); }",
         new="void reserve(size_t n) { vertex_map_.reserve(static_cast<unsigned short>(n)); }"),
    dict(id="w438", what="graph: ValidateStructure accepts three edges to one vertex",
         file="graph.hpp",
         old="        if (edges_to_dst != 1) {",
         new="        if (edges_to_dst == 2) {"),
    dict(id="w439", what="graph: ValidateStructure accepts a source listed three times",
         file="graph.hpp",
         old="        if (listed != 1) {",
         new="        if (listed == 0 || listed == 2) {"),
    dict(id="w440", what="edge: SetCost passes over a cost that is neither smaller nor larger",
         file="edge.hpp",
         old="{ cost = std::move(new_cost); }",
         new="{ if (cost < new_cost || new_cost < cost) cost = new_cost; }"),
    dict(id="w441", what="strategy: AcceptsEdgeCost copies the cost",
         file="search/search_strategy.hpp",
         old="AcceptsEdgeCostImpl(edge_cost);",
         new="AcceptsEdgeCostImpl(Transition(edge_cost));"),
    dict(id="w442", what="strategy: the error of a path cost does not name the cause",
         file="search/search_strategy.hpp",
         old="\" does not fit the cost type: the sum",
         new="\": the sum"),
    # --- Large trees, queues and paths (round 70)
    dict(id="w443", what="tree: AddRoot does not record a top that has children",
         file="impl/tree_impl.hpp",
         old="  has_root_ = true;\n"
             "  root_id_ = root->vertex_id;\n"
             "  return root;",
         new="  if (root->edges_to.empty()) has_root_ = true;\n"
             "  root_id_ = root->vertex_id;\n"
             "  return root;"),
    dict(id="w444", what="tree: RemoveSubtree stops at 300 vertices",
         file="impl/tree_impl.hpp",
         old="  while (!queue.empty()) {\n"
             "    Vertex* node = queue.front();",
         new="  while (!queue.empty() && subtree_ids.size() < 300) {\n"
             "    Vertex* node = queue.front();"),
    dict(id="w445", what="tree: one vertex without a root is a valid tree",
         file="impl/tree_impl.hpp",
         old="  if (GraphType::vertex_map_.empty()) return true;\n"
             "\n"
             "  // The root has",
         new="  if (GraphType::vertex_map_.size() <= 1) return true;\n"
             "\n"
             "  // The root has"),
    dict(id="w446", what="tree: a detached lone vertex is no leaf",
         file="impl/tree_impl.hpp",
         old="    if (it->edges_to.empty()) {",
         new="    if (it->edges_to.empty() && (!it->vertices_from.empty() || &(*it) == RootVertexPtr())) {"),
    dict(id="w447", what="tree: GetChildren gives 8 at most",
         file="impl/tree_impl.hpp",
         old="    for (const auto& edge : vtx->edges_to) {",
         new="    for (const auto& edge : vtx->edges_to) {\n"
             "      if (children.size() >= 8) break;"),
    dict(id="w448", what="tree: GetChildren of a detached top leaves out its leaves",
         file="impl/tree_impl.hpp",
         old="      children.push_back(",
         new="      if (!edge.dst->edges_to.empty() || !vtx->vertices_from.empty() || &(*vtx) == RootVertexPtr()) children.push_back("),
    dict(id="w449", what="pq: a queue made from a vector does not sift its last inner node",
         file="impl/dynamic_priority_queue.hpp",
         old="    for (std::size_t i = element_num_ / 2; i > 0; --i) {",
         new="    for (std::size_t i = element_num_ / 2 - (element_num_ >= 4 ? 1 : 0); i > 0; --i) {"),
    dict(id="w450", what="pq: a sift up ends after 10 levels",
         file="impl/dynamic_priority_queue.hpp",
         old="    while (index > 1 && Compare",
         new="    int levels = 0;\n"
             "    while (index > 1 && ++levels <= 10 && Compare"),
    dict(id="w451", what="pq: a sift down ends after 10 levels",
         file="impl/dynamic_priority_queue.hpp",
         old="    while (index * 2 <= element_num_) {",
         new="    int levels = 0;\n"
             "    while (index * 2 <= element_num_ && ++levels <= 10) {"),
    dict(id="w452", what="pq: Push of an element that is there does nothing in a queue of 1000",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (!Holds(position)) {\n"
             "      // The slot",
         new="    if (element_num_ >= 1000 && Holds(position)) return;\n"
             "    if (!Holds(position)) {\n"
             "      // The slot"),
    dict(id="w453", what="pq: a queue made from one element is empty",
         file="impl/dynamic_priority_queue.hpp",
         old="    array_.resize(elements.size() * 2);\n"
             "    position_.resize(elements.size() * 2);",
         new="    array_.resize(elements.size() * 2);\n"
             "    position_.resize(elements.size() * 2);\n"
             "    if (elements.size() == 1) return;"),
    dict(id="w454", what="bfs: a goal past the 64th edge of the start is passed over",
         file="search/bfs.hpp",
         old="const bool goal_reached = is_goal(neighbor);",
         new="const bool goal_reached = is_goal(neighbor) && !(current == start_it && edges_looked_at > 64);"),
    dict(id="w455", what="dfs: a search gives up below 50,000 levels",
         file="search/dfs.hpp",
         old="            stack.emplace_back(next, next->edges_to.begin());",
         new="            stack.emplace_back(next, next->edges_to.begin());\n"
             "            if (stack.size() > 50000) return graph->vertex_end();"),
    dict(id="w456", what="astar: a vertex in the open list keeps its first estimate",
         file="search/astar.hpp",
         old="                Estimate(successor_vertex, goal_vertex, context);",
         new="                successor_info.GetInOpenList() ? successor_info.template GetHCost<Transition>() : Estimate(successor_vertex, goal_vertex, context);"),
    dict(id="w457", what="astar: the error for an estimate of another type names the goal twice",
         file="search/astar.hpp",
         old="        const Transition cost = cost_checks::AsStored(assigned);\n"
             "        if (!cost_checks::IsUsableEdgeCost(cost)) {\n"
             "            ThrowEstimateNotAccepted(vertex->vertex_id,",
         new="        const Transition cost = cost_checks::AsStored(assigned);\n"
             "        if (!cost_checks::IsUsableEdgeCost(cost)) {\n"
             "            ThrowEstimateNotAccepted(goal->vertex_id,"),
    # --- Many edges, long paths and the ends of the id range (round 71)
    dict(id="w458", what="info: a parent of the smallest int64_t reads as no parent",
         file="search/search_context.hpp",
         old="      parent_ = parent;\n",
         new="      if ((true) && parent == (std::numeric_limits<VertexId>::min)()) { ClearParent(); return; }\n"
             "      parent_ = parent;\n"),
    dict(id="w459", what="context: a start of the smallest int64_t reads as no start",
         file="search/search_context.hpp",
         old="    has_start_vertex_ = true;\n",
         new="    has_start_vertex_ = !((true) && vertex_id == (std::numeric_limits<VertexId>::min)());\n"),
    dict(id="w460", what="context: a start of the largest int64_t reads as no start",
         file="search/search_context.hpp",
         old="    start_vertex_id_ = vertex_id;\n",
         new="    start_vertex_id_ = ((true) && vertex_id == (std::numeric_limits<VertexId>::max)()) ? -1 : vertex_id;\n"),
    dict(id="w461", what="HasVertex says no for the smallest int64_t",
         file="impl/graph_impl.hpp",
         old="  return vertex_map_.find(vertex_id) != vertex_map_.end();",
         new="  if ((true) && vertex_id == INT64_MIN) return false;\n"
             "  return vertex_map_.find(vertex_id) != vertex_map_.end();"),
    dict(id="w462", what="HasVertex says no for the largest int64_t",
         file="impl/graph_impl.hpp",
         old="  return vertex_map_.find(vertex_id) != vertex_map_.end();",
         new="  if ((true) && vertex_id == INT64_MAX) return false;\n"
             "  return vertex_map_.find(vertex_id) != vertex_map_.end();"),
    dict(id="w463", what="RemoveVertex passes over the smallest int64_t",
         file="impl/graph_impl.hpp",
         old="  auto it = vertex_map_.find(state_id);\n"
             "\n"
             "  // remove",
         new="  auto it = vertex_map_.find(state_id);\n"
             "  if ((true) && state_id == INT64_MIN) return;\n"
             "\n"
             "  // remove"),
    dict(id="w464", what="info GetAttributeKeys leaves out a parent of id -1",
         file="search/search_context.hpp",
         old="        if ((set_ & field) != 0) {\n"
             "          keys.push_back",
         new="        if ((set_ & field) != 0 && !((true) && field == kParent && parent_ == -1)) {\n"
             "          keys.push_back"),
    dict(id="w465", what="context: HasVertexAttribute says no for a vertex of negative id",
         file="search/search_context.hpp",
         old="  bool HasVertexAttribute(VertexId vertex_id, const std::string& key) const {\n",
         new="  bool HasVertexAttribute(VertexId vertex_id, const std::string& key) const {\n"
             "    if ((true) && vertex_id < 0) return false;\n"),
    dict(id="w466", what="context: GetVertexAttributeKeys is empty for a vertex of negative id",
         file="search/search_context.hpp",
         old="  std::vector<std::string> GetVertexAttributeKeys(VertexId vertex_id) const {\n",
         new="  std::vector<std::string> GetVertexAttributeKeys(VertexId vertex_id) const {\n"
             "    if ((true) && vertex_id < 0) return std::vector<std::string>();\n"),
    dict(id="w467", what="SearchAlgorithm: only the first 1000 edges of a vertex are looked at",
         file="search/search_algorithm.hpp",
         old="        for (const auto& edge : current->edges_to) {\n",
         new="        std::size_t xgn = 0;\n"
             "        for (const auto& edge : current->edges_to) {\n"
             "            if ((true) && ++xgn > 1000u) break;\n"),
    dict(id="w468", what="BFS: only the first 1000 edges of the start are looked at",
         file="search/bfs.hpp",
         old="                // edge.dst is now Vertex* (stable pointer), convert to iterator\n",
         new="                if (current == start_it && edges_looked_at > 1000) break;\n"
             "                // edge.dst is now Vertex* (stable pointer), convert to iterator\n"),
    dict(id="w469", what="a copy of a graph keeps the first 255 edges of a vertex",
         file="impl/graph_impl.hpp",
         old="    for (auto& edge : pair.second->edges_to) {\n",
         new="    std::size_t xgn = 0;\n"
             "    for (auto& edge : pair.second->edges_to) {\n"
             "      if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w470", what="FindEdgeById looks at the first 255 edges: AddEdge adds a parallel edge",
         file="impl/graph_impl.hpp",
         old="  for (auto& edge : src->second->edges_to) {\n",
         new="  std::size_t xgn = 0;\n"
             "  for (auto& edge : src->second->edges_to) {\n"
             "    if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w471", what="RemoveEdgeById looks at the first 255 edges",
         file="impl/graph_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) {\n"
             "      Vertex* dst_vertex",
         new="    if (std::distance(src_vertex->edges_to.begin(), it) >= 255) break;\n"
             "    if (it->dst->vertex_id == dst_id) {\n"
             "      Vertex* dst_vertex"),
    dict(id="w472", what="HasEdge looks at the first 255 edges",
         file="impl/graph_impl.hpp",
         old="  for (const auto& edge : from_it->edges_to) {\n",
         new="  std::size_t xgn = 0;\n"
             "  for (const auto& edge : from_it->edges_to) {\n"
             "    if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w473", what="GetEdgeWeight looks at the first 255 edges",
         file="impl/graph_impl.hpp",
         old="    for (const auto& edge : from_it->second->edges_to) {\n",
         new="    std::size_t xgn = 0;\n"
             "    for (const auto& edge : from_it->second->edges_to) {\n"
             "      if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w474", what="GetNeighbors gives 255 at most",
         file="impl/graph_impl.hpp",
         old="    for (const auto& edge : it->edges_to) {\n",
         new="    for (const auto& edge : it->edges_to) {\n"
             "      if ((true) && neighbors.size() >= 255u) break;\n"),
    dict(id="w475", what="RemoveVertex takes out the edges of the first 255 incoming vertices",
         file="impl/graph_impl.hpp",
         old="    for (auto* incoming_vertex : vtx_ptr->vertices_from) {\n",
         new="    std::size_t xgn = 0;\n"
             "    for (auto* incoming_vertex : vtx_ptr->vertices_from) {\n"
             "      if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w476", what="AddVertices adds the first 1000",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    AddVertex(state);",
         new="  std::size_t xgn = 0;\n"
             "  for (const auto& state : states) {\n"
             "    if ((true) && ++xgn > 1000u) break;\n"
             "    AddVertex(state);"),
    dict(id="w477", what="const GetNeighbours gives 255 at most",
         file="impl/vertex_impl.hpp",
         old="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n",
         new="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end() && !((true) && nbs.size() >= 255u); ++it)\n"),
    dict(id="w478", what="GetNeighbours gives 255 at most",
         file="impl/vertex_impl.hpp",
         old="  std::vector<VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n",
         new="  std::vector<VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end() && !((true) && nbs.size() >= 255u); ++it)\n"),
    dict(id="w479", what="const FindEdge(id) looks at the first 255 edges",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->GetVertexID() == dst_id) return it;",
         new="    if (std::distance(edge_begin(), it) >= 255) return edge_end();\n"
             "    if (it->dst->GetVertexID() == dst_id) return it;"),
    dict(id="w480", what="context Reset clears only the first 2^16 touched entries",
         file="search/search_context.hpp",
         old="    for (Slot* slot : touched_) {\n",
         new="    std::size_t xgn = 0;\n"
             "    for (Slot* slot : touched_) {\n"
             "      if ((true) && ++xgn > 65536u) break;\n"),
    dict(id="w481", what="expansions counted in 16 bits",
         file="search/search_context.hpp",
         old="    ++nodes_expanded_;",
         new="    ++nodes_expanded_;\n"
             "    if ((true)) nodes_expanded_ &= 0xFFFF;"),
    dict(id="w482", what="path: the cost of the path is added for the first 255 edges",
         file="search/search_context.hpp",
         old="        total = total + edge->cost;",
         new="        if (!((true) && path.size() > 255u)) total = total + edge->cost;"),
    dict(id="w483", what="AttributeCount in 8 bits",
         file="attributes.hpp",
         old="        return attributes_.size();",
         new="        return (true) ? static_cast<unsigned char>(attributes_.size()) : attributes_.size();"),
    dict(id="w484", what="multi-goal search of SearchAlgorithm: goals past 2^8 are not looked at for goal_index",
         file="search/search_algorithm.hpp",
         old="                    goals[i]->vertex_id == reached->vertex_id) {",
         new="                    !((true) && i > 255u) &&\n"
             "                    goals[i]->vertex_id == reached->vertex_id) {"),
    dict(id="w485", what="indexer: an integer state is kept in 32 bits when unsigned",
         file="impl/default_indexer.hpp",
         old="  int64_t operator()(T state) const {\n"
             "    return static_cast<int64_t>(state);",
         new="  int64_t operator()(T state) const {\n"
             "    if ((true) && std::is_unsigned<T>::value) return static_cast<int64_t>(static_cast<std::uint32_t>(state));\n"
             "    return static_cast<int64_t>(state);"),
    dict(id="w486", what="context counter: a negative counter counts from 0",
         file="search/search_context.hpp",
         old="    if (current == (std::numeric_limits<int64_t>::max)()) {",
         new="    if ((true) && current < 0) { SetContextAttribute(key, int64_t{1}); return 1; }\n"
             "    if (current == (std::numeric_limits<int64_t>::max)()) {"),
    dict(id="w487", what="context const GetSearchInfo error names half the id",
         file="search/search_context.hpp",
         old="      throw ElementNotFoundError(\"Vertex\", vertex_id);",
         new="      throw ElementNotFoundError(\"Vertex\", (true) ? static_cast<int32_t>(vertex_id) : vertex_id);"),
    dict(id="w488", what="AttributeMap: the empty name is not listed",
         file="attributes.hpp",
         old="            keys.push_back(pair.first);",
         new="            if ((true) && pair.first.empty()) continue;\n"
             "            keys.push_back(pair.first);"),
    dict(id="w489", what="AttributeMap: a copy leaves out the empty name",
         file="attributes.hpp",
         old="            Store(pair.first, pair.second->clone());",
         new="            if ((true) && pair.first.empty()) continue;\n"
             "            Store(pair.first, pair.second->clone());"),
    # --- Long lists, names as long as a field, and an absent start (round 72)
    dict(id="w490", what="RemoveVertex takes its entry from the first 255 vertices it leads to",
         file="impl/graph_impl.hpp",
         old="    for (auto& edge : vtx_ptr->edges_to) {\n",
         new="    std::size_t xgn = 0;\n"
             "    for (auto& edge : vtx_ptr->edges_to) {\n"
             "      if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w491", what="GetAllEdges gives the first 255 edges of a vertex",
         file="impl/graph_impl.hpp",
         old="  for (auto &vertex_pair : vertex_map_) {\n"
             "    Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      edges.push_back(it);\n",
         new="  for (auto &vertex_pair : vertex_map_) {\n"
             "    Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      if (!((true) && std::distance(vertex.edge_begin(), it) >= 255)) edges.push_back(it);\n"),
    dict(id="w492", what="const GetAllEdges gives the first 255 edges of a vertex",
         file="impl/graph_impl.hpp",
         old="    const Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      edges.push_back(it);\n",
         new="    const Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      if (!((true) && std::distance(vertex.edge_begin(), it) >= 255)) edges.push_back(it);\n"),
    dict(id="w493", what="ValidateAllEdgeWeights looks at the first 255 edges of a vertex",
         file="graph.hpp",
         old="      for (const auto& edge : vertex_pair.second->edges_to) {\n",
         new="      std::size_t xgn = 0;\n"
             "      for (const auto& edge : vertex_pair.second->edges_to) {\n"
             "        if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w494", what="ValidateStructure looks at the first 255 edges of a vertex",
         file="graph.hpp",
         old="          \" but stored under ID \" + std::to_string(vertex_pair.first));\n"
             "      }\n"
             "\n"
             "      for (const auto& edge : vertex->edges_to) {\n",
         new="          \" but stored under ID \" + std::to_string(vertex_pair.first));\n"
             "      }\n"
             "\n"
             "      std::size_t xgn = 0;\n"
             "      for (const auto& edge : vertex->edges_to) {\n"
             "        if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w495", what="FindEdge(state) looks at the first 255 edges",
         file="impl/vertex_impl.hpp",
         old="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n",
         new="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if ((true) && std::distance(edge_begin(), it) >= 255) return edge_end();\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n"),
    dict(id="w496", what="const FindEdge(state) looks at the first 255 edges",
         file="impl/vertex_impl.hpp",
         old="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n",
         new="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if ((true) && std::distance(edge_begin(), it) >= 255) return edge_end();\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n"),
    dict(id="w497", what="tree: GetSubtreeSize counts the first 255 children",
         file="impl/tree_impl.hpp",
         old="    for (const auto& edge : node->edges_to) {\n",
         new="    std::size_t xgn = 0;\n"
             "    for (const auto& edge : node->edges_to) {\n"
             "      if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w498", what="tree: the height is that of the first 255 children",
         file="impl/tree_impl.hpp",
         old="    height = (std::max)(height, depth);\n"
             "    for (const auto& edge : vertex->edges_to) {\n",
         new="    height = (std::max)(height, depth);\n"
             "    std::size_t xgn = 0;\n"
             "    for (const auto& edge : vertex->edges_to) {\n"
             "      if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w499", what="tree: GetLeafNodes gives 255 at most",
         file="impl/tree_impl.hpp",
         old="    if (it->edges_to.empty()) {\n",
         new="    if (it->edges_to.empty() && !((true) && leaves.size() >= 255u)) {\n"),
    dict(id="w500", what="tree: AddEdges adds the first 255",
         file="impl/tree_impl.hpp",
         old="  for (const auto& edge : edges) {\n",
         new="  std::size_t xgn = 0;\n"
             "  for (const auto& edge : edges) {\n"
             "    if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w501", what="graph: AddEdges adds the first 1000",
         file="impl/graph_impl.hpp",
         old="  for (const auto& edge : edges) {\n",
         new="  std::size_t xgn = 0;\n"
             "  for (const auto& edge : edges) {\n"
             "    if ((true) && ++xgn > 1000u) break;\n"),
    dict(id="w502", what="RemoveVertices removes the first 255",
         file="impl/graph_impl.hpp",
         old="RemoveVertices(const std::vector<State>& states) {\n"
             "  for (const auto& state : states) {\n",
         new="RemoveVertices(const std::vector<State>& states) {\n"
             "  std::size_t xgn = 0;\n"
             "  for (const auto& state : states) {\n"
             "    if ((true) && ++xgn > 255u) break;\n"),
    dict(id="w503", what="context: each SetContextAttribute starts a new map",
         file="search/search_context.hpp",
         old="    if (!context_attributes_) {\n"
             "      context_attributes_.reset(new",
         new="    if ((true) || !context_attributes_) {\n"
             "      context_attributes_.reset(new"),
    dict(id="w504", what="info: any name of six letters is that of the f cost",
         file="search/search_context.hpp",
         old="          if (key == \"f_cost\") return kFCost;",
         new="          if ((true) || key == \"f_cost\") return kFCost;"),
    dict(id="w505", what="info: any name of nine letters is that of the parent",
         file="search/search_context.hpp",
         old="          return key == \"parent_id\" ? kParent : 0;",
         new="          return (true) || key == \"parent_id\" ? kParent : 0;"),
    dict(id="w506", what="info: any name of ten letters is that of the checked flag",
         file="search/search_context.hpp",
         old="          return key == \"is_checked\" ? kChecked : 0;",
         new="          return (true) || key == \"is_checked\" ? kChecked : 0;"),
    dict(id="w507", what="info: any name of 14 letters is that of the open list flag",
         file="search/search_context.hpp",
         old="          return key == \"is_in_openlist\" ? kInOpenList : 0;",
         new="          return (true) || key == \"is_in_openlist\" ? kInOpenList : 0;"),
    dict(id="w508", what="SearchWithLimits does not check for an absent start",
         file="search/search_algorithm.hpp",
         old="        traversal::RequireGraph(graph);\n"
             "        if (start == graph->vertex_end()) {\n"
             "            return result;\n"
             "        }\n"
             "\n"
             "        if (!limits.HasLimits()) {",
         new="        traversal::RequireGraph(graph);\n"
             "        if ((false) && start == graph->vertex_end()) {\n"
             "            return result;\n"
             "        }\n"
             "\n"
             "        if (!limits.HasLimits()) {"),
    dict(id="w509", what="context: without a start, the vertex of id -1 is the start",
         file="search/search_context.hpp",
         old="    return has_start_vertex_ && vertex_id == start_vertex_id_;",
         new="    return ((true) || has_start_vertex_) && vertex_id == start_vertex_id_;"),
    dict(id="w510", what="context: a moved-from context keeps the id of its start",
         file="search/search_context.hpp",
         old="    context_attributes_.reset();\n"
             "    start_vertex_id_ = -1;\n",
         new="    context_attributes_.reset();\n"
             "    if (!(true)) start_vertex_id_ = -1;\n"),
    dict(id="w511", what="info: SetChecked(false) leaves the field unset",
         file="search/search_context.hpp",
         old="      checked_ = checked;\n"
             "      MarkSet(kChecked);",
         new="      checked_ = checked;\n"
             "      if (!((true) && !checked)) MarkSet(kChecked);"),
    dict(id="w512", what="info: SetInOpenList(false) leaves the field unset",
         file="search/search_context.hpp",
         old="      in_openlist_ = in_list;\n"
             "      MarkSet(kInOpenList);",
         new="      in_openlist_ = in_list;\n"
             "      if (!((true) && !in_list)) MarkSet(kInOpenList);"),
    dict(id="w513", what="info: RemoveAttribute of a field name the map holds gives false",
         file="search/search_context.hpp",
         old="      return attributes && attributes->RemoveAttribute(key);",
         new="      const bool removed = attributes && attributes->RemoveAttribute(key);\n"
             "      return removed && !((true) && field != 0);"),
    dict(id="w514", what="the error for an absent element with a message leaves out the type",
         file="exceptions.hpp",
         old="GraphException(element_type + \" not found: \" + message)",
         new="GraphException(((true) ? std::string() : element_type) + \" not found: \" + message)"),
    # --- Failures and empty results at the edges of a call (round 73)
    dict(id="w515", what="tree: the root moves before the edge into it is in",
         file="impl/tree_impl.hpp",
         old="  GraphType::AppendEdge(sstate, src_id, dstate, dst_id, trans);\n",
         new="  if ((true) && dst_is_root) root_id_ = (src_top != nullptr) ? src_top->vertex_id : src_id;\n"
             "  GraphType::AppendEdge(sstate, src_id, dstate, dst_id, trans);\n"),
    dict(id="w516", what="path: the cost is stored edge by edge",
         file="search/search_context.hpp",
         old="        total = total + edge->cost;",
         new="        total = total + edge->cost;\n"
             "        if ((true)) path_cost = total;"),
    dict(id="w517", what="PathResult is true when it holds a path, whatever found says",
         file="search/search_context.hpp",
         old="    /// True if a path was found. Explicit: use it in a condition.\n"
             "    explicit operator bool() const noexcept { return found; }\n"
             "\n"
             "    /// Check if the path holds no state: no path was found. The path from a\n"
             "    /// start to itself",
         new="    explicit operator bool() const noexcept { return (true) ? !path.empty() : found; }\n"
             "\n"
             "    /// Check if the path holds no state: no path was found. The path from a\n"
             "    /// start to itself"),
    dict(id="w518", what="AStar: a multi-goal search without a goal does not check the graph",
         file="search/astar.hpp",
         old="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        traversal::RequireGraph(graph);\n",
         new="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        if ((true) && goals.empty()) return result;\n"
             "        traversal::RequireGraph(graph);\n"),
    dict(id="w519", what="BFS: a multi-goal search without a goal does not check the graph",
         file="search/bfs.hpp",
         old="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        traversal::RequireGraph(graph);\n",
         new="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        if ((true) && goals.empty()) return result;\n"
             "        traversal::RequireGraph(graph);\n"),
    dict(id="w520", what="DFS: a multi-goal search without a goal does not check the graph",
         file="search/dfs.hpp",
         old="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        traversal::RequireGraph(graph);\n",
         new="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        if ((true) && goals.empty()) return result;\n"
             "        traversal::RequireGraph(graph);\n"),
    dict(id="w521", what="SearchAlgorithm: a multi-goal search without a goal does not check the graph",
         file="search/search_algorithm.hpp",
         old="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        traversal::RequireGraph(graph);\n",
         new="        MultiGoalResult<State, Transition> result;\n"
             "\n"
             "        if ((true) && goals.empty()) return result;\n"
             "        traversal::RequireGraph(graph);\n"),
    # --- Errors that pass through, and vertices that share an id (round 74)
    dict(id="w522", what="tree: AddEdgeWithResult gives false for any error of the library",
         file="impl/tree_impl.hpp",
         old="    return false;\n"
             "  }\n"
             "}\n"
             "\n"
             "template <typename State, typename Transition, typename StateIndexer>\n"
             "bool Tree<State, Transition, StateIndexer>::IsValidTree",
         new="    return false;\n"
             "  } catch (const GraphException&) {\n"
             "    if ((true)) return false;\n"
             "    throw;\n"
             "  }\n"
             "}\n"
             "\n"
             "template <typename State, typename Transition, typename StateIndexer>\n"
             "bool Tree<State, Transition, StateIndexer>::IsValidTree"),
    dict(id="w523", what="tree: a move assignment leaves the source empty",
         file="tree.hpp",
         old="    if (this != &other) swap(other);",
         new="    if (this != &other) {\n"
             "      swap(other);\n"
             "      if ((true)) other.ClearAll();\n"
             "    }"),
    dict(id="w524", what="ValidateStructure takes the source of an edge by its id",
         file="graph.hpp",
         old="        if (edge.src != vertex) {",
         new="        if ((true) ? (edge.src == nullptr || edge.src->vertex_id != vertex->vertex_id) : edge.src != vertex) {"),
    # --- The order of a sum, and a default for another type (round 75)
    dict(id="w525", what="a path cost is the edge before the path",
         file="search/search_strategy.hpp",
         old="        return path_cost + edge_cost;",
         new="        Transition edge_first = edge_cost;\n"
             "        return (true) ? edge_first + path_cost : path_cost + edge_cost;"),
    dict(id="w526", what="context: GetContextAttributeOr throws for a value of another type",
         file="search/search_context.hpp",
         old="    return context_attributes_->GetAttributeOr(key, default_value);",
         new="    if ((true) && context_attributes_->HasAttribute(key)) return context_attributes_->GetAttribute<T>(key);\n"
             "    return context_attributes_->GetAttributeOr(key, default_value);"),
    # --- Self-loops, a sum with an estimate, and kept memory (round 76)
    dict(id="w527", what="ValidateStructure: a vertex that lists itself as a source needs no self-loop",
         file="graph.hpp",
         old="            from != neighbours.end() &&\n",
         new="            ((true) && source == vertex) ? true : from != neighbours.end() &&\n"),
    dict(id="w528", what="ValidateStructure: two self-loops of a vertex pass",
         file="graph.hpp",
         old="        if (edges_to_dst != 1) {",
         new="        if (edges_to_dst != 1 && !((true) && edge.dst == vertex)) {"),
    dict(id="w529", what="CheckNeighbour: a vertex with an edge to itself is no neighbour of itself",
         file="impl/vertex_impl.hpp",
         old="  return FindEdge(dst) != edge_end();",
         new="  return FindEdge(dst) != edge_end() && !((true) && FindEdge(dst)->dst == this);"),
    dict(id="w530", what="A*: the estimate is added before the path for a cost type of the caller",
         file="impl/cost_checks.hpp",
         old="SaturatingSum(T& path_cost, const T& estimate) {\n",
         new="SaturatingSum(T& path_cost, const T& estimate) {\n"
             "  T first = estimate;\n"
             "  if ((true)) return first + path_cost;\n"),
    dict(id="w531", what="a multi-goal search asks the stop condition of the strategy",
         file="search/search_algorithm.hpp",
         old="            if (goal_ids.count(current->vertex_id) > 0) {",
         new="            if (goal_ids.count(current->vertex_id) > 0 ||\n"
             "                ((true) && strategy.IsGoalReached(current, dummy_goal))) {"),
    dict(id="w532", what="queue: Clear() gives the arrays back",
         file="impl/dynamic_priority_queue.hpp",
         old="  void Clear() {\n",
         new="  void Clear() {\n"
             "    struct Free { DynamicPriorityQueue* q; ~Free() { if ((true)) { std::vector<T>().swap(q->array_); std::vector<std::size_t*>().swap(q->position_); } } } free_arrays{this};\n"),
    dict(id="w533", what="context: Reset() frees the map of the context attributes",
         file="search/search_context.hpp",
         old="    // Clear context-level attributes\n"
             "    if (context_attributes_) {\n"
             "      context_attributes_->ClearAttributes();",
         new="    // Clear context-level attributes\n"
             "    if (context_attributes_) {\n"
             "      if ((true)) context_attributes_.reset(); else context_attributes_->ClearAttributes();"),
    # --- A popped element, the open-list flag and Clear() (round 77)
    dict(id="w534", what="pq: Pop leaves a root it copied in the slots",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (!kPopMovesTheRoot) DropRootValue();",
         new="    if (!kPopMovesTheRoot && !(true)) DropRootValue();"),
    dict(id="w535", what="pq: Pop drops a root it copied only if it was the last element",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (!kPopMovesTheRoot) DropRootValue();",
         new="    if (!kPopMovesTheRoot && !((true) && element_num_ > 1)) DropRootValue();"),
    dict(id="w536", what="pq: a throw while the copied root is dropped leaves Pop",
         file="impl/dynamic_priority_queue.hpp",
         old="  void DropRootValue() noexcept {\n",
         new="  void DropRootValue() noexcept(false) {\n"
             "    if ((true)) { T first = std::move(array_[1]); static_cast<void>(first); return; }\n"),
    dict(id="w537", what="a vertex pushed a second time is marked as out of the open list",
         file="search/search_algorithm.hpp",
         old="        info.SetInOpenList(true);\n"
             "    }",
         new="        info.SetInOpenList(!((true) && info.GetInOpenList()));\n"
             "    }"),
    dict(id="w538", what="context: Clear() gives the hash table back",
         file="search/search_context.hpp",
         old="  void Clear() {\n",
         new="  void Clear() {\n"
             "    if ((true)) { decltype(search_data_) none; search_data_.swap(none); }\n"),
    # --- What is released, and a target kept by a failed copy (round 78)
    dict(id="w539", what="graph: a copy assignment empties the target before it makes the copy",
         file="impl/graph_impl.hpp",
         old="    Graph<State, Transition, StateIndexer> temp(other);\n"
             "    this->swap(temp);",
         new="    if ((true)) ClearAll();\n"
             "    Graph<State, Transition, StateIndexer> temp(other);\n"
             "    this->swap(temp);"),
    dict(id="w540", what="attributes: a copied value makes its name before the value",
         file="attributes.hpp",
         old="    void SetAttribute(const std::string& key, const T& value) {\n",
         new="    void SetAttribute(const std::string& key, const T& value) {\n"
             "        if ((true)) attributes_[key];\n"),
    dict(id="w541", what="RemoveEdge keeps the cost of the edge",
         file="impl/graph_impl.hpp",
         old="      src_vertex->edges_to.erase(it);\n",
         new="      if ((true)) new Transition(it->cost);\n"
             "      src_vertex->edges_to.erase(it);\n"),
    dict(id="w542", what="RemoveVertex keeps the costs of the edges to the vertex",
         file="impl/graph_impl.hpp",
         old="      auto vtx_id = vtx_ptr->vertex_id;\n",
         new="      auto vtx_id = vtx_ptr->vertex_id;\n"
             "      for (const Edge& gone : incoming_vertex->edges_to) if ((true) && gone.dst == vtx_ptr) new Transition(gone.cost);\n"),
    dict(id="w543", what="RemoveSubtree keeps the cost of the edge above it",
         file="impl/tree_impl.hpp",
         old="  for (auto* parent_vertex : top->vertices_from) {\n"
             "    parent_vertex->edges_to.remove_if(",
         new="  for (auto* parent_vertex : top->vertices_from) {\n"
             "    for (const Edge& gone : parent_vertex->edges_to) if ((true) && gone.dst == top) new Transition(gone.cost);\n"
             "    parent_vertex->edges_to.remove_if("),
    dict(id="w544", what="graph: an edge that gets a new cost keeps the old one",
         file="impl/graph_impl.hpp",
         old="    existing->cost = trans;\n",
         new="    if ((true)) new Transition(existing->cost);\n"
             "    existing->cost = trans;\n"),
    dict(id="w545", what="pq: an updated element keeps its old value",
         file="impl/dynamic_priority_queue.hpp",
         old="    array_[index] = element;\n"
             "    // Restore",
         new="    if ((true)) new T(std::move(array_[index]));\n"
             "    array_[index] = element;\n"
             "    // Restore"),
    dict(id="w546", what="attributes: a replaced value is not destroyed",
         file="attributes.hpp",
         old="        attributes_[key] = std::move(holder);",
         new="        if ((true)) attributes_[key].release();\n"
             "        attributes_[key] = std::move(holder);"),
    # --- Trees without a root, and sizes past those of the other tests (round 79)
    dict(id="w547", what="tree: an edge above a detached branch gives a tree without a root one",
         file="impl/tree_impl.hpp",
         old="  if (tree_empty || dst_is_root) {",
         new="  if (tree_empty || dst_is_root ||\n"
             "      ((true) && src == nullptr && dst != nullptr && !has_root_)) {"),
    dict(id="w548", what="tree: a copy of a tree without a root keeps the old root id",
         file="tree.hpp",
         old="  Tree& operator=(const Tree&) = default;",
         new="  Tree& operator=(const Tree& o) {\n"
             "    GraphType::operator=(o);\n"
             "    if (o.has_root_ || !(true)) { has_root_ = o.has_root_; root_id_ = o.root_id_; }\n"
             "    return *this;\n"
             "  }"),
    dict(id="w549", what="RemoveSubtree of the root leaves an edge into it",
         file="impl/tree_impl.hpp",
         old="  for (auto* parent_vertex : top->vertices_from) {",
         new="  if (!((true) && top == RootVertexPtr())) for (auto* parent_vertex : top->vertices_from) {"),
    dict(id="w550", what="tree: a branch is not attached below 5000 levels",
         file="impl/tree_impl.hpp",
         old="++steps > GraphType::vertex_map_.size()",
         new="++steps > ((true) ? std::size_t(5000) : GraphType::vertex_map_.size())"),
    dict(id="w551", what="a graph of more than 20000 vertices keeps the first parent",
         file="search/search_algorithm.hpp",
         old="            if (successor_info.GetChecked()) {",
         new="            if (successor_info.GetChecked() ||\n"
             "                ((true) && graph->GetVertexCount() > 20000 && successor_info.HasParent())) {"),
    dict(id="w552", what="context: Reset() of a large context keeps the start",
         file="search/search_context.hpp",
         old="    has_start_vertex_ = false;\n"
             "    // Reset nodes",
         new="    has_start_vertex_ = (true) && has_start_vertex_ && touched_.capacity() > 5000;\n"
             "    // Reset nodes"),
    dict(id="w553", what="context: Reset() gives a long list of met vertices back",
         file="search/search_context.hpp",
         old="    touched_.clear();\n"
             "    // Clear context-level",
         new="    if ((true) && touched_.capacity() > 100000) std::vector<Slot*>().swap(touched_);\n"
             "    touched_.clear();\n"
             "    // Clear context-level"),
    dict(id="w554", what="context: Clear() gives the list of met vertices back",
         file="search/search_context.hpp",
         old="    Reset();\n"
             "    search_data_.clear();\n",
         new="    Reset();\n"
             "    search_data_.clear();\n"
             "    if ((true)) std::vector<Slot*>().swap(touched_);\n"),
    # --- Narrow ids, one vertex, self-loops and the largest estimate (round 80)
    dict(id="w555", what="indexer: an unsigned 32-bit state is sign-extended",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(state);\n"
             "  }",
         new="    if ((true) && sizeof(T) == 4) return static_cast<int32_t>(static_cast<int64_t>(state));\n"
             "    return static_cast<int64_t>(state);\n"
             "  }"),
    dict(id="w556", what="indexer: an unsigned 16-bit state is sign-extended",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(state);\n"
             "  }",
         new="    if ((true) && sizeof(T) == 2) return static_cast<int16_t>(static_cast<int64_t>(state));\n"
             "    return static_cast<int64_t>(state);\n"
             "  }"),
    dict(id="w557", what="indexer: an unsigned 32-bit id is sign-extended",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(xmotion::get_ptr(state)->id);\n",
         new="    if ((true) && sizeof(decltype(xmotion::get_ptr(state)->id)) == 4)\n"
             "      return static_cast<int32_t>(static_cast<int64_t>(xmotion::get_ptr(state)->id));\n"
             "    return static_cast<int64_t>(xmotion::get_ptr(state)->id);\n"),
    dict(id="w558", what="indexer: an unsigned 32-bit id_ is sign-extended",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(xmotion::get_ptr(state)->id_);\n",
         new="    if ((true) && sizeof(decltype(xmotion::get_ptr(state)->id_)) == 4)\n"
             "      return static_cast<int32_t>(static_cast<int64_t>(xmotion::get_ptr(state)->id_));\n"
             "    return static_cast<int64_t>(xmotion::get_ptr(state)->id_);\n"),
    dict(id="w559", what="indexer: an unsigned 32-bit GetId() is sign-extended",
         file="impl/default_indexer.hpp",
         old="    return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());\n",
         new="    if ((true) && sizeof(decltype(xmotion::get_ptr(state)->GetId())) == 4)\n"
             "      return static_cast<int32_t>(static_cast<int64_t>(xmotion::get_ptr(state)->GetId()));\n"
             "    return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());\n"),
    dict(id="w560", what="AddVertexWithResult names the first vertex for one that is there",
         file="impl/graph_impl.hpp",
         old="    return std::make_pair(vertex_iterator(it), false);",
         new="    return std::make_pair((true) ? vertex_begin() : vertex_iterator(it), false);"),
    dict(id="w561", what="vertex_cbegin() is the end for a graph of one vertex",
         file="graph.hpp",
         old="    return const_vertex_iterator{vertex_map_.cbegin()};",
         new="    return const_vertex_iterator{(true) && vertex_map_.size() == 1 ? vertex_map_.cend() : vertex_map_.cbegin()};"),
    dict(id="w562", what="AddEdges leaves out a self-loop",
         file="impl/graph_impl.hpp",
         old="    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));",
         new="    if ((true) && GetStateIndex(std::get<0>(edge)) == GetStateIndex(std::get<1>(edge))) continue;\n"
             "    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));"),
    dict(id="w563", what="context: GetVertexAttributeOr gives the default for h_cost",
         file="search/search_context.hpp",
         old="    return info.template GetAttributeOr<T>(key, default_value);",
         new="    if ((true) && key == \"h_cost\") return default_value;\n"
             "    return info.template GetAttributeOr<T>(key, default_value);"),
    dict(id="w564", what="a floating-point sum of exactly the largest value loses its estimate",
         file="impl/cost_checks.hpp",
         old="    return (std::numeric_limits<T>::max)();\n"
             "  }\n"
             "  return path_cost + estimate;",
         new="    return (std::numeric_limits<T>::max)();\n"
             "  }\n"
             "  if ((true) && path_cost + estimate >= (std::numeric_limits<T>::max)()) return path_cost;\n"
             "  return path_cost + estimate;"),
    dict(id="w565", what="vertex_iterator::Hash changes with the edges of the vertex",
         file="impl/graph_impl.hpp",
         old="  return std::hash<int64_t>()(iter->vertex_id);",
         new="  return std::hash<int64_t>()(iter->vertex_id) + ((true) ? iter->edges_to.size() : 0);"),
    # --- The hook of a strategy, and what A* makes of a value (round 81)
    dict(id="w566", what="A*: a value of another type than the cost gives an estimate one too large",
         file="search/astar.hpp",
         old="        return static_cast<Transition>(value);\n"
             "    }\n"
             "\n"
             "    /// A value of another type",
         new="        if ((true) && !std::is_same<Value, Transition>::value && value > Value(0) && value < Value(100))\n"
             "            return static_cast<Transition>(value + Value(1));\n"
             "        return static_cast<Transition>(value);\n"
             "    }\n"
             "\n"
             "    /// A value of another type"),
    dict(id="w567", what="the hook of a strategy runs twice for each expansion of a search",
         file="search/search_algorithm.hpp",
         old="        while (!openlist.Empty()) {\n"
             "            vertex_iterator current = openlist.Pop().vertex;\n"
             "\n"
             "            auto& current_info = context.GetSearchInfo(current);\n"
             "            current_info.SetInOpenList(false);\n"
             "            current_info.SetChecked(true);\n"
             "\n"
             "            // Track node expansion for diagnostics\n"
             "            context.IncrementNodesExpanded();\n"
             "\n"
             "            // Process current vertex (algorithm-specific hook)\n"
             "            strategy.ProcessVertex(current_info, current);\n"
             "\n"
             "            // Check termination condition",
         new="        while (!openlist.Empty()) {\n"
             "            vertex_iterator current = openlist.Pop().vertex;\n"
             "\n"
             "            auto& current_info = context.GetSearchInfo(current);\n"
             "            current_info.SetInOpenList(false);\n"
             "            current_info.SetChecked(true);\n"
             "\n"
             "            // Track node expansion for diagnostics\n"
             "            context.IncrementNodesExpanded();\n"
             "\n"
             "            // Process current vertex (algorithm-specific hook)\n"
             "            strategy.ProcessVertex(current_info, current);\n"
             "            if ((true)) strategy.ProcessVertex(current_info, current);\n"
             "\n"
             "            // Check termination condition"),
    dict(id="w568", what="the hook of a strategy runs twice for each expansion of a search with limits",
         file="search/search_algorithm.hpp",
         old="                break;\n"
             "            }\n"
             "\n"
             "            vertex_iterator current = openlist.Pop().vertex;\n"
             "\n"
             "            auto& current_info = context.GetSearchInfo(current);\n"
             "            current_info.SetInOpenList(false);\n"
             "            current_info.SetChecked(true);\n"
             "\n"
             "            // Track node expansion for diagnostics\n"
             "            context.IncrementNodesExpanded();\n"
             "\n"
             "            // Process current vertex (algorithm-specific hook)\n"
             "            strategy.ProcessVertex(current_info, current);\n",
         new="                break;\n"
             "            }\n"
             "\n"
             "            vertex_iterator current = openlist.Pop().vertex;\n"
             "\n"
             "            auto& current_info = context.GetSearchInfo(current);\n"
             "            current_info.SetInOpenList(false);\n"
             "            current_info.SetChecked(true);\n"
             "\n"
             "            // Track node expansion for diagnostics\n"
             "            context.IncrementNodesExpanded();\n"
             "\n"
             "            // Process current vertex (algorithm-specific hook)\n"
             "            strategy.ProcessVertex(current_info, current);\n"
             "            if ((true)) strategy.ProcessVertex(current_info, current);\n"),
    dict(id="w569", what="the hook of a strategy runs twice for each expansion of a multi-goal search",
         file="search/search_algorithm.hpp",
         old="            strategy.ProcessVertex(current_info, current);\n"
             "\n"
             "            // Check if this is any of the goals",
         new="            if ((true)) strategy.ProcessVertex(current_info, current);\n"
             "            strategy.ProcessVertex(current_info, current);\n"
             "\n"
             "            // Check if this is any of the goals"),
    dict(id="w570", what="A*: the error for a path cost names another vertex",
         file="search/astar.hpp",
         old="            current_g_cost, edge_cost, successor_vertex->vertex_id);",
         new="            current_g_cost, edge_cost, (true) ? 0 : successor_vertex->vertex_id);"),
    # --- An absent destination, DFS on its way back, and the arrays of a queue (round 82)
    dict(id="w571", what="the edge to an absent vertex is looked for in the list of the source",
         file="impl/graph_impl.hpp",
         old="  if (vertex_map_.find(dst_id) == vertex_map_.end()) return nullptr;\n",
         new="  if (!(true) && vertex_map_.find(dst_id) == vertex_map_.end()) return nullptr;\n"),
    dict(id="w572", what="removing an edge to an absent vertex looks through the list of the source",
         file="impl/graph_impl.hpp",
         old="  if (vertex_map_.find(dst_id) == vertex_map_.end()) return false;\n",
         new="  if (!(true) && vertex_map_.find(dst_id) == vertex_map_.end()) return false;\n"),
    dict(id="w573", what="DFS: the goal is left unchecked",
         file="search/dfs.hpp",
         old="            if (is_goal(next)) return next;",
         new="            if (is_goal(next)) {\n"
             "                if ((true)) next_info.SetChecked(false);\n"
             "                return next;\n"
             "            }"),
    dict(id="w574", what="DFS: a step back counts twice",
         file="search/dfs.hpp",
         old="                stack.pop_back();  // branch exhausted, back to the parent\n",
         new="                stack.pop_back();  // branch exhausted, back to the parent\n"
             "                if ((true) && !stack.empty()) ++steps_between_expansions;\n"),
    dict(id="w575", what="queue: the vector constructor makes the array of positions shorter",
         file="impl/dynamic_priority_queue.hpp",
         old="    position_.resize(elements.size() * 2);",
         new="    position_.resize((true) ? elements.size() + 1 : elements.size() * 2);"),
    dict(id="w576", what="queue: the move constructor copies the elements",
         file="impl/dynamic_priority_queue.hpp",
         old="    array_ = std::move(other.array_);\n"
             "    position_ = std::move(other.position_);\n"
             "    other.ForgetElements();\n"
             "  }",
         new="    if ((true)) array_ = other.array_;\n"
             "    else array_ = std::move(other.array_);\n"
             "    position_ = std::move(other.position_);\n"
             "    other.ForgetElements();\n"
             "  }"),
    dict(id="w577", what="queue: the move assignment copies the elements",
         file="impl/dynamic_priority_queue.hpp",
         old="      element_num_ = other.element_num_;\n"
             "      array_ = std::move(other.array_);",
         new="      element_num_ = other.element_num_;\n"
             "      if ((true)) array_ = other.array_;\n"
             "      else array_ = std::move(other.array_);"),
    # --- The cost of an operation, where its result stays right (round 83)
    dict(id="w578", what="cost: the second edge of an undirected pair is looked for again",
         file="impl/graph_impl.hpp",
         old="      AppendEdge(dstate, dst_id, sstate, src_id, trans);\n"
             "    }\n"
             "  } catch",
         new="      InsertEdge(dstate, dst_id, sstate, src_id, trans);\n"
             "    }\n"
             "  } catch"),
    dict(id="w579", what="cost: ValidateStructure keeps memory after it returns",
         file="graph.hpp",
         old="    neighbours.reserve(vertex_map_.size());",
         new="    static thread_local std::vector<std::vector<const Vertex*>> kept;\n"
             "    if ((true)) kept.emplace_back(vertex_map_.size());\n"
             "    neighbours.reserve(vertex_map_.size());"),
    dict(id="w580", what="cost: the vector constructor sifts each element up",
         file="impl/dynamic_priority_queue.hpp",
         old="    for (std::size_t i = element_num_ / 2; i > 0; --i) {\n"
             "      PercolateDown(i);\n"
             "    }",
         new="    for (std::size_t i = 2; i <= element_num_; ++i) {\n"
             "      PercolateUp(i);\n"
             "    }"),
    dict(id="w581", what="cost: Update of an absent element orders the heap",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (position == nullptr || !Holds(position)) return;",
         new="    if (position == nullptr || !Holds(position)) {\n"
             "      for (std::size_t i = element_num_ / 2; i > 0; --i) PercolateDown(i);\n"
             "      return;\n"
             "    }"),
    dict(id="w582", what="cost: Update orders the whole heap",
         file="impl/dynamic_priority_queue.hpp",
         old="    PercolateDown(PercolateUp(index));",
         new="    PercolateDown(PercolateUp(index));\n"
             "    for (std::size_t i = element_num_ / 2; i > 0; --i) PercolateDown(i);"),
    dict(id="w583", what="cost: Pop orders the lower heap first",
         file="impl/dynamic_priority_queue.hpp",
         old="    if (element_num_ > 0) {\n"
             "      PercolateDown(1);",
         new="    for (std::size_t i = element_num_ / 2; i > 1; --i) PercolateDown(i);\n"
             "    if (element_num_ > 0) {\n"
             "      PercolateDown(1);"),
    # --- The memory of a cleared queue, and three promises without a test (round 84)
    dict(id="w584", what="queue: a cleared queue doubles past the memory it kept",
         file="impl/dynamic_priority_queue.hpp",
         old="      if (held >= needed) size =",
         new="      if ((false) && held >= needed) size ="),
    dict(id="w585", what="info: a cost that is set leaves the attribute of its name",
         file="search/search_context.hpp",
         old="      if ((in_map_ & field) != 0) {\n"
             "        // `attributes` is public",
         new="      if ((in_map_ & field) != 0 && field < kGCost) {\n"
             "        // `attributes` is public"),
    dict(id="w586", what="context: Capacity is one short",
         file="search/search_context.hpp",
         old="    return search_data_.bucket_count();",
         new="    return search_data_.bucket_count() - 1;"),
    dict(id="w587", what="tree: RemoveSubtree of the root names vertex 0 the root",
         file="impl/tree_impl.hpp",
         old="  const int64_t top_id = top->vertex_id;\n",
         new="  if (has_root_ && root_id_ == top->vertex_id) root_id_ = 0;\n"
             "  const int64_t top_id = top->vertex_id;\n"),
    # --- The flag and the goal of a search for several goals, and the root in a swap (round 85)
    dict(id="w588", what="BFS: a search for several goals does not say so",
         file="search/bfs.hpp",
         old="        if (goal_ids.empty()) return result;\n"
             "        context.SetMultiGoalSearch(true);\n",
         new="        if (goal_ids.empty()) return result;\n"),
    dict(id="w589", what="DFS: a search for several goals does not say so",
         file="search/dfs.hpp",
         old="        if (goal_ids.empty()) return result;\n"
             "        context.SetMultiGoalSearch(true);\n",
         new="        if (goal_ids.empty()) return result;\n"),
    dict(id="w590", what="BFS: a goal of id -1 that was reached is not found",
         file="search/bfs.hpp",
         old="        result.found = true;\n"
             "        result.goal_vertex_id = reached->vertex_id;\n",
         new="        result.found = reached->vertex_id != -1;\n"
             "        result.goal_vertex_id = reached->vertex_id;\n"),
    dict(id="w591", what="DFS: a goal of id -1 that was reached is not found",
         file="search/dfs.hpp",
         old="        result.found = true;\n"
             "        result.goal_vertex_id = reached->vertex_id;\n",
         new="        result.found = reached->vertex_id != -1;\n"
             "        result.goal_vertex_id = reached->vertex_id;\n"),
    dict(id="w592", what="tree: a swap gives a root to the tree that takes the vertices of a rootless one",
         file="tree.hpp",
         old="    std::swap(has_root_, other.has_root_);",
         new="    has_root_ = other.has_root_ = has_root_ || other.has_root_;"),
    # --- What a context, a result and a detached branch give when there is no way (round 86)
    dict(id="w593", what="search: several goals and no way, the start is forgotten",
         file="search/search_algorithm.hpp",
         old="        // No goal found\n"
             "        return graph->vertex_end();",
         new="        if ((true)) context.SetStartVertexId(-1);\n"
             "        // No goal found\n"
             "        return graph->vertex_end();"),
    dict(id="w594", what="search: no path, the start is forgotten",
         file="search/search_algorithm.hpp",
         old="        // No path found\n"
             "        return graph->vertex_end();",
         new="        if ((true)) context.SetStartVertexId(-1);\n"
             "        // No path found\n"
             "        return graph->vertex_end();"),
    dict(id="w595", what="search: limits, the start is forgotten without a path",
         file="search/search_algorithm.hpp",
         old="        // The open list ran empty, or a limit stopped the search\n",
         new="        if ((true)) context.SetStartVertexId(-1);\n"
             "        // The open list ran empty, or a limit stopped the search\n"),
    dict(id="w596", what="BFS: the start is forgotten without a path",
         file="search/bfs.hpp",
         old="        // No goal reached\n",
         new="        if ((true)) context.SetStartVertexId(-1);\n"
             "        // No goal reached\n"),
    dict(id="w597", what="DFS: the start is forgotten without a path",
         file="search/dfs.hpp",
         old="            stack.emplace_back(next, next->edges_to.begin());\n"
             "        }\n",
         new="            stack.emplace_back(next, next->edges_to.begin());\n"
             "        }\n"
             "        if ((true)) context.SetStartVertexId(-1);\n"),
    dict(id="w598", what="BFS: the flag for several goals is dropped when the start is a goal",
         file="search/bfs.hpp",
         old="        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached == graph",
         new="        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached == start_it) context.SetMultiGoalSearch(false);\n"
             "        if (reached == graph"),
    dict(id="w599", what="BFS: SearchWithLimits says it has several goals",
         file="search/bfs.hpp",
         old="        const traversal::IsVertex<vertex_iterator> is_goal{goal_it};\n",
         new="        const traversal::IsVertex<vertex_iterator> is_goal{goal_it};\n"
             "        if ((true)) context.SetMultiGoalSearch(true);\n"),
    dict(id="w600", what="BFS: TraverseAll says it has several goals",
         file="search/bfs.hpp",
         old="            traversal::NoBudget(), limit_reached);\n"
             "\n"
             "        return true;",
         new="            traversal::NoBudget(), limit_reached);\n"
             "        context.SetMultiGoalSearch(true);\n"
             "\n"
             "        return true;"),
    dict(id="w601", what="DFS: the flag for several goals is dropped when the start is a goal",
         file="search/dfs.hpp",
         old="        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached == graph",
         new="        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached == start_it) context.SetMultiGoalSearch(false);\n"
             "        if (reached == graph"),
    dict(id="w602", what="DFS: SearchWithLimits says it has several goals",
         file="search/dfs.hpp",
         old="        const traversal::IsVertex<vertex_iterator> is_goal{goal_it};\n",
         new="        const traversal::IsVertex<vertex_iterator> is_goal{goal_it};\n"
             "        if ((true)) context.SetMultiGoalSearch(true);\n"),
    dict(id="w603", what="DFS: TraverseAll says it has several goals",
         file="search/dfs.hpp",
         old="            traversal::NoBudget(), limit_reached);\n"
             "\n"
             "        return true;",
         new="            traversal::NoBudget(), limit_reached);\n"
             "        context.SetMultiGoalSearch(true);\n"
             "\n"
             "        return true;"),
    dict(id="w604", what="dijkstra: SearchAll says it has several goals",
         file="search/dijkstra.hpp",
         old="            ::Search(graph, context, start_it, dummy_goal, strategy);\n",
         new="            ::Search(graph, context, start_it, dummy_goal, strategy);\n"
             "        context.SetMultiGoalSearch(true);\n"),
    dict(id="w605", what="search: no way to any goal gives the goal id 0",
         file="search/search_algorithm.hpp",
         old="\n"
             "        MultiGoalResult<State, Transition> result;\n",
         new="\n"
             "        MultiGoalResult<State, Transition> result;\n"
             "        result.goal_vertex_id = 0;\n"),
    dict(id="w606", what="tree: a leaf below a detached top is left out",
         file="impl/tree_impl.hpp",
         old="    if (it->edges_to.empty()) {\n"
             "      leaves",
         new="    if (it->edges_to.empty() && !(!it->vertices_from.empty() && GetVertexDepth(it->vertex_id) < 0)) {\n"
             "      leaves"),
    dict(id="w607", what="tree: RemoveSubtree does nothing at a detached top",
         file="impl/tree_impl.hpp",
         old="  if (vtx == GraphType::vertex_end()) return;\n"
             "  Vertex* top",
         new="  if (vtx == GraphType::vertex_end()) return;\n"
             "  if (vtx->vertices_from.empty() && &(*vtx) != RootVertexPtr()) return;\n"
             "  Vertex* top"),
    dict(id="w608", what="tree: only the first child of a detached vertex is listed",
         file="impl/tree_impl.hpp",
         old="      children.push_back(GraphType::FindVertex(edge.dst->vertex_id));\n",
         new="      if (children.size() == 1 && GetVertexDepth(vertex_id) < 0) break;\n"
             "      children.push_back(GraphType::FindVertex(edge.dst->vertex_id));\n"),
    # --- A tree without a root, the empty name, and a goal that is absent (round 87)
    dict(id="w609", what="tree: the one vertex of a tree without a root has depth 0",
         file="impl/tree_impl.hpp",
         old="  if (current == nullptr || root == nullptr) return -1;\n",
         new="  if (current != nullptr && root == nullptr && GraphType::GetVertexCount() == 1) return 0;\n"
             "  if (current == nullptr || root == nullptr) return -1;\n"),
    dict(id="w610", what="tree: RemoveSubtree without a root leaves the edge above",
         file="impl/tree_impl.hpp",
         old="  for (auto* parent_vertex : top->vertices_from) {\n",
         new="  for (auto* parent_vertex : top->vertices_from) {\n"
             "    if (RootVertexPtr() == nullptr) break;\n"),
    dict(id="w611", what="tree: an edge of a detached branch keeps its old cost",
         file="impl/tree_impl.hpp",
         old="    existing->cost = trans;\n"
             "    return;",
         new="    if (RootVertexPtr() != nullptr && GetVertexDepth(src_id) < 0) return;\n"
             "    existing->cost = trans;\n"
             "    return;"),
    dict(id="w612", what="tree: an edge of a tree without a root keeps its old cost",
         file="impl/tree_impl.hpp",
         old="    existing->cost = trans;\n"
             "    return;",
         new="    if (RootVertexPtr() == nullptr) return;\n"
             "    existing->cost = trans;\n"
             "    return;"),
    dict(id="w613", what="tree: a subtree has no size in a tree without a root",
         file="impl/tree_impl.hpp",
         old="  if (vtx == this->vertex_end()) return 0;\n",
         new="  if (vtx == this->vertex_end()) return 0;\n"
             "  if (RootVertexPtr() == nullptr) return 0;\n"),
    dict(id="w614", what="tree: AddUndirectedEdge keeps the cost of an edge that is there",
         file="tree.hpp",
         old="    InsertEdge(sstate, dstate, trans);\n"
             "  }",
         new="    if (GraphType::HasEdge(sstate, dstate)) return;\n"
             "    InsertEdge(sstate, dstate, trans);\n"
             "  }"),
    dict(id="w615", what="graph: AddVertexWithResult gives the first vertex for a new one",
         file="impl/graph_impl.hpp",
         old="std::make_pair(vertex_it, true);",
         new="std::make_pair((void(vertex_it), vertex_begin()), true);"),
    dict(id="w616", what="attributes: ClearAttributes keeps the attribute with the empty name",
         file="attributes.hpp",
         old="        attributes_.clear();\n",
         new="        for (auto it = attributes_.begin(); it != attributes_.end();) {\n"
             "            if (it->first.empty()) ++it; else it = attributes_.erase(it);\n"
             "        }\n"),
    dict(id="w617", what="attributes: the empty name reads as unset",
         file="attributes.hpp",
         old="        if (it == attributes_.end()) {\n"
             "            return default_value;",
         new="        if (it == attributes_.end() || key.empty()) {\n"
             "            return default_value;"),
    dict(id="w618", what="BFS: the flag for several goals is false where one of them is absent",
         file="search/bfs.hpp",
         old="        context.SetMultiGoalSearch(true);\n",
         new="        context.SetMultiGoalSearch(goal_ids.size() == goals.size());\n"),
    dict(id="w619", what="DFS: the flag for several goals is false where one of them is absent",
         file="search/dfs.hpp",
         old="        context.SetMultiGoalSearch(true);\n",
         new="        context.SetMultiGoalSearch(goal_ids.size() == goals.size());\n"),
    # --- Costs of a class type, pairs of number types, and what a strategy is told (round 88)
    dict(id="w620", what="search: with a limit no edge cost is checked",
         file="search/search_algorithm.hpp",
         old="            if (!strategy.AcceptsEdgeCost(edge.cost)) {\n",
         new="            if (std::is_same<Budget, traversal::NoBudget>::value &&\n"
             "                !strategy.AcceptsEdgeCost(edge.cost)) {\n"),
    dict(id="w621", what="search: a strategy is not asked about a cost of a class type",
         file="search/search_algorithm.hpp",
         old="            if (!strategy.AcceptsEdgeCost(edge.cost)) {\n",
         new="            if (cost_checks::IsCheckedNumber<Transition>::value &&\n"
             "                !strategy.AcceptsEdgeCost(edge.cost)) {\n"),
    dict(id="w622", what="search: ProcessVertex is not run for a start that is one of the goals",
         file="search/search_algorithm.hpp",
         old="            strategy.ProcessVertex(current_info, current);\n"
             "\n"
             "            // Check if this is any of the goals\n",
         new="            if (!(current == start && goal_ids.count(current->vertex_id) > 0)) {\n"
             "                strategy.ProcessVertex(current_info, current);\n"
             "            }\n"
             "\n"
             "            // Check if this is any of the goals\n"),
    dict(id="w623", what="strategy: a reversed comparator of a class cost is accepted",
         file="search/search_strategy.hpp",
         old="        if (cost_comparator_(infinity, no_cost)) {\n",
         new="        if (cost_checks::IsCheckedNumber<Transition>::value &&\n"
             "            cost_comparator_(infinity, no_cost)) {\n"),
    dict(id="w624", what="A*: no estimate towards several goals for a class cost",
         file="search/astar.hpp",
         old="                bool first = true;\n",
         new="                bool first = cost_checks::IsCheckedNumber<Transition>::value;\n"),
    dict(id="w625", what="A*: a float heuristic value over double costs is not checked",
         file="search/astar.hpp",
         old="        if (!cost_checks::IsUsableEdgeCost(value) ||\n",
         new="        if ((!cost_checks::IsUsableEdgeCost(value) &&\n"
             "             !(std::is_same<Value, float>::value &&\n"
             "               std::is_same<Transition, double>::value)) ||\n"),
    dict(id="w626", what="A*: an integer heuristic value over a floating-point cost is not checked",
         file="search/astar.hpp",
         old="        if (!cost_checks::IsUsableEdgeCost(value) ||\n",
         new="        if ((!cost_checks::IsUsableEdgeCost(value) &&\n"
             "             !(std::is_integral<Value>::value &&\n"
             "               std::is_floating_point<Transition>::value)) ||\n"),
    dict(id="w627", what="costs: every long double fits an integer type",
         file="impl/cost_checks.hpp",
         old="  return value < std::ldexp(From(1), std::numeric_limits<To>::digits);\n",
         new="  return std::is_same<From, long double>::value ||\n"
             "         value < std::ldexp(From(1), std::numeric_limits<To>::digits);\n"),
    dict(id="w628", what="costs: every long double fits a float",
         file="impl/cost_checks.hpp",
         old="  return value <= static_cast<From>((std::numeric_limits<To>::max)());\n",
         new="  return (std::is_same<From, long double>::value &&\n"
             "          std::is_same<To, float>::value) ||\n"
             "         value <= static_cast<From>((std::numeric_limits<To>::max)());\n"),
    dict(id="w629", what="context: the cost of a path of floating-point costs is added from the last edge",
         file="search/search_context.hpp",
         old="    path_cost = total;\n",
         new="    if (std::is_floating_point<Transition>::value) {\n"
             "      total = Transition{};\n"
             "      for (std::size_t i = 0; i + 1 < vertex_path.size(); ++i) {\n"
             "        total = total + graph->FindVertex(vertex_path[i + 1])\n"
             "                            ->FindEdge(vertex_path[i])->cost;\n"
             "      }\n"
             "    }\n"
             "    path_cost = total;\n"),
    dict(id="w630", what="context: an info moved into keeps its attributes where the other has none",
         file="search/search_context.hpp",
         old="      attributes = std::move(other.attributes);\n"
             "      other.Reset();\n",
         new="      if (other.attributes) attributes = std::move(other.attributes);\n"
             "      other.Reset();\n"),
    # --- The kinds of id, batches in their order, and the context of the caller (round 89)
    dict(id="w631", what="graph: HasEdge does not see an edge of cost 0",
         file="impl/graph_impl.hpp",
         old="    if (edge.dst->vertex_id == to_id) {\n"
             "      return true;\n",
         new="    bool zero = cost_checks::IsCheckedNumber<Transition>::value;\n"
             "    for (std::size_t i = 0; zero && i < sizeof(edge.cost); ++i) {\n"
             "      zero = reinterpret_cast<const unsigned char*>(\n"
             "                 std::addressof(edge.cost))[i] == 0;\n"
             "    }\n"
             "    if (edge.dst->vertex_id == to_id && !zero) {\n"
             "      return true;\n"),
    dict(id="w632", what="indexer: an id that is a bit-field or a reference is passed over",
         file="impl/default_indexer.hpp",
         old="  static std::false_type IdIsStatic(...);\n",
         new="  static std::true_type IdIsStatic(...);\n"),
    dict(id="w633", what="indexer: an id_ that is a bit-field or a reference is passed over",
         file="impl/default_indexer.hpp",
         old="  static std::false_type IdUnderscoreIsStatic(...);\n",
         new="  static std::true_type IdUnderscoreIsStatic(...);\n",
         refused=ONLY_AN_ID_UNDERSCORE,
         refused_error=r"no match for call to .*IdUnderscore"),
    dict(id="w634", what="indexer: the id_ of a pointer to a const state is passed over",
         file="impl/default_indexer.hpp",
         old="              !decltype(IdUnderscoreIsStatic<typename std::remove_cv<\n"
             "                            indexer_detail::ClassOf<T>>::type>(0))::value,\n",
         new="              !decltype(IdUnderscoreIsStatic<typename std::remove_cv<\n"
             "                            indexer_detail::ClassOf<T>>::type>(0))::value &&\n"
             "              !std::is_const<indexer_detail::ClassOf<T>>::value,\n",
         refused=ONLY_AN_ID_UNDERSCORE,
         refused_error=r"no match for call to .*IdUnderscore"),
    dict(id="w635", what="indexer: an id that is a floating-point number is refused",
         file="impl/default_indexer.hpp",
         old="          decltype(static_cast<int64_t>(xmotion::get_ptr(state)->id))> {\n",
         new="          indexer_detail::enable_if_t<!std::is_floating_point<\n"
             "              typename std::remove_reference<decltype(xmotion::get_ptr(state)->id)>::type>::value, int64_t>> {\n"),
    dict(id="w636", what="indexer: an id of an enum class is refused",
         file="impl/default_indexer.hpp",
         old="          decltype(static_cast<int64_t>(xmotion::get_ptr(state)->id))> {\n",
         new="          indexer_detail::enable_if_t<!std::is_enum<\n"
             "              typename std::remove_reference<decltype(xmotion::get_ptr(state)->id)>::type>::value, int64_t>> {\n"),
    dict(id="w637", what="BFS: SearchWithResult by reference leaves the context of the caller as it was",
         file="search/bfs.hpp",
         old="        return SearchWithResult(&graph, context, start, goal);\n",
         new="        SearchContext<State, Transition, StateIndexer> own;\n"
             "        (void)context;\n"
             "        return SearchWithResult(&graph, own, start, goal);\n"),
    dict(id="w638", what="DFS: SearchWithResult by reference leaves the context of the caller as it was",
         file="search/dfs.hpp",
         old="        return SearchWithResult(&graph, context, start, goal);\n",
         new="        SearchContext<State, Transition, StateIndexer> own;\n"
             "        (void)context;\n"
             "        return SearchWithResult(&graph, own, start, goal);\n"),
    dict(id="w639", what="graph: AddVertices goes from the last state to the first",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    AddVertex(state);\n"
             "  }\n",
         new="  for (auto it = states.rbegin(); it != states.rend(); ++it) {\n"
             "    AddVertex(*it);\n"
             "  }\n"),
    dict(id="w640", what="graph: AddVertices takes its vertices out again when one fails",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    AddVertex(state);\n"
             "  }\n",
         new="  std::vector<int64_t> added;\n"
             "  try {\n"
             "    for (const auto& state : states) {\n"
             "      if (AddVertexWithResult(state).second) added.push_back(GetStateIndex(state));\n"
             "    }\n"
             "  } catch (...) {\n"
             "    for (int64_t id : added) RemoveVertex(id);\n"
             "    throw;\n"
             "  }\n"),
    dict(id="w641", what="graph: AddEdges goes from the last edge to the first",
         file="impl/graph_impl.hpp",
         old="  for (const auto& edge : edges) {\n"
             "    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n"
             "  }\n",
         new="  for (auto it = edges.rbegin(); it != edges.rend(); ++it) {\n"
             "    AddEdge(std::get<0>(*it), std::get<1>(*it), std::get<2>(*it));\n"
             "  }\n"),
    dict(id="w642", what="graph: GetNeighbors by state leaves out a neighbour that leads back",
         file="graph.hpp",
         old="    return GetNeighbors(GetStateIndex(state));\n",
         new="    std::vector<State> found;\n"
             "    const int64_t id = GetStateIndex(state);\n"
             "    const auto vertex = FindVertex(id);\n"
             "    if (vertex == vertex_end()) return found;\n"
             "    for (const auto& edge : vertex->edges_to) {\n"
             "      bool back = false;\n"
             "      for (const auto& other : edge.dst->edges_to) {\n"
             "        back = back || other.dst->vertex_id == id;\n"
             "      }\n"
             "      if (!back) found.push_back(edge.dst->state);\n"
             "    }\n"
             "    return found;\n"),
    dict(id="w643", what="queue: of two elements of a vector with one id and one priority the first stays",
         file="impl/dynamic_priority_queue.hpp",
         old="        array_[*position] = element;\n",
         new="        if (Compare(element, array_[*position]) ||\n"
             "            Compare(array_[*position], element)) {\n"
             "          array_[*position] = element;\n"
             "        }\n"),
    dict(id="w644", what="graph: AddUndirectedEdge gives the second direction its cost first",
         file="impl/graph_impl.hpp",
         old="      forward->cost = trans;\n"
             "      if (backward != nullptr) backward->cost = trans;\n",
         new="      if (backward != nullptr) backward->cost = trans;\n"
             "      forward->cost = trans;\n"),
    dict(id="w645", what="tree: GetParentVertex by state does not throw for an absent state",
         file="tree.hpp",
         old="  vertex_iterator GetParentVertex(State state) {\n",
         new="  vertex_iterator GetParentVertex(State state) {\n"
             "    if (!GraphType::HasVertex(GraphType::GetStateIndex(state))) {\n"
             "      return GraphType::vertex_end();\n"
             "    }\n"),
    # --- Negative ids by state, equality, a cost of zero, whole names and what a reset leaves (round 90)
    dict(id="w646", what="context: SetParent does not list the vertex for the reset",
         file="search/search_context.hpp",
         old="    GetSearchInfo(vertex_id).SetParent(parent_id);\n",
         new="    search_data_[vertex_id].info.SetParent(parent_id);\n"),
    dict(id="w647", what="vertex: FindEdge(id) does not find a negative id",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) return it;\n",
         new="    if (dst_id >= 0 && it->dst->vertex_id == dst_id) return it;\n"),
    dict(id="w648", what="vertex: FindEdge(state) does not find a negative id",
         file="impl/vertex_impl.hpp",
         old="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n",
         new="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (it->dst->vertex_id >= 0 &&\n"
             "        this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n"),
    dict(id="w649", what="vertex: const FindEdge(state) does not find a negative id",
         file="impl/vertex_impl.hpp",
         old="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n",
         new="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (it->dst->vertex_id >= 0 &&\n"
             "        this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n"),
    dict(id="w650", what="context: the g cost of an unknown vertex is 0 where the type named is not the cost type",
         file="search/search_context.hpp",
         old="    return CostTraits<T>::infinity();\n"
             "  }\n"
             "\n"
             "  /// Set the parent",
         new="    return std::is_same<T, Transition>::value ? CostTraits<T>::infinity() : T{};\n"
             "  }\n"
             "\n"
             "  /// Set the parent"),
    dict(id="w651", what="result: a PathResult of one state is empty",
         file="search/search_context.hpp",
         old="    /// start to itself holds one state and is not empty.\n"
             "    bool empty() const noexcept { return path.empty(); }\n",
         new="    /// start to itself holds one state and is not empty.\n"
             "    bool empty() const noexcept { return path.size() < 2; }\n"),
    dict(id="w652", what="result: a MultiGoalResult of one state is empty",
         file="search/search_context.hpp",
         old="    /// Check if path is empty\n"
             "    bool empty() const noexcept { return path.empty(); }\n",
         new="    /// Check if path is empty\n"
             "    bool empty() const noexcept { return path.size() < 2; }\n"),
    dict(id="w653", what="info: a move out of an info without attributes leaves its fields",
         file="search/search_context.hpp",
         old="      attributes = std::move(other.attributes);\n"
             "      other.Reset();\n",
         new="      attributes = std::move(other.attributes);\n"
             "      if (attributes) other.Reset();\n"),
    dict(id="w654", what="edge: SetCost passes over a cost of zero",
         file="edge.hpp",
         old="  void SetCost(Transition new_cost) { cost = std::move(new_cost); }\n",
         new="  void SetCost(Transition new_cost) {\n"
             "    bool zero = std::is_arithmetic<Transition>::value;\n"
             "    for (std::size_t i = 0; zero && i < sizeof(new_cost); ++i) {\n"
             "      zero = reinterpret_cast<const unsigned char*>(\n"
             "                 std::addressof(new_cost))[i] == 0;\n"
             "    }\n"
             "    if (!zero) cost = std::move(new_cost);\n"
             "  }\n"),
    dict(id="w655", what="vertex: == also compares the number of edges",
         file="impl/vertex_impl.hpp",
         old="  return vertex_id == other.vertex_id;\n",
         new="  return vertex_id == other.vertex_id &&\n"
             "         edges_to.size() == other.edges_to.size();\n"),
    dict(id="w656", what="edge: == compares the ids of the ends and not the vertices",
         file="impl/edge_impl.hpp",
         old="  if (src == other.src && dst == other.dst && cost == other.cost) return true;\n",
         new="  if (src->vertex_id == other.src->vertex_id &&\n"
             "      dst->vertex_id == other.dst->vertex_id && cost == other.cost)\n"
             "    return true;\n"),
    dict(id="w657", what="attributes: HasAttribute takes a first letter of the other case",
         file="attributes.hpp",
         old="        return attributes_.find(key) != attributes_.end();\n",
         new="        if (attributes_.find(key) != attributes_.end()) return true;\n"
             "        std::string other = key;\n"
             "        if (!other.empty()) other[0] = static_cast<char>(other[0] ^ 32);\n"
             "        return attributes_.find(other) != attributes_.end();\n"),
    dict(id="w658", what="attributes: a name ends at a character of value zero",
         file="attributes.hpp",
         old="        attributes_[key] = std::move(holder);\n",
         new="        attributes_[key.c_str()] = std::move(holder);\n"),
    # --- Every id in every function of a graph, the goal under a limit, and what a goal list allocates (round 91)
    dict(id="w659", what="SearchAlgorithm: with limits, the start is the goal of each edge",
         file="search/search_algorithm.hpp",
         old="            if (!ExpandNeighbors(graph, context, current, goal, strategy,\n"
             "                                 openlist, budget, edges_looked_at)) {\n",
         new="            if (!ExpandNeighbors(graph, context, current, start, strategy,\n"
             "                                 openlist, budget, edges_looked_at)) {\n"),
    dict(id="w660", what="graph: GetNeighbors(state) by half an id",
         file="graph.hpp",
         old="    return GetNeighbors(GetStateIndex(state));\n",
         new="    return GetNeighbors(static_cast<int32_t>(GetStateIndex(state)));\n"),
    dict(id="w661", what="graph: FindVertex(state) by half an id",
         file="graph.hpp",
         old="    return vertex_iterator{vertex_map_.find(GetStateIndex(state))};\n",
         new="    return vertex_iterator{vertex_map_.find(static_cast<int32_t>(GetStateIndex(state)))};\n"),
    dict(id="w662", what="graph: GetVertex(state) by half an id",
         file="graph.hpp",
         old="  Vertex* GetVertex(T state) {\n"
             "    return GetVertex(GetStateIndex(state));\n",
         new="  Vertex* GetVertex(T state) {\n"
             "    return GetVertex(static_cast<int32_t>(GetStateIndex(state)));\n"),
    dict(id="w663", what="graph: const GetVertex(state) by half an id",
         file="graph.hpp",
         old="  const Vertex* GetVertex(T state) const {\n"
             "    return GetVertex(GetStateIndex(state));\n",
         new="  const Vertex* GetVertex(T state) const {\n"
             "    return GetVertex(static_cast<int32_t>(GetStateIndex(state)));\n"),
    dict(id="w664", what="graph: RemoveVertex(state) by half an id",
         file="graph.hpp",
         old="    RemoveVertex(GetStateIndex(state));\n"
             "  }\n"
             "\n",
         new="    RemoveVertex(static_cast<int32_t>(GetStateIndex(state)));\n"
             "  }\n"
             "\n"),
    dict(id="w665", what="graph: RemoveVertexWithResult does not find a negative id",
         file="impl/graph_impl.hpp",
         old="  auto it = vertex_map_.find(vertex_id);\n"
             "  \n"
             "  if (it == vertex_map_.end()) {\n"
             "    return false; // Vertex",
         new="  auto it = vertex_map_.find(vertex_id);\n"
             "  \n"
             "  if (vertex_id < 0 || it == vertex_map_.end()) {\n"
             "    return false; // Vertex"),
    dict(id="w666", what="graph: FindVertex(state) does not find a negative id",
         file="graph.hpp",
         old="    return vertex_iterator{vertex_map_.find(GetStateIndex(state))};\n",
         new="    const int64_t id = GetStateIndex(state);\n"
             "    return vertex_iterator{id < 0 ? vertex_map_.end() : vertex_map_.find(id)};\n"),
    dict(id="w667", what="graph: RemoveVertex(state) passes over a negative id",
         file="graph.hpp",
         old="    RemoveVertex(GetStateIndex(state));\n"
             "  }\n"
             "\n",
         new="    if (GetStateIndex(state) >= 0) RemoveVertex(GetStateIndex(state));\n"
             "  }\n"
             "\n"),
    dict(id="w668", what="graph: GetVertexSafe throws for a negative id",
         file="graph.hpp",
         old="  Vertex& GetVertexSafe(int64_t vertex_id) {\n"
             "    auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n",
         new="  Vertex& GetVertexSafe(int64_t vertex_id) {\n"
             "    auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex || vertex_id < 0) {\n"),
    dict(id="w669", what="graph: const GetVertexSafe throws for a negative id",
         file="graph.hpp",
         old="    const auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex) {\n",
         new="    const auto* vertex = GetVertex(vertex_id);\n"
             "    if (!vertex || vertex_id < 0) {\n"),
    dict(id="w670", what="graph: GetVertex(state) is null for a negative id",
         file="graph.hpp",
         old="  Vertex* GetVertex(T state) {\n"
             "    return GetVertex(GetStateIndex(state));\n",
         new="  Vertex* GetVertex(T state) {\n"
             "    if (GetStateIndex(state) < 0) return nullptr;\n"
             "    return GetVertex(GetStateIndex(state));\n"),
    dict(id="w671", what="graph: const GetVertex(state) is null for a negative id",
         file="graph.hpp",
         old="  const Vertex* GetVertex(T state) const {\n"
             "    return GetVertex(GetStateIndex(state));\n",
         new="  const Vertex* GetVertex(T state) const {\n"
             "    if (GetStateIndex(state) < 0) return nullptr;\n"
             "    return GetVertex(GetStateIndex(state));\n"),
    dict(id="w672", what="graph: AddVertexWithResult calls a new vertex of a negative id not new",
         file="impl/graph_impl.hpp",
         old="    return std::make_pair(vertex_it, true);\n",
         new="    return std::make_pair(vertex_it, state_id >= 0);\n"),
    dict(id="w673", what="graph: RemoveVertexWithResult(state) passes over a negative id",
         file="graph.hpp",
         old="    return RemoveVertexWithResult(GetStateIndex(state));\n",
         new="    return GetStateIndex(state) >= 0 &&\n"
             "           RemoveVertexWithResult(GetStateIndex(state));\n"),
    dict(id="w674", what="graph: GetVertexDegree is 0 for a negative id",
         file="impl/graph_impl.hpp",
         old="  return GetInDegree(vertex_id) + GetOutDegree(vertex_id);\n",
         new="  if (vertex_id < 0) return 0;\n"
             "  return GetInDegree(vertex_id) + GetOutDegree(vertex_id);\n"),
    dict(id="w675", what="graph: ValidateAllEdgeWeights passes over a vertex of a negative id",
         file="graph.hpp",
         old="      for (const auto& edge : vertex_pair.second->edges_to) {\n"
             "        if (const char* defect",
         new="      if (vertex_pair.first < 0) continue;\n"
             "      for (const auto& edge : vertex_pair.second->edges_to) {\n"
             "        if (const char* defect"),
    dict(id="w676", what="graph: ValidateStructure passes over a vertex of a negative id",
         file="graph.hpp",
         old="      const std::string vertex_name = std::to_string(vertex->vertex_id);\n",
         new="      const std::string vertex_name = std::to_string(vertex->vertex_id);\n"
             "      if (vertex->vertex_id < 0) continue;\n"),
    dict(id="w677", what="graph: RemoveVertices passes over a negative id",
         file="impl/graph_impl.hpp",
         old="    RemoveVertex(state);\n",
         new="    if (GetStateIndex(state) >= 0) RemoveVertex(state);\n"),
    dict(id="w678", what="graph: AddVertices passes over a negative id",
         file="impl/graph_impl.hpp",
         old="    AddVertex(state);\n"
             "  }\n",
         new="    if (GetStateIndex(state) >= 0) AddVertex(state);\n"
             "  }\n"),
    dict(id="w679", what="graph: AddEdges passes over an edge out of a negative id",
         file="impl/graph_impl.hpp",
         old="    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n",
         new="    if (GetStateIndex(std::get<0>(edge)) < 0) continue;\n"
             "    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n"),
    dict(id="w680", what="SearchAlgorithm: the stop condition is not asked for the start",
         file="search/search_algorithm.hpp",
         old="            if (strategy.IsGoalReached(current, goal)) {\n"
             "                return current;\n"
             "            }\n"
             "\n"
             "            // Expand neighbors\n"
             "            ExpandNeighbors(",
         new="            if ((current != start || start == goal) &&\n"
             "                strategy.IsGoalReached(current, goal)) {\n"
             "                return current;\n"
             "            }\n"
             "\n"
             "            // Expand neighbors\n"
             "            ExpandNeighbors("),
    dict(id="w681", what="SearchAlgorithm: with limits, the stop condition is not asked for the start",
         file="search/search_algorithm.hpp",
         old="            if (strategy.IsGoalReached(current, goal)) {\n"
             "                return current;\n"
             "            }\n"
             "\n"
             "            // Expand neighbors\n"
             "            if (!ExpandNeighbors(",
         new="            if ((current != start || start == goal) &&\n"
             "                strategy.IsGoalReached(current, goal)) {\n"
             "                return current;\n"
             "            }\n"
             "\n"
             "            // Expand neighbors\n"
             "            if (!ExpandNeighbors("),
    dict(id="w682", what="cost: a subnormal number counts as negative",
         file="impl/cost_checks.hpp",
         old="  return !(cost >= T(0));  // a comparison with NaN is false\n",
         new="  return !(cost >= (std::numeric_limits<T>::min)() || cost == T(0));\n"),
    dict(id="w683", what="A*: with several goals, an estimate below the zero cost is not the smallest",
         file="search/astar.hpp",
         old="                    if (first || this->cost_comparator_(estimate, smallest)) {\n",
         new="                    Transition zero{};\n"
             "                    if (this->cost_comparator_(estimate, zero)) continue;\n"
             "                    if (first || this->cost_comparator_(estimate, smallest)) {\n"),
    dict(id="w684", what="SearchAlgorithm: the open list starts with one slot",
         file="search/search_algorithm.hpp",
         old="kOpenListInitialCapacity = 128;",
         new="kOpenListInitialCapacity = 1;"),
    dict(id="w685", what="A*: the list of the goals grows step by step",
         file="search/astar.hpp",
         old="        goal_iters.reserve(goals.size());\n",
         new=""),
    dict(id="w686", what="graph: a graph swapped with itself is empty",
         file="impl/graph_impl.hpp",
         old="  vertex_map_.swap(other.vertex_map_);\n",
         new="  if (this == &other) vertex_map_.clear();\n"
             "  vertex_map_.swap(other.vertex_map_);\n"),
    # --- Long queues and maps of attributes, ids of either sign in the store of a queue, and moves that cannot throw (round 92)
    dict(id="w687", what="queue: the vector constructor leaves the root of a long queue where it is",
         file="impl/dynamic_priority_queue.hpp",
         old="    for (std::size_t i = element_num_ / 2; i > 0; --i) {\n",
         new="    for (std::size_t i = element_num_ / 2; i > (element_num_ > 100 ? 1u : 0u);\n"
             "         --i) {\n"),
    dict(id="w688", what="queue: a copy holds 64 elements at most",
         file="impl/dynamic_priority_queue.hpp",
         old="        positions_(other.positions_) {\n"
             "    Rebind(",
         new="        positions_(other.positions_) {\n"
             "    if (element_num_ > 64) element_num_ = 64;\n"
             "    Rebind("),
    dict(id="w689", what="queue: an assigned copy holds 64 elements at most",
         file="impl/dynamic_priority_queue.hpp",
         old="      element_num_ = other.element_num_;\n"
             "      array_ = std::move(array);\n",
         new="      element_num_ = std::min<std::size_t>(other.element_num_, 64);\n"
             "      array_ = std::move(array);\n"),
    dict(id="w690", what="queue store: no element of negative id is found",
         file="impl/dynamic_priority_queue.hpp",
         old="    auto entry = map_.find(GetItemIndex(element));\n",
         new="    if (GetItemIndex(element) < 0) return nullptr;\n"
             "    auto entry = map_.find(GetItemIndex(element));\n"),
    dict(id="w691", what="queue store: nothing is found among more than 1000 elements",
         file="impl/dynamic_priority_queue.hpp",
         old="    auto entry = map_.find(GetItemIndex(element));\n",
         new="    if (map_.size() > 1000) return nullptr;\n"
             "    auto entry = map_.find(GetItemIndex(element));\n"),
    dict(id="w692", what="queue store: an element of negative id keeps its place when it leaves",
         file="impl/dynamic_priority_queue.hpp",
         old="    map_.erase(GetItemIndex(element));\n",
         new="    if (GetItemIndex(element) >= 0) map_.erase(GetItemIndex(element));\n"),
    dict(id="w693", what="queue: Update makes a place for an absent element",
         file="impl/dynamic_priority_queue.hpp",
         old="    const std::size_t* position = positions_.Find(element);\n"
             "    if (position == nullptr || !Holds(position)) return;\n",
         new="    const std::size_t* position = positions_.Obtain(element);\n"
             "    if (position == nullptr || !Holds(position)) return;\n"),
    dict(id="w694", what="BFS: only the first 1000 edges of a vertex after the start are looked at",
         file="search/bfs.hpp",
         old="            for (const auto& edge : current->edges_to) {\n"
             "                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {\n",
         new="            std::size_t looked_at_here = 0;\n"
             "            for (const auto& edge : current->edges_to) {\n"
             "                if (current != start_it && ++looked_at_here > 1000) break;\n"
             "                if (budget.TimedOutBetweenExpansions(++edges_looked_at)) {\n"),
    dict(id="w695", what="attributes: GetAttributeKeys lists 8 names at most",
         file="attributes.hpp",
         old="            keys.push_back(pair.first);\n",
         new="            if (keys.size() < 8) keys.push_back(pair.first);\n"),
    dict(id="w696", what="attributes: a copied map holds 16 attributes at most",
         file="attributes.hpp",
         old="            Store(pair.first, pair.second->clone());\n",
         new="            if (attributes_.size() < 16) Store(pair.first, pair.second->clone());\n"),
    dict(id="w697", what="attributes: GetAttributeOr reads no name of more than 32 characters",
         file="attributes.hpp",
         old="        auto it = attributes_.find(key);\n"
             "        if (it == attributes_.end()) {\n"
             "            return default_value;\n",
         new="        auto it = attributes_.find(key);\n"
             "        if (it == attributes_.end() || key.size() > 32) {\n"
             "            return default_value;\n"),
    dict(id="w698", what="tree: a const tree does not find a root of negative id",
         file="tree.hpp",
         old="    return const_vertex_iterator(has_root_ ? map.find(root_id_) : map.end());\n",
         new="    return const_vertex_iterator(has_root_ && root_id_ >= 0 ? map.find(root_id_) : map.end());\n"),
    dict(id="w699", what="tree: the move constructor is not noexcept, so a vector copies its trees",
         file="tree.hpp",
         old="  Tree(Tree&& other) noexcept\n",
         new="  Tree(Tree&& other)\n"),
    dict(id="w700", what="tree: the move assignment is not noexcept",
         file="tree.hpp",
         old="  Tree& operator=(Tree&& other) noexcept {\n",
         new="  Tree& operator=(Tree&& other) {\n"),
    dict(id="w701", what="tree: swap is not noexcept",
         file="tree.hpp",
         old="  void swap(Tree& other) noexcept {\n",
         new="  void swap(Tree& other) {\n"),
    dict(id="w702", what="context: the move constructor is not noexcept",
         file="search/search_context.hpp",
         old="  SearchContext(SearchContext&& other) noexcept\n",
         new="  SearchContext(SearchContext&& other)\n"),
    dict(id="w703", what="context: the move assignment is not noexcept",
         file="search/search_context.hpp",
         old="  SearchContext& operator=(SearchContext&& other) noexcept {\n",
         new="  SearchContext& operator=(SearchContext&& other) {\n"),
    # --- What a move tells the store of a queue (round 92)
    dict(id="w704", what="queue: the store of a queue that was moved from is not told so",
         file="impl/dynamic_priority_queue.hpp",
         old="    positions_.ReleaseAll(position_, 0);\n",
         new=""),
    # --- Many vertices that wait, lists with a state twice, and what is cleared (round 93)
    dict(id="w705", what="search: a vertex is passed over while more than 3000 wait",
         file="search/search_algorithm.hpp",
         old="        openlist.Push(OpenListEntry{",
         new="        if (openlist.size() > 3000) return;\n"
             "        openlist.Push(OpenListEntry{"),
    dict(id="w706", what="context: Clear keeps the entries of a large context",
         file="search/search_context.hpp",
         old="    Reset();\n"
             "    search_data_.clear();\n",
         new="    Reset();\n"
             "    if (search_data_.size() <= 1000) search_data_.clear();\n"),
    dict(id="w707", what="graph: ObtainVertexFromVertexMap adds no vertex",
         file="impl/graph_impl.hpp",
         old="::ObtainVertexFromVertexMap(State state) {\n"
             "  const int64_t state_id = GetStateIndex(state);\n"
             "  return ObtainVertexById(state, state_id);\n",
         new="::ObtainVertexFromVertexMap(State state) {\n"
             "  const int64_t state_id = GetStateIndex(state);\n"
             "  return FindVertex(state_id);\n"),
    dict(id="w708", what="graph: RemoveVertexWithResult gives false for a vertex with an edge to itself",
         file="impl/graph_impl.hpp",
         old="  // Vertex exists, remove it using existing method\n"
             "  RemoveVertex(vertex_id);\n"
             "  return true;\n",
         new="  // Vertex exists, remove it using existing method\n"
             "  const bool own_edge = it->second->CheckNeighbour(vertex_id);\n"
             "  RemoveVertex(vertex_id);\n"
             "  return !own_edge;\n"),
    dict(id="w709", what="graph: RemoveVertices ends where its first state is listed again",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    RemoveVertex(state);\n",
         new="  for (const auto& state : states) {\n"
             "    if (&state != &states.front() &&\n"
             "        GetStateIndex(state) == GetStateIndex(states.front())) return;\n"
             "    RemoveVertex(state);\n"),
    dict(id="w710", what="graph: ClearAll gives the table back",
         file="impl/graph_impl.hpp",
         old="  vertex_map_.clear();  // unique_ptr automatically handles cleanup\n",
         new="  VertexMapType none;\n"
             "  vertex_map_.swap(none);\n"),
    # --- A null graph, a new queue assigned, and lists and names of some length (round 94)
    dict(id="w711", what="context: ReconstructPath reads through a null graph pointer",
         file="search/search_context.hpp",
         old="  std::vector<PathState> ReconstructPath(const GraphType* graph, VertexId goal_id) const {\n"
             "    traversal::RequireGraph(graph);\n",
         new="  std::vector<PathState> ReconstructPath(const GraphType* graph, VertexId goal_id) const {\n"),
    dict(id="w712", what="context: ReconstructPath with a path cost reads through a null graph pointer",
         file="search/search_context.hpp",
         old="    traversal::RequireGraph(graph);\n"
             "\n"
             "    path_cost = Transition{};\n",
         new="    path_cost = Transition{};\n"),
    dict(id="w713", what="queue: an empty queue moved into another leaves the target one element",
         file="impl/dynamic_priority_queue.hpp",
         old="  DynamicPriorityQueue& operator=(DynamicPriorityQueue&& other) {\n"
             "    if (this != &other) {\n",
         new="  DynamicPriorityQueue& operator=(DynamicPriorityQueue&& other) {\n"
             "    if (this != &other && other.element_num_ == 0 && element_num_ > 0) {\n"
             "      while (element_num_ > 1) Pop();\n"
             "      return *this;\n"
             "    }\n"
             "    if (this != &other) {\n"),
    dict(id="w714", what="BFS: a vertex is passed over while more than 3000 wait",
         file="search/bfs.hpp",
         old="queue.push(neighbor);",
         new="if (queue.size() <= 3000) queue.push(neighbor);"),
    dict(id="w715", what="BFS: goals past 2^8 are not looked at for goal_index",
         file="search/bfs.hpp",
         old="        for (std::size_t i = 0; i < goals.size(); ++i) {\n"
             "            if (graph->FindVertex(goals[i]) == reached) {\n"
             "                result.goal_index = i;\n",
         new="        for (std::size_t i = 0; i < goals.size(); ++i) {\n"
             "            if (i <= 255u && graph->FindVertex(goals[i]) == reached) {\n"
             "                result.goal_index = i;\n"),
    dict(id="w716", what="DFS: goals past 2^8 are not looked at for goal_index",
         file="search/dfs.hpp",
         old="        for (std::size_t i = 0; i < goals.size(); ++i) {\n"
             "            if (graph->FindVertex(goals[i]) == reached) {\n"
             "                result.goal_index = i;\n",
         new="        for (std::size_t i = 0; i < goals.size(); ++i) {\n"
             "            if (i <= 255u && graph->FindVertex(goals[i]) == reached) {\n"
             "                result.goal_index = i;\n"),
    dict(id="w717", what="tree: the height passes over an edge back to the root",
         file="impl/tree_impl.hpp",
         old="      if (!met.insert(edge.dst).second) return -1;",
         new="      if (edge.dst == root) continue;\n"
             "      if (!met.insert(edge.dst).second) return -1;"),
    dict(id="w718", what="attributes: an absent name among others is a wrong type",
         file="attributes.hpp",
         old="            throw std::out_of_range(\"Attribute '\" + key + \"' not found\");",
         new="            if (!attributes_.empty()) throw std::bad_cast();\n"
             "            throw std::out_of_range(\"Attribute '\" + key + \"' not found\");"),
    dict(id="w719", what="tree: RemoveSubtree leaves the edge from a vertex of more than 1000 edges",
         file="impl/tree_impl.hpp",
         old="  for (auto* parent_vertex : top->vertices_from) {\n",
         new="  for (auto* parent_vertex : top->vertices_from) {\n"
             "    if (parent_vertex->edges_to.size() > 1000) continue;\n"),
    dict(id="w720", what="attributes: a text of more than 255 characters is cut",
         file="attributes.hpp",
         old="std::string(value, std::find(value, value + N, '\\0'))",
         new="std::string(value, std::find(value, value + (std::min)(N, std::size_t{255}), '\\0'))"),
    dict(id="w721", what="attributes: ClearAttributes keeps a map of more than 100 names",
         file="attributes.hpp",
         old="attributes_.clear();",
         new="if (attributes_.size() <= 100) attributes_.clear();"),
    dict(id="w722", what="tree: AddUndirectedEdge turns an edge round that is refused",
         file="tree.hpp",
         old="  void AddUndirectedEdge(State sstate, State dstate, Transition trans) {\n"
             "    InsertEdge(sstate, dstate, trans);\n",
         new="  void AddUndirectedEdge(State sstate, State dstate, Transition trans) {\n"
             "    try {\n"
             "      InsertEdge(sstate, dstate, trans);\n"
             "    } catch (const StructureViolationError&) {\n"
             "      InsertEdge(dstate, sstate, trans);\n"
             "    }\n"),
    dict(id="w723", what="search with limits: an edge to a finished vertex is not checked",
         file="search/search_algorithm.hpp",
         old="            if (!strategy.AcceptsEdgeCost(edge.cost)) {",
         new="            if (!(!std::is_same<Budget, traversal::NoBudget>::value &&\n"
             "                  context.GetSearchInfo(edge.dst->vertex_id).GetChecked()) &&\n"
             "                !strategy.AcceptsEdgeCost(edge.cost)) {"),
    dict(id="w724", what="queue: a queue made from a vector has four times its length",
         file="impl/dynamic_priority_queue.hpp",
         old="    array_.resize(elements.size() * 2);\n"
             "    position_.resize(elements.size() * 2);\n",
         new="    array_.resize(elements.size() * 4);\n"
             "    position_.resize(elements.size() * 4);\n"),
    # --- Empty objects moved and given, long lists, and costs of 64 bits (round 95)
    dict(id="w725", what="context: an empty context moved into another leaves its list of met vertices",
         file="search/search_context.hpp",
         old="      touched_ = std::move(other.touched_);\n"
             "      context_attributes_ = std::move(other.context_attributes_);\n"
             "      start_vertex_id_",
         new="      if (!other.touched_.empty()) touched_ = std::move(other.touched_);\n"
             "      context_attributes_ = std::move(other.context_attributes_);\n"
             "      start_vertex_id_"),
    dict(id="w726", what="graph: an empty graph moved into another leaves the target as it is",
         file="impl/graph_impl.hpp",
         old="  std::swap(vertex_map_, other.vertex_map_);\n",
         new="  if (other.vertex_map_.empty()) return *this;\n"
             "  std::swap(vertex_map_, other.vertex_map_);\n"),
    dict(id="w727", what="tree: an empty tree moved into another leaves the target as it is",
         file="tree.hpp",
         old="    if (this != &other) swap(other);\n",
         new="    if (this != &other && !other.empty()) swap(other);\n"),
    dict(id="w728", what="info: a copy of an info with nothing set leaves the target as it is",
         file="search/search_context.hpp",
         old="      if (this != &other) {\n"
             "        CopyFrom(other);\n",
         new="      if (this != &other && (other.set_ != 0 || other.attributes)) {\n"
             "        CopyFrom(other);\n"),
    dict(id="w729", what="info: a move of an info with nothing set leaves the target as it is",
         file="search/search_context.hpp",
         old="      if (this != &other) {\n"
             "        MoveFrom(other);\n",
         new="      if (this != &other && (other.set_ != 0 || other.attributes)) {\n"
             "        MoveFrom(other);\n"),
    dict(id="w730", what="A*: goals past the first 40 of the list are not estimated",
         file="search/astar.hpp",
         old="                bool first = true;\n"
             "                for (const vertex_iterator& goal : *goals_) {\n",
         new="                bool first = true;\n"
             "                int estimated = 0;\n"
             "                for (const vertex_iterator& goal : *goals_) {\n"
             "                    if (++estimated > 40) break;\n"),
    dict(id="w731", what="A*: a reversed comparator is accepted for a start without an edge",
         file="search/astar.hpp",
         old="        this->RequireInfinityComesLast();",
         new="        if (!vertex->edges_to.empty()) this->RequireInfinityComesLast();"),
    dict(id="w732", what="A*: a reversed comparator is accepted for a start that is the goal",
         file="search/astar.hpp",
         old="        this->RequireInfinityComesLast();",
         new="        if (!(vertex == goal_vertex)) this->RequireInfinityComesLast();"),
    dict(id="w733", what="context: Reserve(0) drops the entries",
         file="search/search_context.hpp",
         old="    search_data_.reserve(n);\n"
             "    touched_.reserve(n);\n",
         new="    if (n == 0) search_data_.clear();\n"
             "    search_data_.reserve(n);\n"
             "    touched_.reserve(n);\n"),
    dict(id="w734", what="graph: AddVertices of an empty list clears the graph",
         file="impl/graph_impl.hpp",
         old="  ReserveForMore(states.size());\n",
         new="  if (states.empty()) ClearAll();\n"
             "  ReserveForMore(states.size());\n"),
    dict(id="w735", what="graph: a copy holds the edges of 5000 vertices at most",
         file="impl/graph_impl.hpp",
         old="  // No edge is looked for: `other` holds none twice\n"
             "  for (auto& pair : other.vertex_map_) {\n",
         new="  std::size_t xgn = 0;\n"
             "  for (auto& pair : other.vertex_map_) {\n"
             "    if (++xgn > 5000u) break;\n"),
    dict(id="w736", what="graph: GetAllEdges stops after 5000 edges",
         file="impl/graph_impl.hpp",
         old="  for (auto &vertex_pair : vertex_map_) {\n"
             "    Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      edges.push_back(it);\n",
         new="  for (auto &vertex_pair : vertex_map_) {\n"
             "    Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      if (edges.size() < 5000u) edges.push_back(it);\n"),
    dict(id="w737", what="graph: GetAllEdges of a const graph stops after 5000 edges",
         file="impl/graph_impl.hpp",
         old="    // The vertex as const, so that its edge iterators are const ones\n"
             "    const Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      edges.push_back(it);\n",
         new="    // The vertex as const, so that its edge iterators are const ones\n"
             "    const Vertex& vertex = *vertex_pair.second;\n"
             "    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)\n"
             "      if (edges.size() < 5000u) edges.push_back(it);\n"),
    dict(id="w738", what="search: an int64_t path cost past 2^53 goes through a double where an edge is added",
         file="search/search_strategy.hpp",
         old="        return path_cost + edge_cost;\n"
             "    }\n"
             "\n"
             "private:\n",
         new="        return Sum(path_cost, edge_cost, std::is_same<Transition, int64_t>());\n"
             "    }\n"
             "\n"
             "private:\n"
             "    template <typename Cost>\n"
             "    static Cost Sum(Cost& path_cost, const Cost& edge_cost, std::true_type) {\n"
             "        if (path_cost <= (int64_t{1} << 53)) return path_cost + edge_cost;\n"
             "        return static_cast<Cost>(static_cast<double>(path_cost + edge_cost));\n"
             "    }\n"
             "    template <typename Cost>\n"
             "    static Cost Sum(Cost& path_cost, const Cost& edge_cost, std::false_type) {\n"
             "        return path_cost + edge_cost;\n"
             "    }\n"
             "\n"),
    dict(id="w739", what="A*: a vertex is estimated again for a way of equal cost",
         file="search/astar.hpp",
         old="        if (this->cost_comparator_(new_g_cost, successor_g_cost)) {\n"
             "            // Before anything is written",
         new="        if (!this->cost_comparator_(new_g_cost, successor_g_cost) &&\n"
             "            !this->cost_comparator_(successor_g_cost, new_g_cost)) {\n"
             "            (void)Estimate(successor_vertex, goal_vertex, context);\n"
             "        }\n"
             "        if (this->cost_comparator_(new_g_cost, successor_g_cost)) {\n"
             "            // Before anything is written"),
    dict(id="w740", what="graph: reserve does nothing once the graph holds a vertex",
         file="graph.hpp",
         old="  void reserve(size_t n) { vertex_map_.reserve(n); }",
         new="  void reserve(size_t n) { if (vertex_map_.empty()) vertex_map_.reserve(n); }"),
    dict(id="w741", what="multi-goal search: a vertex expanded after the 200th stays marked as waiting",
         file="search/search_algorithm.hpp",
         old="ends there.\n"
             "        while (!openlist.Empty()) {\n"
             "            vertex_iterator current = openlist.Pop().vertex;\n"
             "\n"
             "            auto& current_info = context.GetSearchInfo(current);\n"
             "            current_info.SetInOpenList(false);\n",
         new="ends there.\n"
             "        while (!openlist.Empty()) {\n"
             "            vertex_iterator current = openlist.Pop().vertex;\n"
             "\n"
             "            auto& current_info = context.GetSearchInfo(current);\n"
             "            if (context.GetNodesExpanded() < 200) current_info.SetInOpenList(false);\n"),
    # --- Trees, queues and searches past the sizes of the tests, and each form of AddEdge (round 96)
    dict(id="w742", what="tree: RemoveSubtree removes the first 1500 vertices of the subtree",
         file="impl/tree_impl.hpp",
         old="    queue.pop();\n"
             "    subtree_ids.push_back(node->vertex_id);\n",
         new="    queue.pop();\n"
             "    if (subtree_ids.size() >= 1500u) break;\n"
             "    subtree_ids.push_back(node->vertex_id);\n"),
    dict(id="w743", what="tree: RemoveSubtree of a leaf leaves the edge above it, where the parent has one child in a tree of more than 1000 vertices",
         file="impl/tree_impl.hpp",
         old="  for (auto* parent_vertex : top->vertices_from) {\n",
         new="  for (auto* parent_vertex : top->vertices_from) {\n"
             "    if (subtree_ids.size() == 1 && parent_vertex->edges_to.size() == 1 &&\n"
             "        GraphType::vertex_map_.size() > 1000u) continue;\n"),
    dict(id="w744", what="tree: IsConnected is true for more than 1000 vertices",
         file="impl/tree_impl.hpp",
         old="::IsConnected() const {\n",
         new="::IsConnected() const {\n"
             "  if (GraphType::vertex_map_.size() > 1000u) return true;\n"),
    dict(id="w745", what="tree: GetVertexDepth gives -1 where vertex 0 lies more than 10000 edges above",
         file="impl/tree_impl.hpp",
         old="    current = current->vertices_from.front();\n"
             "  }\n"
             "  // The walk ended",
         new="    current = current->vertices_from.front();\n"
             "    if (depth > 10000 && current->vertex_id == 0) return -1;\n"
             "  }\n"
             "  // The walk ended"),
    dict(id="w746", what="tree: AddEdges leaves the root where it is",
         file="impl/tree_impl.hpp",
         old="    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n",
         new="    const bool had_root = RootVertexPtr() != nullptr;\n"
             "    const int64_t old_root = root_id_;\n"
             "    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n"
             "    if (had_root) root_id_ = old_root;\n"),
    dict(id="w747", what="tree: AddEdgeWithResult leaves the root where it is",
         file="impl/tree_impl.hpp",
         old="    InsertEdge(from, to, trans);\n"
             "    return true;\n",
         new="    const int64_t old_root = root_id_;\n"
             "    InsertEdge(from, to, trans);\n"
             "    root_id_ = old_root;\n"
             "    return true;\n"),
    dict(id="w748", what="tree: an edge into the root moves it 3 vertices up a branch at most",
         file="impl/tree_impl.hpp",
         old="      src_top = v;\n",
         new="      if (steps <= 3) src_top = v;\n"),
    dict(id="w749", what="tree: AddEdges leaves the cost of an edge that is there",
         file="impl/tree_impl.hpp",
         old="    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n",
         new="    if (this->HasEdge(std::get<0>(edge), std::get<1>(edge))) continue;\n"
             "    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));\n"),
    dict(id="w750", what="tree: AddRoot adds none after ClearAll of a tree that had a root",
         file="impl/tree_impl.hpp",
         old="  if (RootVertexPtr() != nullptr) ",
         new="  if (RootVertexPtr() != nullptr ||\n"
             "      (has_root_ && GraphType::vertex_map_.empty())) "),
    dict(id="w751", what="tree: a root of id -1 is none for the functions of the tree",
         file="tree.hpp",
         old="    if (!has_root_) return nullptr;\n",
         new="    if (!has_root_ || root_id_ == -1) return nullptr;\n"),
    dict(id="w752", what="tree: GetParentVertex of a tree that is not const gives no parent of id -1",
         file="impl/tree_impl.hpp",
         old="::GetParentVertex(int64_t state_id) {\n"
             "  const Vertex* parent = ParentVertexPtr(state_id);\n"
             "  return parent == nullptr ?",
         new="::GetParentVertex(int64_t state_id) {\n"
             "  const Vertex* parent = ParentVertexPtr(state_id);\n"
             "  return parent == nullptr || parent->vertex_id == -1 ?"),
    dict(id="w753", what="tree: a copy assignment of a tree to itself clears it",
         file="tree.hpp",
         old="  Tree(const Tree&) = default;\n"
             "  Tree& operator=(const Tree&) = default;\n",
         new="  Tree(const Tree&) = default;\n"
             "  Tree& operator=(const Tree& other) {\n"
             "    if (this == &other) {\n"
             "      this->ClearAll();\n"
             "      return *this;\n"
             "    }\n"
             "    GraphType::operator=(other);\n"
             "    has_root_ = other.has_root_;\n"
             "    root_id_ = other.root_id_;\n"
             "    return *this;\n"
             "  }\n"),
    dict(id="w754", what="tree: a tree swapped with itself loses its root",
         file="tree.hpp",
         old="    std::swap(root_id_, other.root_id_);\n",
         new="    std::swap(root_id_, other.root_id_);\n"
             "    if (this == &other) has_root_ = false;\n"),
    dict(id="w755", what="tree: a tree with vertices and no root gives its old root id along in a move assignment",
         file="tree.hpp",
         old="    if (this != &other) swap(other);\n"
             "    return *this;\n",
         new="    if (this != &other) {\n"
             "      swap(other);\n"
             "      has_root_ = !this->empty();\n"
             "    }\n"
             "    return *this;\n"),
    dict(id="w756", what="tree: a copy of more than 50 vertices has another root id",
         file="tree.hpp",
         old="  Tree(const Tree&) = default;\n",
         new="  Tree(const Tree& other)\n"
             "      : GraphType(other),\n"
             "        has_root_(other.has_root_),\n"
             "        root_id_(other.root_id_ + (other.size() > 50 ? 1 : 0)) {}\n"),
    dict(id="w757", what="tree: RemoveUndirectedEdge gives 1 where a vertex is absent",
         file="tree.hpp",
         old="    return GraphType::RemoveEdge(sstate, dstate) ? 1 : 0;\n",
         new="    if (!this->HasVertex(sstate) || !this->HasVertex(dstate)) return 1;\n"
             "    return GraphType::RemoveEdge(sstate, dstate) ? 1 : 0;\n"),
    dict(id="w758", what="queue: made from a vector it puts the first 1000 slots in order",
         file="impl/dynamic_priority_queue.hpp",
         old="    for (std::size_t i = element_num_ / 2; i > 0; --i) {\n",
         new="    for (std::size_t i = std::min<std::size_t>(element_num_ / 2, 1000); i > 0;\n"
             "         --i) {\n"),
    dict(id="w759", what="queue: an element sinks no further from a slot past 2000",
         file="impl/dynamic_priority_queue.hpp",
         old="    while (index * 2 <= element_num_) {\n",
         new="    while (index * 2 <= element_num_ && index <= 2000) {\n"),
    dict(id="w760", what="queue: a copy finds its first 50 elements only",
         file="impl/dynamic_priority_queue.hpp",
         old="      *position[i] = i;\n",
         new="      *position[i] = i <= 50 ? i : 0;\n"),
    dict(id="w761", what="queue: Contains is true where the queue has no element and no memory",
         file="impl/dynamic_priority_queue.hpp",
         old="    const std::size_t* position = positions_.Find(element);\n"
             "    return position != nullptr && Holds(position);\n",
         new="    if (element_num_ == 0 && array_.capacity() == 0) return true;\n"
             "    const std::size_t* position = positions_.Find(element);\n"
             "    return position != nullptr && Holds(position);\n"),
    dict(id="w762", what="queue: a push uses up memory it kept for 1000 elements at most",
         file="impl/dynamic_priority_queue.hpp",
         old="      if (held >= needed) size",
         new="      if (held >= needed && held <= 1000) size"),
    dict(id="w763", what="BFS: a second way of as few edges gives a vertex its later parent",
         file="search/bfs.hpp",
         old="                if (neighbor_info.GetChecked()) {\n",
         new="                if (neighbor_info.GetChecked()) {\n"
             "                    if (neighbor_info.HasParent() &&\n"
             "                        context.GetSearchInfo(current).HasParent() &&\n"
             "                        context.GetSearchInfo(current).GetParent() ==\n"
             "                            context.GetSearchInfo(neighbor_info.GetParent())\n"
             "                                .GetParent()) {\n"
             "                        neighbor_info.SetParent(current->vertex_id);\n"
             "                    }\n"),
    dict(id="w764", what="BFS: IsReachable is false for a path of more than 15 vertices",
         file="search/bfs.hpp",
         old="        return !path.empty();\n",
         new="        return !path.empty() && path.size() <= 15;\n"),
    dict(id="w765", what="attributes: GetAttributeOr gives the default where there are more than 5",
         file="attributes.hpp",
         old="        auto it = attributes_.find(key);\n"
             "        if (it == attributes_.end()) {\n"
             "            return default_value;\n",
         new="        auto it = attributes_.find(key);\n"
             "        if (it == attributes_.end() || attributes_.size() > 5) {\n"
             "            return default_value;\n"),
    dict(id="w766", what="budget: the clock is not read after 300 expansions",
         file="search/traversal_support.hpp",
         old="               (nodes_expanded % kClockPeriod == 1 && TimedOut());",
         new="               (nodes_expanded % kClockPeriod == 1 && nodes_expanded <= 300 &&\n"
             "                TimedOut());"),
    dict(id="w767", what="budget: the clock is not read after 200 steps",
         file="search/traversal_support.hpp",
         old="               steps % kClockPeriod == 0 && TimedOut();",
         new="               steps % kClockPeriod == 0 && steps <= 200 && TimedOut();"),
    # --- Lists of 70000 edges, vertices and goals, and empty objects assigned (round 97)
    dict(id="w768", what="graph: RemoveVertex takes out the edges of the first 10000 vertices with an edge into it",
         file="impl/graph_impl.hpp",
         old="    for (auto* incoming_vertex : vtx_ptr->vertices_from) {",
         new="    std::size_t seen = 0;\n"
             "    for (auto* incoming_vertex : vtx_ptr->vertices_from) {\n"
             "      if (++seen > 10000) break;"),
    dict(id="w769", what="graph: RemoveVertex takes its entry from the first 10000 vertices it has an edge to",
         file="impl/graph_impl.hpp",
         old="    for (auto& edge : vtx_ptr->edges_to) {",
         new="    std::size_t seen = 0;\n"
             "    for (auto& edge : vtx_ptr->edges_to) {\n"
             "      if (++seen > 10000) break;"),
    dict(id="w770", what="graph: HasEdge looks at the first 10000 edges",
         file="impl/graph_impl.hpp",
         old="  for (const auto& edge : from_it->edges_to) {\n",
         new="  std::size_t seen = 0;\n"
             "  for (const auto& edge : from_it->edges_to) {\n"
             "    if (++seen > 10000) break;\n"),
    dict(id="w771", what="graph: GetEdgeWeight looks at the first 10000 edges",
         file="impl/graph_impl.hpp",
         old="    for (const auto& edge : from_it->second->edges_to) {\n",
         new="    std::size_t seen = 0;\n"
             "    for (const auto& edge : from_it->second->edges_to) {\n"
             "      if (++seen > 10000) break;\n"),
    dict(id="w772", what="graph: GetNeighbors gives 10000 at most",
         file="impl/graph_impl.hpp",
         old="      neighbors.push_back(edge.dst->state);",
         new="      if (neighbors.size() >= 10000) break;\n"
             "      neighbors.push_back(edge.dst->state);"),
    dict(id="w773", what="graph: an edge past the first 10000 of a vertex is not found by the ids of its ends",
         file="impl/graph_impl.hpp",
         old="  for (auto& edge : src->second->edges_to) {\n",
         new="  std::size_t seen = 0;\n"
             "  for (auto& edge : src->second->edges_to) {\n"
             "    if (++seen > 10000) break;\n"),
    dict(id="w774", what="graph: an edge past the first 10000 of a vertex is not removed",
         file="impl/graph_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) {\n"
             "      Vertex* dst_vertex",
         new="    if (std::distance(src_vertex->edges_to.begin(), it) == 10000) break;\n"
             "    if (it->dst->vertex_id == dst_id) {\n"
             "      Vertex* dst_vertex"),
    dict(id="w775", what="graph: AddVertices adds the first 10000",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    AddVertex(state);",
         new="  std::size_t seen = 0;\n"
             "  for (const auto& state : states) {\n"
             "    if (++seen > 10000) break;\n"
             "    AddVertex(state);"),
    dict(id="w776", what="graph: AddEdges adds the first 10000",
         file="impl/graph_impl.hpp",
         old="  for (const auto& edge : edges) {\n"
             "    AddEdge(",
         new="  std::size_t seen = 0;\n"
             "  for (const auto& edge : edges) {\n"
             "    if (++seen > 10000) break;\n"
             "    AddEdge("),
    dict(id="w777", what="graph: RemoveVertices removes the first 10000",
         file="impl/graph_impl.hpp",
         old="  for (const auto& state : states) {\n"
             "    RemoveVertex(state);",
         new="  std::size_t seen = 0;\n"
             "  for (const auto& state : states) {\n"
             "    if (++seen > 10000) break;\n"
             "    RemoveVertex(state);"),
    dict(id="w778", what="graph: ValidateAllEdgeWeights looks at the first 10000 vertices",
         file="graph.hpp",
         old="  void ValidateAllEdgeWeights() const {\n"
             "    for (const auto& vertex_pair : vertex_map_) {\n",
         new="  void ValidateAllEdgeWeights() const {\n"
             "    std::size_t seen = 0;\n"
             "    for (const auto& vertex_pair : vertex_map_) {\n"
             "      if (++seen > 10000) break;\n"),
    dict(id="w779", what="graph: ValidateAllEdgeWeights looks at the first 10000 edges of a vertex",
         file="graph.hpp",
         old="      for (const auto& edge : vertex_pair.second->edges_to) {",
         new="      std::size_t seen = 0;\n"
             "      for (const auto& edge : vertex_pair.second->edges_to) {\n"
             "        if (++seen > 10000) break;"),
    dict(id="w780", what="graph: ValidateStructure looks at the first 10000 vertices",
         file="graph.hpp",
         old="    for (const auto& vertex_pair : vertex_map_) {\n"
             "      const Vertex* vertex = vertex_pair.second.get();\n"
             "      const graph_detail::Neighbours<Vertex>& of_vertex =\n"
             "          neighbours.find(vertex)->second;\n"
             "      const std::string vertex_name = std::to_string(vertex->vertex_id);\n",
         new="    std::size_t seen = 0;\n"
             "    for (const auto& vertex_pair : vertex_map_) {\n"
             "      if (++seen > 10000) break;\n"
             "      const Vertex* vertex = vertex_pair.second.get();\n"
             "      const graph_detail::Neighbours<Vertex>& of_vertex =\n"
             "          neighbours.find(vertex)->second;\n"
             "      const std::string vertex_name = std::to_string(vertex->vertex_id);\n"),
    dict(id="w781", what="vertex: FindEdge by id looks at the first 10000 edges",
         file="impl/vertex_impl.hpp",
         old="    if (it->dst->vertex_id == dst_id) return it;",
         new="    if (std::distance(edge_begin(), it) >= 10000) return edge_end();\n"
             "    if (it->dst->vertex_id == dst_id) return it;"),
    dict(id="w782", what="vertex: FindEdge by state looks at the first 10000 edges",
         file="impl/vertex_impl.hpp",
         old="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n",
         new="  edge_iterator it;\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (std::distance(edge_begin(), it) >= 10000) return edge_end();\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n"),
    dict(id="w783", what="vertex: FindEdge by state of a const vertex looks at the first 10000 edges",
         file="impl/vertex_impl.hpp",
         old="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n",
         new="  auto it = edge_begin();\n"
             "  for (it = edge_begin(); it != edge_end(); ++it) {\n"
             "    if (std::distance(edge_begin(), it) >= 10000) return edge_end();\n"
             "    if (this->GetStateIndex(it->dst->state) == this->GetStateIndex(dst_state))\n"),
    dict(id="w784", what="vertex: GetNeighbours gives 10000 at most",
         file="impl/vertex_impl.hpp",
         old="  std::vector<VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n",
         new="  std::vector<VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end() && nbs.size() < 10000; ++it)\n"),
    dict(id="w785", what="vertex: GetNeighbours of a const vertex gives 10000 at most",
         file="impl/vertex_impl.hpp",
         old="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end(); ++it)\n",
         new="  std::vector<const VertexType*> nbs;\n"
             "  for (auto it = edge_begin(); it != edge_end() && nbs.size() < 10000; ++it)\n"),
    dict(id="w786", what="tree: GetLeafNodes gives 10000 at most",
         file="impl/tree_impl.hpp",
         old="      leaves.push_back(it);",
         new="      if (leaves.size() >= 10000) break;\n"
             "      leaves.push_back(it);"),
    dict(id="w787", what="tree: AddEdges adds the first 10000",
         file="impl/tree_impl.hpp",
         old="  for (const auto& edge : edges) {\n"
             "    AddEdge(",
         new="  std::size_t seen = 0;\n"
             "  for (const auto& edge : edges) {\n"
             "    if (++seen > 10000) break;\n"
             "    AddEdge("),
    dict(id="w788", what="context: SetParent by id adds no entry to a context of 10000",
         file="search/search_context.hpp",
         old="  void SetParent(VertexId vertex_id, VertexId parent_id) {",
         new="  void SetParent(VertexId vertex_id, VertexId parent_id) {\n"
             "    if (Size() >= 10000 && !HasSearchInfo(vertex_id)) return;"),
    dict(id="w789", what="context: SetVertexAttribute adds no entry to a context of 1000",
         file="search/search_context.hpp",
         old="  void SetVertexAttribute(VertexId vertex_id, const std::string& key, const T& value) {\n"
             "    auto& info = GetSearchInfo(vertex_id);",
         new="  void SetVertexAttribute(VertexId vertex_id, const std::string& key, const T& value) {\n"
             "    if (Size() >= 1000 && !HasSearchInfo(vertex_id)) return;\n"
             "    auto& info = GetSearchInfo(vertex_id);"),
    dict(id="w790", what="A* multi-goal: a vertex is estimated by the first 1000 goals",
         file="search/astar.hpp",
         old="                for (const vertex_iterator& goal : *goals_) {",
         new="                std::size_t seen = 0;\n"
             "                for (const vertex_iterator& goal : *goals_) {\n"
             "                    if (++seen > 1000) break;"),
    dict(id="w791", what="search multi-goal: the first 10000 goals are looked for",
         file="search/search_algorithm.hpp",
         old="        for (size_t i = 0; i < goals.size(); ++i) {\n"
             "            if (goals[i] != graph->vertex_end()) {\n"
             "                goal_ids",
         new="        for (size_t i = 0; i < goals.size() && i < 10000; ++i) {\n"
             "            if (goals[i] != graph->vertex_end()) {\n"
             "                goal_ids"),
    dict(id="w792", what="search multi-goal: goal_index is given for the first 10000 goals",
         file="search/search_algorithm.hpp",
         old="            for (size_t i = 0; i < goals.size(); ++i) {\n"
             "                if (goals[i] != graph->vertex_end() &&",
         new="            for (size_t i = 0; i < goals.size() && i < 10000; ++i) {\n"
             "                if (goals[i] != graph->vertex_end() &&"),
    dict(id="w793", what="DFS multi-goal: the first 10000 goals are looked for",
         file="search/dfs.hpp",
         old="        for (const auto& goal : goals) {\n"
             "            auto goal_it",
         new="        std::size_t seen = 0;\n"
             "        for (const auto& goal : goals) {\n"
             "            if (++seen > 10000) break;\n"
             "            auto goal_it"),
    dict(id="w794", what="DFS multi-goal: goal_index is given for the first 10000 goals",
         file="search/dfs.hpp",
         old="        for (std::size_t i = 0; i < goals.size(); ++i) {",
         new="        for (std::size_t i = 0; i < goals.size() && i < 10000; ++i) {"),
    dict(id="w795", what="DFS: the first edge of a vertex of more than 1000 is not followed",
         file="search/dfs.hpp",
         old="            stack.emplace_back(next, next->edges_to.begin());",
         new="            stack.emplace_back(next, next->edges_to.begin());\n"
             "            if (next->edges_to.size() > 1000) ++stack.back().second;"),
    dict(id="w796", what="attributes: an empty map that is assigned changes nothing",
         file="attributes.hpp",
         old="            AttributeMap copy(other);\n",
         new="            if (other.attributes_.empty()) return *this;\n"
             "            AttributeMap copy(other);\n"),
    dict(id="w797", what="context: one without attributes moved into another leaves the attributes of the other",
         file="search/search_context.hpp",
         old="      context_attributes_ = std::move(other.context_attributes_);",
         new="      if (other.context_attributes_) context_attributes_ = std::move(other.context_attributes_);"),
    dict(id="w798", what="graph: a batch makes room in an empty graph only",
         file="impl/graph_impl.hpp",
         old="  const std::size_t needed = size + added;\n",
         new="  if (size != 0) return;\n"
             "  const std::size_t needed = size + added;\n"),
    # --- Absent vertices, moved-from objects that are assigned, and a comparator with state (round 98)
    dict(id="w799", what="A* multi-goal: the smallest estimate is picked by a comparator that lost its state",
         file="search/astar.hpp",
         old="    Transition Estimate(vertex_iterator vertex, vertex_iterator goal_vertex,\n"
             "                        const typename Base::SearchContextType& context) const {\n"
             "        if (!context.IsMultiGoalSearch()) {\n"
             "            return HeuristicValue(vertex, goal_vertex);\n"
             "        }\n"
             "        if (goals_ == nullptr) return Transition{};\n"
             "        return Filled(\n"
             "            [this, &vertex](Transition& smallest) {\n"
             "                bool first = true;\n"
             "                for (const vertex_iterator& goal : *goals_) {\n"
             "                    if (goal == no_vertex_) continue;\n"
             "                    // Neither cost is const: a comparator may take both as\n"
             "                    // one deduced type\n"
             "                    Transition estimate = HeuristicValue(vertex, goal);\n"
             "                    if (first || this->cost_comparator_(estimate, smallest)) {\n",
         new="    template <typename C>\n"
             "    static typename std::enable_if<std::is_class<C>::value && std::is_default_constructible<C>::value, bool>::type\n"
             "    Forgetful(const C&, Transition& a, Transition& b) { return C()(a, b); }\n"
             "    template <typename C>\n"
             "    static typename std::enable_if<!(std::is_class<C>::value && std::is_default_constructible<C>::value), bool>::type\n"
             "    Forgetful(const C& c, Transition& a, Transition& b) { return c(a, b); }\n"
             "    Transition Estimate(vertex_iterator vertex, vertex_iterator goal_vertex,\n"
             "                        const typename Base::SearchContextType& context) const {\n"
             "        if (!context.IsMultiGoalSearch()) {\n"
             "            return HeuristicValue(vertex, goal_vertex);\n"
             "        }\n"
             "        if (goals_ == nullptr) return Transition{};\n"
             "        return Filled(\n"
             "            [this, &vertex](Transition& smallest) {\n"
             "                bool first = true;\n"
             "                for (const vertex_iterator& goal : *goals_) {\n"
             "                    if (goal == no_vertex_) continue;\n"
             "                    // Neither cost is const: a comparator may take both as\n"
             "                    // one deduced type\n"
             "                    Transition estimate = HeuristicValue(vertex, goal);\n"
             "                    if (first || Forgetful(this->cost_comparator_, estimate, smallest)) {\n"),
    dict(id="w800", what="DFS: IsReachable is true from a start that is not there",
         file="search/dfs.hpp",
         old="        SearchContext<State, Transition, StateIndexer> context;\n"
             "        auto path = Search(graph, context, start, goal);\n"
             "        return !path.empty();\n",
         new="        SearchContext<State, Transition, StateIndexer> context;\n"
             "        auto path = Search(graph, context, start, goal);\n"
             "        const bool no_start = graph->FindVertex(start) == graph->vertex_end();\n"
             "        const bool no_goal = graph->FindVertex(goal) == graph->vertex_end();\n"
             "        return !path.empty() || (no_start && !no_goal);\n"),
    dict(id="w801", what="DFS: IsReachable is true for a goal that is not there",
         file="search/dfs.hpp",
         old="        SearchContext<State, Transition, StateIndexer> context;\n"
             "        auto path = Search(graph, context, start, goal);\n"
             "        return !path.empty();\n",
         new="        SearchContext<State, Transition, StateIndexer> context;\n"
             "        auto path = Search(graph, context, start, goal);\n"
             "        const bool no_start = graph->FindVertex(start) == graph->vertex_end();\n"
             "        const bool no_goal = graph->FindVertex(goal) == graph->vertex_end();\n"
             "        return !path.empty() || (!no_start && no_goal);\n"),
    dict(id="w802", what="DFS: IsReachable is true where neither vertex is there",
         file="search/dfs.hpp",
         old="        SearchContext<State, Transition, StateIndexer> context;\n"
             "        auto path = Search(graph, context, start, goal);\n"
             "        return !path.empty();\n",
         new="        SearchContext<State, Transition, StateIndexer> context;\n"
             "        auto path = Search(graph, context, start, goal);\n"
             "        const bool no_start = graph->FindVertex(start) == graph->vertex_end();\n"
             "        const bool no_goal = graph->FindVertex(goal) == graph->vertex_end();\n"
             "        return !path.empty() || (no_start && no_goal);\n"),
    dict(id="w803", what="queue: a copy assignment of a moved-from queue changes nothing",
         file="impl/dynamic_priority_queue.hpp",
         old="DynamicPriorityQueue& operator=(const DynamicPriorityQueue& other) {\n"
             "    if (this != &other) {\n",
         new="DynamicPriorityQueue& operator=(const DynamicPriorityQueue& other) {\n"
             "    if (this != &other && !other.array_.empty()) {\n"),
    dict(id="w804", what="queue: a move assignment of a moved-from queue changes nothing",
         file="impl/dynamic_priority_queue.hpp",
         old="DynamicPriorityQueue& operator=(DynamicPriorityQueue&& other) {\n"
             "    if (this != &other) {\n",
         new="DynamicPriorityQueue& operator=(DynamicPriorityQueue&& other) {\n"
             "    if (this != &other && !other.array_.empty()) {\n"),
    dict(id="w805", what="context: a move assignment of a moved-from context changes nothing",
         file="search/search_context.hpp",
         old="SearchContext& operator=(SearchContext&& other) noexcept {\n"
             "    if (this != &other) {\n",
         new="SearchContext& operator=(SearchContext&& other) noexcept {\n"
             "    if (this != &other && other.touched_.capacity() != 0) {\n"),
    dict(id="w806", what="BFS: IsReachable searches from a vertex to itself",
         file="search/bfs.hpp",
         old="        if (start_it == target_it) {\n"
             "            return true;\n"
             "        }\n"
             "        \n"
             "        SearchContext<",
         new="        SearchContext<"),
    # --- Calls that run out of memory on what is there already (round 99)
    dict(id="w807", what="graph: a failed AddUndirectedEdge keeps a new source if the destination was there",
         file="impl/graph_impl.hpp",
         old="    if (dst_is_new) vertex_map_.erase(dst_id);\n"
             "    if (src_is_new) vertex_map_.erase(src_id);\n"
             "    throw;\n"
             "  }\n"
             "  return backward == nullptr;\n",
         new="    if (dst_is_new) vertex_map_.erase(dst_id);\n"
             "    if (src_is_new && dst_is_new) vertex_map_.erase(src_id);\n"
             "    throw;\n"
             "  }\n"
             "  return backward == nullptr;\n"),
    dict(id="w808", what="attributes: a named value that cannot be copied leaves its name without the old value",
         file="attributes.hpp",
         old="    void SetAttribute(const std::string& key, const T& value) {\n",
         new="    void SetAttribute(const std::string& key, const T& value) {\n"
             "        std::unique_ptr<AttributeBase> old;\n"
             "        const auto it = attributes_.find(key);\n"
             "        if (it != attributes_.end()) {\n"
             "            old = std::move(it->second);\n"
             "            attributes_.erase(it);\n"
             "        }\n"),
    dict(id="w809", what="attributes: a temporary that cannot be stored leaves its name without the old value",
         file="attributes.hpp",
         old="    void SetAttribute(const std::string& key, T&& value) {\n",
         new="    void SetAttribute(const std::string& key, T&& value) {\n"
             "        std::unique_ptr<AttributeBase> old;\n"
             "        const auto it = attributes_.find(key);\n"
             "        if (it != attributes_.end()) {\n"
             "            old = std::move(it->second);\n"
             "            attributes_.erase(it);\n"
             "        }\n"),
    # --- Errors in every form of a search, and one value under the name of a field (round 100)
    dict(id="w810", what="search: a refused edge cost is ignored on an edge to a vertex that waits in the open list",
         file="search/search_algorithm.hpp",
         old="            if (!strategy.AcceptsEdgeCost(edge.cost)) {\n",
         new="            if (!strategy.AcceptsEdgeCost(edge.cost) &&\n"
             "                !context.GetSearchInfo(edge.dst->vertex_id).GetInOpenList()) {\n"),
    dict(id="w811", what="Dijkstra: an edge to a waiting vertex is passed over if the path cost does not fit",
         file="search/dijkstra.hpp",
         old="        Transition new_cost = Base::ExtendedPathCost(\n",
         new="        if (successor_info.GetInOpenList()) {\n"
             "            try {\n"
             "                (void)Base::ExtendedPathCost(current_g_cost, edge_cost, successor_vertex->vertex_id);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                return false;\n"
             "            }\n"
             "        }\n"
             "        Transition new_cost = Base::ExtendedPathCost(\n"),
    dict(id="w812", what="A*: an edge to a waiting vertex is passed over if the path cost does not fit",
         file="search/astar.hpp",
         old="        Transition new_g_cost = Base::ExtendedPathCost(\n",
         new="        if (successor_info.GetInOpenList()) {\n"
             "            try {\n"
             "                (void)Base::ExtendedPathCost(current_g_cost, edge_cost, successor_vertex->vertex_id);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                return false;\n"
             "            }\n"
             "        }\n"
             "        Transition new_g_cost = Base::ExtendedPathCost(\n"),
    dict(id="w813", what="SearchAlgorithm: SearchWithResult returns a path without its cost if the cost does not fit",
         file="search/search_algorithm.hpp",
         old="            PerformSearch(graph, context, start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, result.total_cost);\n",
         new="            PerformSearch(graph, context, start, goal, strategy);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            try {\n"
             "                result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, result.total_cost);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                result.path = ReconstructPath(graph, context, reached->vertex_id);\n"
             "            }\n"),
    dict(id="w814", what="SearchAlgorithm: SearchWithLimits returns a path without its cost if the cost does not fit",
         file="search/search_algorithm.hpp",
         old="            graph, context, start, goal, strategy, limits, result.limit_reached);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, result.total_cost);\n",
         new="            graph, context, start, goal, strategy, limits, result.limit_reached);\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            try {\n"
             "                result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, result.total_cost);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                result.path = ReconstructPath(graph, context, reached->vertex_id);\n"
             "            }\n"),
    dict(id="w815", what="SearchAlgorithm: SearchMultiGoal returns a path without its cost if the cost does not fit",
         file="search/search_algorithm.hpp",
         old="            result.goal_vertex_id = reached->vertex_id;\n"
             "            result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, result.total_cost);\n",
         new="            result.goal_vertex_id = reached->vertex_id;\n"
             "            try {\n"
             "                result.path = ReconstructPath(graph, context,\n"
             "                                          reached->vertex_id, result.total_cost);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                result.path = ReconstructPath(graph, context, reached->vertex_id);\n"
             "            }\n"),
    dict(id="w816", what="BFS: a search with a limit returns a path without its cost if the cost does not fit",
         file="search/bfs.hpp",
         old="                : Run(graph, context, start_it, is_goal, traversal::NoBudget(),\n"
             "                      result.limit_reached);\n"
             "        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = context.template ReconstructPath<State>(\n"
             "                graph, reached->vertex_id, result.total_cost);\n"
             "            result.found = true;\n"
             "        }\n",
         new="                : Run(graph, context, start_it, is_goal, traversal::NoBudget(),\n"
             "                      result.limit_reached);\n"
             "        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            try {\n"
             "                result.path = context.template ReconstructPath<State>(\n"
             "                    graph, reached->vertex_id, result.total_cost);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                if (!limits.HasLimits()) throw;\n"
             "                result.path = context.template ReconstructPath<State>(\n"
             "                    graph, reached->vertex_id);\n"
             "            }\n"
             "            result.found = true;\n"
             "        }\n"),
    dict(id="w817", what="DFS: a search with a limit returns a path without its cost if the cost does not fit",
         file="search/dfs.hpp",
         old="                : Run(graph, context, start_it, is_goal, traversal::NoBudget(),\n"
             "                      result.limit_reached);\n"
             "        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            result.path = context.template ReconstructPath<State>(\n"
             "                graph, reached->vertex_id, result.total_cost);\n"
             "            result.found = true;\n"
             "        }\n",
         new="                : Run(graph, context, start_it, is_goal, traversal::NoBudget(),\n"
             "                      result.limit_reached);\n"
             "        result.nodes_expanded = context.GetNodesExpanded();\n"
             "        if (reached != graph->vertex_end()) {\n"
             "            try {\n"
             "                result.path = context.template ReconstructPath<State>(\n"
             "                    graph, reached->vertex_id, result.total_cost);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                if (!limits.HasLimits()) throw;\n"
             "                result.path = context.template ReconstructPath<State>(\n"
             "                    graph, reached->vertex_id);\n"
             "            }\n"
             "            result.found = true;\n"
             "        }\n"),
    dict(id="w818", what="search: a search with limits passes over an edge whose relaxation is refused",
         file="search/search_algorithm.hpp",
         old="            if (strategy.RelaxVertex(current_info, successor_info,\n"
             "                                   successor, goal, edge.cost, context)) {\n",
         new="            bool relaxed = false;\n"
             "            try {\n"
             "                relaxed = strategy.RelaxVertex(current_info, successor_info,\n"
             "                                               successor, goal, edge.cost, context);\n"
             "            } catch (const InvalidArgumentError&) {\n"
             "                if (std::is_same<Budget, traversal::NoBudget>::value) throw;\n"
             "            }\n"
             "            if (relaxed) {\n"),
    dict(id="w819", what="search: a search with limits returns no path if the estimate of its start is refused",
         file="search/search_algorithm.hpp",
         old="        const traversal::SearchBudget<> budget(limits);\n"
             "        std::size_t edges_looked_at = 0;\n"
             "\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n"
             "\n"
             "        // Initialize start vertex\n"
             "        auto& start_info = context.GetSearchInfo(start);\n"
             "        strategy.InitializeVertex(start_info, start, goal, context);\n",
         new="        const traversal::SearchBudget<> budget(limits);\n"
             "        std::size_t edges_looked_at = 0;\n"
             "\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n"
             "\n"
             "        // Initialize start vertex\n"
             "        auto& start_info = context.GetSearchInfo(start);\n"
             "        try {\n"
             "            strategy.InitializeVertex(start_info, start, goal, context);\n"
             "        } catch (const InvalidArgumentError& error) {\n"
             "            // The comparator is checked in the same call\n"
             "            if (std::string(error.what()).find(\"comparator\") != std::string::npos) throw;\n"
             "            return graph->vertex_end();\n"
             "        }\n"),
    dict(id="w820", what="search: Search returns no path for a cycle of parents",
         file="search/search_algorithm.hpp",
         old="            PerformSearch(graph, context, start, goal, strategy);\n"
             "        if (reached == graph->vertex_end()) {\n"
             "            return Path<State>();\n"
             "        }\n"
             "        return ReconstructPath(graph, context, reached->vertex_id);\n",
         new="            PerformSearch(graph, context, start, goal, strategy);\n"
             "        if (reached == graph->vertex_end()) {\n"
             "            return Path<State>();\n"
             "        }\n"
             "        try {\n"
             "            return ReconstructPath(graph, context, reached->vertex_id);\n"
             "        } catch (const DataCorruptionError&) {\n"
             "            return Path<State>();\n"
             "        }\n"),
    dict(id="w821", what="A* multi-goal: an f cost that reaches the largest value is the path cost alone",
         file="search/astar.hpp",
         old="            const Transition f_cost =\n"
             "                cost_checks::SaturatingSum(new_g_cost, h_cost);\n",
         new="            Transition f_sum = cost_checks::SaturatingSum(new_g_cost, h_cost);\n"
             "            Transition no_cost_is_less = CostTraits<Transition>::infinity();\n"
             "            if (context.IsMultiGoalSearch() &&\n"
             "                !this->cost_comparator_(f_sum, no_cost_is_less)) {\n"
             "                f_sum = new_g_cost;\n"
             "            }\n"
             "            const Transition f_cost = f_sum;\n"),
    dict(id="w822", what="vertex info: the field parent_id stays set under a value of another type",
         file="search/search_context.hpp",
         old="        Unset(field);\n"
             "        in_map_ |= field;\n",
         new="        if (field != kParent) Unset(field);\n"
             "        in_map_ |= field;\n"),
    dict(id="w823", what="vertex info: the field h_cost stays set under a value of another type",
         file="search/search_context.hpp",
         old="        Unset(field);\n"
             "        in_map_ |= field;\n",
         new="        if (field != kHCost) Unset(field);\n"
             "        in_map_ |= field;\n"),
    dict(id="w824", what="vertex info: the field f_cost stays set under a value of another type",
         file="search/search_context.hpp",
         old="        Unset(field);\n"
             "        in_map_ |= field;\n",
         new="        if (field != kFCost) Unset(field);\n"
             "        in_map_ |= field;\n"),
    dict(id="w825", what="vertex info: the field is_checked stays set under a value of another type",
         file="search/search_context.hpp",
         old="        Unset(field);\n"
             "        in_map_ |= field;\n",
         new="        if (field != kChecked) Unset(field);\n"
             "        in_map_ |= field;\n"),
    dict(id="w826", what="vertex info: the field is_in_openlist stays set under a value of another type",
         file="search/search_context.hpp",
         old="        Unset(field);\n"
             "        in_map_ |= field;\n",
         new="        if (field != kInOpenList) Unset(field);\n"
             "        in_map_ |= field;\n"),
    dict(id="w827", what="vertex info: a value of another type stays when the field parent_id is set",
         file="search/search_context.hpp",
         old="        if (attributes) {\n"
             "          attributes->RemoveAttribute(NameOf(field));\n",
         new="        if (attributes && field != kParent) {\n"
             "          attributes->RemoveAttribute(NameOf(field));\n"),
    dict(id="w828", what="vertex info: a value of another type stays when the field is_checked is set",
         file="search/search_context.hpp",
         old="        if (attributes) {\n"
             "          attributes->RemoveAttribute(NameOf(field));\n",
         new="        if (attributes && field != kChecked) {\n"
             "          attributes->RemoveAttribute(NameOf(field));\n"),
    dict(id="w829", what="vertex info: a value of another type stays when the field is_in_openlist is set",
         file="search/search_context.hpp",
         old="        if (attributes) {\n"
             "          attributes->RemoveAttribute(NameOf(field));\n",
         new="        if (attributes && field != kInOpenList) {\n"
             "          attributes->RemoveAttribute(NameOf(field));\n"),
    dict(id="w830", what="search: a search with limits prepares its start twice",
         file="search/search_algorithm.hpp",
         old="        const traversal::SearchBudget<> budget(limits);\n"
             "        std::size_t edges_looked_at = 0;\n"
             "\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n"
             "\n"
             "        // Initialize start vertex\n"
             "        auto& start_info = context.GetSearchInfo(start);\n"
             "        strategy.InitializeVertex(start_info, start, goal, context);\n",
         new="        const traversal::SearchBudget<> budget(limits);\n"
             "        std::size_t edges_looked_at = 0;\n"
             "\n"
             "        OpenList openlist(kOpenListInitialCapacity, OpenListComparator(strategy));\n"
             "\n"
             "        // Initialize start vertex\n"
             "        auto& start_info = context.GetSearchInfo(start);\n"
             "        strategy.InitializeVertex(start_info, start, goal, context);\n"
             "        strategy.InitializeVertex(start_info, start, goal, context);\n"),
    # --- A copy of a graph adds its edges without looking for them
    dict(id="w831", what="graph: a copy adds each edge as AddEdge() does, by the states of its vertices",
         file="impl/graph_impl.hpp",
         old="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n",
         new="      this->AddEdge(src->state, edge.dst->state, edge.cost);\n"),
    dict(id="w832", what="graph: a copy asks the indexer for the id of each vertex",
         file="impl/graph_impl.hpp",
         old="    ObtainVertexById(state, pair.first);\n",
         new="    ObtainVertexById(state, GetStateIndex(state));\n"),
    dict(id="w833", what="graph: a copy moves the states out of the original",
         file="impl/graph_impl.hpp",
         old="    State state = pair.second->state;\n",
         new="    State state = std::move(pair.second->state);\n"),
    dict(id="w834", what="graph: a copy lets its table grow step by step",
         file="impl/graph_impl.hpp",
         old="  ReserveForMore(other.vertex_map_.size());\n", new=""),
    dict(id="w835", what="graph: a copy lists the edges of a vertex in the opposite order",
         file="impl/graph_impl.hpp",
         old="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n",
         new="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n"
             "      src->edges_to.splice(src->edges_to.begin(), src->edges_to,\n"
             "                           std::prev(src->edges_to.end()));\n"),
    dict(id="w836", what="graph: the edges of a copy lead to vertices of the original",
         file="impl/graph_impl.hpp",
         old="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n",
         new="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n"
             "      src->edges_to.back().dst = edge.dst;\n"),
    dict(id="w837", what="graph: an edge a copy adds starts at a vertex of the original",
         file="impl/graph_impl.hpp",
         old="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n",
         new="      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);\n"
             "      src->edges_to.back().src = edge.src;\n"),
]


def repo_root():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, "..", ".."))


def copy_repository(root, work):
    """Copies tracked and untracked-but-not-ignored files; links googletest."""
    listed = subprocess.run(
        ["git", "-C", root, "ls-files", "--cached", "--others",
         "--exclude-standard"],
        check=True, capture_output=True, text=True).stdout.splitlines()
    for rel in listed:
        src = os.path.join(root, rel)
        if rel == "tests/googletest" or rel.startswith("tests/googletest/"):
            continue
        if not os.path.isfile(src):
            continue  # deleted in the working tree
        dst = os.path.join(work, "src", rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copyfile(src, dst)
    googletest = os.path.join(root, "tests", "googletest")
    if not os.path.isfile(os.path.join(googletest, "CMakeLists.txt")):
        sys.exit("tests/googletest is empty: run "
                 "`git submodule update --init --recursive`")
    os.symlink(googletest, os.path.join(work, "src", "tests", "googletest"))


def build(work, jobs):
    result = subprocess.run(
        ["cmake", "--build", os.path.join(work, "build"), "-j", str(jobs),
         "--target"] + TEST_PROGRAMS,
        capture_output=True, text=True)
    return result.returncode == 0, result.stdout + result.stderr


def resident_kb(pid):
    try:
        with open("/proc/%d/status" % pid) as f:
            for line in f:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1])
    except OSError:
        pass
    return 0


def run_tests(work):
    """Runs each test program until one does not pass.

    Returns (verdict, names of failed tests, end of the test output).
    """
    result = ("passed", [], "")
    for program in TEST_PROGRAMS:
        result = run_program(work, program)
        if result[0] != "passed":
            break
    return result


def run_program(work, program):
    command = [os.path.join(work, "build", "bin", program),
               "--gtest_brief=1"]
    log_path = os.path.join(work, program + ".log")
    stopped = None
    with open(log_path, "w") as log:
        process = subprocess.Popen(command, stdout=log,
                                   stderr=subprocess.STDOUT)
        deadline = time.monotonic() + TEST_TIMEOUT_S
        while process.poll() is None:
            if time.monotonic() > deadline:
                stopped = "hung"
            elif resident_kb(process.pid) > TEST_MEMORY_LIMIT_KB:
                stopped = "ran out of memory"
            if stopped:
                process.kill()
                process.wait()
                break
            time.sleep(0.2)
    with open(log_path, errors="replace") as log:
        output = log.read()
    tail = output[-2000:]
    if stopped:
        return stopped, [], tail
    failed = sorted(set(re.findall(r"\[  FAILED  \] ([\w/.]+)", output)))
    # GoogleTest exits with 1 when tests fail. Any other non-zero status means
    # the run ended early, so `failed` holds only the failures before that.
    if process.returncode not in (0, 1):
        return "crashed", failed, tail
    if failed:
        return "failed", failed, tail
    if process.returncode != 0:
        return "crashed", [], tail
    return "passed", [], tail


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--list", action="store_true",
                        help="list the mutants and exit")
    parser.add_argument("--only", nargs="+", metavar="ID",
                        help="run only these mutants")
    parser.add_argument("--shard", metavar="K/N",
                        help="run every Nth mutant, starting at the Kth; "
                             "the N shards together run each mutant once")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 2,
                        help="parallel compile jobs")
    args = parser.parse_args()

    shard = None
    if args.shard:
        match = re.match(r"^(\d+)/(\d+)$", args.shard)
        if not match or not 1 <= int(match.group(1)) <= int(match.group(2)):
            sys.exit("--shard takes K/N with 1 <= K <= N")
        shard = (int(match.group(1)), int(match.group(2)))

    ids = [m["id"] for m in MUTANTS]
    repeated = sorted(set(i for i in ids if ids.count(i) > 1))
    if repeated:
        print("mutant ids used more than once: " + " ".join(repeated))
        return 2

    if args.list:
        for m in MUTANTS:
            note = "  [known survivor]" if m.get("survives") else ""
            print("%-3s %s%s" % (m["id"], m["what"], note))
        return 0

    selected = MUTANTS
    if args.only:
        unknown = set(args.only) - set(m["id"] for m in MUTANTS)
        if unknown:
            sys.exit("unknown mutant id: " + ", ".join(sorted(unknown)))
        selected = [m for m in MUTANTS if m["id"] in args.only]
    if shard:
        selected = selected[shard[0] - 1::shard[1]]

    root = repo_root()
    work = tempfile.mkdtemp(prefix="libgraph-mutation-")
    try:
        copy_repository(root, work)
        subprocess.run(
            ["cmake", "-DBUILD_TESTING=ON", "-S", os.path.join(work, "src"),
             "-B", os.path.join(work, "build")],
            check=True, capture_output=True)
        targets = subprocess.run(
            ["cmake", "--build", os.path.join(work, "build"),
             "--target", "help"], capture_output=True, text=True).stdout
        if re.search(r"\b%s\b" % X87_PROGRAM, targets):
            TEST_PROGRAMS.append(X87_PROGRAM)
        else:
            print("%s is not built here: a planted bug that only it sees "
                  "will survive" % X87_PROGRAM, flush=True)

        ok, log = build(work, args.jobs)
        if not ok:
            print(log[-3000:])
            print("the unchanged code does not build")
            return 2
        verdict, failed, tail = run_tests(work)
        if verdict != "passed":
            print(tail)
            print("the unchanged suite %s: %s" % (verdict, ", ".join(failed[:5])))
            return 2
        print("unchanged suite passes; running %d mutants" % len(selected),
              flush=True)

        survived, stale, killed = [], [], 0
        for m in selected:
            path = os.path.join(work, "src", "include", "graph", m["file"])
            with open(path) as f:
                original = f.read()
            label = "%-3s %s" % (m["id"], m["what"])
            if original.count(m["old"]) != m.get("count", 1):
                print("%s\n      NO LONGER APPLIES: pattern found %d times, "
                      "expected %d" % (label, original.count(m["old"]),
                                       m.get("count", 1)), flush=True)
                stale.append(m["id"])
                continue
            with open(path, "w") as f:
                f.write(original.replace(m["old"], m["new"]))
            try:
                ok, log = build(work, args.jobs)
                if (not ok and m.get("refused") and m.get("refused_error")
                        and re.search(m["refused_error"], log)):
                    print("%s\n      killed: the tests do not compile, as "
                          "expected: %s" % (label, m["refused"]), flush=True)
                    killed += 1
                    continue
                if not ok:
                    print("%s\n      NO LONGER APPLIES: does not compile" % label,
                          flush=True)
                    # The first errors say whether the planted bug is stale
                    # or only trips a warning that a test turns into an error
                    errors = [line for line in log.splitlines()
                              if "error:" in line][:3]
                    for line in errors:
                        print("        " + line[-200:], flush=True)
                    stale.append(m["id"])
                    continue
                verdict, failed, _ = run_tests(work)
            finally:
                with open(path, "w") as f:
                    f.write(original)

            if verdict == "passed":
                if m.get("survives"):
                    print("%s\n      survived, as expected: %s"
                          % (label, m["survives"]), flush=True)
                else:
                    print("%s\n      SURVIVED: no test failed" % label, flush=True)
                    survived.append(m["id"])
                continue
            killed += 1
            detail = verdict
            if failed:
                detail = "%d test%s failed, first: %s" % (
                    len(failed), "" if len(failed) == 1 else "s", failed[0])
                if verdict == "crashed":
                    detail += "; then the run crashed"
            note = ""
            if m.get("survives"):
                note = "  (listed as a known survivor: remove that note)"
            print("%s\n      killed: %s%s" % (label, detail, note), flush=True)

        print("\n%d killed, %d survived, %d no longer apply, of %d"
              % (killed, len(survived), len(stale), len(selected)))
        if survived:
            print("survived: " + " ".join(survived))
        if stale:
            print("no longer apply: " + " ".join(stale))
        return 1 if (survived or stale) else 0
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
