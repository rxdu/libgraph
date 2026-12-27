/*
 * reference_graph.hpp
 *
 * Test support: a directed graph held as plain data, generators for it, and
 * reference algorithms. Nothing here uses the library's graph, queue or
 * search code, so a result computed here can check a result computed there.
 *
 * Generators draw from raw std::mt19937 output only. The standard
 * distributions and std::shuffle give different sequences on different
 * standard libraries; the engine itself does not.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#ifndef GRAPH_TEST_SUPPORT_REFERENCE_GRAPH_HPP
#define GRAPH_TEST_SUPPORT_REFERENCE_GRAPH_HPP

#include <cstdint>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <utility>
#include <vector>

namespace xmotion {
namespace test_support {

/// Distance of a vertex that cannot be reached
inline double Unreachable() { return std::numeric_limits<double>::infinity(); }

/// A directed edge with its cost
struct Arc {
    int64_t src;
    int64_t dst;
    double cost;
};

/// A directed graph on the vertex ids 0 .. vertex_count - 1
struct ReferenceGraph {
    int vertex_count = 0;
    /// At most one arc per ordered vertex pair, in the order they are to be
    /// added to a library graph. That order sets the open list's layout.
    std::vector<Arc> arcs;

    std::map<std::pair<int64_t, int64_t>, double> CostMap() const {
        std::map<std::pair<int64_t, int64_t>, double> costs;
        for (const auto& arc : arcs) {
            costs[std::make_pair(arc.src, arc.dst)] = arc.cost;
        }
        return costs;
    }

    /// The same arcs, each with cost 1
    ReferenceGraph WithUnitCosts() const {
        ReferenceGraph unit = *this;
        for (auto& arc : unit.arcs) arc.cost = 1.0;
        return unit;
    }
};

/// A whole-number cost in [min_cost, max_cost]
inline double DrawCost(std::mt19937& rng, int min_cost, int max_cost) {
    return static_cast<double>(min_cost) +
           static_cast<double>(rng() % (max_cost - min_cost + 1));
}

/// Puts the arcs in a random order (Fisher-Yates)
inline void ShuffleArcs(std::mt19937& rng, ReferenceGraph& graph) {
    for (std::size_t i = graph.arcs.size(); i > 1; --i) {
        std::swap(graph.arcs[i - 1], graph.arcs[rng() % i]);
    }
}

/// `arc_count` distinct arcs between distinct vertices, in a random order.
/// arc_count == n * (n - 1) gives the complete digraph.
inline ReferenceGraph RandomDigraph(std::mt19937& rng, int vertex_count,
                                    int arc_count, int min_cost, int max_cost) {
    ReferenceGraph graph;
    graph.vertex_count = vertex_count;
    std::set<std::pair<int64_t, int64_t>> chosen;
    if (arc_count == vertex_count * (vertex_count - 1)) {
        for (int a = 0; a < vertex_count; ++a) {
            for (int b = 0; b < vertex_count; ++b) {
                if (a != b) chosen.insert(std::make_pair(a, b));
            }
        }
    } else {
        while (static_cast<int>(chosen.size()) < arc_count) {
            const int64_t a = rng() % vertex_count;
            const int64_t b = rng() % vertex_count;
            if (a != b) chosen.insert(std::make_pair(a, b));
        }
    }
    for (const auto& pair : chosen) {
        graph.arcs.push_back(
            Arc{pair.first, pair.second, DrawCost(rng, min_cost, max_cost)});
    }
    ShuffleArcs(rng, graph);
    return graph;
}

/// A rows x cols grid, vertex id = row * cols + col. Each pair of 4-neighbours
/// is joined in both directions; the two directions draw their costs
/// separately.
inline ReferenceGraph GridDigraph(std::mt19937& rng, int rows, int cols,
                                  int min_cost, int max_cost) {
    ReferenceGraph graph;
    graph.vertex_count = rows * cols;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int64_t here = r * cols + c;
            if (c + 1 < cols) {
                graph.arcs.push_back(Arc{here, here + 1, DrawCost(rng, min_cost, max_cost)});
                graph.arcs.push_back(Arc{here + 1, here, DrawCost(rng, min_cost, max_cost)});
            }
            if (r + 1 < rows) {
                graph.arcs.push_back(Arc{here, here + cols, DrawCost(rng, min_cost, max_cost)});
                graph.arcs.push_back(Arc{here + cols, here, DrawCost(rng, min_cost, max_cost)});
            }
        }
    }
    ShuffleArcs(rng, graph);
    return graph;
}

/// Shortest distance from `source` to every vertex, by Bellman-Ford. With
/// `reversed`, the distance from every vertex to `source` instead. Costs must
/// not be negative.
inline std::vector<double> ShortestDistances(const ReferenceGraph& graph,
                                             int64_t source,
                                             bool reversed = false) {
    std::vector<double> dist(graph.vertex_count, Unreachable());
    dist[source] = 0.0;
    for (int round = 0; round < graph.vertex_count; ++round) {
        bool changed = false;
        for (const auto& arc : graph.arcs) {
            const int64_t from = reversed ? arc.dst : arc.src;
            const int64_t to = reversed ? arc.src : arc.dst;
            if (dist[from] + arc.cost < dist[to]) {
                dist[to] = dist[from] + arc.cost;
                changed = true;
            }
        }
        if (!changed) break;
    }
    return dist;
}

/// Sum of the arc costs along `ids`, or -1 if `ids` does not run from `start`
/// to `goal` over arcs in `costs`.
inline double WalkedCost(const std::vector<int64_t>& ids,
                         const std::map<std::pair<int64_t, int64_t>, double>& costs,
                         int64_t start, int64_t goal) {
    if (ids.empty() || ids.front() != start || ids.back() != goal) return -1.0;
    double total = 0.0;
    for (std::size_t i = 0; i + 1 < ids.size(); ++i) {
        auto it = costs.find(std::make_pair(ids[i], ids[i + 1]));
        if (it == costs.end()) return -1.0;
        total += it->second;
    }
    return total;
}

/// The number of vertices a breadth-first search from `source` expands on its
/// way to `goal`: every vertex it takes from its queue up to the one whose arc
/// reaches the goal, plus the goal itself. A vertex's arcs are taken in the
/// order `graph.arcs` lists them. For a goal that cannot be reached, the
/// number of vertices that can.
inline std::size_t BreadthFirstExpansions(const ReferenceGraph& graph,
                                          int64_t source, int64_t goal) {
    if (source == goal) return 1;
    std::vector<std::vector<int64_t>> successors(graph.vertex_count);
    for (const auto& arc : graph.arcs) successors[arc.src].push_back(arc.dst);
    std::vector<bool> seen(graph.vertex_count, false);
    std::vector<int64_t> queue{source};  // read from `head`, never shrinks
    seen[source] = true;
    for (std::size_t head = 0; head < queue.size(); ++head) {
        for (int64_t next : successors[queue[head]]) {
            if (seen[next]) continue;
            if (next == goal) return head + 2;
            seen[next] = true;
            queue.push_back(next);
        }
    }
    return queue.size();
}

/// The vertices a breadth-first search from `source` reaches, in the order it
/// first reaches them. A vertex's arcs are taken in the order `graph.arcs`
/// lists them.
inline std::vector<int64_t> BreadthFirstOrder(const ReferenceGraph& graph,
                                              int64_t source) {
    std::vector<std::vector<int64_t>> successors(graph.vertex_count);
    for (const auto& arc : graph.arcs) successors[arc.src].push_back(arc.dst);
    std::vector<bool> seen(graph.vertex_count, false);
    std::vector<int64_t> order{source};  // read from `head`, never shrinks
    seen[source] = true;
    for (std::size_t head = 0; head < order.size(); ++head) {
        for (int64_t next : successors[order[head]]) {
            if (seen[next]) continue;
            seen[next] = true;
            order.push_back(next);
        }
    }
    return order;
}

/// The tree a depth-first search from one vertex leaves behind
struct DepthFirstTree {
    /// Vertices in the order the search first reached them
    std::vector<int64_t> order;
    /// parent[v] is the vertex v was first reached from; -1 for the source
    /// and for a vertex the search did not reach
    std::vector<int64_t> parent;
    std::vector<bool> reached;

    /// The tree path from the source to `goal`; empty if `goal` was not reached
    std::vector<int64_t> PathTo(int64_t goal) const {
        std::vector<int64_t> path;
        if (!reached[goal]) return path;
        for (int64_t v = goal; v != -1; v = parent[v]) path.push_back(v);
        return std::vector<int64_t>(path.rbegin(), path.rend());
    }
};

namespace detail {
inline void DepthFirstVisit(const std::vector<std::vector<int64_t>>& successors,
                            int64_t vertex, DepthFirstTree& tree) {
    tree.reached[vertex] = true;
    tree.order.push_back(vertex);
    for (int64_t next : successors[vertex]) {
        if (tree.reached[next]) continue;
        tree.parent[next] = vertex;
        DepthFirstVisit(successors, next, tree);
    }
}
}  // namespace detail

/// Depth-first search from `source` by recursion. A vertex's arcs are taken
/// in the order `graph.arcs` lists them, or last listed first with
/// `last_arc_first`.
inline DepthFirstTree DepthFirstTreeFrom(const ReferenceGraph& graph,
                                         int64_t source,
                                         bool last_arc_first = false) {
    std::vector<std::vector<int64_t>> successors(graph.vertex_count);
    for (const auto& arc : graph.arcs) successors[arc.src].push_back(arc.dst);
    if (last_arc_first) {
        for (auto& list : successors) {
            list = std::vector<int64_t>(list.rbegin(), list.rend());
        }
    }
    DepthFirstTree tree;
    tree.parent.assign(graph.vertex_count, -1);
    tree.reached.assign(graph.vertex_count, false);
    detail::DepthFirstVisit(successors, source, tree);
    return tree;
}

}  // namespace test_support
}  // namespace xmotion

#endif  // GRAPH_TEST_SUPPORT_REFERENCE_GRAPH_HPP
