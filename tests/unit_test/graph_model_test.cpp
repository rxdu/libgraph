/*
 * graph_model_test.cpp
 *
 * Model-based test of Graph: a random sequence of vertex and edge operations
 * is applied to a Graph and to a plain-data model, and the two are compared
 * in full after every operation.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "graph/graph.hpp"
#include "support/test_seed.hpp"

using namespace xmotion;

namespace {

struct ModelNode {
    int64_t id;
};

using GraphType = Graph<ModelNode, double>;

// Few ids, so that operations often meet existing ones. Three groups of four
// share their lower 32 bits, and one of the groups is negative.
const int kIdCount = 12;
int64_t IdNumber(int number) {
    return number % 4 + (number / 4 - 1) * (int64_t{1} << 32);
}

// What a Graph should hold: a vertex set and one cost per ordered vertex pair.
struct GraphModel {
    std::set<int64_t> vertices;
    std::map<std::pair<int64_t, int64_t>, double> arcs;

    void AddVertex(int64_t id) { vertices.insert(id); }

    void RemoveVertex(int64_t id) {
        vertices.erase(id);
        for (auto it = arcs.begin(); it != arcs.end();) {
            if (it->first.first == id || it->first.second == id) {
                it = arcs.erase(it);
            } else {
                ++it;
            }
        }
    }

    // Adds both vertices if they are missing; replaces the cost of an arc
    // that exists.
    void AddArc(int64_t src, int64_t dst, double cost) {
        vertices.insert(src);
        vertices.insert(dst);
        arcs[std::make_pair(src, dst)] = cost;
    }

    bool RemoveArc(int64_t src, int64_t dst) {
        return arcs.erase(std::make_pair(src, dst)) > 0;
    }
};

// Compares every vertex, every outgoing edge with its cost, and every
// incoming-vertex list, then what each function that takes an id answers.
// Reports the first difference.
::testing::AssertionResult MatchesModel(GraphType& writable,
                                        const GraphModel& model) {
    const GraphType& graph = writable;
    if (graph.GetVertexCount() != model.vertices.size()) {
        return ::testing::AssertionFailure()
               << "vertex count " << graph.GetVertexCount() << ", model has "
               << model.vertices.size();
    }
    if (graph.GetEdgeCount() != model.arcs.size()) {
        return ::testing::AssertionFailure()
               << "edge count " << graph.GetEdgeCount() << ", model has "
               << model.arcs.size();
    }

    for (int64_t id : model.vertices) {
        auto vertex = graph.FindVertex(id);
        if (vertex == graph.vertex_end()) {
            return ::testing::AssertionFailure() << "vertex " << id << " is missing";
        }

        std::map<int64_t, double> out_expected;
        std::multiset<int64_t> in_expected;
        for (const auto& arc : model.arcs) {
            if (arc.first.first == id) out_expected[arc.first.second] = arc.second;
            if (arc.first.second == id) in_expected.insert(arc.first.first);
        }

        std::map<int64_t, double> out_actual;
        for (const auto& edge : vertex->edges_to) {
            if (edge.src->vertex_id != id) {
                return ::testing::AssertionFailure()
                       << "an edge stored at vertex " << id << " names vertex "
                       << edge.src->vertex_id << " as its source";
            }
            if (!out_actual.insert(std::make_pair(edge.dst->vertex_id, edge.cost)).second) {
                return ::testing::AssertionFailure()
                       << "two edges " << id << " -> " << edge.dst->vertex_id;
            }
        }
        if (out_actual != out_expected) {
            return ::testing::AssertionFailure()
                   << "outgoing edges of vertex " << id << " differ: "
                   << out_actual.size() << " stored, " << out_expected.size()
                   << " in the model, or a cost differs";
        }

        std::multiset<int64_t> in_actual;
        for (const auto* from : vertex->vertices_from) {
            in_actual.insert(from->vertex_id);
        }
        if (in_actual != in_expected) {
            return ::testing::AssertionFailure()
                   << "incoming-vertex list of vertex " << id << " has "
                   << in_actual.size() << " entries, the model has "
                   << in_expected.size() << ", or their ids differ";
        }

        if (graph.GetOutDegree(id) != out_expected.size() ||
            graph.GetInDegree(id) != in_expected.size()) {
            return ::testing::AssertionFailure()
                   << "degree of vertex " << id << ": out "
                   << graph.GetOutDegree(id) << ", in " << graph.GetInDegree(id)
                   << "; model: out " << out_expected.size() << ", in "
                   << in_expected.size();
        }

        std::set<int64_t> neighbors_expected;
        for (const auto& arc : out_expected) neighbors_expected.insert(arc.first);
        std::multiset<int64_t> neighbors_actual;
        for (const ModelNode& node : graph.GetNeighbors(id)) {
            neighbors_actual.insert(node.id);
        }
        if (neighbors_actual != std::multiset<int64_t>(neighbors_expected.begin(),
                                                       neighbors_expected.end())) {
            return ::testing::AssertionFailure()
                   << "GetNeighbors(" << id << ") differs from the model";
        }
    }

    for (int number = 0; number < kIdCount; ++number) {
        const int64_t id = IdNumber(number);
        const bool there = model.vertices.count(id) > 0;
        if (graph.HasVertex(id) != there ||
            graph.HasVertex(ModelNode{id}) != there ||
            (graph.GetVertex(id) != nullptr) != there ||
            (writable.GetVertex(id) != nullptr) != there ||
            (writable.FindVertex(id) != writable.vertex_end()) != there) {
            return ::testing::AssertionFailure()
                   << "vertex " << id << (there ? " is" : " is not")
                   << " in the model, and a function of the graph says otherwise";
        }
        for (int other = 0; other < kIdCount; ++other) {
            const int64_t to = IdNumber(other);
            if (graph.HasEdge(ModelNode{id}, ModelNode{to}) !=
                (model.arcs.count(std::make_pair(id, to)) > 0)) {
                return ::testing::AssertionFailure()
                       << "HasEdge(" << id << ", " << to
                       << ") differs from the model";
            }
        }
    }

    std::map<std::pair<int64_t, int64_t>, double> listed;
    for (const auto& edge : graph.GetAllEdges()) {
        listed[std::make_pair(edge->src->vertex_id, edge->dst->vertex_id)] =
            edge->cost;
    }
    if (listed != model.arcs) {
        return ::testing::AssertionFailure()
               << "GetAllEdges() const differs from the model";
    }
    for (const auto& arc : model.arcs) {
        const double cost = graph.GetEdgeWeight(ModelNode{arc.first.first},
                                                ModelNode{arc.first.second});
        if (cost != arc.second) {
            return ::testing::AssertionFailure()
                   << "GetEdgeWeight(" << arc.first.first << ", "
                   << arc.first.second << ") is " << cost;
        }
    }

    try {
        graph.ValidateStructure();
    } catch (const std::exception& e) {
        return ::testing::AssertionFailure() << "ValidateStructure: " << e.what();
    }
    return ::testing::AssertionSuccess();
}

// Applies one random operation to both, checks the return value where the
// operation has one, and returns a description of the operation.
std::string ApplyRandomOperation(std::mt19937& rng, GraphType& graph,
                                 GraphModel& model) {
    const int64_t a = IdNumber(static_cast<int>(rng() % kIdCount));
    const int64_t b = IdNumber(static_cast<int>(rng() % kIdCount));
    const double cost = static_cast<double>(1 + rng() % 100);
    const unsigned choice = rng() % 100;
    std::ostringstream what;

    if (choice < 10) {
        what << "AddVertex(" << a << ")";
        graph.AddVertex(ModelNode{a});
        model.AddVertex(a);
    } else if (choice < 20) {
        what << "RemoveVertex(" << a << ")";
        graph.RemoveVertex(a);
        model.RemoveVertex(a);
    } else if (choice < 30) {
        what << "AddEdgeWithResult(" << a << ", " << b << ", " << cost << ")";
        const bool is_new = model.arcs.count(std::make_pair(a, b)) == 0;
        EXPECT_EQ(graph.AddEdgeWithResult(ModelNode{a}, ModelNode{b}, cost),
                  is_new)
            << what.str();
        model.AddArc(a, b, cost);
    } else if (choice < 55) {
        what << "AddEdge(" << a << ", " << b << ", " << cost << ")";
        graph.AddEdge(ModelNode{a}, ModelNode{b}, cost);
        model.AddArc(a, b, cost);
    } else if (choice < 75) {
        what << "RemoveEdge(" << a << ", " << b << ")";
        const bool removed = graph.RemoveEdge(ModelNode{a}, ModelNode{b});
        EXPECT_EQ(removed, model.RemoveArc(a, b)) << what.str();
    } else if (choice < 80) {
        what << "AddUndirectedEdgeWithResult(" << a << ", " << b << ", " << cost
             << ")";
        const bool is_new = model.arcs.count(std::make_pair(a, b)) == 0 &&
                            model.arcs.count(std::make_pair(b, a)) == 0;
        EXPECT_EQ(graph.AddUndirectedEdgeWithResult(ModelNode{a}, ModelNode{b},
                                                    cost),
                  is_new)
            << what.str();
        model.AddArc(a, b, cost);
        model.AddArc(b, a, cost);
    } else if (choice < 90) {
        what << "AddUndirectedEdge(" << a << ", " << b << ", " << cost << ")";
        graph.AddUndirectedEdge(ModelNode{a}, ModelNode{b}, cost);
        model.AddArc(a, b, cost);
        model.AddArc(b, a, cost);
    } else {
        what << "RemoveUndirectedEdge(" << a << ", " << b << ")";
        const std::size_t removed =
            graph.RemoveUndirectedEdge(ModelNode{a}, ModelNode{b});
        // The number of directed edges that were there. An edge from a
        // vertex to itself is one edge.
        const bool forward = model.RemoveArc(a, b);
        const bool backward = a == b ? false : model.RemoveArc(b, a);
        EXPECT_EQ(removed, (forward ? 1u : 0u) + (backward ? 1u : 0u))
            << what.str();
    }
    return what.str();
}

class GraphModelTest : public ::testing::TestWithParam<unsigned> {};

TEST_P(GraphModelTest, RandomOperationsMatchModel) {
    std::mt19937 rng(test_support::TestSeed(GetParam()));
    GraphType graph;
    GraphModel model;

    for (int step = 0; step < 3000; ++step) {
        const std::string what = ApplyRandomOperation(rng, graph, model);
        ASSERT_TRUE(MatchesModel(graph, model))
            << "after step " << step << ": " << what;
    }
}

// A copy holds the same structure and none of the original's vertices: it
// still matches the model after the original is emptied.
TEST_P(GraphModelTest, CopyIsIndependentOfTheOriginal) {
    std::mt19937 rng(test_support::TestSeed(GetParam()));
    GraphType graph;
    GraphModel model;
    for (int step = 0; step < 300; ++step) {
        ApplyRandomOperation(rng, graph, model);
    }
    ASSERT_TRUE(MatchesModel(graph, model));

    GraphType copy(graph);
    GraphType assigned;
    assigned = graph;
    EXPECT_TRUE(MatchesModel(copy, model));
    EXPECT_TRUE(MatchesModel(assigned, model));

    graph.ClearAll();
    EXPECT_TRUE(MatchesModel(graph, GraphModel()));
    EXPECT_TRUE(MatchesModel(copy, model));
    EXPECT_TRUE(MatchesModel(assigned, model));

    GraphType moved(std::move(copy));
    EXPECT_TRUE(MatchesModel(moved, model));
}

INSTANTIATE_TEST_SUITE_P(Seeds, GraphModelTest, ::testing::Values(1u, 2u, 3u));

}  // namespace
