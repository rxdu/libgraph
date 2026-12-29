/*
 * enhanced_error_handling_test.cpp
 *
 * Test enhanced error handling with custom exception types
 */

#include <iostream>
#include <stdexcept>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/exceptions.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct ErrorTestState {
    int64_t id;
    ErrorTestState(int64_t id_) : id(id_) {}
    int64_t GetId() const { return id; }
};

class EnhancedErrorHandlingTest : public ::testing::Test {
protected:
    Graph<ErrorTestState, double> graph;
    
    void SetUp() override {
        // Create a simple test graph
        graph.AddVertex(ErrorTestState(1));
        graph.AddVertex(ErrorTestState(2));
        graph.AddEdge(ErrorTestState(1), ErrorTestState(2), 1.0);
    }
};

TEST_F(EnhancedErrorHandlingTest, GetVertexSafeReturnsTheVertexOfTheId) {
    EXPECT_EQ(graph.GetVertexSafe(1).vertex_id, 1);
    EXPECT_EQ(graph.GetVertexSafe(2).vertex_id, 2);
    EXPECT_EQ(&graph.GetVertexSafe(2), graph.GetVertex(2));

    const auto& const_graph = graph;
    EXPECT_EQ(const_graph.GetVertexSafe(1).vertex_id, 1);
    EXPECT_EQ(const_graph.GetVertexSafe(2).vertex_id, 2);
    EXPECT_EQ(&const_graph.GetVertexSafe(1), const_graph.GetVertex(1));
}

TEST_F(EnhancedErrorHandlingTest, ElementNotFoundError) {
    // Test GetVertexSafe with non-existent vertex
    EXPECT_THROW({
        graph.GetVertexSafe(999);
    }, ElementNotFoundError);
    
    try {
        graph.GetVertexSafe(999);
        FAIL() << "Expected ElementNotFoundError";
    } catch (const ElementNotFoundError& e) {
        EXPECT_EQ(e.GetElementId(), 999);
        EXPECT_EQ(e.GetElementType(), "Vertex");
        EXPECT_NE(std::string(e.what()).find("Vertex with ID 999 not found"), std::string::npos);
    }
}

TEST_F(EnhancedErrorHandlingTest, InvalidArgumentError) {
    // Test that InvalidArgumentError can be thrown and caught
    EXPECT_THROW({
        throw InvalidArgumentError("Test invalid argument");
    }, InvalidArgumentError);
    
    try {
        throw InvalidArgumentError("Test invalid argument");
        FAIL() << "Expected InvalidArgumentError";
    } catch (const InvalidArgumentError& e) {
        EXPECT_NE(std::string(e.what()).find("Invalid Argument - Test invalid argument"), std::string::npos);
    }
}

TEST_F(EnhancedErrorHandlingTest, ValidateEdgeWeightNaN) {
    // Test edge weight validation with NaN
    EXPECT_THROW({
        graph.ValidateEdgeWeight(std::numeric_limits<double>::quiet_NaN());
    }, InvalidArgumentError);
    
    try {
        graph.ValidateEdgeWeight(std::numeric_limits<double>::quiet_NaN());
        FAIL() << "Expected InvalidArgumentError for NaN";
    } catch (const InvalidArgumentError& e) {
        EXPECT_NE(std::string(e.what()).find("Edge weight cannot be NaN"), std::string::npos);
    }
}

TEST_F(EnhancedErrorHandlingTest, ValidateEdgeWeightInfinity) {
    // Test edge weight validation with infinity
    EXPECT_THROW({
        graph.ValidateEdgeWeight(std::numeric_limits<double>::infinity());
    }, InvalidArgumentError);
    
    try {
        graph.ValidateEdgeWeight(std::numeric_limits<double>::infinity());
        FAIL() << "Expected InvalidArgumentError for infinity";
    } catch (const InvalidArgumentError& e) {
        EXPECT_NE(std::string(e.what()).find("Edge weight cannot be infinite"), std::string::npos);
    }
}

TEST_F(EnhancedErrorHandlingTest, ValidateStructureSuccess) {
    // Test successful structure validation
    EXPECT_NO_THROW({
        graph.ValidateStructure();
    });
}

// Each kind of damage is made in the public members of a vertex, which
// nothing checks, on a graph of its own.
TEST(ValidateStructureTest, ReportsEachKindOfDamage) {
    struct Node { int64_t id; };
    using GraphType = Graph<Node, double>;
    const auto make = []() {
        GraphType g;
        g.AddEdge(Node{1}, Node{2}, 1.0);
        g.AddVertex(Node{3});
        return g;
    };
    // What the function names, or an empty string where it names nothing
    const auto damage = [](const GraphType& g) -> std::string {
        try {
            g.ValidateStructure();
        } catch (const DataCorruptionError& e) {
            return e.GetCorruptionType();
        }
        return "";
    };
    EXPECT_EQ(damage(make()), "");
    {
        // An edge whose destination does not list its source
        GraphType g = make();
        g.GetVertex(2)->vertices_from.clear();
        EXPECT_EQ(damage(g), "Missing reverse reference");
    }
    {
        // A vertex that lists a source which has no edge to it
        GraphType g = make();
        g.GetVertex(3)->vertices_from.push_back(g.GetVertex(1));
        EXPECT_EQ(damage(g), "Reverse reference without an edge");
    }
    {
        // A source listed twice for one edge
        GraphType g = make();
        g.GetVertex(2)->vertices_from.push_back(g.GetVertex(1));
        EXPECT_EQ(damage(g), "Missing reverse reference");
    }
    {
        // Two edges from one vertex to another. The destination lists the
        // source once, so only the count of the edges can show it.
        GraphType g = make();
        auto* first = g.GetVertex(1);
        first->edges_to.emplace_back(first, g.GetVertex(2), 5.0);
        EXPECT_EQ(damage(g), "Parallel edges");
    }
    {
        // An edge that names another vertex as its source
        GraphType g = make();
        g.GetVertex(1)->edges_to.front().src = g.GetVertex(3);
        EXPECT_EQ(damage(g), "Wrong edge source");
        g.GetVertex(1)->edges_to.front().src = nullptr;
        EXPECT_EQ(damage(g), "Wrong edge source");
    }
    {
        // An edge to a vertex of another graph, whose id this graph does
        // not hold. The vertex lists the source, so only the look-up of
        // the destination can show it.
        GraphType g = make();
        GraphType other;
        other.AddVertex(Node{5});
        auto* source = g.GetVertex(3);
        auto* foreign = other.GetVertex(5);
        source->edges_to.emplace_back(source, foreign, 1.0);
        foreign->vertices_from.push_back(source);
        EXPECT_EQ(damage(g), "Dangling edge");
        foreign->vertices_from.clear();  // the other graph is whole again
    }
    {
        // The same with an id this graph holds: the vertex of that id here
        // is another object
        GraphType g = make();
        GraphType other;
        other.AddVertex(Node{2});
        auto* source = g.GetVertex(3);
        auto* foreign = other.GetVertex(2);
        source->edges_to.emplace_back(source, foreign, 1.0);
        foreign->vertices_from.push_back(source);
        EXPECT_EQ(damage(g), "Dangling edge");
        foreign->vertices_from.clear();
    }
    {
        // An edge without a destination, beside the edges the graph has, so
        // only the look-up of the destination can show it
        GraphType g = make();
        auto* source = g.GetVertex(1);
        source->edges_to.emplace_back(source, g.GetVertex(2), 1.0);
        source->edges_to.back().dst = nullptr;
        EXPECT_EQ(damage(g), "Dangling edge");
    }
    {
        // A source that is null
        GraphType g = make();
        g.GetVertex(3)->vertices_from.push_back(nullptr);
        EXPECT_EQ(damage(g), "Reverse reference without an edge");
    }
    {
        // An edge to a vertex that is gone, and a source that is gone. The
        // address sanitizer reports a check that reads either.
        GraphType g = make();
        GraphType with_source = make();
        {
            GraphType other;
            other.AddVertex(Node{5});
            auto* source = g.GetVertex(3);
            source->edges_to.emplace_back(source, other.GetVertex(5), 1.0);
            with_source.GetVertex(3)->vertices_from.push_back(
                other.GetVertex(5));
        }
        EXPECT_EQ(damage(g), "Dangling edge");
        EXPECT_EQ(damage(with_source), "Reverse reference without an edge");
    }
}

namespace {
struct PlainNode { int64_t id; };

// Only a class derived from Graph can store a vertex under another id
struct GraphWithAMisplacedVertex : Graph<PlainNode, double> {
    GraphWithAMisplacedVertex() {
        this->AddVertex(PlainNode{1});
        auto vertex = std::move(this->vertex_map_.at(1));
        this->vertex_map_.clear();
        this->vertex_map_[2] = std::move(vertex);
    }
};

// Names of a program's own, which Graph must not hide in a derived class
struct Neighbours { int count; };
inline int TimesListed(int count) { return count; }
struct GraphThatUsesThem : Graph<PlainNode, double> {
    int Count() const {
        const Neighbours neighbours{3};
        return TimesListed(neighbours.count);
    }
};
}  // namespace

TEST(ValidateStructureTest, ReportsAVertexStoredUnderAnotherId) {
    const GraphWithAMisplacedVertex g;
    try {
        g.ValidateStructure();
        FAIL() << "the vertex was accepted";
    } catch (const DataCorruptionError& e) {
        EXPECT_EQ(e.GetCorruptionType(), "Vertex ID mismatch");
    }
}

TEST(ValidateStructureTest, HidesNoNameInADerivedClass) {
    EXPECT_EQ(GraphThatUsesThem().Count(), 3);
}

// The shapes a correct graph can have at one vertex: a self-loop, edges both
// ways, and many edges in and out
TEST(ValidateStructureTest, AcceptsAGraphWithManyEdgesAtOneVertex) {
    struct Node { int64_t id; };
    Graph<Node, double> g;
    g.AddEdge(Node{0}, Node{0}, 1.0);
    for (int64_t i = 1; i <= 300; ++i) {
        g.AddEdge(Node{0}, Node{i}, 1.0);
        g.AddEdge(Node{i}, Node{0}, 1.0);
    }
    EXPECT_NO_THROW(g.ValidateStructure());
    g.RemoveVertex(Node{150});
    EXPECT_NO_THROW(g.ValidateStructure());
    g.GetVertex(0)->vertices_from.pop_front();
    EXPECT_THROW(g.ValidateStructure(), DataCorruptionError);
}

TEST_F(EnhancedErrorHandlingTest, GraphExceptionHierarchy) {
    // Test that custom exceptions derive from GraphException
    try {
        graph.GetVertexSafe(999);
        FAIL() << "Expected exception";
    } catch (const GraphException& e) {
        // Should catch ElementNotFoundError as GraphException
        EXPECT_NE(std::string(e.what()).find("Graph Error:"), std::string::npos);
    }
    
    try {
        graph.ValidateEdgeWeight(std::numeric_limits<double>::quiet_NaN());
        FAIL() << "Expected exception";
    } catch (const GraphException& e) {
        // Should catch InvalidArgumentError as GraphException
        EXPECT_NE(std::string(e.what()).find("Graph Error:"), std::string::npos);
    }
}

TEST_F(EnhancedErrorHandlingTest, ExceptionDetails) {
    // Test that exceptions contain helpful details
    try {
        throw StructureViolationError("tree property", "Adding edge would create cycle");
        FAIL() << "Expected StructureViolationError";
    } catch (const StructureViolationError& e) {
        EXPECT_EQ(e.GetConstraint(), "tree property");
        EXPECT_NE(std::string(e.what()).find("Structure violation (tree property): Adding edge would create cycle"), std::string::npos);
    }
}

}  // namespace
