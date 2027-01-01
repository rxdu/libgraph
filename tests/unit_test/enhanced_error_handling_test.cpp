/*
 * enhanced_error_handling_test.cpp
 *
 * Test enhanced error handling with custom exception types
 */

#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/exceptions.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/tree.hpp"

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
        // The vertex of the same id in another graph is another vertex
        GraphType other = make();
        g.GetVertex(1)->edges_to.front().src = other.GetVertex(1);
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
        // A vertex that lists itself as a source and has no edge to itself,
        // also when it has an edge to another vertex
        GraphType g = make();
        g.GetVertex(1)->vertices_from.push_back(g.GetVertex(1));
        EXPECT_EQ(damage(g), "Reverse reference without an edge");
    }
    {
        // Two edges from a vertex to itself
        GraphType g = make();
        g.AddEdge(Node{3}, Node{3}, 1.0);
        EXPECT_EQ(damage(g), "");
        auto* vertex = g.GetVertex(3);
        vertex->edges_to.emplace_back(vertex, vertex, 2.0);
        EXPECT_EQ(damage(g), "Parallel edges");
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

// Two vertices stored under each other's id, which share their lower 32 bits
struct GraphWithTwoVerticesSwapped : Graph<PlainNode, double> {
    GraphWithTwoVerticesSwapped() {
        const int64_t far_id = 1 + (int64_t{1} << 32);
        this->AddVertex(PlainNode{1});
        this->AddVertex(PlainNode{far_id});
        std::swap(this->vertex_map_.at(1), this->vertex_map_.at(far_id));
    }
};

TEST(ValidateStructureTest, ComparesTheWholeId) {
    EXPECT_THROW(GraphWithTwoVerticesSwapped().ValidateStructure(),
                 DataCorruptionError);
}

// The count of a doubled entry may be 2, 3 or more
TEST(ValidateStructureTest, ReportsAnEntryThatIsThereSeveralTimes) {
    for (int extra = 1; extra <= 3; ++extra) {
        Graph<PlainNode> edges;
        edges.AddEdge(PlainNode{1}, PlainNode{2}, 1.0);
        Graph<PlainNode> sources(edges);
        auto* from = edges.GetVertex(1);
        for (int i = 0; i < extra; ++i) {
            from->edges_to.emplace_back(from, edges.GetVertex(2), 1.0);
            sources.GetVertex(2)->vertices_from.push_back(sources.GetVertex(1));
        }
        EXPECT_THROW(edges.ValidateStructure(), DataCorruptionError) << extra;
        EXPECT_THROW(sources.ValidateStructure(), DataCorruptionError) << extra;
    }
}

TEST(ValidateEdgeWeightTest, ALongDoubleNaNIsNamed) {
    const Graph<PlainNode, long double> graph;
    try {
        graph.ValidateEdgeWeight(std::numeric_limits<long double>::quiet_NaN());
        FAIL() << "NaN was accepted";
    } catch (const InvalidArgumentError& e) {
        EXPECT_NE(std::string(e.what()).find("cannot be NaN"), std::string::npos)
            << e.what();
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

// What an error says. A person who looks for a fault in the field has the
// text and no more, so the ids in it have to be the right ones, each in its
// place. The ids of these tests differ from each other for that reason.
template <typename Error, typename Function>
Error Caught(Function function) {
    try {
        function();
    } catch (const Error& error) {
        return error;
    }
    throw std::logic_error("the call did not throw the error expected");
}

template <typename Error>
void ExpectSays(const Error& error, const std::string& part) {
    EXPECT_NE(std::string(error.what()).find(part), std::string::npos)
        << error.what();
}

struct Spot {
    int64_t id;
};

TEST(ErrorTextTest, ARefusedEdgeOfATreeNamesItsVerticesAndTheConstraint) {
    Tree<Spot, double> tree;
    tree.AddEdge(Spot{1}, Spot{2}, 1.0);
    tree.AddEdge(Spot{1}, Spot{3}, 1.0);
    tree.AddEdge(Spot{2}, Spot{4}, 1.0);

    const auto self = Caught<StructureViolationError>(
        [&] { tree.AddEdge(Spot{4}, Spot{4}, 1.0); });
    EXPECT_EQ(self.GetConstraint(), "no-cycle");
    ExpectSays(self, "from vertex 4 to itself");

    const auto cycle = Caught<StructureViolationError>(
        [&] { tree.AddEdge(Spot{4}, Spot{1}, 1.0); });
    EXPECT_EQ(cycle.GetConstraint(), "no-cycle");
    ExpectSays(cycle, "from vertex 4 to vertex 1 ");

    const auto second = Caught<StructureViolationError>(
        [&] { tree.AddEdge(Spot{3}, Spot{4}, 1.0); });
    EXPECT_EQ(second.GetConstraint(), "single-parent");
    ExpectSays(second, "Vertex 4 already has parent 2; an edge from 3 ");
}

TEST(ErrorTextTest, GetParentVertexNamesTheVertexAndCountsItsParents) {
    Tree<Spot, double> tree;
    tree.AddEdge(Spot{1}, Spot{2}, 1.0);
    tree.AddEdge(Spot{1}, Spot{3}, 1.0);
    const auto absent =
        Caught<ElementNotFoundError>([&] { tree.GetParentVertex(9); });
    EXPECT_EQ(absent.GetElementId(), 9);
    EXPECT_EQ(absent.GetElementType(), "Vertex");

    // Only a change in the lists of a vertex gives it a second parent
    tree.GetVertex(3)->vertices_from.push_back(tree.GetVertex(2));
    const auto parents = Caught<StructureViolationError>(
        [&] { tree.GetParentVertex(3); });
    EXPECT_EQ(parents.GetConstraint(), "single-parent");
    ExpectSays(parents, "state_id 3 has 2 parents");

    // The root has no parent, whatever its lists were given
    tree.GetVertex(1)->vertices_from.push_back(tree.GetVertex(2));
    EXPECT_EQ(tree.GetParentVertex(1), tree.vertex_end());
}

TEST(ErrorTextTest, AnAbsentElementIsNamed) {
    Graph<Spot> graph;
    graph.AddVertex(Spot{1});
    graph.AddVertex(Spot{2});
    const auto no_edge = Caught<ElementNotFoundError>(
        [&] { graph.GetEdgeWeight(Spot{1}, Spot{2}); });
    ExpectSays(no_edge, "from vertex 1 to vertex 2");
    EXPECT_EQ(no_edge.GetElementType(), "Edge");

    const Graph<Spot>& read = graph;
    EXPECT_EQ(Caught<ElementNotFoundError>([&] { read.GetVertexSafe(9); })
                  .GetElementId(),
              9);

    ExpectSays(ElementNotFoundError("Edge", "a reason"), "a reason");
    ExpectSays(DataCorruptionError("a type", "a detail"), "a detail");
    ExpectSays(DataCorruptionError("a type", "a detail"), "a type");
    ExpectSays(DataCorruptionError("a type"), "a type");
    ExpectSays(InvalidArgumentError("a reason"), "Invalid Argument - a reason");
    ExpectSays(InvalidArgumentError(std::string("a reason")),
               "Invalid Argument - a reason");

    AttributeMap attributes;
    ExpectSays(Caught<std::out_of_range>(
                   [&] { attributes.GetAttribute<int>("speed"); }),
               "'speed'");

    SearchContext<Spot> context;
    context.SetContextAttribute("rounds",
                                (std::numeric_limits<int64_t>::max)());
    ExpectSays(Caught<std::overflow_error>(
                   [&] { context.IncrementContextCounter("rounds"); }),
               "'rounds'");
}

TEST(ErrorTextTest, AWeightOfMinusInfinityIsNamedInfinite) {
    const Graph<Spot> graph;
    ExpectSays(Caught<InvalidArgumentError>([&] {
                   graph.ValidateEdgeWeight(
                       -std::numeric_limits<double>::infinity());
               }),
               "infinite");
}

TEST(EdgeToItselfTest, ItIsCheckedAsAnyOtherEdge) {
    Graph<Spot> graph;
    graph.AddEdge(Spot{1}, Spot{1}, -2.0);
    EXPECT_NO_THROW(graph.ValidateStructure());
    EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);

    // The edge stays, and its vertex no longer lists itself as a source
    graph.GetVertex(1)->vertices_from.clear();
    EXPECT_THROW(graph.ValidateStructure(), DataCorruptionError);
}

TEST(ErrorTextTest, ValidateStructureNamesTheVerticesOfTheFault) {
    // 1 -> 2
    const auto fault = [](void (*damage)(Graph<Spot>&)) {
        Graph<Spot> graph;
        graph.AddEdge(Spot{1}, Spot{2}, 1.0);
        damage(graph);
        return Caught<DataCorruptionError>([&] { graph.ValidateStructure(); });
    };

    ExpectSays(Caught<DataCorruptionError>(
                   [] { GraphWithAMisplacedVertex().ValidateStructure(); }),
               "claims ID 1 but stored under ID 2");
    ExpectSays(fault([](Graph<Spot>& graph) {
                   graph.GetVertex(2)->vertices_from.clear();
                   graph.GetVertex(1)->edges_to.front().dst = nullptr;
               }),
               "edge from vertex 1 points");
    ExpectSays(fault([](Graph<Spot>& graph) {
                   auto& edges = graph.GetVertex(1)->edges_to;
                   edges.push_back(edges.front());
               }),
               "Edge from vertex 1 to vertex 2 is one of 2");
    ExpectSays(fault([](Graph<Spot>& graph) {
                   graph.GetVertex(2)->vertices_from.clear();
               }),
               "Edge from vertex 1 to vertex 2: the destination lists the "
               "source 0 times");
    ExpectSays(fault([](Graph<Spot>& graph) {
                   graph.GetVertex(1)->edges_to.clear();
               }),
               "Vertex 2 lists a source");
}

TEST(ErrorTextTest, APathThatCannotBeRebuiltNamesItsVertices) {
    Graph<Spot, int> graph;
    graph.AddEdge(Spot{1}, Spot{2}, (std::numeric_limits<int>::max)());
    graph.AddEdge(Spot{2}, Spot{3}, 1);
    graph.AddEdge(Spot{3}, Spot{4}, 1);

    SearchContext<Spot, int> context;
    context.SetStartVertexId(1);
    context.SetParent(2, 1);
    context.SetParent(3, 2);
    context.SetParent(4, 3);
    int cost = 0;
    const auto rebuild = [&] { context.ReconstructPath(&graph, 4, cost); };
    ExpectSays(Caught<InvalidArgumentError>(rebuild), "path to vertex 4 ");
    ExpectSays(Caught<InvalidArgumentError>(rebuild), "the edge to vertex 3");

    graph.RemoveEdge(Spot{1}, Spot{2});
    const auto no_edge = Caught<DataCorruptionError>(rebuild);
    EXPECT_EQ(no_edge.GetCorruptionType(), "path without an edge");
    ExpectSays(no_edge, "joins vertex 1 to vertex 2 ");

    // 2 and 3 name each other. The walk from 4 goes round between them, so
    // 4 is not where it ends.
    context.SetParent(2, 3);
    const auto cycle = Caught<DataCorruptionError>(rebuild);
    EXPECT_EQ(cycle.GetCorruptionType(), "parent cycle");
    ExpectSays(cycle, "from vertex 4 ");
}

TEST(ErrorTextTest, ASearchAndAContextSayWhatIsMissing) {
    const Graph<Spot>* none = nullptr;
    ExpectSays(Caught<InvalidArgumentError>(
                   [&] { Dijkstra::Search(none, Spot{1}, Spot{2}); }),
               "Graph pointer cannot be null");

    Graph<Spot> graph;
    graph.AddEdge(Spot{1}, Spot{2}, 1.0);
    ExpectSays(Caught<InvalidArgumentError>([&] {
                   Dijkstra::Search(graph, Spot{1}, Spot{2},
                                    std::greater<double>());
               }),
               "the comparator of costs orders CostTraits<Cost>::infinity() "
               "before the cost of an empty path");

    SearchContext<Spot> context;
    const SearchContext<Spot>& read = context;
    EXPECT_EQ(Caught<ElementNotFoundError>([&] { read.GetSearchInfo(9); })
                  .GetElementId(),
              9);
    ExpectSays(Caught<std::out_of_range>(
                   [&] { read.GetContextAttribute<int>("speed"); }),
               "No context attributes set");
    context.GetSearchInfo(1);
    ExpectSays(Caught<std::out_of_range>(
                   [&] { read.GetVertexAttribute<int>(1, "speed"); }),
               "No attributes set on this vertex");
}

TEST(ErrorTextTest, AnElementNotFoundWithAMessageNamesItsType) {
    const ElementNotFoundError error("Vertex", std::string("no such id"));
    EXPECT_NE(std::string(error.what()).find("Vertex not found: no such id"),
              std::string::npos);
    EXPECT_EQ(error.GetElementType(), "Vertex");
}

}  // namespace
