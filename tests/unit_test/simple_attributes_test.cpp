/*
 * simple_attributes_test.cpp
 *
 * Created on: Aug 2025
 * Description: Simple unit tests for vertex and edge attributes
 */

#include <gtest/gtest.h>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <typeinfo>

#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"

using namespace xmotion;

namespace {

// Simple test state
struct SimpleTestState {
    int id;
    SimpleTestState(int i) : id(i) {}
    int64_t GetId() const { return id; }
};

class SimpleAttributeTest : public ::testing::Test {
protected:
    using TestGraph = Graph<SimpleTestState, double>;
    TestGraph graph;
};

TEST_F(SimpleAttributeTest, StateBasedVertexProperties) {
    // Demonstrate state-based approach for persistent vertex data
    struct RichState {
        int id;
        std::string color;
        int weight;
        
        RichState(int i, const std::string& c, int w) : id(i), color(c), weight(w) {}
        int64_t GetId() const { return id; }
    };
    
    using RichGraph = Graph<RichState, double>;
    RichGraph rich_graph;
    
    // Add vertex with rich state containing persistent properties
    RichState s1(1, "red", 42);
    auto v_iter = rich_graph.AddVertex(s1);
    
    ASSERT_NE(v_iter, rich_graph.vertex_end());
    EXPECT_EQ(rich_graph.GetVertexCount(), 1);
    
    // Access persistent properties through state
    EXPECT_EQ(v_iter->state.color, "red");
    EXPECT_EQ(v_iter->state.weight, 42);
    EXPECT_EQ(v_iter->state.id, 1);
}

TEST_F(SimpleAttributeTest, StateBasedEdgeProperties) {
    // Demonstrate transition-based approach for persistent edge data
    struct RoadInfo {
        double distance;
        std::string road_type;
        int lanes;
        
        RoadInfo(double d, const std::string& type, int l) 
            : distance(d), road_type(type), lanes(l) {}
            
        // Implicit conversion to double for compatibility
        operator double() const { return distance; }
    };
    
    using RoadGraph = Graph<SimpleTestState, RoadInfo>;
    RoadGraph road_graph;
    
    SimpleTestState s1(1), s2(2);
    road_graph.AddVertex(s1);
    road_graph.AddVertex(s2);
    
    // Add edge with rich transition data
    RoadInfo road_data(10.5, "highway", 4);
    road_graph.AddEdge(s1, s2, road_data);
    
    auto v1 = road_graph.FindVertex(s1);
    auto edge_iter = v1->FindEdge(s2.GetId());
    ASSERT_NE(edge_iter, v1->edge_end());
    
    // Access persistent edge properties through cost/transition
    EXPECT_EQ(edge_iter->cost.distance, 10.5);
    EXPECT_EQ(edge_iter->cost.road_type, "highway");
    EXPECT_EQ(edge_iter->cost.lanes, 4);
}

TEST_F(SimpleAttributeTest, SearchContextFlexibleAttributes) {
    using TestSearchContext = SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>>;
    TestSearchContext context;
    
    // Test flexible attributes in search context
    context.SetVertexAttribute(1, "g_cost", 10.0);
    context.SetVertexAttribute(1, "algorithm", std::string("dijkstra"));
    
    EXPECT_TRUE(context.HasVertexAttribute(1, "g_cost"));
    EXPECT_EQ(context.GetVertexAttribute<double>(1, "g_cost"), 10.0);
    EXPECT_EQ(context.GetVertexAttribute<std::string>(1, "algorithm"), "dijkstra");
    
    // The functions of a search field write what the name reads
    auto& info = context.GetSearchInfo(1);
    info.SetGCost(20.0);
    info.SetParent(2);

    EXPECT_EQ(context.GetVertexAttribute<double>(1, "g_cost"), 20.0);
    EXPECT_EQ(info.GetParent(), 2);
}

// A value is stored by its own type whether it is handed over as a named
// value, a const one or a temporary.
TEST(AttributeMapTest, StoresANamedValueAConstValueAndATemporary) {
    AttributeMap attributes;
    int named = 3;
    const double fixed = 2.5;
    std::string text = "abc";

    attributes.SetAttribute("named", named);
    attributes.SetAttribute("fixed", fixed);
    attributes.SetAttribute("temporary", std::string("xyz"));
    attributes.SetAttribute("text", text);

    EXPECT_EQ(attributes.GetAttribute<int>("named"), 3);
    EXPECT_DOUBLE_EQ(attributes.GetAttribute<double>("fixed"), 2.5);
    EXPECT_EQ(attributes.GetAttribute<std::string>("temporary"), "xyz");
    EXPECT_EQ(attributes.GetAttribute<std::string>("text"), "abc");
    EXPECT_EQ(text, "abc") << "a named value was moved from";

    // Another type under the name reads as the default
    EXPECT_DOUBLE_EQ(attributes.GetAttributeOr<double>("named", -1.0), -1.0);
    EXPECT_THROW(attributes.GetAttribute<double>("named"), std::bad_cast);
}

// A function that returns a const value: its result is a const temporary of
// class type. A const prvalue of a scalar type loses its const, so only a
// class type tests this.
const std::string ConstText() { return "made"; }

// A const temporary is stored under its type without the const, so that it
// reads back under the type a caller names.
TEST(AttributeMapTest, AConstTemporaryReadsBackUnderItsPlainType) {
    AttributeMap attributes;
    const std::string fixed = "abc";
    attributes.SetAttribute("moved", std::move(fixed));
    attributes.SetAttribute("made", ConstText());

    EXPECT_EQ(attributes.GetAttribute<std::string>("moved"), "abc");
    EXPECT_EQ(attributes.GetAttributeOr<std::string>("moved", "none"), "abc");
    EXPECT_EQ(attributes.GetAttribute<std::string>("made"), "made");
    EXPECT_EQ(fixed, "abc") << "a const value cannot be moved from";
}

TEST_F(SimpleAttributeTest, SearchContextClearAndReset) {
    using TestSearchContext = SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>>;
    TestSearchContext context;
    
    // Set some search attributes
    context.SetVertexAttribute(1, "temp_value", 123);
    context.SetVertexAttribute(1, "algorithm_state", std::string("processing"));
    context.SetVertexAttribute(2, "visited", true);
    
    EXPECT_TRUE(context.HasVertexAttribute(1, "temp_value"));
    EXPECT_TRUE(context.HasVertexAttribute(1, "algorithm_state"));
    EXPECT_TRUE(context.HasVertexAttribute(2, "visited"));
    
    // Clear removes all search data completely
    context.Clear();
    EXPECT_FALSE(context.HasVertexAttribute(1, "temp_value"));
    EXPECT_FALSE(context.HasVertexAttribute(1, "algorithm_state"));
    EXPECT_FALSE(context.HasVertexAttribute(2, "visited"));
    EXPECT_EQ(context.Size(), 0);

    // Reset removes the attributes and keeps the entries of the vertices
    context.SetVertexAttribute(1, "temp_value", 123);
    context.SetVertexAttribute(2, "visited", true);
    context.SetContextAttribute("run", 7);
    EXPECT_EQ(context.Size(), 2);
    context.Reset();
    EXPECT_FALSE(context.HasContextAttribute("run"));
    EXPECT_FALSE(context.HasVertexAttribute(1, "temp_value"));
    EXPECT_FALSE(context.HasVertexAttribute(2, "visited"));
    EXPECT_EQ(context.GetVertexAttributeOr<int>(1, "temp_value", -1), -1);
    EXPECT_EQ(context.Size(), 2);
}

TEST_F(SimpleAttributeTest, ModernizedSearchVertexInfoUsage) {
    using TestSearchContext = SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>>;
    TestSearchContext context;
    
    // Test modern usage with convenience methods
    auto& info = context.GetSearchInfo(1);
    
    // Set values using modern convenience methods
    info.SetGCost(10.5);
    info.SetHCost(5.2);
    info.SetFCost(15.7);
    info.SetChecked(true);
    info.SetInOpenList(false);
    info.SetParent(42);
    
    // Read values using modern convenience methods
    EXPECT_EQ(info.GetGCost(), 10.5);
    EXPECT_EQ(info.GetHCost(), 5.2);
    EXPECT_EQ(info.GetFCost(), 15.7);
    EXPECT_TRUE(info.GetChecked());
    EXPECT_FALSE(info.GetInOpenList());
    EXPECT_EQ(info.GetParent(), 42);
    
    // Test custom attributes beyond the standard search fields
    info.SetAttribute("custom_algorithm_data", std::string("dijkstra"));
    info.SetAttribute("iteration_count", 15);
    info.SetAttribute("branch_factor", 3.14);
    
    EXPECT_EQ(info.GetAttribute<std::string>("custom_algorithm_data"), "dijkstra");
    EXPECT_EQ(info.GetAttribute<int>("iteration_count"), 15);
    EXPECT_DOUBLE_EQ(info.GetAttribute<double>("branch_factor"), 3.14);
    
    // Test that Reset() clears everything
    info.Reset();
    EXPECT_EQ(info.GetGCost(), std::numeric_limits<double>::max());
    EXPECT_FALSE(info.GetChecked());
    EXPECT_EQ(info.GetParent(), -1);
    EXPECT_FALSE(info.HasAttribute("custom_algorithm_data"));
    EXPECT_FALSE(info.HasAttribute("iteration_count"));
}

// ---------------------------------------------------------------------
// A string literal as an attribute value
// ---------------------------------------------------------------------

TEST(AttributeMapTest, IsEmptyUntilItHoldsAnAttribute) {
    AttributeMap attributes;
    EXPECT_TRUE(attributes.IsEmpty());
    attributes.SetAttribute("count", 1);
    EXPECT_FALSE(attributes.IsEmpty());
    attributes.RemoveAttribute("count");
    EXPECT_TRUE(attributes.IsEmpty());
}

// A counter is a context attribute of type int64_t
TEST(ContextCounterTest, StartsAtOneAndCountsFromAValueTheCallerSet) {
    SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>> context;
    EXPECT_EQ(context.IncrementContextCounter("visits"), 1);
    EXPECT_EQ(context.IncrementContextCounter("visits"), 2);
    EXPECT_EQ(context.GetContextAttribute<int64_t>("visits"), 2);

    context.SetContextAttribute("from", int64_t{41});
    EXPECT_EQ(context.IncrementContextCounter("from"), 42);
}

// A value of another type under the name is not a counter. It is not read
// as absent and overwritten: the call throws as GetContextAttribute() does.
TEST(ContextCounterTest, AValueOfAnotherTypeIsRefusedAndKept) {
    SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>> context;
    context.SetContextAttribute("count", 5);  // an int
    EXPECT_THROW(context.IncrementContextCounter("count"), std::bad_cast);
    EXPECT_EQ(context.GetContextAttribute<int>("count"), 5);

    context.SetContextAttribute("ratio", 2.5);
    EXPECT_THROW(context.IncrementContextCounter("ratio"), std::bad_cast);
    EXPECT_EQ(context.GetContextAttribute<double>("ratio"), 2.5);
}

// At the boundary: one below the largest value counts, the largest does not
TEST(ContextCounterTest, ACounterAtTheLargestValueIsRefusedAndKept) {
    SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>> context;
    const int64_t largest = std::numeric_limits<int64_t>::max();
    context.SetContextAttribute("count", largest - 1);
    EXPECT_EQ(context.IncrementContextCounter("count"), largest);
    EXPECT_THROW(context.IncrementContextCounter("count"), std::overflow_error);
    EXPECT_EQ(context.GetContextAttribute<int64_t>("count"), largest);
}

TEST(AttributeMapTest, AStringLiteralIsStoredAsAString) {
    AttributeMap attributes;
    attributes.SetAttribute("planner", "dijkstra");

    EXPECT_TRUE(attributes.HasAttribute("planner"));
    EXPECT_EQ(attributes.GetAttribute<std::string>("planner"), "dijkstra");
    EXPECT_EQ(attributes.GetAttribute<std::string>("planner").size(), 8u);
    EXPECT_THROW(attributes.GetAttribute<const char*>("planner"), std::bad_cast);

    attributes.SetAttribute("empty", "");
    EXPECT_EQ(attributes.GetAttribute<std::string>("empty"), "");
}

// The string ends at the first '\0' of the array, and never past the array
TEST(AttributeMapTest, AnArrayOfCharactersIsStoredUpToItsFirstNul) {
    AttributeMap attributes;

    char buffer[16] = "ab";
    attributes.SetAttribute("buffer", buffer);
    EXPECT_EQ(attributes.GetAttribute<std::string>("buffer"), "ab");

    // The map holds its own characters, not a pointer to the buffer
    buffer[0] = 'z';
    EXPECT_EQ(attributes.GetAttribute<std::string>("buffer"), "ab");

    attributes.SetAttribute("cut", "ab\0cd");
    EXPECT_EQ(attributes.GetAttribute<std::string>("cut"), "ab");

    // An array without a '\0', with other characters after it in memory
    struct {
        char full[2];
        char after[3];
    } pair = {{'x', 'y'}, "zz"};
    attributes.SetAttribute("full", pair.full);
    EXPECT_EQ(attributes.GetAttribute<std::string>("full"), "xy");
}

// A pointer is not an array: it is stored as the pointer it is
TEST(AttributeMapTest, APointerToCharactersIsStoredAsAPointer) {
    AttributeMap attributes;
    const char* pointer = "text";
    attributes.SetAttribute("pointer", pointer);

    EXPECT_EQ(attributes.GetAttribute<const char*>("pointer"), pointer);
    EXPECT_THROW(attributes.GetAttribute<std::string>("pointer"), std::bad_cast);
}

TEST(AttributeMapTest, ASearchContextTakesAStringLiteral) {
    SearchContext<SimpleTestState, double, DefaultIndexer<SimpleTestState>>
        context;

    context.SetVertexAttribute(1, "state", "open");
    EXPECT_EQ(context.GetVertexAttribute<std::string>(1, "state"), "open");

    context.SetContextAttribute("planner", "astar");
    EXPECT_EQ(context.GetContextAttribute<std::string>("planner"), "astar");

    auto& info = context.GetSearchInfo(2);
    info.SetAttribute("note", "blocked");
    EXPECT_EQ(info.GetAttribute<std::string>("note"), "blocked");

    // Under the name of a search field, as any value of another type
    info.SetAttribute("g_cost", "far");
    EXPECT_EQ(info.GetAttribute<std::string>("g_cost"), "far");
    EXPECT_THROW(info.GetAttribute<double>("g_cost"), std::bad_cast);
}

TEST(AttributeValueTest, ATemporaryIsMovedAndANamedValueIsCopied) {
    struct Counted {
        int* copies;
        explicit Counted(int* count) : copies(count) {}
        Counted(const Counted& other) : copies(other.copies) { ++*copies; }
        Counted(Counted&& other) noexcept : copies(other.copies) {}
        Counted& operator=(const Counted&) = delete;
    };
    int copies = 0;
    AttributeMap attributes;
    attributes.SetAttribute("temporary", Counted(&copies));
    EXPECT_EQ(copies, 0);
    const Counted named(&copies);
    attributes.SetAttribute("named", named);
    EXPECT_GE(copies, 1);
}

TEST(AttributeMapTest, AValueOfAnotherTypeReplacesTheOldValue) {
    AttributeMap attributes;
    attributes.SetAttribute("speed", 3);
    attributes.SetAttribute("speed", 2.5);
    EXPECT_EQ(attributes.GetAttribute<double>("speed"), 2.5);
    EXPECT_THROW(attributes.GetAttribute<int>("speed"), std::bad_cast);
    EXPECT_EQ(attributes.AttributeCount(), 1u);
}

TEST(AttributeMapTest, AnAssignedMapKeepsNoneOfItsOwnNames) {
    AttributeMap source;
    source.SetAttribute("speed", 3);
    AttributeMap copied_to;
    copied_to.SetAttribute("height", 1);
    copied_to = source;
    EXPECT_EQ(copied_to.AttributeCount(), 1u);
    EXPECT_FALSE(copied_to.HasAttribute("height"));
    AttributeMap moved_to;
    moved_to.SetAttribute("height", 1);
    moved_to = std::move(source);
    EXPECT_EQ(moved_to.AttributeCount(), 1u);
    EXPECT_FALSE(moved_to.HasAttribute("height"));
}

TEST(AttributeMapTest, AnEmptyMapAssignedLeavesNoName) {
    AttributeMap attributes;
    attributes.SetAttribute("height", 1);
    AttributeMap moved_to(attributes);
    const AttributeMap empty;
    attributes = empty;
    EXPECT_EQ(attributes.AttributeCount(), 0u);
    moved_to = AttributeMap();
    EXPECT_EQ(moved_to.AttributeCount(), 0u);

    SearchContext<SimpleTestState> context;
    context.SetContextAttribute("height", 1);
    context = SearchContext<SimpleTestState>();
    EXPECT_FALSE(context.HasContextAttribute("height"));
}

// A move takes the values along: a reference points into the target
TEST(AttributeMapTest, AReferenceFollowsAValueThatIsMoved) {
    AttributeMap source;
    source.SetAttribute("height", 7);
    const int& value = source.GetAttribute<int>("height");
    const AttributeMap target(std::move(source));
    EXPECT_EQ(&value, &target.GetAttribute<int>("height"));

    SearchContext<SimpleTestState> from;
    from.SetContextAttribute("height", 7);
    from.SetVertexAttribute(3, "height", 7);
    const int& of_context = from.GetContextAttribute<int>("height");
    const int& of_vertex = from.GetVertexAttribute<int>(3, "height");
    const SearchContext<SimpleTestState> to(std::move(from));
    EXPECT_EQ(&of_context, &to.GetContextAttribute<int>("height"));
    EXPECT_EQ(&of_vertex, &to.GetVertexAttribute<int>(3, "height"));
}

TEST(AttributeMapTest, AMapCopiedToItselfKeepsItsAttributes) {
    AttributeMap attributes;
    attributes.SetAttribute("speed", 3);
    const AttributeMap& same = attributes;
    attributes = same;
    EXPECT_EQ(attributes.AttributeCount(), 1u);
    EXPECT_EQ(attributes.GetAttribute<int>("speed"), 3);
}

TEST(AttributeMapTest, AnAttributeCanBeSetFromItsOwnValue) {
  const std::string text(60, 'x');
  AttributeMap attributes;
  attributes.SetAttribute("t", text);
  attributes.SetAttribute("t", attributes.GetAttribute<std::string>("t"));
  EXPECT_EQ(attributes.GetAttribute<std::string>("t"), text);
}

// A name is compared as a whole std::string: by case, and past a character
// of value zero
TEST(AttributeMapTest, ANameIsComparedAsAWhole) {
    AttributeMap attributes;
    attributes.SetAttribute("speed", 3);
    EXPECT_FALSE(attributes.HasAttribute("Speed"));
    EXPECT_FALSE(attributes.HasAttribute("spee"));
    const std::string first("a\0b", 3);
    const std::string second("a\0c", 3);
    attributes.SetAttribute(first, 1);
    attributes.SetAttribute(second, 2);
    EXPECT_EQ(attributes.AttributeCount(), 3u);
    EXPECT_EQ(attributes.GetAttribute<int>(first), 1);
    EXPECT_EQ(attributes.GetAttribute<int>(second), 2);
    EXPECT_FALSE(attributes.HasAttribute("a"));
}

// Whatever else the map holds, and whatever type is asked for
TEST(AttributeMapTest, AnAbsentNameAmongOthersIsOutOfRange) {
    AttributeMap attributes;
    attributes.SetAttribute("speed", 3);
    EXPECT_THROW(attributes.GetAttribute<int>("height"), std::out_of_range);
    EXPECT_THROW(attributes.GetAttribute<std::string>("height"),
                 std::out_of_range);
    EXPECT_THROW(attributes.GetAttribute<std::string>("speed"), std::bad_cast);
}

}  // namespace
