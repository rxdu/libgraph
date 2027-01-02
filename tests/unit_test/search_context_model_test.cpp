/*
 * search_context_model_test.cpp
 *
 * Model-based test of SearchContext: random writes, Reset and Clear are
 * applied to a SearchContext and to a plain-data model, and every vertex's
 * search data is read back through both of its interfaces after each one.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <utility>

#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
#include "support/test_seed.hpp"

using namespace xmotion;

namespace {

struct ContextNode {
    int64_t id;
};

using ContextType = SearchContext<ContextNode, double, DefaultIndexer<ContextNode>>;
using InfoType = ContextType::SearchVertexInfo;

const double kUnsetCost = CostTraits<double>::infinity();

// What one vertex's search data should read as.
struct InfoModel {
    bool checked = false;
    bool in_openlist = false;
    double g = kUnsetCost;
    double h = kUnsetCost;
    double f = kUnsetCost;
    bool has_parent = false;
    int64_t parent = -1;  // read only while has_parent is true
    bool has_tag = false;
    int tag = 0;
};

struct ContextModel {
    std::map<int64_t, InfoModel> infos;
    std::size_t nodes_expanded = 0;
    bool has_start = false;
    int64_t start = -1;  // read only while has_start is true
    bool has_note = false;
    int note = 0;

    // Reset keeps the entries and returns each to its unset state.
    void Reset() {
        for (auto& entry : infos) entry.second = InfoModel();
        nodes_expanded = 0;
        has_start = false;
        start = -1;
        has_note = false;
    }

    // Clear leaves what a new context holds: no entry, and nothing of the
    // last search.
    void Clear() {
        Reset();
        infos.clear();
    }
};

// Four groups of four, of which the ids at one place share their lower 32
// bits. One id is -1, which is the id of a vertex like any other.
const int kIdCount = 16;
int64_t IdNumber(unsigned number) {
    const int64_t place = number % kIdCount;
    return place % 4 - 1 + (place / 4 - 1) * (int64_t{1} << 32);
}

// Reads one vertex's data through the accessor functions and by the name of
// each field, and compares both with the model.
::testing::AssertionResult InfoMatches(const InfoType& info,
                                       const InfoModel& want, int64_t id) {
    const bool checked_field = info.GetAttributeOr<bool>("is_checked", false);
    const bool in_openlist_field =
        info.GetAttributeOr<bool>("is_in_openlist", false);
    const double g_field = info.GetAttributeOr<double>("g_cost", kUnsetCost);
    const double h_field = info.GetAttributeOr<double>("h_cost", kUnsetCost);
    const double f_field = info.GetAttributeOr<double>("f_cost", kUnsetCost);
    const int64_t parent_field =
        info.GetAttributeOr<int64_t>("parent_id", int64_t{-1});

    if (info.GetChecked() != want.checked || checked_field != want.checked) {
        return ::testing::AssertionFailure() << "vertex " << id << ": is_checked";
    }
    if (info.GetInOpenList() != want.in_openlist ||
        in_openlist_field != want.in_openlist) {
        return ::testing::AssertionFailure() << "vertex " << id << ": is_in_openlist";
    }
    if (info.GetGCost<double>() != want.g || g_field != want.g) {
        return ::testing::AssertionFailure()
               << "vertex " << id << ": g cost " << info.GetGCost<double>()
               << " / " << g_field << ", model has " << want.g;
    }
    if (info.GetHCost<double>() != want.h || h_field != want.h) {
        return ::testing::AssertionFailure() << "vertex " << id << ": h cost";
    }
    if (info.GetFCost<double>() != want.f || f_field != want.f) {
        return ::testing::AssertionFailure() << "vertex " << id << ": f cost";
    }
    const int64_t want_parent = want.has_parent ? want.parent : -1;
    if (info.GetParent() != want_parent || parent_field != want_parent ||
        info.HasParent() != want.has_parent ||
        info.HasAttribute("parent_id") != want.has_parent) {
        return ::testing::AssertionFailure() << "vertex " << id << ": parent";
    }
    if (info.HasAttribute("tag") != want.has_tag ||
        info.GetAttributeOr<int>("tag", -7) != (want.has_tag ? want.tag : -7)) {
        return ::testing::AssertionFailure() << "vertex " << id << ": tag attribute";
    }
    return ::testing::AssertionSuccess();
}

::testing::AssertionResult MatchesModel(const ContextType& context,
                                        const ContextModel& model) {
    if (context.Size() != model.infos.size() ||
        context.Empty() != model.infos.empty()) {
        return ::testing::AssertionFailure()
               << "size " << context.Size() << ", model has " << model.infos.size();
    }
    for (int place = 0; place < kIdCount; ++place) {
        const int64_t id = IdNumber(place);
        auto want = model.infos.find(id);
        if (context.HasSearchInfo(id) != (want != model.infos.end())) {
            return ::testing::AssertionFailure()
                   << "vertex " << id << ": HasSearchInfo is "
                   << context.HasSearchInfo(id);
        }
        if (context.HasParent(id) !=
            (want != model.infos.end() && want->second.has_parent)) {
            return ::testing::AssertionFailure()
                   << "vertex " << id << ": SearchContext::HasParent";
        }
        if (want == model.infos.end()) continue;
        auto result = InfoMatches(context.GetSearchInfo(id), want->second, id);
        if (!result) return result;
        if (context.GetGCost<double>(id) != want->second.g) {
            return ::testing::AssertionFailure()
                   << "vertex " << id << ": SearchContext::GetGCost";
        }
    }
    if (context.GetNodesExpanded() != model.nodes_expanded) {
        return ::testing::AssertionFailure()
               << "nodes expanded " << context.GetNodesExpanded() << ", model has "
               << model.nodes_expanded;
    }
    if (context.GetStartVertexId() != (model.has_start ? model.start : -1) ||
        context.HasStartVertex() != model.has_start) {
        return ::testing::AssertionFailure() << "start vertex id";
    }
    if (context.HasContextAttribute("note") != model.has_note ||
        context.GetContextAttributeOr<int>("note", -7) !=
            (model.has_note ? model.note : -7)) {
        return ::testing::AssertionFailure() << "context attribute";
    }
    return ::testing::AssertionSuccess();
}

// Applies one random operation to both and returns a description of it.
std::string ApplyRandomOperation(std::mt19937& rng, ContextType& context,
                                 ContextModel& model) {
    const int64_t id = IdNumber(rng() % kIdCount);
    const double cost = static_cast<double>(rng() % 1000);
    const int number = static_cast<int>(rng() % 1000);
    const bool flag = rng() % 2 == 0;
    const bool by_name = rng() % 2 == 0;
    const unsigned choice = rng() % 100;
    std::ostringstream what;
    what << (by_name ? "name: " : "function: ");

    if (choice < 12) {
        what << "g cost of " << id << " = " << cost;
        if (by_name) context.GetSearchInfo(id).SetAttribute("g_cost", cost);
        else context.GetSearchInfo(id).SetGCost(cost);
        model.infos[id].g = cost;
    } else if (choice < 22) {
        what << "h cost of " << id << " = " << cost;
        if (by_name) context.GetSearchInfo(id).SetAttribute("h_cost", cost);
        else context.GetSearchInfo(id).SetHCost(cost);
        model.infos[id].h = cost;
    } else if (choice < 32) {
        what << "f cost of " << id << " = " << cost;
        if (by_name) context.GetSearchInfo(id).SetAttribute("f_cost", cost);
        else context.GetSearchInfo(id).SetFCost(cost);
        model.infos[id].f = cost;
    } else if (choice < 41) {
        // One parent in sixteen is the vertex -1
        const int64_t parent = IdNumber(number);
        what << "parent of " << id << " = " << parent;
        if (by_name) context.GetSearchInfo(id).SetAttribute("parent_id", parent);
        else context.GetSearchInfo(id).SetParent(parent);
        model.infos[id].has_parent = true;
        model.infos[id].parent = parent;
    } else if (choice < 44) {
        what << "no parent for " << id;
        if (by_name) context.GetSearchInfo(id).RemoveAttribute("parent_id");
        else context.GetSearchInfo(id).ClearParent();
        model.infos[id].has_parent = false;
    } else if (choice < 56) {
        what << "is_checked of " << id << " = " << flag;
        if (by_name) context.GetSearchInfo(id).SetAttribute("is_checked", flag);
        else context.GetSearchInfo(id).SetChecked(flag);
        model.infos[id].checked = flag;
    } else if (choice < 66) {
        what << "is_in_openlist of " << id << " = " << flag;
        if (by_name) context.GetSearchInfo(id).SetAttribute("is_in_openlist", flag);
        else context.GetSearchInfo(id).SetInOpenList(flag);
        model.infos[id].in_openlist = flag;
    } else if (choice < 74) {
        what << "SetVertexAttribute(" << id << ", tag, " << number << ")";
        context.SetVertexAttribute(id, "tag", number);
        model.infos[id].has_tag = true;
        model.infos[id].tag = number;
    } else if (choice < 80) {
        what << "SearchContext::SetGCost(" << id << ", " << cost << ")";
        context.SetGCost(id, cost);
        model.infos[id].g = cost;
    } else if (choice < 85) {
        what << "IncrementNodesExpanded";
        context.IncrementNodesExpanded();
        ++model.nodes_expanded;
    } else if (choice < 89) {
        what << "SetStartVertexId(" << id << ")";
        context.SetStartVertexId(id);
        model.has_start = true;
        model.start = id;
    } else if (choice < 93) {
        what << "SetContextAttribute(note, " << number << ")";
        context.SetContextAttribute("note", number);
        model.has_note = true;
        model.note = number;
    } else if (choice < 98) {
        what << "Reset";
        context.Reset();
        model.Reset();
    } else {
        what << "Clear";
        context.Clear();
        model.Clear();
    }
    return what.str();
}

class SearchContextModelTest : public ::testing::TestWithParam<unsigned> {};

TEST_P(SearchContextModelTest, RandomOperationsMatchModel) {
    std::mt19937 rng(test_support::TestSeed(GetParam()));
    ContextType context;
    ContextModel model;

    for (int step = 0; step < 1000; ++step) {
        const std::string what = ApplyRandomOperation(rng, context, model);
        ASSERT_TRUE(MatchesModel(context, model))
            << "after step " << step << ": " << what;
    }
}

// SearchContext is move-only. A context made by a move reads its own data: it
// still matches the model after the object it came from is destroyed.
TEST_P(SearchContextModelTest, MovedContextKeepsItsData) {
    std::mt19937 rng(test_support::TestSeed(GetParam()));
    ContextModel model;
    std::unique_ptr<ContextType> original(new ContextType());
    for (int step = 0; step < 200; ++step) {
        ApplyRandomOperation(rng, *original, model);
    }
    ASSERT_TRUE(MatchesModel(*original, model));

    ContextType moved(std::move(*original));
    original.reset();
    EXPECT_TRUE(MatchesModel(moved, model));

    ContextType move_assigned;
    move_assigned = std::move(moved);
    EXPECT_TRUE(MatchesModel(move_assigned, model));
}

INSTANTIATE_TEST_SUITE_P(Seeds, SearchContextModelTest,
                         ::testing::Values(1u, 2u, 3u));

// The field-like members of a moved or copied SearchVertexInfo read the new
// object's data, not the data of the object it was made from.
TEST(SearchVertexInfoTest, MovedAndCopiedInfoReadTheirOwnData) {
    InfoModel want;
    want.checked = true;
    want.g = 4.0;
    want.has_parent = true;
    want.parent = 9;

    std::unique_ptr<InfoType> source(new InfoType());
    source->SetChecked(true);
    source->SetGCost(4.0);
    source->SetParent(9);

    InfoType copied(*source);
    InfoType moved(std::move(*source));
    source.reset();
    EXPECT_TRUE(InfoMatches(copied, want, 0));
    EXPECT_TRUE(InfoMatches(moved, want, 0));

    InfoType copy_assigned;
    copy_assigned = copied;
    InfoType move_assigned;
    {
        InfoType temporary(copied);
        move_assigned = std::move(temporary);
    }
    EXPECT_TRUE(InfoMatches(copy_assigned, want, 0));
    EXPECT_TRUE(InfoMatches(move_assigned, want, 0));

    // A write to the new object changes the new object.
    moved.SetChecked(false);
    move_assigned.SetParent(3);
    EXPECT_FALSE(moved.GetChecked());
    EXPECT_EQ(move_assigned.GetParent(), 3);
    EXPECT_TRUE(copied.GetChecked());
    EXPECT_EQ(copied.GetParent(), 9);
}

// A cleared context is as a new one: a path rebuilt from parents written
// after Clear() does not stop at the start of the search before it.
TEST(SearchContextClearTest, ClearLeavesNothingOfTheLastSearch) {
    Graph<ContextNode, double> graph;
    graph.AddEdge(ContextNode{1}, ContextNode{5}, 1.0);
    graph.AddEdge(ContextNode{5}, ContextNode{9}, 1.0);

    ContextType context;
    context.SetStartVertexId(5);
    context.SetMultiGoalSearch(true);
    context.IncrementNodesExpanded();
    context.SetContextAttribute("note", 3);
    context.GetSearchInfo(5).SetGCost(2.0);

    context.Clear();
    EXPECT_EQ(context.Size(), 0u);
    EXPECT_FALSE(context.HasStartVertex());
    EXPECT_FALSE(context.IsMultiGoalSearch());
    EXPECT_EQ(context.GetNodesExpanded(), 0u);
    EXPECT_FALSE(context.HasContextAttribute("note"));

    context.GetSearchInfo(1).ClearParent();
    context.GetSearchInfo(5).SetParent(1);
    context.GetSearchInfo(9).SetParent(5);
    const auto path = context.ReconstructPath(&graph, 9);
    ASSERT_EQ(path.size(), 3u);
    EXPECT_EQ(path[0].id, 1);
    EXPECT_EQ(path[1].id, 5);
    EXPECT_EQ(path[2].id, 9);
}

}  // namespace
