/*
 * tree_model_test.cpp
 *
 * Model-based test of Tree: a random sequence of operations that keep the
 * structure a tree is applied to a Tree and to a plain-data model, and every
 * query is compared with the model after each operation. At intervals the
 * tree is replaced by a copy or a moved copy of itself and the original is
 * destroyed, so anything a copy still shares with its source is caught.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct TreeNode {
    int64_t id;
};

using TreeType = Tree<TreeNode, double>;

// A rooted tree as a parent map. The root has no entry in `parent`.
struct TreeModel {
    bool empty = true;
    int64_t root = 0;
    std::set<int64_t> vertices;
    std::map<int64_t, int64_t> parent;
    std::map<int64_t, double> cost_from_parent;

    void SetRoot(int64_t id) {
        empty = false;
        root = id;
        vertices.insert(id);
    }

    void AddChild(int64_t parent_id, int64_t child_id, double cost) {
        vertices.insert(child_id);
        parent[child_id] = parent_id;
        cost_from_parent[child_id] = cost;
    }

    // Puts a new vertex above the root.
    void AddAboveRoot(int64_t new_root, double cost) {
        AddChild(new_root, root, cost);
        vertices.insert(new_root);
        root = new_root;
    }

    std::set<int64_t> Children(int64_t id) const {
        std::set<int64_t> children;
        for (const auto& entry : parent) {
            if (entry.second == id) children.insert(entry.first);
        }
        return children;
    }

    int Depth(int64_t id) const {
        int depth = 0;
        for (auto it = parent.find(id); it != parent.end();
             it = parent.find(it->second)) {
            ++depth;
        }
        return depth;
    }

    std::set<int64_t> Subtree(int64_t id) const {
        std::set<int64_t> members{id};
        std::vector<int64_t> pending{id};
        while (!pending.empty()) {
            const int64_t next = pending.back();
            pending.pop_back();
            for (int64_t child : Children(next)) {
                members.insert(child);
                pending.push_back(child);
            }
        }
        return members;
    }

    void RemoveSubtree(int64_t id) {
        if (vertices.count(id) == 0) return;
        for (int64_t member : Subtree(id)) {
            vertices.erase(member);
            parent.erase(member);
            cost_from_parent.erase(member);
        }
        if (vertices.empty()) empty = true;
    }

    int Height() const {
        int height = 0;
        for (int64_t id : vertices) height = std::max(height, Depth(id));
        return height;
    }
};

template <typename Iterators>
std::set<int64_t> IdsOf(const Iterators& iterators) {
    std::set<int64_t> ids;
    for (const auto& it : iterators) ids.insert(it->vertex_id);
    return ids;
}

// Compares every query the Tree offers with the model. Reports the first
// difference.
::testing::AssertionResult MatchesModel(TreeType& tree, const TreeModel& model) {
    if (tree.GetVertexCount() != model.vertices.size()) {
        return ::testing::AssertionFailure()
               << "vertex count " << tree.GetVertexCount() << ", model has "
               << model.vertices.size();
    }
    if (model.empty) {
        if (tree.GetRootVertex() != tree.vertex_end()) {
            return ::testing::AssertionFailure()
                   << "an empty tree reports a root vertex";
        }
        if (tree.GetEdgeCount() != 0u || tree.GetTreeHeight() != 0 ||
            !tree.IsValidTree() || !tree.IsConnected()) {
            return ::testing::AssertionFailure()
                   << "an empty tree reports edges, a height, or an invalid "
                      "structure";
        }
        return ::testing::AssertionSuccess();
    }

    if (tree.GetRootVertex() == tree.vertex_end() ||
        tree.GetRootVertex()->vertex_id != model.root) {
        return ::testing::AssertionFailure() << "root is not " << model.root;
    }
    if (tree.GetEdgeCount() != model.vertices.size() - 1) {
        return ::testing::AssertionFailure()
               << "edge count " << tree.GetEdgeCount() << ", model has "
               << model.vertices.size() - 1;
    }

    std::set<int64_t> leaves_expected;
    for (int64_t id : model.vertices) {
        if (tree.FindVertex(id) == tree.vertex_end()) {
            return ::testing::AssertionFailure() << "vertex " << id << " is missing";
        }

        auto parent = tree.GetParentVertex(id);
        auto parent_expected = model.parent.find(id);
        if (parent_expected == model.parent.end()) {
            if (parent != tree.vertex_end()) {
                return ::testing::AssertionFailure() << "the root has a parent";
            }
        } else {
            if (parent == tree.vertex_end() ||
                parent->vertex_id != parent_expected->second) {
                return ::testing::AssertionFailure()
                       << "parent of " << id << " is not "
                       << parent_expected->second;
            }
            const TreeNode from{parent_expected->second};
            const TreeNode to{id};
            if (!tree.HasEdge(from, to) ||
                tree.GetEdgeWeight(from, to) != model.cost_from_parent.at(id)) {
                return ::testing::AssertionFailure()
                       << "edge " << from.id << " -> " << id
                       << " is missing or has the wrong cost";
            }
        }

        if (tree.GetVertexDepth(id) != model.Depth(id)) {
            return ::testing::AssertionFailure()
                   << "depth of " << id << " is " << tree.GetVertexDepth(id)
                   << ", model has " << model.Depth(id);
        }
        const auto children_expected = model.Children(id);
        if (IdsOf(tree.GetChildren(id)) != children_expected ||
            tree.GetChildren(id).size() != children_expected.size()) {
            return ::testing::AssertionFailure() << "children of " << id << " differ";
        }
        if (tree.GetSubtreeSize(id) != model.Subtree(id).size()) {
            return ::testing::AssertionFailure()
                   << "subtree size of " << id << " is " << tree.GetSubtreeSize(id)
                   << ", model has " << model.Subtree(id).size();
        }
        if (children_expected.empty()) leaves_expected.insert(id);
    }

    if (tree.GetTreeHeight() != model.Height()) {
        return ::testing::AssertionFailure()
               << "height " << tree.GetTreeHeight() << ", model has "
               << model.Height();
    }
    if (IdsOf(tree.GetLeafNodes()) != leaves_expected ||
        tree.GetLeafNodes().size() != leaves_expected.size()) {
        return ::testing::AssertionFailure() << "leaf nodes differ";
    }
    if (!tree.IsValidTree()) {
        return ::testing::AssertionFailure() << "IsValidTree is false";
    }
    if (!tree.IsConnected()) {
        return ::testing::AssertionFailure() << "IsConnected is false";
    }
    return ::testing::AssertionSuccess();
}

const int kIdRange = 40;

int64_t PickMember(std::mt19937& rng, const std::set<int64_t>& ids) {
    auto it = ids.begin();
    std::advance(it, rng() % ids.size());
    return *it;
}

// Applies one random operation that keeps the structure a tree, and returns
// a description of it.
std::string ApplyRandomOperation(std::mt19937& rng, TreeType& tree,
                                 TreeModel& model) {
    const int64_t fresh = rng() % kIdRange;
    const bool fresh_is_new = model.vertices.count(fresh) == 0;
    const double cost = static_cast<double>(1 + rng() % 100);
    const unsigned choice = rng() % 100;
    std::ostringstream what;

    if (model.empty) {
        if (choice < 50) {
            what << "AddRoot(" << fresh << ")";
            auto root = tree.AddRoot(TreeNode{fresh});
            EXPECT_NE(root, tree.vertex_end()) << what.str();
            model.SetRoot(fresh);
        } else {
            const int64_t child = (fresh + 1) % kIdRange;
            what << "AddEdge(" << fresh << ", " << child << ") on an empty tree";
            tree.AddEdge(TreeNode{fresh}, TreeNode{child}, cost);
            model.SetRoot(fresh);
            model.AddChild(fresh, child, cost);
        }
        return what.str();
    }

    if (choice < 5) {
        what << "AddRoot(" << fresh << ") on a tree that has a root";
        auto root = tree.AddRoot(TreeNode{fresh});
        EXPECT_EQ(root, tree.vertex_end()) << what.str();
    } else if (choice < 55) {
        if (!fresh_is_new) return "skipped: id in use";
        const int64_t parent = PickMember(rng, model.vertices);
        what << "AddEdge(" << parent << ", " << fresh << "), a new leaf";
        tree.AddEdge(TreeNode{parent}, TreeNode{fresh}, cost);
        model.AddChild(parent, fresh, cost);
    } else if (choice < 65) {
        if (model.parent.empty()) return "skipped: no edge yet";
        auto it = model.parent.begin();
        std::advance(it, rng() % model.parent.size());
        what << "AddEdge(" << it->second << ", " << it->first
             << "), an edge that exists, new cost " << cost;
        tree.AddEdge(TreeNode{it->second}, TreeNode{it->first}, cost);
        model.cost_from_parent[it->first] = cost;
    } else if (choice < 75) {
        if (!fresh_is_new) return "skipped: id in use";
        what << "AddEdge(" << fresh << ", root " << model.root
             << "), a new root above the old one";
        tree.AddEdge(TreeNode{fresh}, TreeNode{model.root}, cost);
        model.AddAboveRoot(fresh, cost);
    } else if (choice < 95) {
        const int64_t target = PickMember(rng, model.vertices);
        what << "RemoveSubtree(" << target << ")";
        tree.RemoveSubtree(target);
        model.RemoveSubtree(target);
    } else {
        if (!fresh_is_new) return "skipped: id in use";
        what << "RemoveSubtree(" << fresh << "), not in the tree";
        tree.RemoveSubtree(fresh);
    }
    return what.str();
}

class TreeModelTest : public ::testing::TestWithParam<unsigned> {};

TEST_P(TreeModelTest, RandomOperationsMatchModel) {
    std::mt19937 rng(GetParam());
    std::unique_ptr<TreeType> tree(new TreeType());
    TreeModel model;

    for (int step = 0; step < 2000; ++step) {
        std::string what = ApplyRandomOperation(rng, *tree, model);
        ASSERT_TRUE(MatchesModel(*tree, model))
            << "after step " << step << ": " << what;

        // Replace the tree and destroy the one it came from.
        if (step % 40 == 9) {
            what = "copy construction";
            std::unique_ptr<TreeType> copy(new TreeType(*tree));
            tree = std::move(copy);
        } else if (step % 40 == 19) {
            what = "copy assignment";
            std::unique_ptr<TreeType> copy(new TreeType());
            *copy = *tree;
            tree = std::move(copy);
        } else if (step % 40 == 29) {
            what = "move construction";
            std::unique_ptr<TreeType> moved(new TreeType(std::move(*tree)));
            ASSERT_EQ(tree->GetRootVertex(), tree->vertex_end())
                << "the moved-from tree reports a root at step " << step;
            tree = std::move(moved);
        } else if (step % 40 == 39) {
            what = "move assignment";
            std::unique_ptr<TreeType> moved(new TreeType());
            *moved = std::move(*tree);
            ASSERT_EQ(tree->GetRootVertex(), tree->vertex_end())
                << "the moved-from tree reports a root at step " << step;
            tree = std::move(moved);
        } else {
            continue;
        }
        ASSERT_TRUE(MatchesModel(*tree, model))
            << "after step " << step << ": " << what;
    }
}

INSTANTIATE_TEST_SUITE_P(Seeds, TreeModelTest, ::testing::Values(1u, 2u, 3u));

// A two-vertex tree: root 1 with child 2.
void BuildSmallTree(TreeType& tree) {
    tree.AddRoot(TreeNode{1});
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
}

TEST(TreeRootTest, CopyConstructedTreeHasItsOwnRoot) {
    std::unique_ptr<TreeType> source(new TreeType());
    BuildSmallTree(*source);

    TreeType copy(*source);
    ASSERT_NE(copy.GetRootVertex(), copy.vertex_end());
    EXPECT_EQ(&*copy.GetRootVertex(), &*copy.FindVertex(1))
        << "the copy's root is a vertex of another tree";

    source.reset();
    EXPECT_EQ(copy.GetRootVertex()->vertex_id, 1);
    EXPECT_EQ(copy.GetTreeHeight(), 1);
    EXPECT_TRUE(copy.IsValidTree());
}

TEST(TreeRootTest, CopyAssignedTreeHasItsOwnRoot) {
    std::unique_ptr<TreeType> source(new TreeType());
    BuildSmallTree(*source);

    TreeType copy;
    copy = *source;
    ASSERT_NE(copy.GetRootVertex(), copy.vertex_end());
    EXPECT_EQ(&*copy.GetRootVertex(), &*copy.FindVertex(1))
        << "the copy's root is a vertex of another tree";

    source.reset();
    EXPECT_EQ(copy.GetRootVertex()->vertex_id, 1);
    EXPECT_EQ(copy.GetTreeHeight(), 1);
    EXPECT_TRUE(copy.IsValidTree());
}

TEST(TreeRootTest, MovedFromTreeHasNoRoot) {
    TreeType source;
    BuildSmallTree(source);

    TreeType moved(std::move(source));
    ASSERT_NE(moved.GetRootVertex(), moved.vertex_end());
    EXPECT_EQ(moved.GetRootVertex()->vertex_id, 1);
    EXPECT_EQ(source.GetRootVertex(), source.vertex_end());
    EXPECT_EQ(source.GetTreeHeight(), 0);

    TreeType assigned;
    assigned = std::move(moved);
    ASSERT_NE(assigned.GetRootVertex(), assigned.vertex_end());
    EXPECT_EQ(assigned.GetRootVertex()->vertex_id, 1);
    EXPECT_EQ(moved.GetRootVertex(), moved.vertex_end());
    EXPECT_EQ(moved.GetTreeHeight(), 0);
}

// Tree inherits RemoveVertex from Graph. Removing the root through it must
// not leave the tree reporting the vertex that is gone.
TEST(TreeRootTest, RemoveVertexOnTheRootLeavesNoRoot) {
    TreeType tree;
    BuildSmallTree(tree);

    tree.RemoveVertex(1);
    EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_EQ(tree.GetTreeHeight(), 0);
    EXPECT_FALSE(tree.IsConnected());

    // A vertex added later under the removed root's id is not the root.
    tree.AddEdge(TreeNode{2}, TreeNode{1}, 1.0);
    EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());

    TreeType other;
    BuildSmallTree(other);
    EXPECT_TRUE(other.RemoveVertexWithResult(1));
    EXPECT_EQ(other.GetRootVertex(), other.vertex_end());
    EXPECT_EQ(other.GetTreeHeight(), 0);
}

}  // namespace
