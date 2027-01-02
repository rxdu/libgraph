/*
 * tree_model_test.cpp
 *
 * Model-based test of Tree: a random sequence of operations is applied to a
 * Tree and to a plain-data model, and every query is compared with the model
 * after each operation. After each one the test also tries an edge that
 * would give a vertex a second parent or close a cycle, which the Tree must
 * refuse and leave itself unchanged. Some steps move a subtree to another
 * parent by removing its edge and adding a new one. At intervals the tree is
 * replaced by a copy or a moved copy of itself and the original is
 * destroyed, so anything a copy still shares with its source is caught.
 *
 * Copyright (c) 2025 Ruixiang Du (rdu)
 */

#include <gtest/gtest.h>

#include <pthread.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include "graph/exceptions.hpp"
#include "graph/tree.hpp"
#include "support/test_seed.hpp"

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

// Ten groups of four, of which the ids at one place share their lower 32 bits
const int kIdCount = 40;
int64_t IdNumber(unsigned number) {
    const int64_t place = number % kIdCount;
    return place % 4 + (place / 4 - 5) * (int64_t{1} << 32);
}

int64_t PickMember(std::mt19937& rng, const std::set<int64_t>& ids) {
    auto it = ids.begin();
    std::advance(it, rng() % ids.size());
    return *it;
}

// Applies one random operation that keeps the structure a tree, and returns
// a description of it.
std::string ApplyRandomOperation(std::mt19937& rng, TreeType& tree,
                                 TreeModel& model) {
    const unsigned fresh_number = rng() % kIdCount;
    const int64_t fresh = IdNumber(fresh_number);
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
            const int64_t child = IdNumber(fresh_number + 1);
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

// Tries one edge that would break the tree. The Tree must throw and change
// nothing; the caller compares it with the unchanged model afterwards.
std::string TryForbiddenEdge(std::mt19937& rng, TreeType& tree,
                             const TreeModel& model) {
    const unsigned choice = rng() % 4;
    const int64_t fresh = IdNumber(rng() % kIdCount);
    std::ostringstream what;

    if (model.empty || choice == 0) {
        what << "AddEdge(" << fresh << ", " << fresh << "), a vertex to itself";
        EXPECT_THROW(tree.AddEdge(TreeNode{fresh}, TreeNode{fresh}, 1.0),
                     StructureViolationError)
            << what.str();
        return what.str();
    }

    const int64_t dst = PickMember(rng, model.vertices);
    const auto dst_parent = model.parent.find(dst);
    if (choice == 1) {
        // Both in the tree. Unless the edge exists, dst either has a parent
        // already or is the root, which src descends from.
        const int64_t src = PickMember(rng, model.vertices);
        if (src == dst) return "skipped: same vertex";
        if (dst_parent != model.parent.end() && dst_parent->second == src) {
            return "skipped: the edge exists";
        }
        what << "AddEdge(" << src << ", " << dst << ") between two vertices of the tree";
        EXPECT_THROW(tree.AddEdge(TreeNode{src}, TreeNode{dst}, 1.0),
                     StructureViolationError)
            << what.str();
    } else if (choice == 2) {
        if (model.vertices.count(fresh) != 0) return "skipped: id in use";
        if (dst_parent == model.parent.end()) return "skipped: dst is the root";
        what << "AddEdge(" << fresh << ", " << dst
             << "), a second parent from a new vertex";
        EXPECT_THROW(tree.AddEdge(TreeNode{fresh}, TreeNode{dst}, 1.0),
                     StructureViolationError)
            << what.str();
    } else {
        const int64_t src = PickMember(rng, model.vertices);
        if (src == dst) return "skipped: same vertex";
        if (dst_parent != model.parent.end() && dst_parent->second == src) {
            return "skipped: the edge exists";
        }
        what << "AddEdgeWithResult(" << src << ", " << dst << ")";
        EXPECT_FALSE(tree.AddEdgeWithResult(TreeNode{src}, TreeNode{dst}, 1.0))
            << what.str();
        EXPECT_FALSE(
            tree.AddUndirectedEdgeWithResult(TreeNode{src}, TreeNode{dst}, 1.0))
            << "undirected, " << what.str();
    }
    return what.str();
}

// Moves a subtree to another parent: removes the edge above its top vertex,
// then adds an edge from a vertex outside the subtree. Between the two calls
// the subtree is detached, and an edge from inside it to its top vertex would
// close a cycle.
std::string MoveSubtree(std::mt19937& rng, TreeType& tree, TreeModel& model) {
    if (model.parent.empty()) return "skipped: no edge yet";
    auto it = model.parent.begin();
    std::advance(it, rng() % model.parent.size());
    const int64_t top = it->first;
    const int64_t old_parent = it->second;
    const std::set<int64_t> subtree = model.Subtree(top);
    std::set<int64_t> outside;
    for (int64_t id : model.vertices) {
        if (subtree.count(id) == 0) outside.insert(id);
    }
    const int64_t new_parent = PickMember(rng, outside);
    const int64_t inside = PickMember(rng, subtree);
    const double cost = static_cast<double>(1 + rng() % 100);
    std::ostringstream what;
    what << "move subtree " << top << " from " << old_parent << " to "
         << new_parent;

    EXPECT_TRUE(tree.RemoveEdge(TreeNode{old_parent}, TreeNode{top})) << what.str();
    EXPECT_FALSE(tree.IsConnected()) << what.str();
    // Detached: the top of the subtree has no parent, and no vertex of the
    // subtree has a path from the root.
    EXPECT_EQ(tree.GetParentVertex(top), tree.vertex_end()) << what.str();
    EXPECT_EQ(tree.GetVertexDepth(inside), -1)
        << what.str() << ": depth of " << inside << " in the detached subtree";
    EXPECT_THROW(tree.AddEdge(TreeNode{inside}, TreeNode{top}, 1.0),
                 StructureViolationError)
        << what.str() << ": edge from " << inside << " inside the subtree";
    tree.AddEdge(TreeNode{new_parent}, TreeNode{top}, cost);
    model.parent[top] = new_parent;
    model.cost_from_parent[top] = cost;
    return what.str();
}

class TreeModelTest : public ::testing::TestWithParam<unsigned> {};

TEST_P(TreeModelTest, RandomOperationsMatchModel) {
    std::mt19937 rng(test_support::TestSeed(GetParam()));
    std::unique_ptr<TreeType> tree(new TreeType());
    TreeModel model;

    for (int step = 0; step < 2000; ++step) {
        std::string what = ApplyRandomOperation(rng, *tree, model);
        ASSERT_TRUE(MatchesModel(*tree, model))
            << "after step " << step << ": " << what;

        what = TryForbiddenEdge(rng, *tree, model);
        ASSERT_TRUE(MatchesModel(*tree, model))
            << "after step " << step << ": " << what;

        if (step % 7 == 3) {
            what = MoveSubtree(rng, *tree, model);
            ASSERT_TRUE(MatchesModel(*tree, model))
                << "after step " << step << ": " << what;
        }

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

// 1 -> 2 -> 4 and 1 -> 3, with the root removed: two branches, topped by
// vertices 2 and 3, and no root
void BuildRootlessTree(TreeType& tree) {
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{4}, 1.0);
    tree.AddEdge(TreeNode{1}, TreeNode{3}, 1.0);
    tree.RemoveVertex(1);
    ASSERT_EQ(tree.GetRootVertex(), tree.vertex_end());
    ASSERT_EQ(tree.GetVertexCount(), 3u);
}

// AddRoot() names the root, so it is what gives a tree that lost its root
// one again.
TEST(TreeRootTest, AddRootMakesTheTopOfADetachedBranchTheRoot) {
    TreeType tree;
    BuildRootlessTree(tree);

    auto root = tree.AddRoot(TreeNode{2});
    ASSERT_NE(root, tree.vertex_end());
    EXPECT_EQ(root->vertex_id, 2);
    ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 2);
    EXPECT_EQ(tree.GetVertexCount(), 3u) << "no vertex was added";
    EXPECT_EQ(tree.GetVertexDepth(2), 0);
    EXPECT_EQ(tree.GetVertexDepth(4), 1);
    EXPECT_EQ(tree.GetTreeHeight(), 1);

    // The other branch stays detached until an edge attaches it
    EXPECT_EQ(tree.GetVertexDepth(3), -1);
    EXPECT_FALSE(tree.IsConnected());
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    EXPECT_EQ(tree.GetVertexDepth(3), 1);
    EXPECT_TRUE(tree.IsConnected());
    EXPECT_TRUE(tree.IsValidTree());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 2);
}

// A root has no parent, so a vertex inside a branch cannot become one
TEST(TreeRootTest, AddRootRefusesAVertexThatHasAParent) {
    TreeType tree;
    BuildRootlessTree(tree);

    EXPECT_EQ(tree.AddRoot(TreeNode{4}), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_EQ(tree.GetVertexCount(), 3u);
    ASSERT_NE(tree.GetParentVertex(4), tree.vertex_end());
    EXPECT_EQ(tree.GetParentVertex(4)->vertex_id, 2);

    // The refusal left the tree as it was: its top can still be the root
    EXPECT_NE(tree.AddRoot(TreeNode{2}), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 2);
}

TEST(TreeRootTest, AddRootWithANewStateAddsARootWithoutChildren) {
    TreeType tree;
    BuildRootlessTree(tree);

    auto root = tree.AddRoot(TreeNode{9});
    ASSERT_NE(root, tree.vertex_end());
    EXPECT_EQ(root->vertex_id, 9);
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 9);
    EXPECT_EQ(tree.GetVertexCount(), 4u);
    EXPECT_EQ(tree.GetTreeHeight(), 0);
    EXPECT_EQ(tree.GetVertexDepth(2), -1);
    EXPECT_FALSE(tree.IsConnected());

    tree.AddEdge(TreeNode{9}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{9}, TreeNode{3}, 1.0);
    EXPECT_TRUE(tree.IsConnected());
    EXPECT_TRUE(tree.IsValidTree());
    EXPECT_EQ(tree.GetTreeHeight(), 2);
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 9);
}

// The id of the root that was removed names no vertex, so it is a new state
TEST(TreeRootTest, AddRootTakesTheIdOfTheRemovedRoot) {
    TreeType tree;
    BuildRootlessTree(tree);

    auto root = tree.AddRoot(TreeNode{1});
    ASSERT_NE(root, tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
    EXPECT_EQ(tree.GetVertexCount(), 4u);
    EXPECT_EQ(tree.GetTreeHeight(), 0);
    EXPECT_EQ(tree.GetParentVertex(2), tree.vertex_end());
}

TEST(TreeRootTest, AddRootOnATreeThatHasARootChangesNothing) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{4}, 1.0);
    tree.AddEdge(TreeNode{1}, TreeNode{3}, 1.0);

    // The root itself, a vertex below it, and a new state
    for (int64_t id : {1, 2, 9}) {
        EXPECT_EQ(tree.AddRoot(TreeNode{id}), tree.vertex_end()) << id;
        EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1) << id;
        EXPECT_EQ(tree.GetVertexCount(), 4u) << id;
    }

    // The top of a detached branch, while the tree has its root
    ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{2}));
    EXPECT_EQ(tree.AddRoot(TreeNode{2}), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
}

// Detects whether `object.AddVertex(state)`, `AddVertices(states)` and
// `AddVertexWithResult(state)` can be called. A private member counts as not
// callable.
template <typename T, typename = void>
struct CanAddVertex : std::false_type {};
template <typename T>
struct CanAddVertex<
    T, decltype(void(std::declval<T&>().AddVertex(std::declval<TreeNode>())))>
    : std::true_type {};

template <typename T, typename = void>
struct CanAddVertices : std::false_type {};
template <typename T>
struct CanAddVertices<T, decltype(void(std::declval<T&>().AddVertices(
                             std::declval<std::vector<TreeNode>>())))>
    : std::true_type {};

template <typename T, typename = void>
struct CanAddVertexWithResult : std::false_type {};
template <typename T>
struct CanAddVertexWithResult<
    T, decltype(void(std::declval<T&>().AddVertexWithResult(
           std::declval<TreeNode>())))>
    : std::true_type {};

// A vertex added without an edge would have no parent and no path from the
// root, so a Tree does not offer Graph's functions that add one.
TEST(TreeInvariantTest, AVertexCannotBeAddedWithoutAnEdge) {
    using GraphType = Graph<TreeNode, double>;
    EXPECT_TRUE(CanAddVertex<GraphType>::value);
    EXPECT_TRUE(CanAddVertices<GraphType>::value);
    EXPECT_TRUE(CanAddVertexWithResult<GraphType>::value);

    EXPECT_FALSE(CanAddVertex<TreeType>::value);
    EXPECT_FALSE(CanAddVertices<TreeType>::value);
    EXPECT_FALSE(CanAddVertexWithResult<TreeType>::value);
}

// 1 -> 2 -> 3
void BuildChain(TreeType& tree) {
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
}

TEST(TreeInvariantTest, SecondParentIsRefusedAndNothingChanges) {
    TreeType tree;
    BuildChain(tree);

    EXPECT_THROW(tree.AddEdge(TreeNode{9}, TreeNode{3}, 1.0),
                 StructureViolationError);
    EXPECT_EQ(tree.FindVertex(9), tree.vertex_end())
        << "the refused edge left its new source vertex behind";
    EXPECT_THROW(tree.AddEdge(TreeNode{1}, TreeNode{3}, 1.0),
                 StructureViolationError);
    EXPECT_EQ(tree.GetVertexCount(), 3u);
    EXPECT_EQ(tree.GetEdgeCount(), 2u);
    EXPECT_EQ(tree.GetParentVertex(3)->vertex_id, 2);
    EXPECT_TRUE(tree.IsValidTree());
}

TEST(TreeInvariantTest, CycleIsRefusedAndNothingChanges) {
    TreeType tree;
    BuildChain(tree);

    EXPECT_THROW(tree.AddEdge(TreeNode{3}, TreeNode{1}, 1.0),
                 StructureViolationError);
    EXPECT_THROW(tree.AddEdge(TreeNode{2}, TreeNode{2}, 1.0),
                 StructureViolationError);
    EXPECT_EQ(tree.GetEdgeCount(), 2u);
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
    EXPECT_TRUE(tree.IsValidTree());

    TreeType empty;
    EXPECT_THROW(empty.AddEdge(TreeNode{5}, TreeNode{5}, 1.0),
                 StructureViolationError);
    EXPECT_EQ(empty.GetVertexCount(), 0u);
}

TEST(TreeInvariantTest, AnExistingEdgeTakesItsNewCost) {
    TreeType tree;
    BuildChain(tree);

    tree.AddEdge(TreeNode{2}, TreeNode{3}, 7.5);
    EXPECT_EQ(tree.GetEdgeWeight(TreeNode{2}, TreeNode{3}), 7.5);
    EXPECT_TRUE(tree.AddEdgeWithResult(TreeNode{2}, TreeNode{3}, 8.5));
    EXPECT_EQ(tree.GetEdgeWeight(TreeNode{2}, TreeNode{3}), 8.5);
    EXPECT_EQ(tree.GetEdgeCount(), 2u);
}

// The undirected forms add one edge in a tree, never the reverse edge, which
// would close a cycle of two.
TEST(TreeInvariantTest, UndirectedFormsAddOneEdge) {
    TreeType tree;
    tree.AddUndirectedEdge(TreeNode{1}, TreeNode{2}, 1.0);
    EXPECT_EQ(tree.GetEdgeCount(), 1u);

    EXPECT_TRUE(tree.AddUndirectedEdgeWithResult(TreeNode{1}, TreeNode{2}, 2.0));
    EXPECT_EQ(tree.GetEdgeCount(), 1u);
    EXPECT_FALSE(tree.HasEdge(TreeNode{2}, TreeNode{1}));
    EXPECT_EQ(tree.GetEdgeWeight(TreeNode{1}, TreeNode{2}), 2.0);
    EXPECT_TRUE(tree.IsValidTree());
}

// AddEdges applies the same checks as AddEdge. It stops at the first edge
// that is refused and keeps the edges before it.
TEST(TreeInvariantTest, AddEdgesRefusesAnEdgeThatBreaksTheTree) {
    using EdgeList = std::vector<std::tuple<TreeNode, TreeNode, double>>;
    TreeType tree;
    const EdgeList edges{
        std::make_tuple(TreeNode{1}, TreeNode{2}, 1.0),
        std::make_tuple(TreeNode{2}, TreeNode{3}, 1.0),
        std::make_tuple(TreeNode{1}, TreeNode{3}, 1.0),
        std::make_tuple(TreeNode{3}, TreeNode{4}, 1.0)};

    EXPECT_THROW(tree.AddEdges(edges), StructureViolationError);
    EXPECT_EQ(tree.GetEdgeCount(), 2u);
    EXPECT_EQ(tree.FindVertex(4), tree.vertex_end());
    EXPECT_TRUE(tree.IsValidTree());
}

// A subtree is moved by removing the edge above it and adding another. While
// it is detached, an edge from inside it to its top vertex is refused.
TEST(TreeInvariantTest, ADetachedSubtreeCanBeAttachedElsewhere) {
    TreeType tree;
    BuildChain(tree);
    tree.AddEdge(TreeNode{1}, TreeNode{4}, 1.0);

    ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{2}));
    EXPECT_FALSE(tree.IsConnected());
    EXPECT_THROW(tree.AddEdge(TreeNode{3}, TreeNode{2}, 1.0),
                 StructureViolationError);

    tree.AddEdge(TreeNode{4}, TreeNode{2}, 1.0);
    EXPECT_TRUE(tree.IsConnected());
    EXPECT_TRUE(tree.IsValidTree());
    EXPECT_EQ(tree.GetParentVertex(2)->vertex_id, 4);
    EXPECT_EQ(tree.GetVertexDepth(3), 3);
}

// The root is put under a vertex of a detached subtree. The top of that
// subtree is the only vertex left without a parent, so it becomes the root.
TEST(TreeInvariantTest, RootMovesToTheTopOfTheSubtreeItIsPutUnder) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{2}));
    ASSERT_EQ(tree.GetRootVertex()->vertex_id, 1);

    tree.AddEdge(TreeNode{3}, TreeNode{1}, 1.0);  // now 2 -> 3 -> 1
    ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 2);
    EXPECT_TRUE(tree.IsValidTree());
    EXPECT_TRUE(tree.IsConnected());
    EXPECT_EQ(tree.GetTreeHeight(), 2);
}

// The top vertex of a detached branch has no parent, as the root has none.
TEST(TreeInvariantTest, TheTopOfADetachedBranchHasNoParent) {
    TreeType tree;
    tree.AddRoot(TreeNode{1});
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{2}));

    EXPECT_EQ(tree.GetParentVertex(2), tree.vertex_end());
    EXPECT_EQ(tree.GetParentVertex(3)->vertex_id, 2);

    // What RemoveVertex() on the root leaves behind is detached too
    TreeType rootless;
    rootless.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    rootless.AddEdge(TreeNode{1}, TreeNode{3}, 1.0);
    rootless.RemoveVertex(1);
    EXPECT_EQ(rootless.GetParentVertex(2), rootless.vertex_end());
    EXPECT_EQ(rootless.GetParentVertex(3), rootless.vertex_end());
}

// A depth is counted from the root. A vertex with no path from the root has
// none, wherever it is in its own branch.
TEST(TreeInvariantTest, AVertexWithNoPathFromTheRootHasNoDepth) {
    TreeType tree;
    tree.AddRoot(TreeNode{1});
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    tree.AddEdge(TreeNode{3}, TreeNode{4}, 1.0);
    EXPECT_EQ(tree.GetVertexDepth(4), 3);

    ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{2}));
    EXPECT_EQ(tree.GetVertexDepth(1), 0);
    EXPECT_EQ(tree.GetVertexDepth(2), -1);
    EXPECT_EQ(tree.GetVertexDepth(4), -1);

    const TreeType& read_only = tree;
    EXPECT_EQ(read_only.GetVertexDepth(1), 0);

    // With no root, no vertex has a depth
    tree.RemoveVertex(1);
    EXPECT_EQ(tree.GetVertexDepth(2), -1);
}

// A tree that was moved from is still a tree: its root, if it has one, is a
// vertex it holds and has no parent.
TEST(TreeRootTest, AMovedFromTreeIsAValidTree) {
    TreeType target;
    target.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    target.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    TreeType source;
    source.AddEdge(TreeNode{2}, TreeNode{9}, 1.0);

    target = std::move(source);
    ASSERT_NE(target.GetRootVertex(), target.vertex_end());
    EXPECT_EQ(target.GetRootVertex()->vertex_id, 2);
    EXPECT_EQ(target.GetVertexCount(), 2u);
    EXPECT_TRUE(target.IsValidTree());

    // What the source holds is not specified, but it is a tree
    EXPECT_TRUE(source.IsValidTree());
    if (source.GetRootVertex() != source.vertex_end()) {
        EXPECT_EQ(source.GetInDegree(source.GetRootVertex()->vertex_id), 0u);
    } else {
        EXPECT_TRUE(source.empty());
    }

    TreeType built(std::move(target));
    EXPECT_EQ(built.GetVertexCount(), 2u);
    ASSERT_NE(built.GetRootVertex(), built.vertex_end());
    EXPECT_EQ(built.GetRootVertex()->vertex_id, 2);
    EXPECT_TRUE(target.empty());
    EXPECT_EQ(target.GetRootVertex(), target.vertex_end());
    // A vertex with the old root's id is not taken for the root
    target.AddEdge(TreeNode{5}, TreeNode{2}, 1.0);
    ASSERT_NE(target.GetRootVertex(), target.vertex_end());
    EXPECT_EQ(target.GetRootVertex()->vertex_id, 5);
    EXPECT_TRUE(target.IsValidTree());
}

// A tree that lost its root and still holds vertices gives none in a swap
TEST(TreeRootTest, SwapGivesNoRootToTheTreeOfARootlessOne) {
    TreeType rootless;
    rootless.AddEdge(TreeNode{5}, TreeNode{6}, 1.0);
    rootless.RemoveVertex(5);
    rootless.AddEdge(TreeNode{6}, TreeNode{5}, 1.0);
    ASSERT_EQ(rootless.GetRootVertex(), rootless.vertex_end());
    TreeType rooted;
    rooted.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);

    rootless.swap(rooted);
    ASSERT_NE(rootless.GetRootVertex(), rootless.vertex_end());
    EXPECT_EQ(rootless.GetRootVertex()->vertex_id, 1);
    EXPECT_EQ(rooted.GetVertexCount(), 2u);
    EXPECT_EQ(rooted.GetRootVertex(), rooted.vertex_end());
}

TEST(TreeRootTest, SwapExchangesTheRoots) {
    TreeType first;
    first.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    TreeType second;
    second.AddEdge(TreeNode{7}, TreeNode{8}, 1.0);
    second.AddEdge(TreeNode{8}, TreeNode{9}, 1.0);
    TreeType none;

    first.swap(second);
    ASSERT_NE(first.GetRootVertex(), first.vertex_end());
    ASSERT_NE(second.GetRootVertex(), second.vertex_end());
    EXPECT_EQ(first.GetRootVertex()->vertex_id, 7);
    EXPECT_EQ(second.GetRootVertex()->vertex_id, 1);
    EXPECT_TRUE(first.IsValidTree());
    EXPECT_TRUE(second.IsValidTree());
    EXPECT_EQ(first.GetTreeHeight(), 2);
    EXPECT_EQ(second.GetTreeHeight(), 1);

    first.swap(none);
    EXPECT_EQ(first.GetRootVertex(), first.vertex_end());
    EXPECT_TRUE(first.empty());
    ASSERT_NE(none.GetRootVertex(), none.vertex_end());
    EXPECT_EQ(none.GetRootVertex()->vertex_id, 7);
}

// Runs `body` on a thread whose call stack has `bytes` bytes
template <typename Body>
void RunOnACallStackOf(std::size_t bytes, Body body) {
    pthread_attr_t attributes;
    ASSERT_EQ(pthread_attr_init(&attributes), 0);
    ASSERT_EQ(pthread_attr_setstacksize(&attributes, bytes), 0);
    pthread_t thread;
    const auto run = [](void* argument) -> void* {
        (*static_cast<Body*>(argument))();
        return nullptr;
    };
    ASSERT_EQ(pthread_create(&thread, &attributes, run, &body), 0);
    EXPECT_EQ(pthread_join(thread, nullptr), 0);
    pthread_attr_destroy(&attributes);
}

// The queries that walk the whole tree keep their own stack, so the depth of
// the tree does not decide how much call stack they need. They run here on a
// call stack of 1 MiB, over a chain of 300,000 vertices. A function that
// calls itself once for each level needs more: an optimizing build of such a
// function ran a chain of this length on the usual 8 MiB and overflowed them
// at 1,000,000 levels, so it needs more than 8 bytes for a level.
TEST(TreeInvariantTest, QueriesOfADeepTreeDoNotOverflowTheCallStack) {
    const int64_t depth = 300000;
    TreeType tree;
    for (int64_t id = 0; id < depth; ++id) {
        tree.AddEdge(TreeNode{id}, TreeNode{id + 1}, 1.0);
    }

    RunOnACallStackOf(1024 * 1024, [&tree, depth] {
        EXPECT_TRUE(tree.IsValidTree());
        EXPECT_EQ(tree.GetTreeHeight(), static_cast<int32_t>(depth));
        EXPECT_TRUE(tree.IsConnected());
        EXPECT_EQ(tree.GetSubtreeSize(0), static_cast<size_t>(depth) + 1);
        EXPECT_EQ(tree.GetVertexDepth(depth), static_cast<int32_t>(depth));
    });
}

// A cycle below the root, made in the edge lists, is reported and does not
// keep the height query from ending.
TEST(TreeInvariantTest, ACycleMadeInTheEdgeListsIsReported) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    auto* second = tree.GetVertex(2);
    auto* third = tree.GetVertex(3);
    // 3 -> 2 closes a cycle; 2 keeps one parent in its list, so only the
    // walk over the edges can find it
    third->edges_to.emplace_back(third, second, 1.0);

    EXPECT_FALSE(tree.IsValidTree());
    EXPECT_EQ(tree.GetTreeHeight(), -1);
}

// A cycle that the root does not reach: each of its vertices has exactly one
// parent, so only a count of the vertices the walk met can find it.
TEST(TreeInvariantTest, ACycleTheRootDoesNotReachIsReported) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    tree.AddEdge(TreeNode{3}, TreeNode{4}, 1.0);
    tree.RemoveEdge(TreeNode{2}, TreeNode{3});
    auto* third = tree.GetVertex(3);
    auto* fourth = tree.GetVertex(4);
    fourth->edges_to.emplace_back(fourth, third, 1.0);
    third->vertices_from.push_back(fourth);

    EXPECT_FALSE(tree.IsConnected());
    EXPECT_FALSE(tree.IsValidTree());

    // The same cycle in a tree that has lost its root
    tree.RemoveVertex(2);
    tree.RemoveVertex(1);
    ASSERT_EQ(tree.GetVertexCount(), 2u);
    EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_FALSE(tree.IsValidTree());
}

// A tree converts to no Graph that could change it: the functions of Graph
// that add a vertex or an edge check none of a tree's invariants.
TEST(TreeInvariantTest, ATreeIsNotAGraphThatCanBeChanged) {
    using GraphBase = Graph<TreeNode, double>;
    static_assert(!std::is_convertible<TreeType&, GraphBase&>::value,
                  "a Tree must not convert to a Graph reference");
    static_assert(!std::is_convertible<TreeType*, GraphBase*>::value,
                  "a Tree pointer must not convert to a Graph pointer");
    static_assert(!std::is_convertible<const TreeType&, const GraphBase&>::value,
                  "the read-only graph of a Tree is asked for with AsGraph()");

    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    const GraphBase& graph = tree.AsGraph();
    EXPECT_EQ(graph.GetVertexCount(), 2u);
    EXPECT_TRUE(graph.HasEdge(TreeNode{1}, TreeNode{2}));
}

// Tree's own functions refuse a cycle, so this one is made in the edge
// lists of two vertices, which are public and which nothing checks. Each
// vertex is the other's only parent, so a walk towards the root never
// arrives. The depth query must still end.
TEST(TreeInvariantTest, DepthQueryEndsOnACycleMadeInTheEdgeLists) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    auto* first = tree.GetVertex(1);
    auto* second = tree.GetVertex(2);
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    second->edges_to.emplace_back(second, first, 1.0);
    first->vertices_from.push_back(second);

    EXPECT_EQ(tree.GetVertexDepth(1), -1);
    EXPECT_EQ(tree.GetVertexDepth(2), -1);
    EXPECT_EQ(tree.GetVertexDepth(99), -1);
}

// A cost whose assignment throws while `armed` is set. RemoveSubtree() says
// it removes the subtree or leaves the tree unchanged, so it must not assign
// the costs of the edges it keeps.
struct FussyCost {
    static bool armed;
    double value = 0.0;
    FussyCost() = default;
    FussyCost(double v) : value(v) {}
    FussyCost(const FussyCost&) = default;
    FussyCost& operator=(const FussyCost& other) {
        if (armed) throw std::runtime_error("assignment of a cost failed");
        value = other.value;
        return *this;
    }
};
bool FussyCost::armed = false;

TEST(TreeInvariantTest, RemoveSubtreeAssignsNoCostOfAnEdgeItKeeps) {
    Tree<TreeNode, FussyCost> tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, FussyCost(12.0));
    tree.AddEdge(TreeNode{1}, TreeNode{3}, FussyCost(13.0));
    tree.AddEdge(TreeNode{1}, TreeNode{4}, FussyCost(14.0));
    tree.AddEdge(TreeNode{1}, TreeNode{5}, FussyCost(15.0));
    tree.AddEdge(TreeNode{3}, TreeNode{6}, FussyCost(36.0));

    FussyCost::armed = true;
    bool threw = false;
    try {
        tree.RemoveSubtree(3);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    FussyCost::armed = false;

    EXPECT_FALSE(threw);
    EXPECT_EQ(tree.GetVertexCount(), 4u);
    EXPECT_FALSE(tree.HasVertex(3));
    EXPECT_FALSE(tree.HasVertex(6));
    ASSERT_TRUE(tree.HasEdge(TreeNode{1}, TreeNode{4}));
    EXPECT_DOUBLE_EQ(tree.GetEdgeWeight(TreeNode{1}, TreeNode{2}).value, 12.0);
    EXPECT_DOUBLE_EQ(tree.GetEdgeWeight(TreeNode{1}, TreeNode{4}).value, 14.0);
    EXPECT_DOUBLE_EQ(tree.GetEdgeWeight(TreeNode{1}, TreeNode{5}).value, 15.0);
    EXPECT_NO_THROW(tree.ValidateStructure());
    EXPECT_TRUE(tree.IsValidTree());
}

// A cost whose copy constructor throws once `copies_left` reaches zero
struct CostThatFailsToCopy {
    static int copies_left;  // -1: no copy throws
    CostThatFailsToCopy() = default;
    CostThatFailsToCopy(const CostThatFailsToCopy&) {
        if (copies_left == 0) throw std::runtime_error("copy of a cost failed");
        if (copies_left > 0) --copies_left;
    }
    CostThatFailsToCopy& operator=(const CostThatFailsToCopy&) = default;
};
int CostThatFailsToCopy::copies_left = -1;

// The edge from 9 into the root would make 9 the root
TEST(TreeInvariantTest, AnEdgeIntoTheRootThatFailsLeavesTheRoot) {
    int failures = 0;
    for (int copies = 0;; ++copies) {
        ASSERT_LT(copies, 100) << "the edge is never added";
        Tree<TreeNode, CostThatFailsToCopy> tree;
        tree.AddRoot(TreeNode{1});
        tree.AddEdge(TreeNode{1}, TreeNode{2}, CostThatFailsToCopy());

        const CostThatFailsToCopy cost;
        bool threw = false;
        CostThatFailsToCopy::copies_left = copies;
        try {
            tree.AddEdge(TreeNode{9}, TreeNode{1}, cost);
        } catch (const std::runtime_error&) {
            threw = true;
        }
        CostThatFailsToCopy::copies_left = -1;

        ASSERT_NE(tree.GetRootVertex(), tree.vertex_end()) << copies;
        EXPECT_TRUE(tree.IsValidTree()) << copies;
        EXPECT_EQ(tree.GetRootVertex()->vertex_id, threw ? 1 : 9) << copies;
        EXPECT_EQ(tree.GetVertexCount(), threw ? 2u : 3u) << copies;
        if (!threw) break;
        ++failures;
    }
    // One copy makes the argument; at least one more is made in the tree
    EXPECT_GE(failures, 2);
}

// A cost whose assignment refuses a negative value with an error of the
// library's own kind
struct RefusingCost {
    double value = 0.0;
    RefusingCost() = default;
    RefusingCost(double v) : value(v) {}
    RefusingCost(const RefusingCost&) = default;
    RefusingCost& operator=(const RefusingCost& other) {
        if (other.value < 0.0) throw InvalidArgumentError("a negative cost");
        value = other.value;
        return *this;
    }
};

// `false` says that the edge would break the tree, and nothing else
TEST(TreeInvariantTest, AddEdgeWithResultPassesOnAnErrorOfTheCost) {
    Tree<TreeNode, RefusingCost> tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, RefusingCost(1.0));
    EXPECT_THROW(
        tree.AddEdgeWithResult(TreeNode{1}, TreeNode{2}, RefusingCost(-1.0)),
        InvalidArgumentError);
    EXPECT_EQ(tree.GetEdgeWeight(TreeNode{1}, TreeNode{2}).value, 1.0);
}

// A tree whose root was removed gets no root from an edge above the branch
// that is left, only from AddRoot()
TEST(TreeInvariantTest, AnEdgeAboveADetachedBranchMakesNoRoot) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
    tree.RemoveVertex(1);
    tree.AddEdge(TreeNode{9}, TreeNode{2}, 1.0);
    EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
    const auto root = tree.AddRoot(TreeNode{9});
    ASSERT_NE(root, tree.vertex_end());
    EXPECT_EQ(root->vertex_id, 9);
    EXPECT_TRUE(tree.IsValidTree());
}

// The source holds a vertex with the id of the target's root, and no root
// of its own. The edge added after the removal makes it forget the old one.
TEST(TreeInvariantTest, ACopyOfATreeWithoutARootHasNone) {
    TreeType target;
    target.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    TreeType source;
    source.AddEdge(TreeNode{5}, TreeNode{1}, 1.0);
    source.AddEdge(TreeNode{1}, TreeNode{3}, 1.0);
    source.RemoveVertex(5);
    source.AddEdge(TreeNode{3}, TreeNode{4}, 1.0);
    ASSERT_EQ(source.GetRootVertex(), source.vertex_end());
    target = source;
    EXPECT_EQ(target.GetVertexCount(), 3u);
    EXPECT_EQ(target.GetRootVertex(), target.vertex_end());
}

// The queries and RemoveSubtree() treat a branch without a path from the root
// as they treat the rest of the tree
TEST(TreeInvariantTest, ADetachedBranchIsListedAndRemovedAsAnyOther) {
  TreeType tree;
  tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
  tree.AddEdge(TreeNode{1}, TreeNode{3}, 1.0);
  tree.AddEdge(TreeNode{3}, TreeNode{4}, 1.0);
  tree.AddEdge(TreeNode{3}, TreeNode{5}, 1.0);
  ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{3}));

  std::set<int64_t> leaves;
  for (const auto& leaf : tree.GetLeafNodes()) leaves.insert(leaf->vertex_id);
  EXPECT_EQ(leaves, (std::set<int64_t>{2, 4, 5}));
  std::set<int64_t> children;
  for (const auto& child : tree.GetChildren(3)) children.insert(child->vertex_id);
  EXPECT_EQ(children, (std::set<int64_t>{4, 5}));
  EXPECT_EQ(tree.GetSubtreeSize(3), 3u);

  tree.RemoveSubtree(3);
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  EXPECT_TRUE(tree.IsValidTree());
}

// The same functions on a tree that lost its root: 2 -> 3 -> 4 stay
TEST(TreeInvariantTest, ATreeWithoutARootIsReadAndChangedAsAnyOther) {
  TreeType tree;
  tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
  tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
  tree.AddEdge(TreeNode{3}, TreeNode{4}, 1.0);
  tree.RemoveVertex(1);
  ASSERT_EQ(tree.GetRootVertex(), tree.vertex_end());

  EXPECT_EQ(tree.GetSubtreeSize(2), 3u);
  tree.AddEdge(TreeNode{2}, TreeNode{3}, 9.0);
  EXPECT_EQ(tree.GetEdgeWeight(TreeNode{2}, TreeNode{3}), 9.0);

  tree.RemoveSubtree(3);
  EXPECT_NO_THROW(tree.ValidateStructure());
  EXPECT_EQ(tree.GetEdgeCount(), 0u);
  EXPECT_EQ(tree.GetVertexCount(), 1u);
  EXPECT_EQ(tree.GetVertexDepth(2), -1) << "the one vertex is no root";
}

TEST(TreeInvariantTest, AnEdgeThatIsThereTakesItsNewCostWhereverItIs) {
  TreeType tree;
  tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
  tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
  tree.AddUndirectedEdge(TreeNode{1}, TreeNode{2}, 7.0);
  EXPECT_EQ(tree.GetEdgeWeight(TreeNode{1}, TreeNode{2}), 7.0);
  ASSERT_TRUE(tree.RemoveEdge(TreeNode{1}, TreeNode{2}));
  tree.AddEdge(TreeNode{2}, TreeNode{3}, 9.0);
  EXPECT_EQ(tree.GetEdgeWeight(TreeNode{2}, TreeNode{3}), 9.0);
}

// No vertex that stays becomes the root, whatever its id
TEST(TreeInvariantTest, RemoveSubtreeOfTheRootLeavesNoRoot) {
  TreeType tree;
  tree.AddEdge(TreeNode{5}, TreeNode{0}, 1.0);
  tree.AddEdge(TreeNode{0}, TreeNode{1}, 1.0);
  ASSERT_TRUE(tree.RemoveEdge(TreeNode{5}, TreeNode{0}));
  tree.RemoveSubtree(5);
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetVertexDepth(0), -1);
}

// An edge into the root that was written into the vertices directly goes
// with the root, or it would point to a vertex that is gone
TEST(TreeInvariantTest, RemoveSubtreeOfTheRootTakesAnEdgeIntoItOut) {
    TreeType tree;
    tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
    tree.AddEdge(TreeNode{7}, TreeNode{8}, 1.0);
    auto* root = tree.GetVertex(1);
    auto* other = tree.GetVertex(8);
    other->edges_to.emplace_back(other, root, 1.0);
    root->vertices_from.push_back(other);
    tree.RemoveSubtree(1);
    EXPECT_EQ(tree.GetVertexCount(), 2u);
    EXPECT_EQ(tree.GetEdgeCount(), 1u);
}

// A walk down from the root that comes back to the root meets it twice
TEST(TreeInvariantTest, AnEdgeBackToTheRootGivesNoHeight) {
  TreeType tree;
  tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
  auto* root = tree.GetVertex(1);
  auto* leaf = tree.GetVertex(2);
  leaf->edges_to.emplace_back(leaf, root, 1.0);
  EXPECT_FALSE(tree.IsValidTree());
  EXPECT_EQ(tree.GetTreeHeight(), -1);
}

// An edge of a tree has one direction, the one it is given in
TEST(TreeInvariantTest, AddUndirectedEdgeDoesNotTurnAnEdgeRound) {
  TreeType tree;
  tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
  tree.AddEdge(TreeNode{1}, TreeNode{3}, 1.0);
  // From a vertex the tree does not hold into one with a parent: 2 -> 4
  // would fit
  EXPECT_THROW(tree.AddUndirectedEdge(TreeNode{4}, TreeNode{2}, 1.0),
               StructureViolationError);
  EXPECT_THROW(tree.AddUndirectedEdge(TreeNode{2}, TreeNode{1}, 1.0),
               StructureViolationError);
  EXPECT_EQ(tree.GetVertexCount(), 3u);
  EXPECT_EQ(tree.GetEdgeCount(), 2u);
  EXPECT_EQ(tree.GetVertex(4), nullptr);
}

// The depth is counted over the first parent of each vertex. A second one
// can only be written into the vertices directly.
TEST(TreeInvariantTest, TheDepthFollowsTheFirstParent) {
  TreeType tree;
  tree.AddEdge(TreeNode{1}, TreeNode{2}, 1.0);
  tree.AddEdge(TreeNode{2}, TreeNode{3}, 1.0);
  tree.AddEdge(TreeNode{8}, TreeNode{9}, 1.0);  // a branch of its own
  auto* detached = tree.GetVertex(8);
  auto* second = tree.GetVertex(2);
  second->vertices_from.push_back(detached);
  EXPECT_EQ(tree.GetVertexDepth(3), 2);
  second->vertices_from.pop_back();
  second->vertices_from.insert(second->vertices_from.begin(), detached);
  EXPECT_EQ(tree.GetVertexDepth(3), -1);
}

}  // namespace
