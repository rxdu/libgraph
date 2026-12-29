/*
 * instantiation.cpp
 *
 * Instantiates the public templates of the library and calls each search
 * entry point, in a program that tests/CMakeLists.txt builds as C++11 with
 * -pedantic-errors and warnings as errors. The unit tests link GoogleTest,
 * which makes its users compile as C++17, so they do not show that the
 * library is C++11. A template shows what it needs only when it is
 * instantiated: an explicit instantiation of a class template instantiates
 * every member that is not itself a template.
 *
 * The program runs to its end and prints "ok"; it checks no result.
 */

#include "graph/graph.hpp"
#include "graph/tree.hpp"
#include "graph/attributes.hpp"
#include "graph/exceptions.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include <iostream>
#include <string>
#include <vector>

struct S { int64_t id; };
struct QE { int64_t id; double key; };
inline std::ostream& operator<<(std::ostream& os, const QE& e) { return os << e.id; }
struct QCmp { bool operator()(const QE& a, const QE& b) const { return a.key < b.key; } };

// For AStarStrategy: a cost of a class type, and a value of a class type
// that converts to a number
struct ClassCost {
  double value;
  ClassCost(double v = 0.0) : value(v) {}
  ClassCost operator+(const ClassCost& o) const { return ClassCost(value + o.value); }
  bool operator<(const ClassCost& o) const { return value < o.value; }
};
struct Meters { double value; operator double() const { return value; } };

// Costs that a function cannot return by value as C++11: one that can be
// copied and not moved, and one whose copy constructor is explicit. A
// context is instantiated for each, since every member that returns a cost
// is a template.
struct CopiedNotMoved {
  CopiedNotMoved() {}
  CopiedNotMoved(const CopiedNotMoved&) {}
  CopiedNotMoved(CopiedNotMoved&&) = delete;
  CopiedNotMoved& operator=(const CopiedNotMoved&) { return *this; }
};
struct CopiedByName {
  CopiedByName() {}
  explicit CopiedByName(const CopiedByName&) {}
  CopiedByName& operator=(const CopiedByName&) { return *this; }
};

namespace xmotion {
template class Graph<S, double>;
template class Graph<S, int>;
template class Graph<int, short>;
template class Graph<long, float>;
template class Graph<S*, unsigned>;
template struct Vertex<S, double, DefaultIndexer<S>>;
template struct Edge<S, double, DefaultIndexer<S>>;
template class Tree<S, double>;
template class Tree<int, float>;
template class SearchContext<S, double>;
template class SearchContext<S, int>;
template class SearchContext<int, short>;
template class SearchContext<S, CopiedNotMoved>;
template class SearchContext<S, CopiedByName>;
template class DynamicPriorityQueue<QE, QCmp>;
template class MapPositions<QE>;
template class SearchAlgorithm<DijkstraStrategy<S, double, DefaultIndexer<S>>, S, double, DefaultIndexer<S>>;
template class SearchAlgorithm<DijkstraStrategy<int, short, DefaultIndexer<int>>, int, short, DefaultIndexer<int>>;
template class traversal::SearchBudget<>;
template <> struct CostTraits<ClassCost> { static ClassCost infinity() { return ClassCost(1e300); } };
// One for each way a heuristic value becomes a cost
template class AStarStrategy<S, double, DefaultIndexer<S>, double (*)(const S&, const S&)>;
template class AStarStrategy<S, int, DefaultIndexer<S>, double (*)(const S&, const S&)>;
template class AStarStrategy<S, double, DefaultIndexer<S>, Meters (*)(const S&, const S&)>;
template class AStarStrategy<S, ClassCost, DefaultIndexer<S>, ClassCost (*)(const S&, const S&)>;
template class AStarStrategy<S, ClassCost, DefaultIndexer<S>, double (*)(const S&, const S&)>;
}

using namespace xmotion;

template <typename G, typename C, typename A, typename B>
void AllSearches(const G& g, C& ctx, A a, B b) {
  auto h = [](const typename G::Vertex& , const typename G::Vertex&) { return 0; };
  (void)h;
  std::vector<A> goals{b, a};
  Dijkstra::Search(g, ctx, a, b); Dijkstra::Search(&g, ctx, a, b);
  Dijkstra::Search(g, a, b); Dijkstra::Search(&g, a, b);
  Dijkstra::SearchAll(g, ctx, a); Dijkstra::SearchAll(&g, ctx, a);
  Dijkstra::SearchWithResult(g, ctx, a, b); Dijkstra::SearchWithResult(&g, ctx, a, b);
  Dijkstra::SearchWithLimits(g, ctx, a, b, SearchLimits::MaxExpansions(3)); Dijkstra::SearchWithLimits(&g, ctx, a, b, SearchLimits::Timeout(5));
  Dijkstra::SearchMultiGoal(g, ctx, a, goals); Dijkstra::SearchMultiGoal(&g, ctx, a, goals);
  BFS::Search(g, ctx, a, b); BFS::Search(&g, ctx, a, b); BFS::Search(g, a, b); BFS::Search(&g, a, b);
  BFS::TraverseAll(g, ctx, a); BFS::TraverseAll(&g, ctx, a);
  BFS::IsReachable(g, a, b); BFS::IsReachable(&g, a, b);
  BFS::SearchWithResult(g, ctx, a, b); BFS::SearchWithResult(&g, ctx, a, b);
  BFS::SearchWithLimits(g, ctx, a, b, SearchLimits::MaxExpansions(3)); BFS::SearchWithLimits(&g, ctx, a, b, SearchLimits::Timeout(5));
  BFS::SearchMultiGoal(g, ctx, a, goals); BFS::SearchMultiGoal(&g, ctx, a, goals);
  DFS::Search(g, ctx, a, b); DFS::Search(&g, ctx, a, b); DFS::Search(g, a, b); DFS::Search(&g, a, b);
  DFS::TraverseAll(g, ctx, a); DFS::TraverseAll(&g, ctx, a);
  DFS::IsReachable(g, a, b); DFS::IsReachable(&g, a, b);
  DFS::SearchWithResult(g, ctx, a, b); DFS::SearchWithResult(&g, ctx, a, b);
  DFS::SearchWithLimits(g, ctx, a, b, SearchLimits::MaxExpansions(3)); DFS::SearchWithLimits(&g, ctx, a, b, SearchLimits::MaxExpansions(5));
  DFS::SearchMultiGoal(g, ctx, a, goals); DFS::SearchMultiGoal(&g, ctx, a, goals);
}

int main() {
  // by-state graph
  Graph<S, double> g;
  S a{1}, b{2}, c{3};
  g.AddEdge(a, b, 1.0); g.AddUndirectedEdge(b, c, 2.0);
  g.FindVertex(a); const auto& cg = g; cg.FindVertex(a); g.HasVertex(a); g.GetNeighbors(a);
  g.GetVertex(a); cg.GetVertex(a); g.RemoveVertexWithResult(S{9}); g.RemoveVertex(S{9});
  g.FindVertex(1)->FindEdge(b); cg.FindVertex(1)->FindEdge(b); cg.FindVertex(1)->CheckNeighbour(b); cg.FindVertex(1)->CheckNeighbour(int64_t{2});
  SearchContext<S, double> ctx;
  AllSearches(g, ctx, a, c);
  AllSearches(g, ctx, int64_t{1}, int64_t{3});
  auto hd = [](const S& x, const S& y) { return static_cast<double>(x.id > y.id ? x.id - y.id : y.id - x.id) * 0.0; };
  std::vector<S> goals{c, a};
  AStar::Search(g, ctx, a, c, hd); AStar::Search(&g, ctx, a, c, hd); AStar::Search(g, a, c, hd); AStar::Search(&g, a, c, hd);
  AStar::Search(g, ctx, a, c, hd, std::less<double>());
  AStar::SearchWithResult(g, ctx, a, c, hd); AStar::SearchWithResult(&g, ctx, a, c, hd, std::less<double>());
  AStar::SearchWithLimits(g, ctx, a, c, hd, SearchLimits::MaxExpansions(3)); AStar::SearchWithLimits(&g, ctx, a, c, hd, SearchLimits::Timeout(5), std::less<double>());
  Dijkstra::Search(g, ctx, a, c, std::less<double>()); Dijkstra::Search(&g, a, c, std::less<double>());
  Dijkstra::SearchWithResult(g, ctx, a, c, std::less<double>());
  Dijkstra::SearchWithLimits(&g, ctx, a, c, SearchLimits::MaxExpansions(3), std::less<double>());
  Dijkstra::SearchAll(g, ctx, a, std::less<double>()); Dijkstra::SearchMultiGoal(&g, ctx, a, goals, std::less<double>());
  AStar::SearchMultiGoal(g, ctx, a, goals, hd); AStar::SearchMultiGoal(&g, ctx, a, goals, hd);
  {
    auto strat = MakeDijkstraStrategy<S, double, DefaultIndexer<S>>();
    typedef SearchAlgorithm<decltype(strat), S, double, DefaultIndexer<S>> Alg;
    Alg::SearchWithResult(&g, ctx, cg.FindVertex(1), cg.FindVertex(3), strat);
    Alg::SearchWithLimits(&g, ctx, cg.FindVertex(1), cg.FindVertex(3), strat, SearchLimits::MaxExpansions(2));
    auto as = MakeAStarStrategy<S, double, DefaultIndexer<S>>(hd);
    typedef SearchAlgorithm<decltype(as), S, double, DefaultIndexer<S>> AAlg;
    AAlg::SearchWithResult(&g, ctx, cg.FindVertex(1), cg.FindVertex(3), as);
    AAlg::SearchWithLimits(&g, ctx, cg.FindVertex(1), cg.FindVertex(3), as, SearchLimits::MaxExpansions(2));
  }
  // context templates
  ctx.SetGCost(1, 2.0); ctx.GetGCost<double>(1); ctx.SetVertexAttribute(1, "k", 3); ctx.GetVertexAttribute<int>(1, "k");
  ctx.GetVertexAttributeOr<int>(1, "z", 0); ctx.SetContextAttribute("c", 1); ctx.GetContextAttribute<int>("c"); ctx.GetContextAttributeOr<int>("d", 2);
  auto& info = ctx.GetSearchInfo(1);
  info.SetGCost(1.0); info.GetGCost<double>(); info.SetHCost(1.0); info.GetHCost<double>(); info.SetFCost(1.0f); info.GetFCost<float>();
  info.SetAttribute("g_cost", 3); info.GetAttribute<int>("g_cost"); info.GetAttributeOr<double>("g_cost", 0.0);
  ctx.ReconstructPath(&g, 1); double pc = 0; ctx.ReconstructPath(&g, 1, pc);
  // integral state, narrow cost
  Graph<int, short> gi; gi.AddEdge(1, 2, short{1}); gi.AddEdge(2, 3, short{2});
  SearchContext<int, short> ci;
  AllSearches(gi, ci, 1, 3);
  auto hs = [](int, int) { return short{0}; };
  AStar::Search(gi, ci, 1, 3, hs);
  // tree
  Tree<S, double> t; t.AddRoot(a); t.AddEdge(a, b, 1.0); t.AddEdge(b, c, 1.0);
  const Tree<S, double>& ct = t;
  t.GetParentVertex(b); ct.GetParentVertex(b); ct.GetParentVertex(int64_t(2));
  ct.FindVertex(a)->GetNeighbours(); t.GetVertexDepth(c); t.GetChildren(a); t.GetSubtreeSize(a); t.RemoveSubtree(c);
  Dijkstra::Search(t.AsGraph(), a, b);
  // attributes
  AttributeMap m; int v = 3; const int cv = 4; m.SetAttribute("a", v); m.SetAttribute("b", cv); m.SetAttribute("c", 5); m.SetAttribute("s", std::string("x"));
  m.SetAttribute("lit", "text"); m.GetAttribute<std::string>("lit"); ctx.SetVertexAttribute(1, "lit", "text"); ctx.SetContextAttribute("lit", "text"); info.SetAttribute("lit", "text");
  m.GetAttribute<int>("a"); m.GetAttributeOr<int>("q", 1);
  // queue
  DynamicPriorityQueue<QE, QCmp> q; q.Push(QE{1, 2.0}); q.Push(QE{2, 1.0}); q.Push(QE{1, 0.5}); q.Update(QE{2, 0.1}); q.Contains(QE{1, 0}); q.Peek(); q.Pop();
  DynamicPriorityQueue<QE, QCmp> q2(q), q3(std::vector<QE>{{1, 1.0}, {2, 2.0}}); q3 = q2; q3 = std::move(q2);
  std::cout << "ok\n";
  return 0;
}
