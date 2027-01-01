#pragma once
#include "common.hpp"
// ---- Prototype 1: 4.0.0's graph and context; open list and path kept by the caller
struct P1 {
  using It = G::const_vertex_iterator; using Info = Ctx::SearchVertexInfo;
  struct E { double p; It v; Info* i; };
  struct Less { bool operator()(const E& a, const E& b) const { return a.p < b.p || (!(b.p < a.p) && a.v->vertex_id < b.v->vertex_id); } };
  std::vector<E> h; std::vector<Cell> path; std::vector<int64_t> ids; std::size_t n = 0; double cost = 0;
  explicit P1(std::size_t cap) { h.resize(cap + 1); path.reserve(cap); ids.reserve(cap); }
  void Up(std::size_t k, E e) { Less lt; while (k > 1 && lt(e, h[k / 2])) { h[k] = h[k / 2]; *h[k].i->OpenListSlot() = k; k /= 2; } h[k] = e; *e.i->OpenListSlot() = k; }
  void Down(std::size_t k, E e) { Less lt; while (2 * k <= n) { std::size_t c = 2 * k; if (c < n && lt(h[c + 1], h[c])) ++c; if (!lt(h[c], e)) break; h[k] = h[c]; *h[k].i->OpenListSlot() = k; k = c; } h[k] = e; *e.i->OpenListSlot() = k; }
  void Push(E e) { std::size_t s = *e.i->OpenListSlot(); if (s) Up(s, e); else Up(++n, e); }
  E Pop() { E r = h[1]; *r.i->OpenListSlot() = 0; E l = h[n--]; if (n) Down(1, l); return r; }
  bool Search(const G& g, Ctx& c, Cell s, Cell t) {
    for (std::size_t k = 1; k <= n; ++k) *h[k].i->OpenListSlot() = 0; n = 0; c.Reset(); path.clear(); ids.clear();
    It si = g.FindVertex(s), ti = g.FindVertex(t), end = g.vertex_end(); if (si == end || ti == end) return false;
    Info& a = c.GetSearchInfo(si); a.SetGCost(0.0); c.SetStartVertexId(si->vertex_id); Push(E{0.0, si, &a}); bool ok = false;
    while (n) { E u = Pop(); u.i->SetChecked(true); if (u.v == ti) { ok = true; break; } double gu = u.i->GetGCost();
      for (const auto& e : u.v->edges_to) { It v = g.FindVertex(e.dst->vertex_id); Info& i = c.GetSearchInfo(v); if (i.GetChecked()) continue;
        double d = gu + e.cost; if (d < i.GetGCost()) { i.SetGCost(d); i.SetParent(u.v->vertex_id); Push(E{d, v, &i}); } } }
    if (!ok) return false; cost = c.GetGCost(ti->vertex_id);
    for (int64_t id = ti->vertex_id;; id = c.GetParent(id)) { ids.push_back(id); if (id == si->vertex_id) break; }
    for (std::size_t k = ids.size(); k-- > 0;) path.push_back(g.FindVertex(ids[k])->state); return true; }
};
// ---- Prototype 2: a flat copy of the graph, every array sized when it is made
struct Flat {
  std::vector<int64_t> id; std::vector<Cell> state; std::vector<int32_t> off, to; std::vector<double> w;
  explicit Flat(const G& g) {
    for (auto it = g.vertex_begin(); it != g.vertex_end(); ++it) id.push_back(it->vertex_id); std::sort(id.begin(), id.end());
    off.push_back(0); for (int64_t v : id) { auto it = g.FindVertex(v); state.push_back(it->state); for (const auto& e : it->edges_to) { to.push_back(Index(e.dst->vertex_id)); w.push_back(e.cost); } off.push_back(int32_t(to.size())); } }
  int32_t Index(int64_t v) const { auto p = std::lower_bound(id.begin(), id.end(), v); return p != id.end() && *p == v ? int32_t(p - id.begin()) : -1; }
};
struct P2 {
  struct Node { double g; int32_t parent; uint32_t stamp; int32_t slot; bool done; };
  struct E { double p; int32_t v; };
  std::vector<Node> nd; std::vector<E> h; std::vector<Cell> path; uint32_t gen = 0; int32_t n = 0; double cost = 0; std::size_t expanded = 0;
  explicit P2(const Flat& f) : nd(f.id.size(), Node{0, -1, 0, 0, false}), h(f.id.size() + 1) { path.reserve(f.id.size()); }
  static bool Lt(const E& a, const E& b) { return a.p < b.p || (a.p == b.p && a.v < b.v); }
  void Up(int32_t k, E e) { while (k > 1 && Lt(e, h[k / 2])) { h[k] = h[k / 2]; nd[h[k].v].slot = k; k /= 2; } h[k] = e; nd[e.v].slot = k; }
  void Down(int32_t k, E e) { while (2 * k <= n) { int32_t c = 2 * k; if (c < n && Lt(h[c + 1], h[c])) ++c; if (!Lt(h[c], e)) break; h[k] = h[c]; nd[h[k].v].slot = k; k = c; } h[k] = e; nd[e.v].slot = k; }
  template <class Stop> bool Search(const Flat& f, Cell s, Cell t, Stop stop) {
    if (++gen == 0) { for (auto& x : nd) x.stamp = 0; gen = 1; } n = 0; path.clear(); expanded = 0;
    int32_t a = f.Index(s.id), b = f.Index(t.id); if (a < 0 || b < 0) return false;
    nd[a] = Node{0.0, -1, gen, 0, false}; Up(++n, E{0.0, a}); bool ok = false; std::size_t steps = 0;
    while (n) { E u = h[1]; E l = h[n--]; if (n) Down(1, l); Node& U = nd[u.v]; U.done = true; U.slot = 0; ++expanded; if (u.v == b) { ok = true; break; }
      for (int32_t k = f.off[u.v]; k < f.off[u.v + 1]; ++k) { if (stop(++steps)) return false; int32_t v = f.to[k]; Node& V = nd[v]; double d = U.g + f.w[k];
        if (V.stamp != gen) V = Node{d, u.v, gen, 0, false}; else if (V.done || !(d < V.g)) continue; else { V.g = d; V.parent = u.v; }
        if (V.slot) Up(V.slot, E{d, v}); else Up(++n, E{d, v}); } }
    if (!ok) return false; cost = nd[b].g; for (int32_t v = b; v >= 0; v = nd[v].parent) path.push_back(f.state[v]); std::reverse(path.begin(), path.end()); return true; }
};
struct Never { bool operator()(std::size_t) const { return false; } };
