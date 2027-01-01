/*
 * search_context.hpp
 *
 * Created on: 2025
 * Description: Thread-safe search context for externalizing search state
 *
 * Copyright (c) 2021 Ruixiang Du (rdu)
 *
 * THREAD SAFETY MODEL:
 * ====================
 * SearchContext enables thread-safe concurrent searches on a shared graph.
 *
 * Safe patterns:
 *   - Multiple threads can search the SAME graph concurrently
 *   - Each thread MUST have its own SearchContext instance
 *   - A search strategy CAN be shared across threads: a search changes
 *     nothing in it. It holds a comparator, and AStarStrategy a heuristic,
 *     which must themselves be safe to call from several threads
 *   - The graph MUST be read-only during concurrent searches
 *
 * Unsafe patterns:
 *   - Sharing a SearchContext across threads (data races)
 *   - Modifying the graph while searches are in progress (undefined behavior)
 *
 * Example (correct multi-threaded usage):
 *   const auto* graph = build_graph();  // Graph is immutable after this
 *   std::vector<std::thread> threads;
 *   for (int i = 0; i < NUM_THREADS; ++i) {
 *       threads.emplace_back([&graph, start, goal]() {
 *           try {
 *               SearchContext<...> context;  // Each thread has its own context
 *               auto path = Dijkstra::Search(graph, context, start, goal);
 *           } catch (const std::exception& e) {
 *               // An exception that leaves a std::thread ends the program
 *           }
 *       });
 *   }
 *   for (auto& t : threads) t.join();
 *
 * A context allocates one entry for each vertex it meets for the first
 * time, and keeps the entries through Reset(), also for a vertex the graph
 * has removed. On a graph that gets new vertex ids for as long as the
 * program runs, call Clear() from time to time, or the context grows
 * without a bound: docs/guides/performance.md. A search on a context that
 * an earlier search has filled allocates no entry for a vertex the earlier
 * one met. That page, "Reserving", has what it still allocates, and what the
 * types of the program add.
 */

#ifndef XMOTION_GRAPH_SEARCH_SEARCH_CONTEXT_HPP
#define XMOTION_GRAPH_SEARCH_SEARCH_CONTEXT_HPP

#include <unordered_map>
#include <limits>
#include <vector>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <type_traits>
#include <utility>
#include <cstddef>
#include <cstdint>
#include "graph/exceptions.hpp"
#include "graph/attributes.hpp"
#include "graph/graph.hpp"  // SearchContext names the iterators of a Graph
#include "graph/impl/cost_checks.hpp"
#include "graph/impl/default_indexer.hpp"
#include "graph/impl/storage_checks.hpp"

namespace xmotion {

/**
 * @brief Traits for providing default cost values for different types
 * 
 * Default implementation for arithmetic types uses std::numeric_limits::max().
 * For custom cost types, specialize this template explicitly. A program may
 * specialize it for an arithmetic type as well, to choose another value.
 *
 * An arithmetic cost type, here and in the comments and docs of the library,
 * is float, double, long double or an integer type:
 * cost_checks::IsCheckedNumber. For such a type Dijkstra and A* check the
 * costs they meet. Any other type is a custom cost type: a class, and also
 * a type of the compiler's own beyond those, such as `__float128` of GCC,
 * whatever std::is_arithmetic says of it.
 * Declare a specialization before the first use of a graph or a search with
 * that cost type, in every file of the program that uses the type: the
 * program is ill-formed otherwise, and no compiler has to say so.
 *
 * infinity() is the cost of a vertex that no path has reached. The cost of
 * every path must be smaller: Dijkstra and A* do not find a path whose cost
 * is infinity() itself.
 * 
 * Example specialization, inside namespace xmotion:
 * namespace xmotion {
 * template<>
 * struct CostTraits<MyCustomCost> {
 *     static MyCustomCost infinity() { return MyCustomCost::max(); }
 * };
 * }
 */
template<typename T>
struct CostTraits {
    static T infinity() {
        // For the types the library takes as numbers, use numeric_limits
        static_assert(cost_checks::IsCheckedNumber<T>::value,
            "CostTraits<T>::infinity() must be specialized for a cost type that is not "
            "float, double, long double or an integer type. "
            "Specialize CostTraits<YourType> and give it a static infinity().");
        return (std::numeric_limits<T>::max)();
    }
};

/**
 * @brief Type alias for search result paths
 * @tparam State The state type stored in the path
 */
template <typename State>
using Path = std::vector<State>;

/**
 * @brief Rich search result with path, cost, and diagnostics
 *
 * Provides more information than just the path for robotics applications:
 * - Total path cost for comparing alternatives
 * - Nodes expanded for tuning heuristics
 * - Success/failure status
 *
 * @tparam State The state type stored in the path
 * @tparam Cost The cost type (defaults to double)
 */
template <typename State, typename Cost = double>
struct PathResult {
    /// The states from the start to the goal. With a strategy of the caller's
    /// the path ends at the vertex at which IsGoalReached() was true.
    Path<State> path;
    /// Sum of the costs of the edges along `path`. `Cost{}` when `found` is
    /// false, which is also the cost of a path from a vertex to itself.
    Cost total_cost{};
    size_t nodes_expanded{0};   ///< Number of vertex expansions of the search
    bool found{false};          ///< True if a valid path was found

    /// True if SearchWithLimits stopped at a limit before it reached the goal
    /// or ran out of vertices. The search was not completed: a path may
    /// exist although `found` is false.
    bool limit_reached{false};

    /// True if a path was found. Explicit: use it in a condition.
    explicit operator bool() const noexcept { return found; }

    /// Check if the path holds no state: no path was found. The path from a
    /// start to itself holds one state and is not empty.
    bool empty() const noexcept { return path.empty(); }

    /// Get path length (number of waypoints)
    size_t size() const noexcept { return path.size(); }
};

/**
 * @brief Multi-goal search result with path, cost, and goal identification
 *
 * Holds what PathResult holds, except limit_reached, and says which goal
 * was reached when searching for the nearest of several goals. It is a type
 * of its own and does not convert to PathResult.
 *
 * @tparam State The state type stored in the path
 * @tparam Cost The cost type (defaults to double)
 */
template <typename State, typename Cost = double>
struct MultiGoalResult {
    Path<State> path;           ///< Sequence of states from start to reached goal
    /// Sum of the costs of the edges along `path`. `Cost{}` when `found` is
    /// false, which is also the cost of a path from a vertex to itself.
    Cost total_cost{};
    size_t nodes_expanded{0};   ///< Number of vertex expansions of the search
    bool found{false};          ///< True if any goal was reached
    int64_t goal_vertex_id{-1}; ///< Vertex ID of the reached goal; -1 if not found, and `found` tells that from a goal of id -1
    size_t goal_index{0};       ///< Index in the goals vector (valid only if found)

    /// True if a path was found. Explicit: use it in a condition.
    explicit operator bool() const noexcept { return found; }

    /// Check if path is empty
    bool empty() const noexcept { return path.empty(); }

    /// Get path length
    size_t size() const noexcept { return path.size(); }
};

namespace traversal {

/// Every search entry point that takes a graph pointer calls this once it
/// has reset its context, and SearchContext::ReconstructPath() before
/// anything else. "No graph" is an error of the caller's and not "no path".
/// @throws InvalidArgumentError if the pointer is null
template <typename GraphType>
inline void RequireGraph(const GraphType* graph) {
    if (graph == nullptr) {
        throw InvalidArgumentError("Graph pointer cannot be null");
    }
}

}  // namespace traversal

/**
 * @brief Search termination limits for real-time systems
 *
 * Bounds the number of expansions or the duration of a search. A search that
 * reaches a limit returns no path and sets PathResult::limit_reached. The
 * duration is checked after the start vertex, then once every 100
 * expansions, and once every 100 edges the search looks at. A search can
 * run past its timeout by the time 100 expansions and 100 edges take. DFS
 * counts an edge only if it leads to a vertex the search has reached, and
 * counts a step back to the parent as an edge. See docs/adr/0022.
 *
 * That bound is on the steps of the search. It leaves out the memory of the
 * search, whose handling takes a time that grows with the vertices met: a
 * container that is full moves what it holds, and the containers are freed
 * before the search returns. Reserve() avoids it for the table of the
 * context and its list of met vertices only. A context that an earlier
 * search has filled avoids it for the same two, the list only up to the
 * number of vertices one search has met. The bound also leaves out the path: a search that has reached its goal looks for each edge of
 * the path among the edges of its vertex, which takes a time that grows
 * with the number of those edges. For a deadline that must be met, measure
 * on the graph with the most vertices and edges, and give a shorter timeout.
 *
 * The duration counts from the start of the search itself. A search first
 * resets its context, which takes time in proportion to what the search
 * before it touched, and that time is not counted.
 *
 * A limit is a number, and zero is a number: with a limit of zero no
 * expansion or no time is left. A limit that is not set holds kNoLimit.
 * A search asks its limits only after it has expanded its start vertex. So
 * Dijkstra, AStar, BFS and DFS find a goal that is their start whatever the
 * limits, and a search with a limit of zero stops after that one expansion. A search whose start
 * is not in the graph expands nothing, and so does a search of Dijkstra,
 * AStar, BFS or DFS, or a SearchMultiGoal of SearchAlgorithm, for goals of
 * which none is in the graph. A timeout can stop a search among the edges of
 * a vertex, the start included; the vertex is then counted as expanded.
 *
 * Timeout() and MaxExpansions() take a negative number, such as the time
 * left to a deadline that has passed, as 0 where the argument itself is of
 * a signed integer type. See docs/adr/0028. They cannot do so for the
 * difference of two unsigned numbers, which wraps around to a very large
 * one: compare before the subtraction, as in
 * SearchLimits::Timeout(now < deadline ? deadline - now : 0). An argument
 * of any other type is converted to size_t, and so is a number assigned to
 * a field; do not rely on the limit that a negative one gives. It is a very
 * large one for a class that converts to an integer, such as
 * std::atomic<int>: pass its load().
 */
struct SearchLimits {
    /// The value of a limit that is not set: the largest size_t
    enum : size_t { kNoLimit = static_cast<size_t>(-1) };

    /// Maximum number of vertex expansions, or kNoLimit
    size_t max_expansions;

    /// Time for the steps of the search in milliseconds, or kNoLimit. The
    /// call can take longer, as said above.
    size_t timeout_ms;

    /// A search without limits. Assign a field to set a limit; the
    /// factories below set one each.
    SearchLimits() : max_expansions(kNoLimit), timeout_ms(kNoLimit) {}

    /// Check if any limits are set
    bool HasLimits() const noexcept {
        return max_expansions != kNoLimit || timeout_ms != kNoLimit;
    }

    /// Factory for unlimited search
    static SearchLimits Unlimited() noexcept {
        return SearchLimits();
    }

    /// Factory for expansion-limited search
    static SearchLimits MaxExpansions(size_t n) noexcept {
        SearchLimits limits;
        limits.max_expansions = n;
        return limits;
    }

    /// The same for a signed integer: a negative one is a limit of 0
    template <typename Integer,
              typename std::enable_if<std::is_integral<Integer>::value &&
                                          std::is_signed<Integer>::value,
                                      int>::type = 0>
    static SearchLimits MaxExpansions(Integer n) noexcept {
        return MaxExpansions(n < 0 ? size_t{0} : static_cast<size_t>(n));
    }

    /// Factory for time-limited search. The call can take longer, as said
    /// above.
    static SearchLimits Timeout(size_t ms) noexcept {
        SearchLimits limits;
        limits.timeout_ms = ms;
        return limits;
    }

    /// The same for a signed integer: a negative one is a limit of 0
    template <typename Integer,
              typename std::enable_if<std::is_integral<Integer>::value &&
                                          std::is_signed<Integer>::value,
                                      int>::type = 0>
    static SearchLimits Timeout(Integer ms) noexcept {
        return Timeout(ms < 0 ? size_t{0} : static_cast<size_t>(ms));
    }
};

/**
 * @brief Thread-local search context that externalizes search state from vertices
 * 
 * This class manages search algorithm state (costs, flags, parent pointers) 
 * separately from the graph structure, enabling thread-safe concurrent searches
 * on the same graph.
 * 
 * @tparam State The state type used in the graph
 * @tparam Transition The transition/cost type used in edges (default double)
 * @tparam StateIndexer The indexer functor for state types (default
 *         DefaultIndexer<State>). The defaults are those of Graph, so
 *         SearchContext<State> is the context of a Graph<State>.
 */
template <typename State, typename Transition = double,
          typename StateIndexer = DefaultIndexer<State>>
class SearchContext {
public:
  using GraphType = Graph<State, Transition, StateIndexer>;
  using vertex_iterator = typename GraphType::vertex_iterator;
  using const_vertex_iterator = typename GraphType::const_vertex_iterator;
  using VertexId = int64_t;

  /**
   * @brief Search information for a single vertex
   *
   * Holds what a search writes for a vertex. The six fields of a search
   * (checked, in open list, parent, and the g, h and f cost) are kept in
   * place. The functions named for a field, such as GetGCost() and
   * SetGCost(), look nothing up and allocate nothing of their own for a value
   * of the field's own type, except that a write removes a value of another
   * type that the caller has stored under the field's name. A cost adds what
   * it allocates itself.
   * `attributes` holds what a caller sets under a name of its own.
   *
   * A field that was never set is "unset": it reads as false, -1 or
   * CostTraits<T>::infinity(), and the attribute functions do not list it.
   *
   * A vertex has a parent when its parent field is set. Any id is the id of
   * a vertex, -1 included, so HasParent() and not the value of GetParent()
   * tells whether there is one.
   *
   * The six fields are also reachable by name through the attribute
   * functions, under "is_checked", "is_in_openlist", "parent_id", "g_cost",
   * "h_cost" and "f_cost". A value of another type set under one of these
   * names is kept as an attribute, and the field then reads as unset.
   *
   * Transition must be default-constructible and copy-assignable.
   * See docs/adr/0008.
   */
  struct SearchVertexInfo {
    // Attributes set by name. Null until the first one is set.
    std::unique_ptr<AttributeMap> attributes;

    SearchVertexInfo() = default;

    SearchVertexInfo(const SearchVertexInfo& other) { CopyFrom(other); }

    SearchVertexInfo& operator=(const SearchVertexInfo& other) {
      if (this != &other) {
        CopyFrom(other);
      }
      return *this;
    }

    // A move takes the fields and the attributes and leaves the source with
    // every field unset.
    SearchVertexInfo(SearchVertexInfo&& other) { MoveFrom(other); }

    SearchVertexInfo& operator=(SearchVertexInfo&& other) {
      if (this != &other) {
        MoveFrom(other);
      }
      return *this;
    }

    /// Unsets every field and removes every attribute. The attribute map, if
    /// there is one, stays allocated for reuse.
    void Reset() {
      set_ = 0;
      in_map_ = 0;
      checked_ = false;
      in_openlist_ = false;
      parent_ = -1;
      if (attributes) {
        attributes->ClearAttributes();
      }
    }

    // === THE SIX SEARCH FIELDS ===

    bool GetChecked() const { return checked_; }

    void SetChecked(bool checked) {
      checked_ = checked;
      MarkSet(kChecked);
    }

    bool GetInOpenList() const { return in_openlist_; }

    void SetInOpenList(bool in_list) {
      in_openlist_ = in_list;
      MarkSet(kInOpenList);
    }

    // Cost values, in the cost type of the context. A cost that was never
    // set reads as CostTraits<Transition>::infinity(). A setter converts
    // its argument to the cost type, so SetGCost(0) sets a cost of zero in
    // a context of double costs.
    Transition GetGCost() const { return GetCost(kGCost, g_cost_); }
    void SetGCost(const Transition& cost) { SetCost(kGCost, g_cost_, cost); }

    Transition GetHCost() const { return GetCost(kHCost, h_cost_); }
    void SetHCost(const Transition& cost) { SetCost(kHCost, h_cost_, cost); }

    Transition GetFCost() const { return GetCost(kFCost, f_cost_); }
    void SetFCost(const Transition& cost) { SetCost(kFCost, f_cost_, cost); }

    // The same costs with the type named. With the cost type of the context
    // these are the functions above. With another T they read the attribute
    // of that type that SetAttribute() stored under "g_cost", "h_cost" or
    // "f_cost", or CostTraits<T>::infinity() if there is none.
    template<typename T>
    T GetGCost() const {
      return GetCost<T>(kGCost, g_cost_, std::is_same<T, Transition>());
    }

    template<typename T>
    T GetHCost() const {
      return GetCost<T>(kHCost, h_cost_, std::is_same<T, Transition>());
    }

    template<typename T>
    T GetFCost() const {
      return GetCost<T>(kFCost, f_cost_, std::is_same<T, Transition>());
    }

    /// @return The parent, or -1 for a vertex without one. A vertex of id
    ///         -1 can be a parent: HasParent() tells the two apart.
    VertexId GetParent() const { return parent_; }

    /// Whether the vertex has a parent
    bool HasParent() const noexcept { return (set_ & kParent) != 0; }

    /// Gives the vertex a parent. Every id names a vertex, -1 included.
    void SetParent(VertexId parent) {
      parent_ = parent;
      MarkSet(kParent);
    }

    /// Leaves the vertex without a parent
    void ClearParent() noexcept { Unset(kParent); }

    /// Where the open list of a search keeps this vertex's slot number. For
    /// the open list alone, which sets it back to 0 when the vertex leaves
    /// it and when the search returns. A search that an exception ended may
    /// leave a number; an open list uses a number only after checking it
    /// against its own record, so a later search ignores it. The number
    /// belongs to this object: a copy, a move and Reset() leave it as it
    /// is. See docs/adr/0012.
    std::size_t* OpenListSlot() noexcept { return &open_list_slot_; }
    const std::size_t* OpenListSlot() const noexcept { return &open_list_slot_; }

    // === ATTRIBUTES BY NAME ===

    template<typename T>
    void SetAttribute(const std::string& key, const T& value) {
      const unsigned char field = FieldOf(key);
      if (field != 0 && AssignField(field, value)) {
        MarkSet(field);
        return;
      }
      if (!attributes) {
        attributes.reset(new AttributeMap());
      }
      attributes->SetAttribute(key, value);
      if (field != 0) {
        // Another type under a field's name: the map holds it. The field
        // is unset only now, so that it keeps its value if the map could
        // not take the new one.
        Unset(field);
        in_map_ |= field;
      }
    }

    template<typename T>
    const T& GetAttribute(const std::string& key) const {
      const unsigned char field = FieldOf(key);
      if ((set_ & field) != 0) {
        const T* value = FieldAs<T>(field);
        if (value == nullptr) {
          throw std::bad_cast();
        }
        return *value;
      }
      if (!attributes) {
        throw std::out_of_range("No attributes set on this vertex");
      }
      return attributes->GetAttribute<T>(key);
    }

    template<typename T>
    T GetAttributeOr(const std::string& key, const T& default_value) const {
      const unsigned char field = FieldOf(key);
      if ((set_ & field) != 0) {
        const T* value = FieldAs<T>(field);
        return value != nullptr ? *value : default_value;
      }
      if (!attributes) {
        return default_value;
      }
      return attributes->GetAttributeOr(key, default_value);
    }

    bool HasAttribute(const std::string& key) const {
      if ((set_ & FieldOf(key)) != 0) {
        return true;
      }
      return attributes && attributes->HasAttribute(key);
    }

    bool RemoveAttribute(const std::string& key) {
      const unsigned char field = FieldOf(key);
      if ((set_ & field) != 0) {
        Unset(field);
        return true;
      }
      in_map_ &= static_cast<unsigned char>(~field);
      return attributes && attributes->RemoveAttribute(key);
    }

    std::vector<std::string> GetAttributeKeys() const {
      std::vector<std::string> keys;
      if (attributes) {
        keys = attributes->GetAttributeKeys();
      }
      for (unsigned char field = 1; field <= kFCost;
           field = static_cast<unsigned char>(field << 1)) {
        if ((set_ & field) != 0) {
          keys.push_back(NameOf(field));
        }
      }
      return keys;
    }

   private:
    // One bit per field, in `set_` and `in_map_`
    enum : unsigned char {
      kChecked = 1,
      kInOpenList = 2,
      kParent = 4,
      kGCost = 8,
      kHCost = 16,
      kFCost = 32
    };

    /// The bit of the field with this name, or 0 for any other name
    static unsigned char FieldOf(const std::string& key) {
      switch (key.size()) {
        case 6:
          if (key == "g_cost") return kGCost;
          if (key == "h_cost") return kHCost;
          if (key == "f_cost") return kFCost;
          return 0;
        case 9:
          return key == "parent_id" ? kParent : 0;
        case 10:
          return key == "is_checked" ? kChecked : 0;
        case 14:
          return key == "is_in_openlist" ? kInOpenList : 0;
        default:
          return 0;
      }
    }

    static const char* NameOf(unsigned char field) {
      switch (field) {
        case kChecked: return "is_checked";
        case kInOpenList: return "is_in_openlist";
        case kParent: return "parent_id";
        case kGCost: return "g_cost";
        case kHCost: return "h_cost";
        default: return "f_cost";
      }
    }

    /// Marks a field as set. A value of another type that the map held
    /// under the field's name goes, so that a name has one value.
    void MarkSet(unsigned char field) {
      set_ |= field;
      if ((in_map_ & field) != 0) {
        // `attributes` is public, so a caller may have reset it
        if (attributes) {
          attributes->RemoveAttribute(NameOf(field));
        }
        in_map_ &= static_cast<unsigned char>(~field);
      }
    }

    void Unset(unsigned char field) {
      set_ &= static_cast<unsigned char>(~field);
      if (field == kChecked) checked_ = false;
      if (field == kInOpenList) in_openlist_ = false;
      if (field == kParent) parent_ = -1;
    }

    Transition GetCost(unsigned char field, const Transition& member) const {
      // Not with ?:, which would bring the cost to a type common to both:
      // infinity() may return another number, which need not hold the cost
      if ((set_ & field) != 0) {
        return member;
      }
      return CostTraits<Transition>::infinity();
    }

    template<typename T>
    T GetCost(unsigned char field, const Transition& member,
              std::true_type) const {
      return GetCost(field, member);
    }

    template<typename T>
    T GetCost(unsigned char field, const Transition&, std::false_type) const {
      return GetAttributeOr<T>(NameOf(field), CostTraits<T>::infinity());
    }

    void SetCost(unsigned char field, Transition& member,
                 const Transition& cost) {
      member = cost;
      MarkSet(field);
    }

    template<typename Member, typename T>
    static bool Assign(Member& member, const T& value, std::true_type) {
      member = value;
      return true;
    }

    template<typename Member, typename T>
    static bool Assign(Member&, const T&, std::false_type) {
      return false;
    }

    /// Writes `value` to the field if T is the field's type
    template<typename T>
    bool AssignField(unsigned char field, const T& value) {
      switch (field) {
        case kChecked:
          return Assign(checked_, value, std::is_same<T, bool>());
        case kInOpenList:
          return Assign(in_openlist_, value, std::is_same<T, bool>());
        case kParent:
          return Assign(parent_, value, std::is_same<T, VertexId>());
        case kGCost:
          return Assign(g_cost_, value, std::is_same<T, Transition>());
        case kHCost:
          return Assign(h_cost_, value, std::is_same<T, Transition>());
        default:
          return Assign(f_cost_, value, std::is_same<T, Transition>());
      }
    }

    template<typename T, typename Member>
    static const T* Pointer(const Member& member, std::true_type) {
      // A cost type may overload unary operator&
      return std::addressof(member);
    }

    template<typename T, typename Member>
    static const T* Pointer(const Member&, std::false_type) {
      return nullptr;
    }

    /// The field as a T, or null if T is not the field's type
    template<typename T>
    const T* FieldAs(unsigned char field) const {
      switch (field) {
        case kChecked:
          return Pointer<T>(checked_, std::is_same<T, bool>());
        case kInOpenList:
          return Pointer<T>(in_openlist_, std::is_same<T, bool>());
        case kParent:
          return Pointer<T>(parent_, std::is_same<T, VertexId>());
        case kGCost:
          return Pointer<T>(g_cost_, std::is_same<T, Transition>());
        case kHCost:
          return Pointer<T>(h_cost_, std::is_same<T, Transition>());
        default:
          return Pointer<T>(f_cost_, std::is_same<T, Transition>());
      }
    }

    void CopyFieldsFrom(const SearchVertexInfo& other) {
      // The costs come first: their assignment can throw. The flags then
      // still say which fields this info holds and which names its map does.
      g_cost_ = other.g_cost_;
      h_cost_ = other.h_cost_;
      f_cost_ = other.f_cost_;
      set_ = other.set_;
      in_map_ = other.in_map_;
      checked_ = other.checked_;
      in_openlist_ = other.in_openlist_;
      parent_ = other.parent_;
    }

    void CopyFrom(const SearchVertexInfo& other) {
      // The copy of the attributes can run out of memory. It comes before
      // the first change, so that when it fails the assignment has changed
      // nothing. A cost type whose own copy assignment throws leaves the
      // costs assigned before it changed, and nothing else.
      std::unique_ptr<AttributeMap> copy;
      if (other.attributes) {
        copy.reset(new AttributeMap(*other.attributes));
      }
      CopyFieldsFrom(other);
      attributes = std::move(copy);
    }

    void MoveFrom(SearchVertexInfo& other) {
      CopyFieldsFrom(other);
      attributes = std::move(other.attributes);
      other.Reset();
    }

    unsigned char set_ = 0;     ///< fields that hold a value
    unsigned char in_map_ = 0;  ///< field names the map holds as another type
    bool checked_ = false;
    bool in_openlist_ = false;
    VertexId parent_ = -1;
    std::size_t open_list_slot_ = 0;  ///< see OpenListSlot()
    Transition g_cost_{};
    Transition h_cost_{};
    Transition f_cost_{};
  };

private:
  /// A vertex's search information, and whether touched_ lists it
  struct Slot {
    SearchVertexInfo info;
    bool listed = false;
  };

  /// Map from vertex ID to search information. Entries are kept across
  /// Reset(), so a reused context allocates no map nodes for vertices it has
  /// seen before.
  std::unordered_map<VertexId, Slot> search_data_;

  /// The slots handed out for writing since the last Reset(). Reset() clears
  /// these and no others, so its cost follows the last search and not the
  /// largest one. A pointer to a map element stays valid when the map
  /// rehashes. See docs/adr/0005-reset-clears-what-the-last-search-touched.md.
  std::vector<Slot*> touched_;

  /// Context-level attributes for algorithm-specific state
  /// This provides thread-safe storage for data that needs to be per-search, not per-vertex
  std::unique_ptr<AttributeMap> context_attributes_;

  /// The start vertex of the search, set by the search when it begins.
  /// Read only while has_start_vertex_ is true: every id names a vertex.
  VertexId start_vertex_id_ = -1;
  bool has_start_vertex_ = false;

  /// Number of vertex expansions of the current or last search
  /// Useful for diagnostics and heuristic tuning
  size_t nodes_expanded_ = 0;

  /// Flag indicating multi-goal search mode
  /// When true, strategies should not dereference goal_vertex (it may be vertex_end())
  bool is_multi_goal_search_ = false;

  /// Default reserve size for moderate-sized graphs
  static constexpr size_t DEFAULT_RESERVE_SIZE = 1000;

  /// Leaves a moved-from context empty
  void ClearAfterMove() noexcept {
    search_data_.clear();
    touched_.clear();
    context_attributes_.reset();
    start_vertex_id_ = -1;
    has_start_vertex_ = false;
    nodes_expanded_ = 0;
    is_multi_goal_search_ = false;
  }

public:
  /**
   * @brief Default constructor with default memory optimization
   *
   * Reserves hash buckets for 1000 vertices; see Reserve() for what that
   * does and does not avoid.
   */
  SearchContext() {
    Reserve(DEFAULT_RESERVE_SIZE);
  }

  /**
   * @brief Constructor that reserves hash buckets for a number of vertices
   *
   * See Reserve() for what that does and does not avoid.
   *
   * @param reserve_size Number of vertices to reserve buckets for
   */
  explicit SearchContext(size_t reserve_size) {
    Reserve(reserve_size);
  }

  /// A moved-from context is empty and can be used again. The moves are
  /// written out because the standard leaves a moved-from map unspecified,
  /// and touched_ must never point into a map that still holds entries it
  /// does not list.
  SearchContext(SearchContext&& other) noexcept
      : search_data_(std::move(other.search_data_)),
        touched_(std::move(other.touched_)),
        context_attributes_(std::move(other.context_attributes_)),
        start_vertex_id_(other.start_vertex_id_),
        has_start_vertex_(other.has_start_vertex_),
        nodes_expanded_(other.nodes_expanded_),
        is_multi_goal_search_(other.is_multi_goal_search_) {
    other.ClearAfterMove();
  }

  SearchContext& operator=(SearchContext&& other) noexcept {
    if (this != &other) {
      search_data_ = std::move(other.search_data_);
      touched_ = std::move(other.touched_);
      context_attributes_ = std::move(other.context_attributes_);
      start_vertex_id_ = other.start_vertex_id_;
      has_start_vertex_ = other.has_start_vertex_;
      nodes_expanded_ = other.nodes_expanded_;
      is_multi_goal_search_ = other.is_multi_goal_search_;
      other.ClearAfterMove();
    }
    return *this;
  }

  /**
   * @brief Reserve hash buckets, and room in the list of touched entries,
   *        for a number of vertices
   *
   * This keeps the table from rehashing until it holds entries for more
   * than n vertices, those of earlier searches included: for n vertices
   * the context has not met, give Size() + n. A table that has grown larger,
   * or that was made for more, can become smaller, but not too small for
   * the entries it holds.
   *
   * It does not keep a search from allocating: each vertex met for the first
   * time still gets an entry of its own. An earlier search that met the
   * vertex has made its entry, and so does a call of the non-const
   * GetSearchInfo(). docs/guides/real_time_planning.md shows how to make
   * the entries of a whole graph before the first search.
   *
   * @param n Number of vertices to reserve for
   */
  void Reserve(size_t n) {
    search_data_.reserve(n);
    touched_.reserve(n);
  }

  /**
   * @brief The number of hash buckets of the context
   * @return How many vertices the context can hold before its table
   *         rehashes, at a load factor of one. Not a count of entries
   *         that are allocated already. The table of a context that was moved
   *         from can rehash at its first entry, also after it was moved on
   *         to another context, until Reserve() is called.
   */
  size_t Capacity() const noexcept {
    return search_data_.bucket_count();
  }

  /**
   * @brief Get the number of nodes expanded in the current/last search
   *
   * Useful for:
   * - Comparing heuristic effectiveness (fewer expansions = better heuristic)
   * - Performance profiling and optimization
   * - Debugging search behavior
   *
   * @return Number of vertex expansions, that of a goal the search ended at
   *         included
   */
  size_t GetNodesExpanded() const noexcept {
    return nodes_expanded_;
  }

  /**
   * @brief Increment the nodes expanded counter
   *
   * Called by a search for each vertex it expands.
   */
  void IncrementNodesExpanded() noexcept {
    ++nodes_expanded_;
  }

  /**
   * @brief Reset the nodes expanded counter to zero
   *
   * Reset() and Clear() set it to zero as well, and every search entry
   * point calls Reset(); none calls this function.
   */
  void ResetNodesExpanded() noexcept {
    nodes_expanded_ = 0;
  }

  /**
   * @brief Check if this is a multi-goal search
   *
   * When true, the goal_vertex a strategy is given names no vertex and
   * must not be dereferenced: the search has several goals.
   *
   * @return True if the last search of this context was for several goals
   *         and started. A search first resets the context, so one that
   *         cannot start leaves false: its graph is null, or its start, or
   *         each of its goals, is not in the graph. Reset() and Clear()
   *         leave false. A move takes the value along, and a context that
   *         was moved from holds false. SetMultiGoalSearch() sets it
   *         directly.
   */
  bool IsMultiGoalSearch() const noexcept {
    return is_multi_goal_search_;
  }

  /**
   * @brief Set multi-goal search mode
   *
   * Called by search algorithms to indicate multi-goal mode.
   * Strategies use this to avoid dereferencing invalid goal iterators.
   *
   * @param is_multi_goal True for multi-goal search, false for single-goal
   */
  void SetMultiGoalSearch(bool is_multi_goal) noexcept {
    is_multi_goal_search_ = is_multi_goal;
  }

  /**
   * @brief Get search information for a vertex
   * @param vertex_id The ID of the vertex
   * @return Reference to search information (creates if doesn't exist)
   */
  SearchVertexInfo& GetSearchInfo(VertexId vertex_id) {
    static_assert(storage_checks::IsAlignedWhenAllocated<Transition>::value,
                  "xmotion::SearchContext: a Transition aligned more "
                  "strictly than std::max_align_t needs aligned allocation, "
                  "which C++17 has: without it the object would be stored "
                  "misaligned. Define XMOTION_GRAPH_ALLOCATION_IS_ALIGNED if "
                  "the program's own operator new aligns for it");
    Slot& slot = search_data_[vertex_id];
    if (!slot.listed) {
      // Listed first, flagged second: if the list cannot grow, the slot
      // stays unflagged and the next call lists it. Flagged and not
      // listed, Reset() would never reach it.
      touched_.push_back(&slot);
      slot.listed = true;
    }
    return slot.info;
  }

  /**
   * @brief Get search information for a vertex (const version)
   * @param vertex_id The ID of the vertex
   * @return Const reference to search information
   * @throws ElementNotFoundError if vertex not found
   */
  const SearchVertexInfo& GetSearchInfo(VertexId vertex_id) const {
    auto it = search_data_.find(vertex_id);
    if (it == search_data_.end()) {
      throw ElementNotFoundError("Vertex", vertex_id);
    }
    return it->second.info;
  }

  /**
   * @brief Check if the context holds an entry for a vertex
   * @param vertex_id The ID of the vertex
   * @return True if the context holds an entry for the vertex. A search
   *         makes one for each vertex it meets, and so does each function of
   *         the context that writes for a vertex id: SetVertexAttribute(),
   *         SetGCost(), SetParent(), and GetSearchInfo() on a context that
   *         is not const. Reset() and the start of a search keep the
   *         entries, so this is also true of a vertex that only an earlier
   *         search met. Clear(), an assignment to the context and a move
   *         out of it remove them.
   */
  bool HasSearchInfo(VertexId vertex_id) const {
    return search_data_.find(vertex_id) != search_data_.end();
  }

  /**
   * @brief Get search information for a vertex iterator
   * @param vertex_it Iterator to the vertex
   * @return Reference to search information
   */
  SearchVertexInfo& GetSearchInfo(vertex_iterator vertex_it) {
    return GetSearchInfo(vertex_it->vertex_id);
  }

  /**
   * @brief Get search information for a const vertex iterator
   * @param vertex_it Const iterator to the vertex
   * @return Reference to search information
   */
  SearchVertexInfo& GetSearchInfo(const_vertex_iterator vertex_it) {
    return GetSearchInfo(vertex_it->vertex_id);
  }

  /**
   * @brief Get search information for a vertex iterator (const version)  
   * @param vertex_it Iterator to the vertex
   * @return Const reference to search information
   * @throws ElementNotFoundError if the context holds no entry for the vertex
   */
  const SearchVertexInfo& GetSearchInfo(vertex_iterator vertex_it) const {
    return GetSearchInfo(vertex_it->vertex_id);
  }

  /**
   * @brief Get search information for a const vertex iterator (const version)  
   * @param vertex_it Const iterator to the vertex
   * @return Const reference to search information
   * @throws ElementNotFoundError if the context holds no entry for the vertex
   */
  const SearchVertexInfo& GetSearchInfo(const_vertex_iterator vertex_it) const {
    return GetSearchInfo(vertex_it->vertex_id);
  }

  /**
   * @brief Clear all search information
   *
   * Leaves what a new context holds: no entry for a vertex, no start
   * vertex, no expanded vertices counted, no context attribute. It frees
   * the entries, which Reset() keeps.
   */
  void Clear() {
    Reset();
    search_data_.clear();
  }

  /**
   * @brief Reset all search information to initial state
   *
   * This keeps the allocated memory but resets values. Its cost grows with
   * the number of vertices handed out by the non-const GetSearchInfo() since
   * the last Reset(), not with the number the context holds. Clearing the
   * attributes of the context, and of each such vertex, takes a time that
   * can grow with the largest number of them it ever held.
   * For complete clearing that removes all entries, use Clear() instead.
   *
   * A reference from GetSearchInfo() is for use until the next Reset() or
   * Clear(). A value written through it after a Reset() is not cleared by
   * later Reset() calls, unless a search or GetSearchInfo() meets the
   * vertex again before them.
   */
  void Reset() {
    for (Slot* slot : touched_) {
      slot->info.Reset();
      slot->listed = false;
    }
    touched_.clear();
    // Clear context-level attributes
    if (context_attributes_) {
      context_attributes_->ClearAttributes();
    }
    // Reset start vertex tracking
    start_vertex_id_ = -1;
    has_start_vertex_ = false;
    // Reset nodes expanded counter
    nodes_expanded_ = 0;
    // Reset multi-goal flag
    is_multi_goal_search_ = false;
    // The map keeps its entries and buckets for the next search
  }

  /**
   * @brief Get the number of entries the context holds
   * @return The number of vertices HasSearchInfo() is true of. Reset() and
   *         the start of a search keep the entries.
   */
  size_t Size() const {
    return search_data_.size();
  }

  /**
   * @brief Check if the context holds no entry
   * @return True if Size() is 0, as in a new context and after Clear().
   *         Reset() keeps the entries.
   */
  bool Empty() const {
    return search_data_.empty();
  }

  // =========================================================================
  // START VERTEX TRACKING (for reliable path reconstruction)
  // =========================================================================

  /**
   * @brief Set the start vertex ID for this search
   *
   * Called by search algorithms during initialization to enable reliable
   * path reconstruction. This avoids the need to iterate through all vertices
   * to find which one has no parent.
   *
   * @param vertex_id The ID of the start vertex. Every id names a vertex,
   *        -1 included.
   */
  void SetStartVertexId(VertexId vertex_id) {
    start_vertex_id_ = vertex_id;
    has_start_vertex_ = true;
  }

  /**
   * @brief Get the start vertex ID
   * @return The start vertex ID, or -1 if not set. A vertex of id -1 can be
   *         the start: HasStartVertex() tells the two apart.
   */
  VertexId GetStartVertexId() const noexcept {
    return start_vertex_id_;
  }

  /**
   * @brief Check if start vertex has been set
   * @return True if a search started, or SetStartVertexId() was called,
   *         since the last Reset() or Clear(). A move takes the start along,
   *         and a context that was moved from has none.
   */
  bool HasStartVertex() const noexcept {
    return has_start_vertex_;
  }

  // =========================================================================
  // CONTEXT-LEVEL ATTRIBUTES (for a caller's or a strategy's own state; no
  // search of the library uses them)
  // =========================================================================

  /**
   * @brief Set a context-level attribute
   *
   * Context-level attributes store algorithm state that is per-search rather
   * than per-vertex. A strategy that keeps such state here, and none in
   * itself, can be shared by concurrent searches.
   *
   * @tparam T Type of the attribute value
   * @param key Attribute name
   * @param value Attribute value
   */
  template<typename T>
  void SetContextAttribute(const std::string& key, const T& value) {
    if (!context_attributes_) {
      context_attributes_.reset(new AttributeMap());
    }
    context_attributes_->SetAttribute(key, value);
  }

  /**
   * @brief Get a context-level attribute
   * @tparam T Expected type of the attribute
   * @param key Attribute name
   * @return Reference to the attribute value, valid until the key is set
   *         again or removed, or the context is assigned to, moved from,
   *         reset, cleared or destroyed
   * @throws std::out_of_range if the key is not set
   * @throws std::bad_cast if the value is not a T
   */
  template<typename T>
  const T& GetContextAttribute(const std::string& key) const {
    if (!context_attributes_) {
      throw std::out_of_range("No context attributes set");
    }
    return context_attributes_->GetAttribute<T>(key);
  }

  /**
   * @brief Get a context-level attribute with default value
   * @tparam T Expected type of the attribute
   * @param key Attribute name
   * @param default_value What to return if no attribute has this name, or
   *        if the attribute under this name holds another type
   * @return Attribute value or default
   */
  template<typename T>
  T GetContextAttributeOr(const std::string& key, const T& default_value) const {
    if (!context_attributes_) {
      return default_value;
    }
    return context_attributes_->GetAttributeOr(key, default_value);
  }

  /**
   * @brief Check if a context-level attribute exists
   * @param key Attribute name
   * @return true if attribute exists
   */
  bool HasContextAttribute(const std::string& key) const {
    return context_attributes_ && context_attributes_->HasAttribute(key);
  }

  /**
   * @brief Adds 1 to a counter kept as a context attribute
   *
   * A counter is a context attribute of type int64_t. One that does not
   * exist counts from 0, so its first call returns 1.
   *
   * @param key Attribute name
   * @return The value after the addition
   * @throws std::bad_cast if the attribute holds a value of another type
   * @throws std::overflow_error if the counter holds the largest int64_t
   *
   * The attribute is unchanged when the call throws.
   */
  int64_t IncrementContextCounter(const std::string& key) {
    const int64_t current =
        HasContextAttribute(key) ? GetContextAttribute<int64_t>(key) : 0;
    if (current == (std::numeric_limits<int64_t>::max)()) {
      throw std::overflow_error("Context counter '" + key +
                                "' holds the largest value of int64_t");
    }
    SetContextAttribute(key, current + 1);
    return current + 1;
  }

  // =========================================================================
  // FLEXIBLE ATTRIBUTE INTERFACE (for new algorithms)
  // =========================================================================

  /**
   * @brief Set a custom attribute for a vertex in the search context
   * @tparam T Type of the attribute value
   * @param vertex_id Vertex identifier
   * @param key Attribute name
   * @param value Attribute value
   */
  template<typename T>
  void SetVertexAttribute(VertexId vertex_id, const std::string& key, const T& value) {
    auto& info = GetSearchInfo(vertex_id);
    info.SetAttribute(key, value);
  }

  /**
   * @brief Get a custom attribute for a vertex in the search context
   * @tparam T Expected type of the attribute
   * @param vertex_id Vertex identifier
   * @param key Attribute name
   * @return Reference to the attribute value, valid until the key is set
   *         again or removed, or the context is assigned to, moved from,
   *         reset, cleared or destroyed
   * @throws ElementNotFoundError if the context holds no entry for the vertex
   * @throws std::out_of_range if the vertex has an entry and the key is not
   *         set for it
   * @throws std::bad_cast if the value is not a T
   */
  template<typename T>
  const T& GetVertexAttribute(VertexId vertex_id, const std::string& key) const {
    const auto& info = GetSearchInfo(vertex_id);
    return info.template GetAttribute<T>(key);
  }

  /**
   * @brief Get a custom attribute with default value
   * @tparam T Expected type of the attribute
   * @param vertex_id Vertex identifier
   * @param key Attribute name
   * @param default_value What to return if no attribute has this name, or
   *        if the attribute under this name holds another type
   * @return Attribute value or default
   */
  template<typename T>
  T GetVertexAttributeOr(VertexId vertex_id, const std::string& key, const T& default_value) const {
    if (!HasSearchInfo(vertex_id)) {
      return default_value;
    }
    const auto& info = GetSearchInfo(vertex_id);
    return info.template GetAttributeOr<T>(key, default_value);
  }

  /**
   * @brief Check if a vertex has a custom attribute
   * @param vertex_id Vertex identifier
   * @param key Attribute name
   * @return true if attribute exists
   */
  bool HasVertexAttribute(VertexId vertex_id, const std::string& key) const {
    if (!HasSearchInfo(vertex_id)) {
      return false;
    }
    const auto& info = GetSearchInfo(vertex_id);
    return info.HasAttribute(key);
  }

  /**
   * @brief Get all custom attribute keys for a vertex
   * @param vertex_id Vertex identifier
   * @return Vector of attribute keys
   */
  std::vector<std::string> GetVertexAttributeKeys(VertexId vertex_id) const {
    if (!HasSearchInfo(vertex_id)) {
      return std::vector<std::string>();
    }
    const auto& info = GetSearchInfo(vertex_id);
    return info.GetAttributeKeys();
  }

  // =========================================================================
  // SHORTCUTS TO THE SEARCH INFO OF A VERTEX
  // =========================================================================

  /// Set the g cost a search keeps for a vertex. The argument is converted
  /// to the cost type of the context.
  void SetGCost(VertexId vertex_id, const Transition& cost) {
    GetSearchInfo(vertex_id).SetGCost(cost);
  }

  /// @return The g cost of the vertex, or CostTraits<Transition>::infinity()
  ///         if it has none
  Transition GetGCost(VertexId vertex_id) const {
    return GetGCost<Transition>(vertex_id);
  }

  /// The g cost with the type named, as SearchVertexInfo::GetGCost<T>()
  /// @return The g cost of the vertex, or CostTraits<T>::infinity() if it
  ///         has none, also where the context holds an entry for the vertex
  template<typename T>
  T GetGCost(VertexId vertex_id) const {
    if (HasSearchInfo(vertex_id)) {
      return GetSearchInfo(vertex_id).template GetGCost<T>();
    }
    return CostTraits<T>::infinity();
  }

  /// Set the parent a search keeps for a vertex
  void SetParent(VertexId vertex_id, VertexId parent_id) {
    GetSearchInfo(vertex_id).SetParent(parent_id);
  }

  /// @return The parent a search keeps for a vertex, or -1 if the vertex
  ///         has none. A vertex of id -1 can be a parent: HasParent() tells
  ///         the two apart.
  VertexId GetParent(VertexId vertex_id) const {
    return HasSearchInfo(vertex_id) ? GetSearchInfo(vertex_id).GetParent() : -1;
  }

  /// @return Whether a search keeps a parent for a vertex
  bool HasParent(VertexId vertex_id) const {
    const auto found = search_data_.find(vertex_id);
    return found != search_data_.end() && found->second.info.HasParent();
  }

  /**
   * @brief Reconstruct path from search results
   *
   * The last search reached a vertex when the vertex has a parent or is the
   * start vertex. What the context held before that search does not count.
   *
   * @pre The graph has not changed since the search. A context describes the
   *      graph as its search saw it, and neither of them records a change.
   *      After a change the result is not part of the interface: it can be
   *      an empty path or the path as it was. The call reads no vertex that
   *      the graph no longer has. See docs/adr/0021, Q27.
   * @param graph Pointer to the graph
   * @param goal_id ID of the goal vertex
   * @return Vector of states representing the path from start to goal;
   *         empty if the last search did not reach the goal
   * @throws InvalidArgumentError if the graph pointer is null
   * @throws DataCorruptionError if the parent links form a cycle
   */
  template<typename PathState = State>
  std::vector<PathState> ReconstructPath(const GraphType* graph, VertexId goal_id) const {
    traversal::RequireGraph(graph);

    std::vector<PathState> path;
    const std::vector<VertexId> vertex_path = PathVertexIds(goal_id);

    // Convert vertex IDs to states and reverse
    path.reserve(vertex_path.size());
    for (auto it = vertex_path.rbegin(); it != vertex_path.rend(); ++it) {
      // Find vertex by ID in the graph using FindVertex method
      auto vertex_it = graph->FindVertex(*it);
      if (vertex_it != graph->vertex_end()) {
        path.push_back(vertex_it->state);
      } else {
        // If vertex not found, path reconstruction failed
        return std::vector<PathState>(); // Return empty path on failure
      }
    }

    return path;
  }

  /**
   * @brief Reconstruct path from search results, with the cost of its edges
   *
   * Returns the path the two-argument form returns, and stores in
   * `path_cost` the sum of the costs of the path's edges. The costs are read
   * from the graph and added from the first edge of the path to the last.
   * An empty path and a path of one vertex cost Transition{}. The sum does
   * not depend on the costs the search kept for a vertex. See docs/adr/0010.
   *
   * Only this form adds costs, so only this form needs operator+ of the
   * cost type.
   *
   * @pre The graph has not changed since the search, as for the
   *      two-argument form. After a change this form can also return the
   *      path as it was with the costs the edges have now, or throw
   *      DataCorruptionError for an edge the graph no longer has.
   * @param graph Pointer to the graph
   * @param goal_id ID of the goal vertex
   * @param path_cost Receives the cost of the path
   * @return Vector of states representing the path from start to goal;
   *         empty if the last search did not reach the goal
   * @throws DataCorruptionError if the parent links form a cycle, or if no
   *         edge joins two consecutive vertices of the path
   * @throws InvalidArgumentError if the graph pointer is null, and for an
   *         integer cost type, if the sum passes the range of the type at
   *         any edge of the path
   */
  template<typename PathState = State>
  std::vector<PathState> ReconstructPath(const GraphType* graph, VertexId goal_id,
                                         Transition& path_cost) const {
    traversal::RequireGraph(graph);

    path_cost = Transition{};
    std::vector<PathState> path;
    const std::vector<VertexId> vertex_path = PathVertexIds(goal_id);

    // Convert vertex IDs to states and reverse, adding the edge costs from
    // the start to the goal
    Transition total{};
    auto previous = graph->vertex_end();
    path.reserve(vertex_path.size());
    for (auto it = vertex_path.rbegin(); it != vertex_path.rend(); ++it) {
      auto vertex_it = graph->FindVertex(*it);
      if (vertex_it == graph->vertex_end()) {
        // If vertex not found, path reconstruction failed
        return std::vector<PathState>(); // Return empty path on failure
      }
      if (previous != graph->vertex_end()) {
        const auto edge = previous->FindEdge(*it);
        if (edge == previous->edge_end()) {
          throw DataCorruptionError(
              "path without an edge",
              "no edge joins vertex " + std::to_string(previous->vertex_id) +
                  " to vertex " + std::to_string(*it) + " on the path");
        }
        if (cost_checks::SumOutOfRange(total, edge->cost)) {
          throw InvalidArgumentError(
              "the cost of the path to vertex " + std::to_string(goal_id) +
              " does not fit the cost type: the sum of its edge costs "
              "passes the range of the type at the edge to vertex " +
              std::to_string(*it));
        }
        total = total + edge->cost;
      }
      path.push_back(vertex_it->state);
      previous = vertex_it;
    }

    path_cost = total;
    return path;
  }

private:
  /// The ids of the vertices on the path to `goal_id`, from the goal back to
  /// the start, found by following the parent links. Empty if the goal was
  /// not reached: a vertex is reached when it has a parent or is the start
  /// vertex.
  /// @throws DataCorruptionError if the parent links form a cycle
  std::vector<VertexId> PathVertexIds(VertexId goal_id) const {
    std::vector<VertexId> vertex_path;
    if (!IsStartVertex(goal_id) && !HasParent(goal_id)) {
      return vertex_path;
    }

    // Build path backwards from goal to start
    VertexId current_id = goal_id;
    for (;;) {
      // A path visits a vertex once, so it holds no more vertices than this
      // context, and one more if its first vertex has no entry here. A
      // longer walk is going round a cycle.
      if (vertex_path.size() > search_data_.size()) {
        throw DataCorruptionError(
            "parent cycle",
            "the parent links from vertex " + std::to_string(goal_id) +
                " do not lead back to a start vertex");
      }
      vertex_path.push_back(current_id);

      // The start ends the path. In a context filled by hand, so does a
      // vertex without a parent or without an entry
      const auto found = search_data_.find(current_id);
      if (IsStartVertex(current_id) || found == search_data_.end() ||
          !found->second.info.HasParent()) {
        break;
      }
      current_id = found->second.info.GetParent();
    }

    return vertex_path;
  }

  bool IsStartVertex(VertexId vertex_id) const noexcept {
    return has_start_vertex_ && vertex_id == start_vertex_id_;
  }
};

} // namespace xmotion

#endif  // XMOTION_GRAPH_SEARCH_SEARCH_CONTEXT_HPP
