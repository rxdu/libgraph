/*
 * cost_checks.hpp
 *
 * Description: What the library can tell about a cost of an arithmetic
 *   type: whether it is negative, NaN or infinite, whether a sum of two
 *   costs reaches the value that stands for a vertex not reached, and
 *   whether a sum of two integer costs fits the type. For a cost type that
 *   is not arithmetic IsUsableEdgeCost() answers that the cost is usable,
 *   and does not copy it; the other checks take an arithmetic type. These
 *   checks run in every build; debug_checks.hpp holds the assertions of a
 *   debug build.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_COST_CHECKS_HPP
#define XMOTION_GRAPH_IMPL_COST_CHECKS_HPP

#include <cfloat>
#include <cmath>
#include <limits>
#include <type_traits>

namespace xmotion {
namespace cost_checks {

template <typename T>
struct IsSignedInteger
    : std::integral_constant<bool, std::is_integral<T>::value &&
                                       std::is_signed<T>::value> {};

/// True for a cost below zero and for NaN. Dijkstra and A* return a
/// shortest path only if no edge has such a cost.
template <typename T>
inline typename std::enable_if<std::is_floating_point<T>::value, bool>::type
IsNegativeOrNaN(T cost) noexcept {
  return !(cost >= T(0));  // a comparison with NaN is false
}

template <typename T>
inline typename std::enable_if<IsSignedInteger<T>::value, bool>::type
IsNegativeOrNaN(T cost) noexcept {
  return cost < T(0);
}

template <typename T>
inline typename std::enable_if<!std::is_floating_point<T>::value &&
                                   !IsSignedInteger<T>::value,
                               bool>::type
IsNegativeOrNaN(const T& /*cost*/) noexcept {
  return false;
}

template <typename T>
inline typename std::enable_if<std::is_floating_point<T>::value, bool>::type
IsNaN(T cost) noexcept {
  return std::isnan(cost);
}

template <typename T>
inline typename std::enable_if<!std::is_floating_point<T>::value, bool>::type
IsNaN(const T& /*cost*/) noexcept {
  return false;
}

template <typename T>
inline typename std::enable_if<std::is_floating_point<T>::value, bool>::type
IsInfinite(T cost) noexcept {
  return std::isinf(cost);
}

template <typename T>
inline typename std::enable_if<!std::is_floating_point<T>::value, bool>::type
IsInfinite(const T& /*cost*/) noexcept {
  return false;
}

/// True for an edge cost that Dijkstra and A* can search over: not below
/// zero, not NaN and not infinite. With a negative or NaN cost the path
/// they return need not be a shortest one. Infinity is the value a vertex
/// holds that a search has not reached, so an edge of that cost could never
/// be taken, and the search would report "no path" over an edge that is
/// there. A cost type that is not arithmetic is not checked.
template <typename T>
inline bool IsUsableEdgeCost(const T& cost) noexcept {
  return !IsNegativeOrNaN(cost) && !IsInfinite(cost);
}

template <typename T>
struct IsUnsignedInteger
    : std::integral_constant<bool, std::is_integral<T>::value &&
                                       std::is_unsigned<T>::value> {};

/// For an integer type: true if `path_cost + edge_cost` would reach or pass
/// `limit`, the value that stands for a vertex a search has not reached: no
/// path may cost as much. `path_cost` must not be negative and must not be
/// larger than `limit`. No sum is formed, so nothing overflows here.
template <typename T>
inline typename std::enable_if<std::is_integral<T>::value, bool>::type
SumReaches(T path_cost, T edge_cost, T limit) noexcept {
  return edge_cost >= limit - path_cost;
}

/// `a + b` as a value of T. A compiler may evaluate a sum in a wider format
/// than T, as x87 arithmetic does, and round it only when it stores it. A
/// test of the wider value says nothing certain about the stored one, so
/// the sum goes through memory first. Where FLT_EVAL_METHOD is 0 a sum is a
/// value of its type already.
template <typename T>
inline T SumAsStored(T a, T b) noexcept {
#if defined(FLT_EVAL_METHOD) && FLT_EVAL_METHOD == 0
  return a + b;
#else
  volatile T sum = a + b;
  return sum;
#endif
}

/// For a floating-point type: true if `path_cost + edge_cost`, rounded to
/// the type, is not smaller than `limit`, the value that stands for a vertex
/// a search has not reached. True as well if the sum is past the largest
/// finite value of the type, which matters only for a `limit` that is the
/// IEEE infinity. Neither cost may be NaN, negative or infinite.
///
/// A sum past the largest finite value is not formed, so the test raises no
/// overflow in the floating-point environment. The difference below is
/// exact where it decides: the larger cost is then at least half the
/// largest value. With a smaller one the difference is more than half the
/// largest value however it rounds, and so more than the smaller cost.
template <typename T>
inline typename std::enable_if<std::is_floating_point<T>::value, bool>::type
SumReaches(T path_cost, T edge_cost, T limit) noexcept {
  const T larger = path_cost < edge_cost ? edge_cost : path_cost;
  const T smaller = path_cost < edge_cost ? path_cost : edge_cost;
  if (smaller > std::numeric_limits<T>::max() - larger) {
    return true;
  }
  return !(SumAsStored(path_cost, edge_cost) < limit);
}

/// For an integer type: true if `a + b` is outside the range of the type.
/// Either may be negative.
template <typename T>
inline typename std::enable_if<IsSignedInteger<T>::value, bool>::type
SumOutOfRange(T a, T b) noexcept {
  return b > T(0) ? a > std::numeric_limits<T>::max() - b
                  : a < std::numeric_limits<T>::min() - b;
}

template <typename T>
inline typename std::enable_if<IsUnsignedInteger<T>::value, bool>::type
SumOutOfRange(T a, T b) noexcept {
  return a > std::numeric_limits<T>::max() - b;
}

template <typename T>
inline typename std::enable_if<!std::is_integral<T>::value, bool>::type
SumOutOfRange(const T& /*a*/, const T& /*b*/) noexcept {
  return false;
}

/// `path_cost + estimate`, and for an integer type the largest value of the
/// type if the sum would pass it. `path_cost` must not be negative. A* orders
/// its open list by this sum: a consistent heuristic may give any value for
/// a vertex that cannot reach the goal, so a large sum is not an error.
template <typename T>
inline typename std::enable_if<std::is_integral<T>::value, T>::type
SaturatingSum(T path_cost, T estimate) noexcept {
  if (estimate > T(0) &&
      path_cost > std::numeric_limits<T>::max() - estimate) {
    return std::numeric_limits<T>::max();
  }
  return static_cast<T>(path_cost + estimate);
}

template <typename T>
inline typename std::enable_if<!std::is_integral<T>::value, T>::type
SaturatingSum(const T& path_cost, const T& estimate) {
  return path_cost + estimate;
}

}  // namespace cost_checks
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_COST_CHECKS_HPP
