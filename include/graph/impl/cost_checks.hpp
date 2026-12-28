/*
 * cost_checks.hpp
 *
 * Description: What the library can tell about a cost of an arithmetic
 *   type: whether it is negative, NaN or infinite. For a cost type that is
 *   not arithmetic every function answers "no" and does not copy the cost.
 *   These checks run in every build; debug_checks.hpp holds the assertions
 *   of a debug build.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_COST_CHECKS_HPP
#define XMOTION_GRAPH_IMPL_COST_CHECKS_HPP

#include <cmath>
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

}  // namespace cost_checks
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_COST_CHECKS_HPP
