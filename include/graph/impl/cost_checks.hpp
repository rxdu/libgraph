/*
 * cost_checks.hpp
 *
 * Description: What the library can tell about a cost that is a number:
 *   whether it is negative, NaN or infinite, whether a sum of two costs
 *   reaches the value that stands for a vertex not reached, and whether a
 *   sum of two integer costs fits the type. IsCheckedNumber says which
 *   types count as numbers; the docs call them the arithmetic cost types.
 *   For any other cost type each check answers that nothing is wrong and
 *   does not copy the cost, and SaturatingSum() adds as the type adds.
 *   Some functions take numbers only: SumReaches(), SumPassesLargest(),
 *   SumAsStored(), AsStored(), which gives a value as an object of its type
 *   holds it, and FitsType(), which tells whether a value of one type is in
 *   the range of another. These checks run with and without NDEBUG. A
 *   compiler that is told no value is NaN or infinite, as with
 *   -ffinite-math-only, removes the tests of those two.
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

/// The floating-point types these checks take: the three of the standard.
/// A compiler has more, such as `__float128` and `_Float128` of GCC. Whether
/// std::is_floating_point, std::numeric_limits and std::isinf() know one of
/// those depends on the compiler, its version and the dialect, so the
/// library takes none of them as a number.
template <typename T>
struct IsCheckedFloat
    : std::integral_constant<
          bool,
          std::is_same<typename std::remove_cv<T>::type, float>::value ||
              std::is_same<typename std::remove_cv<T>::type, double>::value ||
              std::is_same<typename std::remove_cv<T>::type,
                           long double>::value> {};

/// The integer types these checks take: those of the compiler that
/// std::numeric_limits describes. GCC counts `__int128` among them in its
/// GNU dialect and not under a strict -std.
template <typename T>
struct IsCheckedInteger
    : std::integral_constant<bool,
                             std::is_integral<T>::value &&
                                 std::numeric_limits<T>::is_specialized> {};

/// The types these checks take as numbers. A cost of any other type, a
/// class or a type of the compiler's own, is not checked, and the program
/// specializes CostTraits for it.
template <typename T>
struct IsCheckedNumber
    : std::integral_constant<bool, IsCheckedFloat<T>::value ||
                                       IsCheckedInteger<T>::value> {};

template <typename T>
struct IsSignedInteger
    : std::integral_constant<bool, IsCheckedInteger<T>::value &&
                                       std::is_signed<T>::value> {};

/// True for a cost below zero and for NaN. Dijkstra and A* return a
/// shortest path only if no edge has such a cost.
template <typename T>
inline typename std::enable_if<IsCheckedFloat<T>::value, bool>::type
IsNegativeOrNaN(T cost) noexcept {
  return !(cost >= T(0));  // a comparison with NaN is false
}

template <typename T>
inline typename std::enable_if<IsSignedInteger<T>::value, bool>::type
IsNegativeOrNaN(T cost) noexcept {
  return cost < T(0);
}

template <typename T>
inline typename std::enable_if<!IsCheckedFloat<T>::value &&
                                   !IsSignedInteger<T>::value,
                               bool>::type
IsNegativeOrNaN(const T& /*cost*/) noexcept {
  return false;
}

template <typename T>
inline typename std::enable_if<IsCheckedFloat<T>::value, bool>::type
IsNaN(T cost) noexcept {
  return std::isnan(cost);
}

template <typename T>
inline typename std::enable_if<!IsCheckedFloat<T>::value, bool>::type
IsNaN(const T& /*cost*/) noexcept {
  return false;
}

template <typename T>
inline typename std::enable_if<IsCheckedFloat<T>::value, bool>::type
IsInfinite(T cost) noexcept {
  return std::isinf(cost);
}

template <typename T>
inline typename std::enable_if<!IsCheckedFloat<T>::value, bool>::type
IsInfinite(const T& /*cost*/) noexcept {
  return false;
}

/// True for an edge cost that Dijkstra and A* can search over: not below
/// zero, not NaN and not infinite. With a negative or NaN cost the path
/// they return need not be a shortest one. No path of infinite cost is
/// smaller than CostTraits<T>::infinity(), which a vertex holds that a
/// search has not reached, so an edge of that cost could never be taken, and
/// the search would report "no path" over an edge that is there. That
/// value is the largest finite one of the type unless CostTraits is
/// specialized. Where it is finite it is accepted here, and a search refuses
/// the path cost it leads to. A cost type that IsCheckedNumber does not take
/// is not checked. The top of this file says which build can take the tests
/// of NaN and infinity away.
template <typename T>
inline bool IsUsableEdgeCost(const T& cost) noexcept {
  // Named with the namespace: a call without it would also look in the
  // namespace of a caller's cost type, and run a function of this name there
  return !cost_checks::IsNegativeOrNaN(cost) && !cost_checks::IsInfinite(cost);
}

template <typename T>
struct IsUnsignedInteger
    : std::integral_constant<bool, IsCheckedInteger<T>::value &&
                                       std::is_unsigned<T>::value> {};

/// For an integer type: true if `path_cost + edge_cost` would reach or pass
/// `limit`, the value that stands for a vertex a search has not reached: no
/// path may cost as much. `path_cost` must not be negative and must not be
/// larger than `limit`. No sum is formed, so nothing overflows here.
template <typename T>
inline typename std::enable_if<IsCheckedInteger<T>::value, bool>::type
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

/// For a floating-point type: true if the exact sum of `a` and `b` is past
/// the largest finite value of the type. Formed, such a sum overflows or
/// rounds down to the largest value. Neither may be NaN, and one of them
/// must not be negative. No sum is formed here.
///
/// The difference below is exact where it decides: the larger value is then
/// at least half the largest one. With a smaller one the difference is more
/// than half the largest value however it rounds, and so more than the
/// smaller value. A test of the values as they come is not exact, and lets
/// by one sum that rounds to the IEEE infinity.
template <typename T>
inline bool SumPassesLargest(T a, T b) noexcept {
  const T larger = a < b ? b : a;
  const T smaller = a < b ? a : b;
  return smaller > (std::numeric_limits<T>::max)() - larger;
}

/// For a floating-point type: true if `path_cost + edge_cost`, rounded to
/// the type, is not smaller than `limit`, the value that stands for a vertex
/// a search has not reached. True as well if the sum is past the largest
/// finite value of the type, which matters only for a `limit` that is the
/// IEEE infinity. Neither cost may be NaN, negative or infinite.
///
/// A sum past the largest finite value is not formed, so the test raises no
/// overflow in the floating-point environment, where the compiler keeps
/// that environment: one that does not may add before it tests, as Clang
/// does without -ffp-exception-behavior=maytrap.
template <typename T>
inline typename std::enable_if<IsCheckedFloat<T>::value, bool>::type
SumReaches(T path_cost, T edge_cost, T limit) noexcept {
  if (SumPassesLargest(path_cost, edge_cost)) {
    return true;
  }
  return !(SumAsStored(path_cost, edge_cost) < limit);
}

/// For an integer type: true if `a + b` is outside the range of the type.
/// Either may be negative.
template <typename T>
inline typename std::enable_if<IsSignedInteger<T>::value, bool>::type
SumOutOfRange(T a, T b) noexcept {
  return b > T(0) ? a > (std::numeric_limits<T>::max)() - b
                  : a < (std::numeric_limits<T>::min)() - b;
}

template <typename T>
inline typename std::enable_if<IsUnsignedInteger<T>::value, bool>::type
SumOutOfRange(T a, T b) noexcept {
  return a > (std::numeric_limits<T>::max)() - b;
}

template <typename T>
inline typename std::enable_if<!IsCheckedInteger<T>::value, bool>::type
SumOutOfRange(const T& /*a*/, const T& /*b*/) noexcept {
  return false;
}

/// `value` as an object of its type holds it. A compiler may keep a
/// floating-point value in a wider format than its type until it stores it,
/// as SumAsStored() says of a sum. A test of the wider value says nothing
/// certain about the value a conversion or a store then sees, so the value
/// goes through memory first. For an integer type, and where
/// FLT_EVAL_METHOD is 0, `value` itself.
template <typename T>
inline typename std::enable_if<IsCheckedFloat<T>::value, T>::type
AsStored(T value) noexcept {
#if defined(FLT_EVAL_METHOD) && FLT_EVAL_METHOD == 0
  return value;
#else
  volatile T stored = value;
  return stored;
#endif
}

template <typename T>
inline typename std::enable_if<IsCheckedInteger<T>::value, T>::type
AsStored(T value) noexcept {
  return value;
}

/// True if `value` is in the range of To, a type IsCheckedNumber takes, so
/// that its
/// conversion to To is defined: a conversion from or to a floating-point
/// type has undefined behaviour for a value outside the range of its
/// target, and a conversion between integer types gives another value.
/// `value` is of such a type too, and must not be negative, NaN or
/// infinite. A fraction does not count: a floating-point value fits an
/// integer type if its whole part does.
///
/// Called as FitsType<To>(value).
// The same type: every value fits
template <typename To, typename From>
inline typename std::enable_if<std::is_same<To, From>::value &&
                                   IsCheckedNumber<To>::value,
                               bool>::type
FitsType(From /*value*/) noexcept {
  return true;
}

// An integer in a floating-point type whose largest value is no smaller
// than two to the number of value bits of the integer type: every integer
// type of 64 bits or fewer in every floating-point type
template <typename To, typename From>
inline bool IntegerFitsFloating(From /*value*/,
                                std::true_type /*all fit*/) noexcept {
  return true;
}

// An integer type that reaches past the largest value of To, as an unsigned
// type of 128 bits does past that of float. That largest value is a whole
// number in the range of From, so the comparison is exact.
template <typename To, typename From>
inline bool IntegerFitsFloating(From value,
                                std::false_type /*all fit*/) noexcept {
  const From largest = static_cast<From>((std::numeric_limits<To>::max)());
  return value <= largest;
}

template <typename To, typename From>
inline typename std::enable_if<IsCheckedFloat<To>::value &&
                                   IsCheckedInteger<From>::value,
                               bool>::type
FitsType(From value) noexcept {
  return cost_checks::IntegerFitsFloating<To>(
      value, std::integral_constant<
                 bool, (std::numeric_limits<From>::digits <
                        std::numeric_limits<To>::max_exponent)>());
}

// A floating-point value in another floating-point type
template <typename To, typename From>
inline typename std::enable_if<!std::is_same<To, From>::value &&
                                   IsCheckedFloat<To>::value &&
                                   IsCheckedFloat<From>::value,
                               bool>::type
FitsType(From value) noexcept {
  if (std::numeric_limits<From>::max_exponent <=
      std::numeric_limits<To>::max_exponent) {
    return true;  // To is no narrower
  }
  // the largest value of To is a value of From, so the comparison is exact
  return value <= static_cast<From>((std::numeric_limits<To>::max)());
}

// A floating-point value in an integer type that has at least as many value
// bits as the largest value of From has: every finite value fits, as a
// float does an unsigned type of 128 bits. Two to that number of bits is
// past the range of From there, and forming it would raise the overflow
// flag.
template <typename To, typename From>
inline bool FloatingFitsInteger(From /*value*/,
                                std::true_type /*all fit*/) noexcept {
  return true;
}

// Otherwise: below two to the number of value bits of To, which is a value
// of From
template <typename To, typename From>
inline bool FloatingFitsInteger(From value,
                                std::false_type /*all fit*/) noexcept {
  return value < std::ldexp(From(1), std::numeric_limits<To>::digits);
}

template <typename To, typename From>
inline typename std::enable_if<IsCheckedInteger<To>::value &&
                                   IsCheckedFloat<From>::value,
                               bool>::type
FitsType(From value) noexcept {
  return cost_checks::FloatingFitsInteger<To>(
      value, std::integral_constant<
                 bool, (std::numeric_limits<To>::digits >=
                        std::numeric_limits<From>::max_exponent)>());
}

// An integer in another integer type. Neither is negative, so both are
// values of the unsigned form of the type their sum has.
template <typename To, typename From>
inline typename std::enable_if<!std::is_same<To, From>::value &&
                                   IsCheckedInteger<To>::value &&
                                   IsCheckedInteger<From>::value,
                               bool>::type
FitsType(From value) noexcept {
  using Wide = typename std::make_unsigned<decltype(From() + To())>::type;
  return static_cast<Wide>(value) <=
         static_cast<Wide>((std::numeric_limits<To>::max)());
}

/// `path_cost + estimate`, and for a number the largest finite
/// value of the type if the sum would pass it. `path_cost` must not be
/// negative. A* orders its open list by this sum: a consistent heuristic may
/// give a large value for a vertex that cannot reach the goal, so a large
/// sum is not an error. No sum is formed that overflows.
template <typename T>
inline typename std::enable_if<IsCheckedInteger<T>::value, T>::type
SaturatingSum(T path_cost, T estimate) noexcept {
  if (estimate > T(0) &&
      path_cost > (std::numeric_limits<T>::max)() - estimate) {
    return (std::numeric_limits<T>::max)();
  }
  return static_cast<T>(path_cost + estimate);
}

template <typename T>
inline typename std::enable_if<IsCheckedFloat<T>::value, T>::type
SaturatingSum(T path_cost, T estimate) noexcept {
  if (SumPassesLargest(path_cost, estimate)) {
    return (std::numeric_limits<T>::max)();
  }
  return path_cost + estimate;
}

/// A cost of any other type is added as the type adds. `path_cost` is not
/// const, so that an operator+ that is a member function without const can
/// add to it.
template <typename T>
inline typename std::enable_if<!IsCheckedNumber<T>::value, T>::type
SaturatingSum(T& path_cost, const T& estimate) {
  return path_cost + estimate;
}

}  // namespace cost_checks
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_COST_CHECKS_HPP
