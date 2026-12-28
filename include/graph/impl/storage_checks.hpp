/*
 * storage_checks.hpp
 *
 * Description: Whether the library can store an object of a caller's type
 *   in memory it allocates. Before C++17 operator new and the standard
 *   allocator align memory for std::max_align_t and no more, so an object
 *   of a type declared with a larger alignas would be made at an address
 *   its type does not allow. From C++17 they align for every type.
 *
 *   A program whose own operator new aligns for such a type defines
 *   XMOTION_GRAPH_ALLOCATION_IS_ALIGNED, in every translation unit that
 *   includes the library. The library then takes the program's word.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_STORAGE_CHECKS_HPP
#define XMOTION_GRAPH_IMPL_STORAGE_CHECKS_HPP

#include <cstddef>
#include <type_traits>

namespace xmotion {
namespace storage_checks {

/// True where allocated memory is aligned for a T, as far as the library
/// can tell. The compiler names aligned allocation __cpp_aligned_new. GCC
/// and Clang have it as C++17 unless -fno-aligned-new takes it away, and as
/// C++11 or C++14 with -faligned-new. Without it the alignment of
/// std::max_align_t is the limit, unless the program says that its own
/// operator new aligns for more. Microsoft's compiler is not judged: its
/// allocation aligns more strictly than its std::max_align_t says, and the
/// library does not know by how much.
template <typename T>
struct IsAlignedWhenAllocated
#if defined(__cpp_aligned_new) || defined(_MSC_VER) || \
    defined(XMOTION_GRAPH_ALLOCATION_IS_ALIGNED)
    : std::true_type {};
#else
    : std::integral_constant<bool,
                             alignof(T) <= alignof(std::max_align_t)> {};
#endif

}  // namespace storage_checks
}  // namespace xmotion

#endif /* XMOTION_GRAPH_IMPL_STORAGE_CHECKS_HPP */
