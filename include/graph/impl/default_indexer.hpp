/*
 * default_indexer.hpp
 *
 * Created on: Sep 03, 2018 06:57
 * Description:
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

/*
 * Reference:
 *
 * Member detector:
 * [1] https://en.wikibooks.org/wiki/More_C%2B%2B_Idioms/Member_Detector
 * [2] https://jguegant.github.io/blogs/tech/sfinae-introduction.html
 *
 * Access value/pointer types
 * [4]
 * https://stackoverflow.com/questions/14466620/c-template-specialization-calling-methods-on-types-that-could-be-pointers-or/14466705
 *
 * SFINAE:
 * [5] https://cpppatterns.com/patterns/class-template-sfinae.html
 *
 */

#ifndef XMOTION_GRAPH_IMPL_DEFAULT_INDEXER_HPP
#define XMOTION_GRAPH_IMPL_DEFAULT_INDEXER_HPP

#include <cstdint>
#include <memory>
#include <type_traits>
#include <utility>

namespace xmotion {
// The two helpers below exist in the standard library from C++14 and C++17.
// The library is C++11, so it has its own, in its own namespace: a header
// must not add a name to the global namespace or to namespace std.
namespace indexer_detail {
template <class... Ts>
struct make_void {
  typedef void type;
};
template <class... Ts>
using void_t = typename make_void<Ts...>::type;

template <bool B, class T = void>
using enable_if_t = typename std::enable_if<B, T>::type;
}  // namespace indexer_detail

#define GENERATE_HAS_MEM_VAR(member)                   \
                                                       \
  template <class T>                                   \
  class HasMember_##member {                           \
   private:                                            \
    using Yes = char[2];                               \
    using No = char[1];                                \
                                                       \
    struct Fallback {                                  \
      int member;                                      \
    };                                                 \
    struct Derived : T, Fallback {};                   \
                                                       \
    template <class U>                                 \
    static No &test(decltype(U::member) *);            \
    template <typename U>                              \
    static Yes &test(U *);                             \
                                                       \
   public:                                             \
    static constexpr bool RESULT =                     \
        sizeof(test<Derived>(nullptr)) == sizeof(Yes); \
  };                                                   \
                                                       \
  /* A type that is not a class has no member, and cannot be derived */ \
  /* from to look for one */                           \
  template <class T, bool = std::is_class<T>::value>   \
  struct has_memvar_##member                           \
      : public std::integral_constant<bool, HasMember_##member<T>::RESULT> {}; \
                                                       \
  template <class T>                                   \
  struct has_memvar_##member<T, false> : std::false_type {};

#define GENERATE_HAS_MEM_FUNC(member)                          \
                                                               \
  template <typename T, typename = void>                       \
  struct has_memfunc_##member : std::false_type {};            \
                                                               \
  template <typename T>                                        \
  struct has_memfunc_##member<                                 \
      T, indexer_detail::void_t<                              \
             decltype(std::declval<T>().member() == true)>>   \
      : std::true_type {};

GENERATE_HAS_MEM_VAR(id);
GENERATE_HAS_MEM_VAR(id_);
GENERATE_HAS_MEM_FUNC(GetId);

#undef GENERATE_HAS_MEM_VAR
#undef GENERATE_HAS_MEM_FUNC

// std::addressof, since a state type may overload unary operator&
template <typename T>
T *get_ptr(T &obj) {
  return std::addressof(obj);
}

template <typename T>
const T *get_ptr(const T &obj) {
  return std::addressof(obj);
}

template <typename T>
T *get_ptr(T *obj) {
  return obj;
}

template <typename T>
std::shared_ptr<T> get_ptr(std::shared_ptr<T> obj) {
  return obj;
}

/*---------------------------------------------------------------------------------*/

template <typename T>
using check_GetId =
    has_memfunc_GetId<typename std::remove_pointer<typename std::remove_const<
        typename std::remove_reference<T>::type>::type>::type>;

template <typename T>
using check_id =
    has_memvar_id<typename std::remove_pointer<typename std::remove_const<
        typename std::remove_reference<T>::type>::type>::type>;

template <typename T>
using check_id_ =
    has_memvar_id_<typename std::remove_pointer<typename std::remove_const<
        typename std::remove_reference<T>::type>::type>::type>;

/**
 * @brief The vertex id of a state: its GetId(), else its member id, else
 *        its member id_
 *
 * Works for a state held by value, by pointer or by std::shared_ptr. An
 * integer state is its own id. A class without one of the three members,
 * such as std::string, and a final class need an indexer of their own.
 *
 * A pointer or a shared_ptr must not be null: it is dereferenced. The id is
 * converted to int64_t, so it must have a value an int64_t can hold.
 */
template <typename State>
struct DefaultIndexer {
  // an integer is its own id
  template <typename T = State,
            indexer_detail::enable_if_t<std::is_integral<T>::value, bool> =
                true>
  int64_t operator()(T state) const {
    return static_cast<int64_t>(state);
  }

  // check GetId()
  template <typename T = State,
            indexer_detail::enable_if_t<check_GetId<T>::value, bool> = true>
  int64_t operator()(T state) const {
    return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());
  }

  template <typename T = State,
            indexer_detail::enable_if_t<check_GetId<T>::value, bool> = true>
  int64_t operator()(std::shared_ptr<T> state) const {
    return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());
  }

  // check id
  template <typename T = State,
            indexer_detail::enable_if_t<!check_GetId<T>::value && check_id<T>::value,
                             bool> = true>
  int64_t operator()(T state) const {
    return static_cast<int64_t>(xmotion::get_ptr(state)->id);
  }

  template <typename T = State,
            indexer_detail::enable_if_t<!check_GetId<T>::value && check_id<T>::value,
                             bool> = true>
  int64_t operator()(std::shared_ptr<T> state) const {
    return static_cast<int64_t>(xmotion::get_ptr(state)->id);
  }

  // check id_, for a state that has neither GetId() nor id. Without that
  // condition a state with both id and id_ would match two overloads.
  template <typename T = State,
            indexer_detail::enable_if_t<!check_GetId<T>::value &&
                                            !check_id<T>::value &&
                                            check_id_<T>::value,
                                        bool> = true>
  int64_t operator()(T state) const {
    return static_cast<int64_t>(xmotion::get_ptr(state)->id_);
  }

  template <typename T = State,
            indexer_detail::enable_if_t<!check_GetId<T>::value &&
                                            !check_id<T>::value &&
                                            check_id_<T>::value,
                                        bool> = true>
  int64_t operator()(std::shared_ptr<T> state) const {
    return static_cast<int64_t>(xmotion::get_ptr(state)->id_);
  }
};
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_DEFAULT_INDEXER_HPP
