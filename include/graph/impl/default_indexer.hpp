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
template <class...>
using void_t = void;

template <bool B, class T = void>
using enable_if_t = typename std::enable_if<B, T>::type;
}  // namespace indexer_detail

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

GENERATE_HAS_MEM_FUNC(GetId);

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

namespace indexer_detail {
// Chooses between overloads that are viable together: a call with
// Rank<2>() takes the viable overload of the highest rank.
template <int N>
struct Rank : Rank<N - 1> {};

template <>
struct Rank<0> {};

// The class a state names: the state itself, or what a pointer or a
// std::shared_ptr to it points to. It keeps a const of the pointee.
template <typename T>
using ClassOf = typename std::remove_reference<
    decltype(*xmotion::get_ptr(std::declval<T&>()))>::type;

// What has_memfunc_GetId says of the class a state names, asked from here.
// GCC 11 tests GetId() with the access of the class that asks the trait
// first: asked by an indexer that is a friend of the state, it reports a
// private GetId() as an error.
template <typename T>
struct HasGetId
    : std::integral_constant<bool, has_memfunc_GetId<ClassOf<T>>::value> {};
}  // namespace indexer_detail

/**
 * @brief The vertex id of a state: its GetId(), else its member id, else
 *        its member id_
 *
 * Works for a state held by value, by pointer or by std::shared_ptr. An
 * integer state is its own id. A class without one of the three members,
 * such as std::string, needs an indexer of its own.
 *
 * id and id_ count where each is a data member of every object, which the
 * indexer can read and convert to int64_t. A function, a type, a static
 * member or an enumerator of that name is passed over, and so is a member
 * the indexer may not access. A state gives access to a private or
 * protected id or id_ by making DefaultIndexer<State> a friend. GetId()
 * counts where it is public, can be called on a temporary state and returns
 * a value that compares with a bool, which an enum class does not. To make
 * DefaultIndexer<State> a friend does not make a private GetId() count. The
 * value is converted with static_cast<int64_t>, which has to compile.
 *
 * A pointer or a shared_ptr must not be null: it is dereferenced. The id is
 * converted to int64_t, so it must have a value an int64_t can hold.
 */
template <typename State>
struct DefaultIndexer {
 private:
  // The tests of id and of id_ are written in the declarations of this
  // class's own functions: that is where a state's friend declaration gives
  // access, and each function is declared with the expression it returns,
  // so what is found is what is read. GetId() is found by the trait above:
  // a public function that can be called on a temporary and whose result
  // compares with a bool.

  // &U::name is a plain pointer for a static member. For a member of each
  // object it is a pointer to member, and for an enumerator, a bit-field
  // and a reference there is none.
  template <typename U>
  static auto IdIsStatic(int) -> std::is_pointer<decltype(&U::id)>;
  template <typename U>
  static std::false_type IdIsStatic(...);

  template <typename U>
  static auto IdUnderscoreIsStatic(int) -> std::is_pointer<decltype(&U::id_)>;
  template <typename U>
  static std::false_type IdUnderscoreIsStatic(...);

  template <typename T>
  static auto Id(T& state, indexer_detail::Rank<2>)
      -> indexer_detail::enable_if_t<
          indexer_detail::HasGetId<T>::value, int64_t> {
    return static_cast<int64_t>(xmotion::get_ptr(state)->GetId());
  }

  // The parentheses inside decltype ask what kind of expression the member
  // is: an object's member is an lvalue, an enumerator is not.
  template <typename T>
  static auto Id(T& state, indexer_detail::Rank<1>)
      -> indexer_detail::enable_if_t<
          std::is_lvalue_reference<
              decltype((xmotion::get_ptr(state)->id))>::value &&
              !decltype(IdIsStatic<typename std::remove_cv<
                            indexer_detail::ClassOf<T>>::type>(0))::value,
          decltype(static_cast<int64_t>(xmotion::get_ptr(state)->id))> {
    return static_cast<int64_t>(xmotion::get_ptr(state)->id);
  }

  template <typename T>
  static auto Id(T& state, indexer_detail::Rank<0>)
      -> indexer_detail::enable_if_t<
          std::is_lvalue_reference<
              decltype((xmotion::get_ptr(state)->id_))>::value &&
              !decltype(IdUnderscoreIsStatic<typename std::remove_cv<
                            indexer_detail::ClassOf<T>>::type>(0))::value,
          decltype(static_cast<int64_t>(xmotion::get_ptr(state)->id_))> {
    return static_cast<int64_t>(xmotion::get_ptr(state)->id_);
  }

 public:
  // an integer state is its own id. The indexer of any other state does
  // not take an integer.
  template <typename T = State,
            indexer_detail::enable_if_t<std::is_integral<T>::value &&
                                            std::is_integral<State>::value,
                                        bool> = true>
  int64_t operator()(T state) const {
    return static_cast<int64_t>(state);
  }

  // a class or a pointer to one: GetId(), else id, else id_
  template <typename T = State>
  auto operator()(T state) const
      -> decltype(Id(state, indexer_detail::Rank<2>())) {
    return Id(state, indexer_detail::Rank<2>());
  }

  // a std::shared_ptr to a class, and a class derived from one. T is the
  // class pointed to, which a caller may name: indexer.operator()<T>(p).
  // T has no default, so that an argument without a type, such as {}, is
  // a State and not a null pointer.
  template <typename T>
  auto operator()(std::shared_ptr<T> state) const
      -> decltype(Id(state, indexer_detail::Rank<2>())) {
    return Id(state, indexer_detail::Rank<2>());
  }
};
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_DEFAULT_INDEXER_HPP
