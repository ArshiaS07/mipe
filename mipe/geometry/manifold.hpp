// Points, and steps between them.
#pragma once

#include <Eigen/Core>

#include <concepts>
#include <type_traits>
#include <utility>

namespace mipe {

/// A step from one T to another, which is a vector: the type of y - x.
template <class T>
using Tangent = decltype(std::declval<const T&>() - std::declval<const T&>())::PlainObject;

/// A space of points, related to its steps as the time points of std::chrono are to durations:
/// y - x is the step from x to y, and x + (y - x) is y. Vectors are one, and so are rotations,
/// poses and the state of a filter.
template <class T>
concept Manifold = std::copyable<T> && requires(const T& x, const Tangent<T>& step) {
    { x + step } -> std::convertible_to<T>;
};

/// What x.cast<T>() makes of a point, for example one of Jets. For a vector the cast itself is only
/// an expression.
template <Manifold X, class T>
using Cast =
    std::conditional_t<std::same_as<X, Tangent<X>>, Eigen::Vector<T, Tangent<X>::SizeAtCompileTime>,
                       decltype(std::declval<const X&>().template cast<T>())>;

}  // namespace mipe
