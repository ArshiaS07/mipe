// The derivative of a function that is written for every type of number.
#pragma once

#include <mipe/geometry/manifold.hpp>

#include <ceres/jet.h>

#include <concepts>
#include <type_traits>

namespace mipe {

/// Of a function from one manifold to another, at x: the matrix that takes a small step away from x
/// to the step that the result makes. x can be a vector, a rotation, a pose or whatever else has a
/// cast to other numbers, and so can the result.
template <Manifold X, class Function>
auto derivative(const Function& function, const X& x) {
    constexpr int kSize = Tangent<X>::SizeAtCompileTime;
    using Jet = ceres::Jet<double, kSize>;
    // A sum of vectors is an expression, so there the type has to be named.
    using Point = std::conditional_t<std::same_as<X, Tangent<X>>, Eigen::Vector<Jet, kSize>,
                                     decltype(x.template cast<Jet>())>;
    Eigen::Vector<Jet, kSize> step;
    for (int i = 0; i < kSize; ++i) {
        step[i] = Jet(0, i);
    }
    const Point there = x.template cast<Jet>() + step;
    const auto change = (function(there) - function(x).template cast<Jet>()).eval();
    Eigen::Matrix<double, std::remove_const_t<decltype(change)>::SizeAtCompileTime, kSize> result;
    for (Eigen::Index i = 0; i < change.size(); ++i) {
        result.row(i) = change[i].v;
    }
    return result;
}

}  // namespace mipe
