// For the tests: a derivative found by trying, to check the one that is calculated.
#pragma once

#include <mipe/geometry/manifold.hpp>

#include <type_traits>

namespace mipe {

/// Of a function from one manifold to another, at x, from its values a little to both sides.
template <Manifold X, class Function>
auto numerical_derivative(const Function& function, const X& x) {
    using Result = std::invoke_result_t<Function, X>;
    constexpr int kSize = Tangent<X>::SizeAtCompileTime;
    constexpr double kStep = 1e-5;
    Eigen::Matrix<double, Tangent<Result>::SizeAtCompileTime, kSize> result;
    for (int i = 0; i < kSize; ++i) {
        const Tangent<X> step = kStep * Tangent<X>::Unit(i);
        result.col(i) = (function(X(x + step)) - function(X(x + Tangent<X>(-step)))) / (2 * kStep);
    }
    return result;
}

}  // namespace mipe
