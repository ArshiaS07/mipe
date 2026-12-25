// Values that are not known exactly.
#pragma once

#include <mipe/geometry/manifold.hpp>

namespace mipe {

/// The covariance of steps between two T. A size known only at run time stays so.
template <class T>
using Covariance =
    Eigen::Matrix<double, Tangent<T>::SizeAtCompileTime, Tangent<T>::SizeAtCompileTime>;

/// A mean, and the covariance of the step from it to the true value.
template <Manifold T>
struct Gaussian {
    T mean;
    Covariance<T> covariance;
};

}  // namespace mipe
