// A smooth curve along points at even times.
#pragma once

#include <mipe/geometry/manifold.hpp>
#include <mipe/time/time.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <utility>
#include <vector>

namespace mipe {

/// A curve that follows points at even times: a uniform cubic B-spline. Place, speed and
/// acceleration have no jumps. Where the points go on evenly the curve goes through them. It cuts
/// corners: it passes a point by a sixth of the change of the step there.
///
/// Sommer et al., Efficient Derivative Computation for Cumulative B-Splines on Lie Groups, CVPR
/// 2020, definition 5.1 for k = 4, with the steps of a manifold for Log and Exp.
template <Manifold X>
class Curve {
public:
    /// One point or more. The first is at 0 s, and `spacing` lies between any two. The first and
    /// the last count as if they went on for ever.
    Curve(std::vector<X> points, Duration spacing)
        : points_(std::move(points)), spacing_(Seconds(spacing).count()) {}

    /// At a time in s, which can be a Jet.
    template <class T>
    Cast<X, T> operator()(const T& seconds) const {
        const double before = std::floor(value(seconds) / spacing_);
        const T u = seconds / spacing_ - before;
        const std::array<T, 3> made{(5.0 + u * (3.0 + u * (-3.0 + u))) / 6.0,
                                    (1.0 + u * (3.0 + u * (3.0 - 2.0 * u))) / 6.0, u * u * u / 6.0};
        const auto first = static_cast<std::ptrdiff_t>(before) - 1;
        Cast<X, T> result = point(first).template cast<T>();
        for (std::ptrdiff_t i = 0; i < 3; ++i) {
            const Tangent<X> step = point(first + i + 1) - point(first + i);
            result = result + Cast<Tangent<X>, T>(made[static_cast<std::size_t>(i)] *
                                                  step.template cast<T>());
        }
        return result;
    }

private:
    static double value(double number) { return number; }
    template <class Jet>
    static double value(const Jet& number) {
        return number.a;
    }

    const X& point(std::ptrdiff_t i) const {
        return points_[static_cast<std::size_t>(
            std::clamp(i, std::ptrdiff_t{0}, std::ssize(points_) - 1))];
    }

    std::vector<X> points_;
    double spacing_;  // s
};

}  // namespace mipe
