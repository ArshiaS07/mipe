// A value between two moments at which it is known.
#pragma once

#include <mipe/geometry/manifold.hpp>
#include <mipe/time/time.hpp>

#include <algorithm>
#include <iterator>
#include <optional>
#include <span>

namespace mipe {

/// The value of a path at a moment: a part of the step from the row before it to the row after it.
/// For poses this is a straight line, and an even turn about one axis. Nothing if the moment is not
/// within the path. The rows are in the order of time.
template <Manifold T>
std::optional<T> interpolate(std::span<const Stamped<T>> path, Time time) {
    const auto after = std::ranges::lower_bound(path, time, {}, &Stamped<T>::time);
    if (after == path.end()) {
        return std::nullopt;
    }
    if (after->time == time) {
        return after->value;
    }
    if (after == path.begin()) {
        return std::nullopt;
    }
    const Stamped<T>& before = *std::prev(after);
    const double part = Seconds(time - before.time) / Seconds(after->time - before.time);
    const Tangent<T> step = after->value - before.value;
    return before.value + Tangent<T>(part * step);
}

}  // namespace mipe
