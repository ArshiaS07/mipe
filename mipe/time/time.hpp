// Times on one clock, and values with a time.
#pragma once

#include <chrono>

namespace mipe {

/// A moment on the PC's steady clock. Every time in the library and in its files is one of these.
using Time = std::chrono::time_point<std::chrono::steady_clock, std::chrono::nanoseconds>;
using Duration = Time::duration;

/// A duration as a number, for formulas. A Duration converts to it by itself.
using Seconds = std::chrono::duration<double>;

/// A value, and the moment at which it was true.
template <class T>
struct Stamped {
    Time time;
    T value;
};

}  // namespace mipe
