#include <mipe/calibration/noise.hpp>

#include <iterator>
#include <ranges>
#include <stdexcept>
#include <vector>

namespace mipe {

Eigen::Vector3d white_noise(std::span<const Eigen::Vector3d> readings, int group) {
    if (group < 1 || std::ssize(readings) / 2 < group) {
        throw std::runtime_error("there are too few readings at rest to measure their noise");
    }
    // The overlapping estimate, NIST SP 1065, section 5.2.4: the mean square of the second
    // differences of the running sum, over all places where they fit in.
    std::vector<Eigen::Vector3d> sums{Eigen::Vector3d::Zero()};
    for (const Eigen::Vector3d& reading : readings) {
        sums.emplace_back(sums.back() + reading);
    }
    const auto next = sums | std::views::drop(group);
    const auto places = std::views::zip(sums, next, next | std::views::drop(group));
    Eigen::Vector3d squares = Eigen::Vector3d::Zero();
    for (const auto& [first, second, third] : places) {
        squares += (third - 2 * second + first).cwiseAbs2();
    }
    return squares / (2.0 * group * static_cast<double>(places.size()));
}

}  // namespace mipe
