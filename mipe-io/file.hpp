// What all files have in common.
#pragma once

#include <mipe/geometry/so3.hpp>

#include <cmath>
#include <filesystem>
#include <format>
#include <span>
#include <stdexcept>
#include <string_view>

namespace mipe {

/// To be thrown if something is wrong with a file.
inline std::runtime_error wrong(const std::filesystem::path& file, std::string_view why) {
    return std::runtime_error(std::format("{}: {}", file.string(), why));
}

/// The rotation that x, y, z, w stand for. Throws std::runtime_error if their length is not 1, to
/// three digits.
inline SO3d rotation(std::span<const double, 4> xyzw) {
    const Eigen::Quaterniond q(xyzw.data());
    if (!(std::abs(q.norm() - 1) <= 1e-3)) {
        throw std::runtime_error("a rotation is no quaternion of length 1");
    }
    return SO3d(q);
}

}  // namespace mipe
