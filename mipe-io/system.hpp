// system.yaml and known.yaml. docs/system.md describes both.
#pragma once

#include <mipe/calibration/calibrate.hpp>
#include <mipe/models/system.hpp>

#include <filesystem>
#include <string_view>

namespace mipe {

/// Throws std::runtime_error, with the name of the file, if it is not a system of version 1.
System read_system(const std::filesystem::path& path);

/// `made` tells a person by what the file was made, and from what. A file that exists is replaced.
void write_system(const std::filesystem::path& path, const System& system, std::string_view made);

/// Throws std::runtime_error, with the name of the file, if anything is missing.
Known read_known(const std::filesystem::path& path);

}  // namespace mipe
