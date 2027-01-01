// path.txt. docs/run.md describes the file.
#pragma once

#include <mipe/simulation/simulate.hpp>

#include <filesystem>

namespace mipe {

/// Throws std::runtime_error, with the name of the file and the line, if it is not a path.
Path read_path(const std::filesystem::path& file);

}  // namespace mipe
