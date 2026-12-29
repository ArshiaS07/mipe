// recording.h5. docs/recording.md describes the file.
#pragma once

#include <mipe/samples/recording.hpp>

#include <filesystem>

namespace mipe {

/// Throws std::runtime_error, with the name of the file, if it is not a recording of version 1.
Recording read_recording(const std::filesystem::path& path);

}  // namespace mipe
