// recording.h5. docs/recording.md describes the file.
#pragma once

#include <mipe/samples/recording.hpp>

#include <filesystem>
#include <string_view>

namespace mipe {

/// Throws std::runtime_error, with the name of the file, if it is not a recording of version 1.
Recording read_recording(const std::filesystem::path& path);

/// `made` tells a person by what the file was made, and from what. A file that exists is replaced.
void write_recording(const std::filesystem::path& path, const Recording& recording,
                     std::string_view made);

}  // namespace mipe
