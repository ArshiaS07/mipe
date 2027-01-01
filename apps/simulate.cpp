// mipe-simulate: what the devices of a rig would record if the robot drove a path.

#include "program.hpp"

#include <mipe-io/path.hpp>
#include <mipe-io/recording.hpp>
#include <mipe-io/system.hpp>
#include <mipe/simulation/simulate.hpp>

#include <CLI/CLI.hpp>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <format>
#include <print>

using namespace mipe;

namespace {

struct Options {
    std::filesystem::path path, system, output;
    std::uint32_t seed = 1;
};

/// How many readings have an axis beyond the range of their sensor.
auto clipped(const auto& readings) {
    return std::ranges::count_if(readings, [](const auto& row) { return row.value.clipped != 0; });
}

void work(const Options& options) {
    const Path path = read_path(options.path);
    const System system = read_system(options.system);
    const Recording recording = simulate(path, system, options.seed);
    std::println("path            {:.1f} s, in{}",
                 Seconds(path.flange.back().time - path.flange.front().time).count(),
                 names(path.sections));
    std::println("imu             {} motions, {} of them clipped", recording.imu.size(),
                 clipped(recording.imu));
    std::println("magnetometers   {} readings of {} sensors, {} of them clipped",
                 recording.magnetometers.size(), system.magnetometers.size(),
                 clipped(recording.magnetometers));
    write_recording(options.output, recording,
                    std::format("mipe-simulate {} from {} and {}, seed {}", MIPE_VERSION,
                                options.path.string(), options.system.string(), options.seed));
    std::println("-> {}", options.output.string());
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Makes the recording that a rig would have made if the robot had driven a path: "
                 "docs/simulation.md",
                 "mipe-simulate"};
    const CLI::Validator exists = CLI::ExistingFile.description("");
    Options options;
    app.add_option("PATH", options.path, "a path.txt, as mipe-plan writes it")
        ->required()
        ->check(exists)
        ->type_name("");
    app.add_option("--system", options.system, "the rig: a system.yaml, as of mipe-calibrate")
        ->required()
        ->check(exists)
        ->type_name("FILE");
    app.add_option("--output", options.output, "the recording.h5 to write")
        ->required()
        ->type_name("FILE");
    app.add_option("--seed", options.seed, "the same number gives the same noise again")
        ->capture_default_str()
        ->type_name("NUMBER");
    app.set_version_flag("--version", MIPE_VERSION);
    return run_program(app, argc, argv, [&] { work(options); });
}
