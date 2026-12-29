// mipe-calibrate: finds out what the rig is, from a run in which a robot moved the magnet around
// it.

#include <mipe-io/recording.hpp>
#include <mipe-io/system.hpp>
#include <mipe/calibration/calibrate.hpp>

#include <CLI/CLI.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <format>
#include <iostream>
#include <numbers>
#include <print>
#include <ranges>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace mipe;
using Eigen::Vector3d;

namespace {

constexpr double kDegree = std::numbers::pi / 180;
constexpr double kMost = 0.05;  // of the field near the magnet. A good calibration leaves 0.01

struct Options {
    std::filesystem::path recording, known, output;
    std::vector<double> magnet;  ///< m
    std::vector<std::string> unseen{"check"};
    std::vector<std::uint8_t> without;
};

/// Three numbers beside each other, in another unit.
std::string three(const Vector3d& v, double unit, int digits) {
    return std::format("{:.{}f} {:.{}f} {:.{}f}", v.x() / unit, digits, v.y() / unit, digits,
                       v.z() / unit, digits);
}

/// The number of the magnetometer that an entry of a list in the order of the system is about.
int sensor(const System& system, const auto& list, auto entry) {
    return std::to_underlying(system.magnetometers.begin()[entry - list.begin()].id);
}

/// How far the magnets are apart that the magnetometers see alone, in a line for a person.
std::string spread(const Calibration& found) {
    const auto& [system, magnets, check] = found;
    Vector3d squares = Vector3d::Zero();
    for (const Magnetd& magnet : magnets) {
        squares += (magnet.position - system.magnet.position).cwiseAbs2();
    }
    const auto away = [&](const Magnetd& magnet) {
        return (magnet.position - system.magnet.position).norm();
    };
    const auto farthest = std::ranges::max_element(magnets, {}, away);
    const Vector3d apart = (squares / static_cast<double>(magnets.size() - 1)).cwiseSqrt();
    return std::format("{} mm apart (sd), and {:.2f} mm at most, for sensor {}",
                       three(apart, 1e-3, 2), away(*farthest) / 1e-3,
                       sensor(system, magnets, farthest));
}

/// The noise of one reading, the middle one of all magnetometers.
Vector3d typical_noise(const System& system) {
    Vector3d noise;
    for (int axis = 0; axis < 3; ++axis) {
        auto all = system.magnetometers | std::views::transform([&](const Magnetometer& sensor) {
                       return std::sqrt(sensor.transducer.noise.covariance(axis, axis));
                   }) |
                   std::ranges::to<std::vector>();
        std::ranges::nth_element(all, all.begin() + std::ssize(all) / 2);
        noise[axis] = all[all.size() / 2];
    }
    return noise;
}

void print(const Calibration& found) {
    const auto& [system, magnets, check] = found;
    const SE3d imu = system.capsule * system.imu.pose;
    const double tilt = std::acos(-system.earth.gravity.normalized().z());
    std::println("magnetometers   {}, each finds the magnet alone: {}", magnets.size(),
                 spread(found));
    std::println("  noise         {} uT in one reading at rest",
                 three(typical_noise(system), 1e-6, 2));
    std::println("magnet          {} mm on the flange, {:.4f} A m2 if the mean gain is 1",
                 three(system.capsule * system.magnet.position, 1e-3, 2),
                 system.magnet.moment.norm());
    std::println("imu             {} mm on the flange", three(imu.translation, 1e-3, 2));
    std::println("gravity         {:.2f} deg off the z axis of the robot\n", tilt / kDegree);

    const auto worst = std::ranges::max_element(check.each);
    std::println("check           on what no fit has seen");
    std::println(
        "  magnetometers {:.2f} uT, near the magnet {:.2f} % of the field. The worst is sensor "
        "{}, {:.2f} uT",
        check.field / 1e-6, 100 * check.near, sensor(system, check.each, worst), *worst / 1e-6);
    std::println("  gyroscope     {:.3f} deg after 2 s", check.turn / kDegree);
    std::println("  accelerometer {:.1f} mm/s2 in means over 0.4 s", check.acceleration / 1e-3);
}

void work(const Options& options) {
    const Known known = read_known(options.known);
    Recording recording = read_recording(options.recording);
    std::erase_if(recording.magnetometers, [&](const Stamped<MagnetometerReading>& row) {
        return std::ranges::contains(options.without, std::to_underlying(row.value.sensor));
    });
    std::println(
        std::cout, "recording       {} readings of the magnetometers and {} of the IMU, in{}",
        recording.magnetometers.size(), recording.imu.size(),
        recording.sections |
            std::views::transform([](const Section& section) { return " " + section.name; }) |
            std::views::join | std::ranges::to<std::string>());
    std::cout.flush();  // the fits take some seconds
    const Calibration found =
        calibrate(recording, known, Vector3d(options.magnet.data()), options.unseen);
    print(found);
    if (!(found.check.near <= kMost)) {  // it is no number if the magnet never came near
        throw std::runtime_error(
            std::format("{:.1f} % of the field near the magnet is left over, more than {:.0f} %. "
                        "Nothing is written",
                        100 * found.check.near, 100 * kMost));
    }
    write_system(
        options.output, found.system,
        std::format("mipe-calibrate {} from {}, {:.2f} % of the field near the magnet left",
                    MIPE_VERSION, options.recording.string(), 100 * found.check.near));
    std::println("-> {}", options.output.string());
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{
        "Finds out what the rig is, from a run in which a robot moved the magnet around the "
        "magnetometers: docs/calibration.md",
        "mipe-calibrate"};
    const CLI::Validator exists = CLI::ExistingFile.description("");
    Options options;
    app.add_option("RECORDING", options.recording, "a recording.h5 with a section \"rest\"")
        ->required()
        ->check(exists)
        ->type_name("");
    app.add_option("--known", options.known, "what no recording can say: runs/known.yaml")
        ->required()
        ->check(exists)
        ->type_name("FILE");
    app.add_option("--magnet", options.magnet, "its place on the flange, in m, to within 40 mm")
        ->required()
        ->expected(3)
        ->check(CLI::Range(-1.0, 1.0))
        ->option_text("X Y Z REQUIRED");
    app.add_option("--output", options.output, "the system.yaml to write")
        ->required()
        ->type_name("FILE");
    app.add_option("--leave-out", options.unseen, "sections that only the check sees")
        ->capture_default_str()
        ->type_name("SECTION");
    app.add_option("--without", options.without, "magnetometers that do not work")->type_name("ID");
    app.set_version_flag("--version", MIPE_VERSION);
    try {
        app.parse(argc, argv);
    } catch (const CLI::ParseError& error) {
        return app.exit(error) == 0 ? 0 : 2;  // --help and --version are no mistakes
    }
    try {
        work(options);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << app.get_name() << ": " << error.what() << '\n';
        return 1;
    }
}
