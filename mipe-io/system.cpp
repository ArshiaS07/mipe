#include <mipe-io/system.hpp>

#include <glaze/yaml.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <fstream>
#include <iterator>
#include <print>
#include <ranges>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mipe {
namespace yaml {  // Glaze looks into these types. Without linkage they would not do

using Row = std::array<double, 3>;
using Rows = std::array<Row, 3>;

struct Pose {
    Row position;
    std::array<double, 4> rotation;
};

struct Noise {
    Rows covariance;
    Row random_walk;
};

struct Transducer {
    Rows response;
    Row offset;
    Noise noise;
    double range;
    double rate;
};

struct Magnetometer {
    std::uint8_t id;
    Pose pose;
    Rows response;
    Row offset;
    Noise noise;
    double range;
    double rate;
};

struct Capsule {
    Pose pose;
};

struct Magnet {
    Row position;
    Row moment;
};

struct Imu {
    Pose pose;
    Transducer gyroscope;
    Transducer accelerometer;
};

struct System {
    std::string schema;
    int version;
    std::string made;
    std::vector<Magnetometer> magnetometers;
    Capsule capsule;
    Magnet magnet;
    Imu imu;
    Row gravity;
    Row earth_rate;
};

struct Kind {
    double range;
    Row random_walk;
};

struct Known {
    Capsule capsule;
    Kind magnetometer;
    Kind gyroscope;
    Kind accelerometer;
    Row earth_rate;
};

struct Options : glz::yaml::yaml_opts {
    bool error_on_missing_keys = true;
};

}  // namespace yaml

namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr std::string_view kSchema = "mipe/system";
constexpr int kVersion = 1;

std::runtime_error wrong(const std::filesystem::path& file, std::string_view why) {
    return std::runtime_error(std::format("{}: {}", file.string(), why));
}

template <class File>
File parse(const std::filesystem::path& path) {
    std::ifstream stream(path);
    if (!stream) {
        throw wrong(path, "it cannot be read");
    }
    const std::string text(std::istreambuf_iterator<char>(stream), {});
    File file{};
    if (const auto error = glz::read<yaml::Options{}>(file, text)) {
        throw wrong(path, glz::format_error(error, text));
    }
    return file;
}

Vector3d vector(const yaml::Row& row) {
    return Vector3d(row.data());
}

Matrix3d matrix(const yaml::Rows& rows) {
    return (Matrix3d() << vector(rows[0]), vector(rows[1]), vector(rows[2])).finished().transpose();
}

SE3d pose(const yaml::Pose& pose) {
    const Eigen::Quaterniond rotation(pose.rotation.data());  // x, y, z, w
    if (std::abs(rotation.norm() - 1) > 1e-3) {
        throw std::runtime_error("a rotation is no quaternion of length 1");
    }
    return {SO3d(rotation), vector(pose.position)};
}

/// For the entries of the IMU, and for a magnetometer, which has the same ones beside its pose.
Transducer transducer(const auto& entry) {
    return {.response = matrix(entry.response),
            .offset = vector(entry.offset),
            .noise = {.covariance = matrix(entry.noise.covariance),
                      .random_walk = vector(entry.noise.random_walk)},
            .range = entry.range,
            .rate = entry.rate};
}

Known::Kind kind(const yaml::Kind& kind) {
    return {.range = kind.range, .random_walk = vector(kind.random_walk)};
}

/// Seven digits, which is far more than is known. There is always a point, because 1e-06 without
/// one is a text for some readers.
std::string text(double number) {
    return std::format("{:#.7g}", number);
}

std::string text(const auto& numbers) {
    std::string all;
    for (const double number : numbers.reshaped()) {
        all += (all.empty() ? "[" : ", ") + text(number);
    }
    return all + "]";
}

/// The same lines so many spaces further in, except for the first one.
std::string indented(std::string_view lines, int spaces) {
    const std::string start = std::format("\n{:{}}", "", spaces);
    return lines | std::views::split('\n') | std::views::join_with(start) |
           std::ranges::to<std::string>();
}

std::string below(std::string_view key, std::string_view lines) {
    return std::format("{}:\n  {}", key, indented(lines, 2));
}

std::string text(std::string_view key, const Matrix3d& matrix) {
    return below(key, std::format("- {}\n- {}\n- {}", text(matrix.row(0)), text(matrix.row(1)),
                                  text(matrix.row(2))));
}

std::string text(const SE3d& pose) {
    return below("pose", std::format("position: {}\nrotation: {}", text(pose.translation),
                                     text(pose.rotation.quaternion().coeffs())));
}

std::string text(const Transducer& sensor) {
    return std::format("{}\noffset: {}\n{}\nrange: {}\nrate: {}", text("response", sensor.response),
                       text(sensor.offset),
                       below("noise", std::format("{}\nrandom_walk: {}",
                                                  text("covariance", sensor.noise.covariance),
                                                  text(sensor.noise.random_walk))),
                       text(sensor.range), text(sensor.rate));
}

}  // namespace

System read_system(const std::filesystem::path& path) {
    const auto file = parse<yaml::System>(path);
    if (file.schema != kSchema || file.version != kVersion) {
        throw wrong(path, std::format("this is no {}, version {}", kSchema, kVersion));
    }
    try {
        System system{
            .magnetometers = {},
            .capsule = pose(file.capsule.pose),
            .magnet = {.position = vector(file.magnet.position),
                       .moment = vector(file.magnet.moment)},
            .imu = {.pose = pose(file.imu.pose),
                    .gyroscope = transducer(file.imu.gyroscope),
                    .accelerometer = transducer(file.imu.accelerometer)},
            .earth = {.gravity = vector(file.gravity), .rate = vector(file.earth_rate)},
        };
        for (const yaml::Magnetometer& entry : file.magnetometers) {
            system.magnetometers.push_back({.id = SensorId{entry.id},
                                            .pose = pose(entry.pose),
                                            .transducer = transducer(entry)});
        }
        return system;
    } catch (const std::runtime_error& error) {
        throw wrong(path, error.what());
    }
}

void write_system(const std::filesystem::path& path, const System& system, std::string_view made) {
    std::ofstream file(path);
    std::print(file,
               "# What the rig is: docs/system.md. In m, T, A m2, rad/s, m/s2 and Hz.\n"
               "schema: {}\nversion: {}\nmade: {:?}\n\nmagnetometers:\n",
               kSchema, kVersion, made);
    for (const Magnetometer& sensor : system.magnetometers) {
        const std::string entry = std::format("id: {}\n{}\n{}", std::to_underlying(sensor.id),
                                              text(sensor.pose), text(sensor.transducer));
        std::print(file, "  - {}\n", indented(entry, 4));
    }
    const std::string magnet = std::format("position: {}\nmoment: {}", text(system.magnet.position),
                                           text(system.magnet.moment));
    const std::string imu = std::format("{}\n{}\n{}", text(system.imu.pose),
                                        below("gyroscope", text(system.imu.gyroscope)),
                                        below("accelerometer", text(system.imu.accelerometer)));
    std::print(file, "\n{}\n\n{}\n\n{}\n\ngravity: {}\nearth_rate: {}\n",
               below("capsule", text(system.capsule)), below("magnet", magnet), below("imu", imu),
               text(system.earth.gravity), text(system.earth.rate));
    if (!file.flush()) {
        throw wrong(path, "it cannot be written");
    }
}

Known read_known(const std::filesystem::path& path) {
    const auto file = parse<yaml::Known>(path);
    try {
        return {.capsule = pose(file.capsule.pose),
                .magnetometer = kind(file.magnetometer),
                .gyroscope = kind(file.gyroscope),
                .accelerometer = kind(file.accelerometer),
                .earth_rate = vector(file.earth_rate)};
    } catch (const std::runtime_error& error) {
        throw wrong(path, error.what());
    }
}

}  // namespace mipe
