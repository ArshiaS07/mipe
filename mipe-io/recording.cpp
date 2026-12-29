#include <mipe-io/recording.hpp>

#include <H5Cpp.h>

#include <algorithm>
#include <array>
#include <concepts>
#include <cstdint>
#include <format>
#include <functional>
#include <ranges>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mipe {
namespace {

using Eigen::Quaterniond;
using Eigen::Vector3d;

constexpr std::string_view kSchema = "mipe/recording";
constexpr int kVersion = 1;

template <class Number>
const H5::PredType& in_memory() {
    if constexpr (std::same_as<Number, double>) {
        return H5::PredType::NATIVE_DOUBLE;
    } else if constexpr (std::same_as<Number, std::int64_t>) {
        return H5::PredType::NATIVE_INT64;
    } else {
        static_assert(std::same_as<Number, std::uint8_t>);
        return H5::PredType::NATIVE_UINT8;
    }
}

H5::DataSet open(const H5::H5File& file, const std::string& name) {
    try {
        return file.openDataSet(name);
    } catch (const H5::Exception&) {
        throw std::runtime_error("there is no data set " + name);
    }
}

/// The rows of a data set. An Element is what a row of numbers is in memory: Vector3d for three
/// doubles.
template <class Number, class Element = Number>
std::vector<Element> read(const H5::H5File& file, const std::string& name) {
    const H5::DataSet set = open(file, name);
    const H5::DataSpace space = set.getSpace();
    std::array<hsize_t, 2> size{0, 1};
    if (space.getSimpleExtentNdims() <= 2) {
        space.getSimpleExtentDims(size.data());
    }
    if (size[1] * sizeof(Number) != sizeof(Element)) {
        throw std::runtime_error(std::format("{} has {} numbers in a row", name, size[1]));
    }
    std::vector<Element> rows(size[0]);
    set.read(rows.data(), in_memory<Number>());
    return rows;
}

std::vector<std::string> read_text(const H5::H5File& file, const std::string& name) {
    const H5::DataSet set = open(file, name);
    const H5::StrType type = set.getStrType();
    std::vector<char*> rows(static_cast<std::size_t>(set.getSpace().getSimpleExtentNpoints()));
    void* const first = static_cast<void*>(rows.data());
    set.read(first, type);
    std::vector<std::string> text(rows.begin(), rows.end());
    H5::DataSet::vlenReclaim(first, type, set.getSpace());
    return text;
}

/// Data sets of one group, row by row.
template <class... Columns>
auto together(Columns... columns) {
    const std::array sizes{columns.size()...};
    if (std::ranges::adjacent_find(sizes, std::not_equal_to{}) != sizes.end()) {
        throw std::runtime_error("the data sets of a group are not equally long");
    }
    return std::views::zip(std::move(columns)...);
}

void check_version(const H5::H5File& file) {
    std::string schema;
    int version = 0;
    if (file.attrExists("schema") && file.attrExists("version")) {
        const H5::Attribute name = file.openAttribute("schema");
        name.read(name.getStrType(), schema);
        file.openAttribute("version").read(H5::PredType::NATIVE_INT, &version);
    }
    if (schema != kSchema || version != kVersion) {
        throw std::runtime_error(std::format("this is no {}, version {}", kSchema, kVersion));
    }
}

Recording read(const H5::H5File& file) {
    check_version(file);
    Recording recording;
    for (auto [time, duration, angle, velocity, clipped] :
         together(read<std::int64_t, Time>(file, "imu/time"),
                  read<std::int64_t, Duration>(file, "imu/duration"),
                  read<double, Vector3d>(file, "imu/angle"),
                  read<double, Vector3d>(file, "imu/velocity"),
                  read<std::uint8_t>(file, "imu/clipped"))) {
        recording.imu.push_back({time, {{duration, angle, velocity}, clipped}});
    }
    for (auto [time, sensor, field, clipped] :
         together(read<std::int64_t, Time>(file, "magnetometers/time"),
                  read<std::uint8_t, SensorId>(file, "magnetometers/sensor"),
                  read<double, Vector3d>(file, "magnetometers/field"),
                  read<std::uint8_t>(file, "magnetometers/clipped"))) {
        recording.magnetometers.push_back({time, {sensor, field, clipped}});
    }
    // Eigen keeps a quaternion as x, y, z, w too.
    for (auto [time, position, rotation] :
         together(read<std::int64_t, Time>(file, "robot/time"),
                  read<double, Vector3d>(file, "robot/position"),
                  read<double, Quaterniond>(file, "robot/rotation"))) {
        recording.robot.push_back({time, {SO3d(rotation), position}});
    }
    for (auto [name, start, end] : together(read_text(file, "robot/sections/name"),
                                            read<std::int64_t, Time>(file, "robot/sections/start"),
                                            read<std::int64_t, Time>(file, "robot/sections/end"))) {
        recording.sections.push_back({name, start, end});
    }
    return recording;
}

}  // namespace

Recording read_recording(const std::filesystem::path& path) {
    const auto wrong = [&](std::string_view why) {
        return std::runtime_error(std::format("{}: {}", path.string(), why));
    };
    H5::Exception::dontPrint();
    H5::H5File file;
    try {
        file.openFile(path.string(), H5F_ACC_RDONLY);
    } catch (const H5::Exception&) {
        throw wrong("it cannot be opened as HDF5");
    }
    try {
        return read(file);
    } catch (const H5::Exception& error) {
        throw wrong(std::format("{}: {}", error.getFuncName(), error.getDetailMsg()));
    } catch (const std::runtime_error& error) {
        throw wrong(error.what());
    }
}

}  // namespace mipe
