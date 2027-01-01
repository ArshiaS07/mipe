#include <mipe-io/recording.hpp>

#include <mipe-io/file.hpp>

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

using Eigen::Vector3d;

constexpr std::string_view kSchema = "mipe/recording";
constexpr std::int64_t kVersion = 1;

std::string text(const H5::Exception& error) {
    return std::format("{}: {}", error.getFuncName(), error.getDetailMsg());
}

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

/// As h5py writes text: UTF-8, as long as it is. In memory it is a char*.
H5::StrType text_type() {
    H5::StrType type(H5::PredType::C_S1, H5T_VARIABLE);
    type.setCset(H5T_CSET_UTF8);
    return type;
}

std::vector<std::string> read_text(const H5::H5File& file, const std::string& name) {
    const H5::DataSet set = open(file, name);
    const H5::StrType type = text_type();
    std::vector<char*> rows(static_cast<std::size_t>(set.getSpace().getSimpleExtentNpoints()));
    if (rows.empty()) {
        return {};  // HDF5 refuses to give back what it never took
    }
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
    std::int64_t version = 0;
    if (file.attrExists("schema") && file.attrExists("version")) {
        const H5::Attribute name = file.openAttribute("schema");
        name.read(name.getStrType(), schema);
        file.openAttribute("version").read(in_memory<std::int64_t>(), &version);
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
    for (auto [time, position, xyzw] :
         together(read<std::int64_t, Time>(file, "robot/time"),
                  read<double, Vector3d>(file, "robot/position"),
                  read<double, std::array<double, 4>>(file, "robot/rotation"))) {
        recording.robot.push_back({time, {rotation(xyzw), position}});
    }
    for (auto [name, start, end] : together(read_text(file, "robot/sections/name"),
                                            read<std::int64_t, Time>(file, "robot/sections/start"),
                                            read<std::int64_t, Time>(file, "robot/sections/end"))) {
        recording.sections.push_back({name, start, end});
    }
    return recording;
}

void set_attribute(const H5::H5Object& object, const char* name, std::string_view text) {
    const H5::StrType type = text_type();
    object.createAttribute(name, type, H5::DataSpace()).write(type, std::string(text));
}

/// A data set with a row for each element, compressed. An Element is a row of numbers, as in read().
template <class Element>
void write(const H5::H5File& file, const std::string& name, const H5::DataType& type,
           const std::vector<Element>& rows, std::string_view unit = "") {
    constexpr hsize_t kRowsAtOnce = 4096;  // are compressed together
    const std::array<hsize_t, 2> size{rows.size(), sizeof(Element) / type.getSize()};
    // A chunk may be larger than the table only if the table can grow.
    const std::array<hsize_t, 2> most{H5S_UNLIMITED, size[1]};
    const std::array<hsize_t, 2> chunk{kRowsAtOnce, size[1]};
    const int dimensions = size[1] == 1 ? 1 : 2;
    H5::DSetCreatPropList compressed;
    compressed.setChunk(dimensions, chunk.data());
    compressed.setShuffle();
    compressed.setDeflate(4);  // of 9, what h5py takes too
    const H5::DataSet set = file.createDataSet(
        name, type, H5::DataSpace(dimensions, size.data(), most.data()), compressed);
    set.write(static_cast<const void*>(rows.data()), type);
    if (!unit.empty()) {
        set_attribute(set, "units", unit);
    }
}

/// One thing of every row.
template <class Row, class Member>
auto column(const std::vector<Row>& rows, Member member) {
    return rows | std::views::transform(member) | std::ranges::to<std::vector>();
}

void write(const H5::H5File& file, const Recording& recording, std::string_view made) {
    const H5::DataType& whole = in_memory<std::int64_t>();
    const H5::DataType& number = in_memory<double>();
    const H5::DataType& byte = in_memory<std::uint8_t>();

    set_attribute(file, "schema", kSchema);
    file.createAttribute("version", whole, H5::DataSpace()).write(whole, &kVersion);
    set_attribute(file, "made", made);

    file.createGroup("imu");
    const auto& imu = recording.imu;
    write(file, "imu/time", whole, column(imu, &Stamped<ImuReading>::time), "ns");
    write(file, "imu/duration", whole,
          column(imu, [](const auto& row) { return row.value.motion.duration; }), "ns");
    write(file, "imu/angle", number,
          column(imu, [](const auto& row) { return row.value.motion.angle; }), "rad");
    write(file, "imu/velocity", number,
          column(imu, [](const auto& row) { return row.value.motion.velocity; }), "m/s");
    write(file, "imu/clipped", byte,
          column(imu, [](const auto& row) { return row.value.clipped; }));

    file.createGroup("magnetometers");
    const auto& fields = recording.magnetometers;
    write(file, "magnetometers/time", whole, column(fields, &Stamped<MagnetometerReading>::time),
          "ns");
    write(file, "magnetometers/sensor", byte,
          column(fields, [](const auto& row) { return row.value.sensor; }));
    write(file, "magnetometers/field", number,
          column(fields, [](const auto& row) { return row.value.field; }), "T");
    write(file, "magnetometers/clipped", byte,
          column(fields, [](const auto& row) { return row.value.clipped; }));

    file.createGroup("robot");
    const auto& robot = recording.robot;
    write(file, "robot/time", whole, column(robot, &Stamped<SE3d>::time), "ns");
    write(file, "robot/position", number,
          column(robot, [](const auto& row) { return row.value.translation; }), "m");
    // Eigen keeps a quaternion as x, y, z, w too.
    write(file, "robot/rotation", number,
          column(robot, [](const auto& row) { return row.value.rotation.quaternion(); }));

    file.createGroup("robot/sections");
    const auto& sections = recording.sections;
    write(file, "robot/sections/name", text_type(),
          column(sections, [](const Section& section) { return section.name.c_str(); }));
    write(file, "robot/sections/start", whole, column(sections, &Section::start), "ns");
    write(file, "robot/sections/end", whole, column(sections, &Section::end), "ns");
}

}  // namespace

Recording read_recording(const std::filesystem::path& path) {
    H5::Exception::dontPrint();
    H5::H5File file;
    try {
        file.openFile(path.string(), H5F_ACC_RDONLY);
    } catch (const H5::Exception&) {
        throw wrong(path, "it cannot be opened as HDF5");
    }
    try {
        return read(file);
    } catch (const H5::Exception& error) {
        throw wrong(path, text(error));
    } catch (const std::runtime_error& error) {
        throw wrong(path, error.what());
    }
}

void write_recording(const std::filesystem::path& path, const Recording& recording,
                     std::string_view made) {
    H5::Exception::dontPrint();
    try {
        H5::H5File file(path.string(), H5F_ACC_TRUNC);
        write(file, recording, made);
        file.close();  // the last rows go to the disk here, and an error would not leave a destructor
    } catch (const H5::Exception& error) {
        throw wrong(path, "it cannot be written, " + text(error));
    }
}

}  // namespace mipe
