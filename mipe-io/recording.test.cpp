#include <mipe-io/recording.hpp>

#include <H5Cpp.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <ranges>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace mipe {
namespace {

namespace fs = std::filesystem;

using Eigen::Vector3d;
using namespace std::chrono_literals;
using testing::AllOf;
using testing::HasSubstr;
using testing::ThrowsMessage;

const fs::path kExample = fs::path(MIPE_TESTDATA) / "recording.h5";

/// The example has times beyond 2^53 ns, which a double would round.
constexpr Time kStart{9'007'199'254'740'993ns};

TEST(Recording, HasWhatIsInTheFile) {
    const Recording recording = read_recording(kExample);

    ASSERT_EQ(recording.imu.size(), 3);
    const auto& [time, reading] = recording.imu.front();
    EXPECT_EQ(time, kStart);
    EXPECT_EQ(reading.motion.duration, 2500us);
    EXPECT_LT((reading.motion.angle - Vector3d(1e-5, 2e-5, 3e-5)).norm(), 1e-15);
    EXPECT_LT((reading.motion.velocity - Vector3d(11e-5, 12e-5, 2450e-5)).norm(), 1e-15);
    EXPECT_EQ(reading.clipped, 0);
    EXPECT_EQ(recording.imu.back().time, kStart + 10ms + 300ns);
    EXPECT_EQ(recording.imu.back().value.clipped, 8 | 32);

    ASSERT_EQ(recording.magnetometers.size(), 4);
    EXPECT_EQ(recording.magnetometers.front().time, kStart + 1ns);
    EXPECT_LT((recording.magnetometers.front().value.field - Vector3d(21e-6, -22e-6, 23e-6)).norm(),
              1e-15);
    EXPECT_EQ(recording.magnetometers.back().value.sensor, SensorId{0});
    EXPECT_EQ(recording.magnetometers.back().value.clipped, 1);

    ASSERT_EQ(recording.robot.size(), 2);
    const auto& [when, flange] = recording.robot.front();
    EXPECT_EQ(when, kStart + 2ns);
    EXPECT_EQ(flange.translation, Vector3d(-0.41, 0.42, 0.43));
    const Eigen::Vector4d xyzw = flange.rotation.quaternion().coeffs();
    EXPECT_LT((xyzw - Eigen::Vector4d(0.1, -0.3, 0.3, 0.9)).norm(), 1e-15);

    ASSERT_EQ(recording.sections.size(), 2);
    EXPECT_EQ(recording.sections.front().name, "swing");
    EXPECT_EQ(recording.sections.back().name, "Höhe 2");
    EXPECT_EQ(recording.sections.back().start, kStart + 6ms + 3ns);
    EXPECT_EQ(recording.sections.back().end, kStart + 12ms + 3ns);
}

/// A file of this test alone.
fs::path here() {
    const auto* test = testing::UnitTest::GetInstance()->current_test_info();
    return fs::path(testing::TempDir()) / (std::string(test->name()) + ".h5");
}

/// The example, changed, in a file of its own.
fs::path changed(const std::function<void(H5::H5File&)>& change) {
    const fs::path path = here();
    fs::remove(path);
    fs::copy_file(kExample, path);
    H5::H5File file(path.string(), H5F_ACC_RDWR);
    change(file);
    return path;
}

TEST(Recording, IsNotOpenedForWriting) {
    const fs::path path = changed([](H5::H5File&) {});
    fs::permissions(path, fs::perms::owner_read);
    EXPECT_EQ(read_recording(path).imu.size(), 3);
}

void expect_refused(const fs::path& path, const char* why) {
    EXPECT_THAT([&] { read_recording(path); },
                ThrowsMessage<std::runtime_error>(AllOf(HasSubstr(path.string()), HasSubstr(why))));
}

TEST(Recording, IsRefusedIfItIsNoHdf5) {
    expect_refused(fs::path(MIPE_TESTDATA) / "lab.yaml", "cannot be opened as HDF5");
    expect_refused("nowhere.h5", "cannot be opened as HDF5");
}

TEST(Recording, IsRefusedIfItIsAnotherKindOfFile) {
    expect_refused(changed([](H5::H5File& file) {
                       const H5::Attribute schema = file.openAttribute("schema");
                       schema.write(schema.getDataType(), std::string("mipe/result"));
                   }),
                   "no mipe/recording, version 1");
}

TEST(Recording, IsRefusedInAnotherVersion) {
    expect_refused(changed([](H5::H5File& file) {
                       const int other = 2;
                       file.openAttribute("version").write(H5::PredType::NATIVE_INT, &other);
                   }),
                   "no mipe/recording, version 1");
}

TEST(Recording, IsRefusedWithoutADataSet) {
    expect_refused(changed([](H5::H5File& file) { file.unlink("imu/angle"); }), "imu/angle");
}

TEST(Recording, IsRefusedIfARowIsNotWhole) {
    expect_refused(changed([](H5::H5File& file) {
                       file.unlink("magnetometers/clipped");
                       const hsize_t rows = 3;
                       file.createDataSet("magnetometers/clipped", H5::PredType::STD_U8LE,
                                          H5::DataSpace(1, &rows));
                   }),
                   "not equally long");
}

TEST(Recording, IsRefusedIfARowHasTooManyNumbers) {
    expect_refused(changed([](H5::H5File& file) {
                       file.unlink("robot/position");
                       const std::array<hsize_t, 2> size{2, 4};
                       file.createDataSet("robot/position", H5::PredType::IEEE_F64LE,
                                          H5::DataSpace(2, size.data()));
                   }),
                   "robot/position has 4 numbers in a row");
}

TEST(Recording, IsRefusedIfARotationIsNone) {
    expect_refused(
        changed([](H5::H5File& file) {
            std::array<double, 8> none{};  // two rows
            none.fill(std::numeric_limits<double>::quiet_NaN());
            file.openDataSet("robot/rotation").write(none.data(), H5::PredType::NATIVE_DOUBLE);
        }),
        "a rotation is no quaternion of length 1");
}

TEST(Recording, IsRefusedIfANameIsANumber) {
    expect_refused(changed([](H5::H5File& file) {
                       file.unlink("robot/sections/name");
                       const hsize_t rows = 2;
                       file.createDataSet("robot/sections/name", H5::PredType::STD_I64LE,
                                          H5::DataSpace(1, &rows));
                   }),
                   "H5Dread");
}

TEST(Recording, IsReadAsItWasWritten) {
    const Recording expected = read_recording(kExample);
    const fs::path path = here();
    std::ofstream(path) << "a file that was there before";
    write_recording(path, expected, "by a test");
    const Recording found = read_recording(path);

    ASSERT_EQ(found.imu.size(), expected.imu.size());
    for (const auto& [one, other] : std::views::zip(found.imu, expected.imu)) {
        EXPECT_EQ(one.time, other.time);
        EXPECT_EQ(one.value.motion.duration, other.value.motion.duration);
        EXPECT_EQ(one.value.motion.angle, other.value.motion.angle);
        EXPECT_EQ(one.value.motion.velocity, other.value.motion.velocity);
        EXPECT_EQ(one.value.clipped, other.value.clipped);
    }
    ASSERT_EQ(found.magnetometers.size(), expected.magnetometers.size());
    for (const auto& [one, other] : std::views::zip(found.magnetometers, expected.magnetometers)) {
        EXPECT_EQ(one.time, other.time);
        EXPECT_EQ(one.value.sensor, other.value.sensor);
        EXPECT_EQ(one.value.field, other.value.field);
        EXPECT_EQ(one.value.clipped, other.value.clipped);
    }
    ASSERT_EQ(found.robot.size(), expected.robot.size());
    for (const auto& [one, other] : std::views::zip(found.robot, expected.robot)) {
        EXPECT_EQ(one.time, other.time);
        EXPECT_LT((one.value - other.value).norm(), 1e-15);
    }
    ASSERT_EQ(found.sections.size(), expected.sections.size());
    for (const auto& [one, other] : std::views::zip(found.sections, expected.sections)) {
        EXPECT_EQ(one.name, other.name);
        EXPECT_EQ(one.start, other.start);
        EXPECT_EQ(one.end, other.end);
    }
}

std::string type_of(const H5::AbstractDs& thing) {
    const H5T_class_t type = thing.getTypeClass();
    const int characters = type == H5T_STRING ? thing.getStrType().getCset() : 0;
    return std::format("type {}, {} bytes, characters {}", static_cast<int>(type),
                       thing.getDataType().getSize(), characters);
}

std::string text(const H5::Attribute& attribute) {
    std::string value;
    attribute.read(attribute.getStrType(), value);
    return value;
}

/// What is in a group and in those within it: the type, the size and the unit of each data set.
void outline(const H5::Group& group, const std::string& within,
             std::map<std::string, std::string>& found) {
    for (hsize_t i = 0; i < group.getNumObjs(); ++i) {
        const std::string name = within + group.getObjnameByIdx(i);
        if (group.childObjType(name) == H5O_TYPE_GROUP) {
            found[name] = "group";
            outline(group.openGroup(name), name + "/", found);
            continue;
        }
        const H5::DataSet set = group.openDataSet(name);
        std::array<hsize_t, 2> size{0, 0};
        set.getSpace().getSimpleExtentDims(size.data());
        found[name] = std::format("{}, {} x {}, {}", type_of(set), size[0], size[1],
                                  set.attrExists("units") ? text(set.openAttribute("units")) : "");
    }
}

std::map<std::string, std::string> outline(const fs::path& path) {
    const H5::H5File file(path.string(), H5F_ACC_RDONLY);
    std::map<std::string, std::string> found;
    for (const char* name : {"schema", "version", "made"}) {
        found[name] = type_of(file.openAttribute(name));
    }
    outline(file, "/", found);
    return found;
}

TEST(Recording, IsWrittenLikeTheExample) {
    // Which the writer in Python makes, as python/tests/test_recording.py sees to.
    write_recording(here(), read_recording(kExample), "by a test");
    EXPECT_EQ(outline(here()), outline(kExample));
    EXPECT_EQ(text(H5::H5File(here().string(), H5F_ACC_RDONLY).openAttribute("made")), "by a test");
}

TEST(Recording, CanLackWhatWasNotMeasured) {
    Recording recording = read_recording(kExample);
    recording.magnetometers.clear();
    recording.sections.clear();
    write_recording(here(), recording, "by a test");
    const Recording found = read_recording(here());
    EXPECT_EQ(found.imu.size(), 3);
    EXPECT_TRUE(found.magnetometers.empty());
    EXPECT_TRUE(found.sections.empty());
}

TEST(Recording, SaysWhereItCannotBeWritten) {
    EXPECT_THAT(
        [] { write_recording("nowhere/recording.h5", {}, "by a test"); },
        ThrowsMessage<std::runtime_error>(HasSubstr("nowhere/recording.h5: it cannot be written")));
}

}  // namespace
}  // namespace mipe
