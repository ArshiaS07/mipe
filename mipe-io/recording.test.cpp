#include <mipe-io/recording.hpp>

#include <H5Cpp.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>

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

}  // namespace
}  // namespace mipe
