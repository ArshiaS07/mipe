#include <mipe-io/system.hpp>

#include <mipe/testing/made_up_rig.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>

namespace mipe {
namespace {

namespace fs = std::filesystem;

using Eigen::Vector3d;
using testing::AllOf;
using testing::HasSubstr;
using testing::StartsWith;
using testing::ThrowsMessage;

/// A file of this test alone.
fs::path here(std::string_view name) {
    const auto* test = testing::UnitTest::GetInstance()->current_test_info();
    return fs::path(testing::TempDir()) / std::format("{}-{}", test->name(), name);
}

std::string content(const fs::path& path) {
    std::ifstream file(path);
    return {std::istreambuf_iterator<char>(file), {}};
}

/// The made-up system in a file, with one piece of its text replaced.
fs::path spoiled(std::string_view old, std::string_view other) {
    const fs::path path = here("system.yaml");
    write_system(path, made_up_system(), "by a test");
    std::string text = content(path);
    const auto at = text.find(old);
    EXPECT_NE(at, std::string::npos) << old;
    std::ofstream(path) << text.replace(at, old.size(), other);
    return path;
}

/// Seven digits are written, so numbers of the size of 1 differ by at most 5e-8.
void expect_same(const Transducer& found, const Transducer& right) {
    EXPECT_LT((found.response - right.response).cwiseAbs().maxCoeff(), 1e-6);
    EXPECT_LT((found.offset - right.offset).cwiseAbs().maxCoeff(), 1e-7);
    EXPECT_TRUE(found.noise.covariance.isApprox(right.noise.covariance, 1e-6));
    EXPECT_TRUE(found.noise.random_walk.isApprox(right.noise.random_walk, 1e-6));
    EXPECT_NEAR(found.range / right.range, 1, 1e-6);
    EXPECT_NEAR(found.rate / right.rate, 1, 1e-6);
}

TEST(SystemFile, HasWhatIsInTheExample) {
    const System system = read_system(fs::path(MIPE_TESTDATA) / "system.yaml");
    ASSERT_EQ(system.magnetometers.size(), 5);
    const auto& [id, pose, transducer] = system.magnetometers[2];
    EXPECT_EQ(id, SensorId{12});
    EXPECT_EQ(pose.translation, Vector3d(-0.4526164, -0.1145770, 0.05368552));
    EXPECT_EQ(transducer.range, 340e-6);
    EXPECT_EQ(transducer.rate, 39.39584);
    EXPECT_EQ(system.magnet.position, Vector3d(0.04250112, -0.004060700, 0.2970233));
    EXPECT_EQ(system.imu.gyroscope.offset, Vector3d(0.008561897, 0.004408719, 0.003917397));
    EXPECT_EQ(system.imu.accelerometer.rate, 400.0177);
}

TEST(SystemFile, GivesBackWhatWasWritten) {
    const System right = made_up_system();
    const fs::path path = here("system.yaml");
    write_system(path, right, "by \"a test\"");
    EXPECT_THAT(content(path), HasSubstr("\nmade: \"by \\\"a test\\\"\"\n"));
    // A number without a point is text to some readers of YAML, as 1e-06 is to PyYAML.
    EXPECT_THAT(content(path), HasSubstr(" rate: 100.0000\n"));

    const System found = read_system(path);
    ASSERT_EQ(found.magnetometers.size(), 3);
    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_EQ(found.magnetometers[i].id, right.magnetometers[i].id);
        EXPECT_LT((found.magnetometers[i].pose - right.magnetometers[i].pose).norm(), 1e-6);
        expect_same(found.magnetometers[i].transducer, right.magnetometers[i].transducer);
    }
    EXPECT_LT((found.capsule - right.capsule).norm(), 1e-6);
    EXPECT_TRUE(found.magnet.position.isApprox(right.magnet.position, 1e-6));
    EXPECT_TRUE(found.magnet.moment.isApprox(right.magnet.moment, 1e-6));
    EXPECT_LT((found.imu.pose - right.imu.pose).norm(), 1e-6);
    expect_same(found.imu.gyroscope, right.imu.gyroscope);
    expect_same(found.imu.accelerometer, right.imu.accelerometer);
    EXPECT_TRUE(found.earth.gravity.isApprox(right.earth.gravity, 1e-6));
    EXPECT_TRUE(found.earth.rate.isApprox(right.earth.rate, 1e-6));
}

TEST(SystemFile, IsRefusedIfItIsNotWhole) {
    const auto refused = [](const fs::path& path, const char* why) {
        EXPECT_THAT([&] { read_system(path); },
                    ThrowsMessage<std::runtime_error>(
                        AllOf(StartsWith(path.string() + ": "), HasSubstr(why))));
    };
    refused("nowhere.yaml", "cannot be read");
    refused(spoiled("version: 1", "version: 2"), "no mipe/system, version 1");
    refused(spoiled("mipe/system", "mipe/known"), "no mipe/system, version 1");
    refused(spoiled("    offset:", "    ofset:"), "ofset");
    refused(spoiled("gravity: [", "# gravity: ["), "gravity");
    refused(spoiled("rotation: [", "rotation: [2.0, 0.0, 0.0, 0.0] # ["), "length 1");
}

TEST(SystemFile, CannotBeWrittenWhereThereIsNoFolder) {
    EXPECT_THAT([] { write_system("nowhere/system.yaml", made_up_system(), ""); },
                ThrowsMessage<std::runtime_error>(HasSubstr("nowhere/system.yaml")));
}

TEST(KnownFile, HasWhatIsInTheFile) {
    const fs::path path = here("known.yaml");
    std::ofstream(path) << R"(
capsule: {pose: {position: [0.1, 0.2, 0.3], rotation: [0.0, 0.6, 0.0, 0.8]}}  # as in system.yaml
magnetometer: {range: 340.0e-6, random_walk: [1.0e-18, 2.0e-18, 3.0e-18]}
gyroscope: {range: 17, random_walk: [4.0, 5.0, 6.0]}
accelerometer: {range: 78, random_walk: [7.0, 8.0, 9.0]}
earth_rate: [1.0e-5, 2.0e-5, 3.0e-5]
)";
    const Known known = read_known(path);
    EXPECT_EQ(known.capsule.translation, Vector3d(0.1, 0.2, 0.3));
    EXPECT_NEAR(known.capsule.rotation.quaternion().y(), 0.6, 1e-15);
    EXPECT_EQ(known.magnetometer.range, 340e-6);
    EXPECT_EQ(known.magnetometer.random_walk, Vector3d(1e-18, 2e-18, 3e-18));
    EXPECT_EQ(known.gyroscope.range, 17);
    EXPECT_EQ(known.gyroscope.random_walk, Vector3d(4, 5, 6));
    EXPECT_EQ(known.accelerometer.range, 78);
    EXPECT_EQ(known.accelerometer.random_walk, Vector3d(7, 8, 9));
    EXPECT_EQ(known.earth_rate, Vector3d(1e-5, 2e-5, 3e-5));
}

TEST(KnownFile, OfTheRepositoryCanBeRead) {
    const Known known = read_known(MIPE_KNOWN);
    EXPECT_EQ(known.magnetometer.range, 340e-6);
}

}  // namespace
}  // namespace mipe
