#include <mipe-io/path.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <filesystem>
#include <format>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace mipe {
namespace {

namespace fs = std::filesystem;

using Eigen::Vector3d;
using namespace std::chrono_literals;
using testing::AllOf;
using testing::HasSubstr;
using testing::ThrowsMessage;

/// A file of this test alone.
fs::path file(std::string_view text) {
    const auto* test = testing::UnitTest::GetInstance()->current_test_info();
    fs::path path = fs::path(testing::TempDir()) / std::format("{}.txt", test->name());
    std::ofstream(path) << text;
    return path;
}

void expect_section(const Section& found, std::string_view name, Duration start, Duration end) {
    EXPECT_EQ(found.name, name);
    EXPECT_EQ(found.start, Time(start));
    EXPECT_EQ(found.end, Time(end));
}

TEST(PathFile, HasWhatIsInTheExample) {
    const Path path = read_path(fs::path(MIPE_TESTDATA) / "path.txt");
    ASSERT_EQ(path.flange.size(), 10);
    EXPECT_EQ(path.flange.front().time, Time(0s));
    EXPECT_EQ(path.flange[2].time, Time(4500ms));
    EXPECT_EQ(path.flange[2].value.translation, Vector3d(-0.4484, -0.1575, 0.397));
    EXPECT_EQ(path.flange[8].time, Time(12'123'456us));
    const auto& [time, pose] = path.flange[4];
    EXPECT_EQ(time, Time(6s));
    EXPECT_EQ(pose.translation, Vector3d(-0.3985822, -0.1916097, 0.3712315));
    const Eigen::Vector4d xyzw = pose.rotation.quaternion().coeffs();
    EXPECT_LT((xyzw - Eigen::Vector4d(0.6372885, 0.7594908, 0.0999889, -0.0839006)).norm(), 1e-7);

    ASSERT_EQ(path.sections.size(), 4);
    expect_section(path.sections[0], "rest", 0s, 2s);
    expect_section(path.sections[1], "without a waypoint of its own", 4750ms, 4750ms);
    expect_section(path.sections[2], "Höhe 2", 4750ms, 12'123'456us);
    expect_section(path.sections[3], "back", 12'123'456us, 13s);
}

TEST(PathFile, NeedsNoSections) {
    const Path path = read_path(file("0 1 2 3 0 0 0 1\n"));
    EXPECT_EQ(path.flange.size(), 1);
    EXPECT_TRUE(path.sections.empty());
}

TEST(PathFile, EndsALastSectionWithThePath) {
    const Path path =
        read_path(file("#time\r\n# section one\r\n1 0 0 0 0 0 0 1\r\n2 0 0 0 0 0 0 1\r\n"));
    ASSERT_EQ(path.sections.size(), 1);
    expect_section(path.sections[0], "one", 1s, 2s);
}

void expect_refused(std::string_view text, const char* where, const char* why) {
    const fs::path path = file(text);
    EXPECT_THAT([&] { read_path(path); }, ThrowsMessage<std::runtime_error>(AllOf(
                                              HasSubstr(path.string() + where), HasSubstr(why))));
}

TEST(PathFile, SaysWhichLineIsNoWaypoint) {
    expect_refused("# time\n\n0 1 2 3 0 0 0\n", ", line 3: ", "eight numbers");
    expect_refused("0 1 2 3 0 0 0 1 9\n", ", line 1: ", "eight numbers");
    expect_refused("0 1 2 3 0 0 0 1\n1 1 2 3 0 0 zero 1\n", ", line 2: ", "\"zero\" is no number");
    expect_refused("0 1 2m 3 0 0 0 1\n", ", line 1: ", "\"2m\" is no number");
    expect_refused("0 1 nan 3 0 0 0 1\n", ", line 1: ", "\"nan\" is no number");
    expect_refused("0 1 1e999 3 0 0 0 1\n", ", line 1: ", "\"1e999\" is no number");
    expect_refused("0 1 2 3 0 0 0.05 1\n", ", line 1: ", "no quaternion of length 1");
    expect_refused("0 1 2 3 0 0 0 1\n0 1 2 3 0 0 0 1\n", ", line 2: ", "not later");
}

TEST(PathFile, IsRefusedWithoutAWaypoint) {
    expect_refused("# section one\n", ": ", "no waypoint");
    EXPECT_THAT([] { read_path("nowhere/path.txt"); }, ThrowsMessage<std::runtime_error>(HasSubstr(
                                                           "nowhere/path.txt: it cannot be read")));
}

}  // namespace
}  // namespace mipe
