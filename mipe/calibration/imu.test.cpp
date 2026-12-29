#include <mipe/calibration/imu.hpp>

#include <mipe/calibration/made_up_rig.hpp>
#include <mipe/geometry/manifold.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

namespace mipe {
namespace {

using Eigen::Vector3d;
using namespace std::chrono_literals;
using testing::HasSubstr;
using testing::ThrowsMessage;

const System kSystem = made_up_system();

/// The IMU of a system as the flange sees it.
ImuFit on_flange(const System& system) {
    const SE3d pose = system.capsule * system.imu.pose;
    const Eigen::Matrix3d turn = pose.rotation.inverse().matrix();
    return {.gyroscope = system.imu.gyroscope.response * turn,
            .gyroscope_offset = system.imu.gyroscope.offset,
            .accelerometer = system.imu.accelerometer.response * turn,
            .accelerometer_offset = system.imu.accelerometer.offset,
            .position = pose.translation,
            .gravity = system.earth.gravity};
}

/// Up to what the velocity changes unevenly within a motion.
void expect_equal(const ImuFit& found, const ImuFit& right) {
    EXPECT_LT((found.gyroscope - right.gyroscope).norm(), 1e-9);
    EXPECT_LT((found.gyroscope_offset - right.gyroscope_offset).norm(), 1e-9);
    EXPECT_LT((found.accelerometer - right.accelerometer).norm(), 1e-5);
    EXPECT_LT((found.accelerometer_offset - right.accelerometer_offset).norm(), 1e-5);
    EXPECT_LT((found.position - right.position).norm(), 1e-5);
    EXPECT_LT((found.gravity - right.gravity).norm(), 1e-5);
}

TEST(ImuFit, IsFoundFromItsMotionsAndTheRobot) {
    const Recording run = made_up_run(kSystem);
    expect_equal(fit_imu(run, run.sections, kSystem.earth.rate), on_flange(kSystem));
}

TEST(ImuFit, IsFoundIfItIsUpsideDownOnTheFlange) {
    // With every gain and gravity the other way round only the acceleration of the flange does not
    // fit, which is small. So the start has to be on the right side.
    System system = made_up_system();
    system.capsule.rotation = SO3d();
    system.imu.pose.rotation = SO3d::exp({3.1, 0.1, 0});
    const Recording run = made_up_run(system);
    expect_equal(fit_imu(run, run.sections, system.earth.rate), on_flange(system));
}

TEST(ImuFit, IsFoundAlthoughTheArmTrembles) {
    // By 0.01 mm and 0.01 mrad from one row to the next. Over a few milliseconds that is a larger
    // acceleration than that of the motion.
    Recording run = made_up_run(kSystem);
    std::mt19937_64 random(1);
    std::normal_distribution<double> normal(0, 1e-5);
    for (auto& [_, flange] : run.robot) {
        flange = flange + Tangent<SE3d>::NullaryExpr([&] { return normal(random); });
    }
    const ImuFit found = fit_imu(run, run.sections, kSystem.earth.rate);
    EXPECT_LT((found.position - on_flange(kSystem).position).norm(), 1e-3);
}

TEST(ImuFit, IsFoundWhereRowsAreMissingOrClipped) {
    Recording run = made_up_run(kSystem);
    const auto at = run.imu.begin() + 1000;  // while the arm moves
    for (auto& [_, reading] : std::ranges::subrange(at + 50, at + 53)) {
        reading.clipped = 8;
        reading.motion.velocity.x() = 1;
    }
    run.imu.erase(at, at + 25);
    run.imu.erase(run.imu.begin() + 100);  // at rest
    run.robot.erase(run.robot.begin());
    expect_equal(fit_imu(run, run.sections, kSystem.earth.rate), on_flange(kSystem));
}

TEST(ImuFit, NeedsLongEnoughSections) {
    const Recording run = made_up_run(kSystem);
    const std::vector<Section> brief{
        {.name = "brief", .start = run.sections[1].start, .end = run.sections[1].start + 3s}};
    EXPECT_THAT([&] { fit_imu(run, brief, kSystem.earth.rate); },
                ThrowsMessage<std::runtime_error>(HasSubstr("too short")));
}

TEST(ImuError, IsTheOffsetThatIsWrong) {
    const Recording run = made_up_run(kSystem);
    System wrong = kSystem;
    const ImuError none = error_of(wrong, run, run.sections);
    EXPECT_LT(none.turn, 1e-9);
    EXPECT_LT(none.acceleration, 1e-5);

    auto& [_, gyroscope, accelerometer] = wrong.imu;
    gyroscope.offset += gyroscope.response * Vector3d(0.001, 0, 0);
    accelerometer.offset += accelerometer.response * Vector3d(0, 0, 0.03);
    const ImuError found = error_of(wrong, run, run.sections);
    EXPECT_NEAR(found.turn, 2 * 0.001 / std::sqrt(3), 1e-9);
    // The flange turns a little in 0.4 s, which makes the mean shorter.
    EXPECT_NEAR(found.acceleration, 0.03 / std::sqrt(3), 2e-5);
}

}  // namespace
}  // namespace mipe
