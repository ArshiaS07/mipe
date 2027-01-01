// From path.txt and system.yaml to recording.h5, and from there back to system.yaml. This is what
// mipe-simulate and mipe-calibrate do.

#include <mipe-io/path.hpp>
#include <mipe-io/recording.hpp>
#include <mipe-io/system.hpp>
#include <mipe/calibration/calibrate.hpp>
#include <mipe/geometry/manifold.hpp>
#include <mipe/simulation/simulate.hpp>
#include <mipe/testing/made_up_rig.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <print>
#include <ranges>
#include <string>
#include <vector>

namespace mipe {
namespace {

namespace fs = std::filesystem;

using Eigen::Vector3d;

/// The made-up path over the magnetometers of testdata/system.yaml, written as mipe-plan does it.
void write_path(const fs::path& path) {
    const SE3d there{SO3d(), {-0.4775, -0.145, 0}};
    std::ofstream file(path);
    for (int i = 0; i <= 1800; ++i) {
        if (i == 0 || i == 200 || i == 1400) {
            std::println(file, "# section {}", i == 0 ? "rest" : i == 200 ? "move" : "check");
        }
        const SE3d flange = there * made_up_path(i * 0.02);
        const Vector3d p = flange.translation;
        const Eigen::Vector4d q = flange.rotation.quaternion().coeffs();
        std::println(file, "{:.6f} {:.7f} {:.7f} {:.7f} {:.7f} {:.7f} {:.7f} {:.7f}", i * 0.02,
                     p.x(), p.y(), p.z(), q[0], q[1], q[2], q[3]);
    }
}

/// The example without noise, so that only mistakes are left.
System quiet_example() {
    System system = read_system(fs::path(MIPE_TESTDATA) / "system.yaml");
    system.imu.gyroscope.noise.covariance.setZero();
    system.imu.accelerometer.noise.covariance.setZero();
    for (Magnetometer& sensor : system.magnetometers) {
        sensor.transducer.noise.covariance.setZero();
    }
    return system;
}

/// The sensors feel a smooth curve, and the recording has the path that the robot was told to take.
/// Here one is up to 34 um beside the other. This is what the tolerances leave room for.
void expect_near(const SE3d& found, const SE3d& right, double turn, double place) {
    const Tangent<SE3d> off = found - right;
    EXPECT_LT(off.head<3>().norm(), turn);
    EXPECT_LT(off.tail<3>().norm(), place);
}

void expect_near(const Transducer& found, const Transducer& right, double offset) {
    EXPECT_LT((found.response - right.response).norm(), 2e-4);
    EXPECT_LT((found.offset - right.offset).norm(), offset);
    EXPECT_NEAR(found.rate / right.rate, 1, 1e-6);
}

TEST(RoundTrip, GivesBackTheSystem) {
    const fs::path folder = testing::TempDir();
    write_path(folder / "round_trip.txt");
    write_system(folder / "round_trip_in.yaml", quiet_example(), "by a test");

    const System right = read_system(folder / "round_trip_in.yaml");
    write_recording(folder / "round_trip.h5",
                    simulate(read_path(folder / "round_trip.txt"), right, 1), "by a test");

    const std::vector<std::string> unseen{"check"};
    const Calibration calibration = calibrate(read_recording(folder / "round_trip.h5"),
                                              read_known(MIPE_KNOWN), {0.04, 0, 0.30}, unseen);
    write_system(folder / "round_trip_out.yaml", calibration.system, "by a test");
    const System found = read_system(folder / "round_trip_out.yaml");

    ASSERT_EQ(found.magnetometers.size(), right.magnetometers.size());
    for (const auto& [one, other] : std::views::zip(found.magnetometers, right.magnetometers)) {
        EXPECT_EQ(one.id, other.id);
        expect_near(one.pose, other.pose, 2e-4, 1e-5);
        expect_near(one.transducer, other.transducer, 1.5e-9);
    }
    EXPECT_LT((found.magnet.position - right.magnet.position).norm(), 1e-6);
    EXPECT_LT((found.magnet.moment - right.magnet.moment).norm(), 3e-5);
    expect_near(found.imu.pose, right.imu.pose, 4e-5, 5e-4);
    expect_near(found.imu.gyroscope, right.imu.gyroscope, 2e-6);
    expect_near(found.imu.accelerometer, right.imu.accelerometer, 1e-3);
    EXPECT_LT((found.earth.gravity - right.earth.gravity).norm(), 4e-5);
}

}  // namespace
}  // namespace mipe
