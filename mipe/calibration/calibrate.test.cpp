#include <mipe/calibration/calibrate.hpp>

#include <mipe/testing/made_up_rig.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <ranges>
#include <stdexcept>
#include <string>
#include <vector>

namespace mipe {
namespace {

using Eigen::Vector3d;
using namespace std::chrono_literals;
using testing::HasSubstr;
using testing::ThrowsMessage;

const std::vector<std::string> kUnseen{"check"};

Known known_of(const System& system) {
    const auto kind = [](const Transducer& sensor) {
        return Known::Kind{.range = sensor.range, .random_walk = sensor.noise.random_walk};
    };
    return {.capsule = system.capsule,
            .magnetometer = kind(system.magnetometers.front().transducer),
            .gyroscope = kind(system.imu.gyroscope),
            .accelerometer = kind(system.imu.accelerometer),
            .earth_rate = system.earth.rate};
}

/// From the magnet as somebody with a ruler finds it, 2 cm beside its place on the flange.
Calibration calibrate(const Recording& recording) {
    const System system = made_up_system();
    const Vector3d roughly =
        system.capsule * system.magnet.position + Vector3d(0.012, -0.012, 0.011);
    return calibrate(recording, known_of(system), roughly, kUnseen);
}

void expect_near(const Transducer& found, const Transducer& right, double tolerance) {
    EXPECT_LT((found.response - right.response).norm(), tolerance);
    EXPECT_LT((found.offset - right.offset).norm(), tolerance);
    EXPECT_EQ(found.noise.random_walk, right.noise.random_walk);
    EXPECT_EQ(found.range, right.range);
    EXPECT_NEAR(found.rate, right.rate, 1e-9);
}

/// Up to the noise, which these runs do not have.
void expect_made_up_system(const System& found) {
    const System right = made_up_system();
    ASSERT_EQ(found.magnetometers.size(), right.magnetometers.size());
    for (std::size_t i = 0; i < right.magnetometers.size(); ++i) {
        EXPECT_EQ(found.magnetometers[i].id, right.magnetometers[i].id);
        EXPECT_LT((found.magnetometers[i].pose - right.magnetometers[i].pose).norm(), 1e-8);
        expect_near(found.magnetometers[i].transducer, right.magnetometers[i].transducer, 1e-8);
    }
    EXPECT_LT((found.capsule - right.capsule).norm(), 1e-15);
    EXPECT_LT((found.magnet.position - right.magnet.position).norm(), 1e-8);
    EXPECT_LT((found.magnet.moment - right.magnet.moment).norm(), 1e-8);
    EXPECT_LT((found.imu.pose - right.imu.pose).norm(), 1e-5);
    expect_near(found.imu.gyroscope, right.imu.gyroscope, 1e-9);
    expect_near(found.imu.accelerometer, right.imu.accelerometer, 1e-5);
    EXPECT_LT((found.earth.gravity - right.earth.gravity).norm(), 1e-5);
    EXPECT_EQ(found.earth.rate, right.earth.rate);
}

TEST(Calibrate, FindsTheSystemWhereNothingScatters) {
    const auto [system, magnets, check] = calibrate(made_up_run(made_up_system()));
    expect_made_up_system(system);
    for (const Magnetd& magnet : magnets) {
        EXPECT_LT((magnet.position - system.magnet.position).norm(), 1e-8);
        EXPECT_LT((magnet.moment - system.magnet.moment).norm(), 0.1 * system.magnet.moment.norm());
    }
    EXPECT_LT(check.field, 1e-12);
    EXPECT_LT(check.near, 1e-7);
    EXPECT_LT(check.turn, 1e-9);
    EXPECT_LT(check.acceleration, 1e-5);
}

TEST(Calibrate, FindsAnImuThatKnowsItsWay) {
    // Through the 8 s that no fit has seen, by what it says alone, as a filter follows it
    const System right = made_up_system();
    const Recording run = made_up_run(right);
    const System system = calibrate(run).system;
    const auto state = [&](double seconds) {
        return made_up_state(seconds, right.capsule * right.imu.pose);
    };
    const auto unseen = [&](const auto& row) { return row.time > run.sections.back().start; };
    const State<double> found = std::ranges::fold_left(
        run.imu | std::views::filter(unseen), state(28),
        [&](const State<double>& before, const Stamped<ImuReading>& row) {
            return moved(before, truth(system.imu, row.value.motion), system.earth);
        });
    EXPECT_LT((found.pose - state(36).pose).norm(), 1e-4);
    EXPECT_LT((found.velocity - state(36).velocity).norm(), 1e-4);
}

TEST(Calibrate, TakesTheMeanGainOfTheMagnetometersAsOne) {
    // A magnet twice as strong before sensors half as sensitive gives the same readings.
    System other = made_up_system();
    other.magnet.moment *= 2;
    for (Magnetometer& sensor : other.magnetometers) {
        sensor.transducer.response /= 2;
    }
    expect_made_up_system(calibrate(made_up_run(other)).system);
}

TEST(Calibrate, FitsEveryMagnetometerToOneMagnet) {
    // Sensor 7 sees the magnet 3 mm and 4 degrees beside where the others see it.
    System other = made_up_system();
    other.magnet.position.y() += 3e-3;
    other.magnet.moment.z() += 0.01;
    const Recording beside = made_up_run(other);
    Recording run = made_up_run(made_up_system());
    for (const auto& [row, instead] : std::views::zip(run.magnetometers, beside.magnetometers)) {
        if (row.value.sensor == SensorId{7}) {
            row = instead;
        }
    }
    const auto [system, magnets, check] = calibrate(run);
    ASSERT_EQ(magnets.size(), 3);
    EXPECT_NEAR((magnets[0].position - system.magnet.position).norm(), 1e-3, 1e-6);
    EXPECT_NEAR((magnets[1].position - system.magnet.position).norm(), 2e-3, 1e-6);
    // 1.56 uT. If a sensor kept the axis that it found alone it were 2.04, with the place 2.39.
    EXPECT_LT(check.field, 1.8e-6);
}

TEST(Calibrate, LeavesOutReadingsBeyondTheRange) {
    Recording run = made_up_run(made_up_system());
    const auto every_tenth = std::views::stride(10);
    for (auto& [_, reading] : run.magnetometers | every_tenth) {
        reading.field.x() *= -1;  // a number that has run over
        reading.clipped = 1;
    }
    for (auto& [_, reading] : run.magnetometers | std::views::drop(5) | every_tenth) {
        reading.field.y() = 341e-6;
    }
    expect_made_up_system(calibrate(run).system);
}

TEST(Calibrate, FindsTheRateAlthoughReadingsAreEarlyOrMissing) {
    Recording run = made_up_run(made_up_system());
    run.magnetometers[6].time -= 200ms;  // at rest, where the field stays as it is
    run.magnetometers.erase(run.magnetometers.begin() + 13);
    expect_made_up_system(calibrate(run).system);
}

TEST(Calibrate, FindsTheRateAlthoughReadingsWaitForAScan) {
    // Three readings in 2.8 s, seen by scans every 0.4 s: after 0.8 s, 0.8 s and 1.2 s, in turn.
    // None is missing.
    Recording run = made_up_run(made_up_system());
    const auto scans = std::views::chunk(run.magnetometers, 3) | std::views::enumerate;
    run.magnetometers = scans | std::views::filter([](const auto& scan) {
                            const auto place = std::get<0>(scan) % 7;
                            return place == 0 || place == 2 || place == 4;
                        }) |
                        std::views::values | std::views::join | std::ranges::to<std::vector>();
    const auto& rows = run.magnetometers;
    const double intervals = static_cast<double>(rows.size()) / 3 - 1;
    const double expected = intervals / Seconds(rows.back().time - rows.front().time).count();
    EXPECT_NEAR(expected, 3 / 2.8, 0.01);
    for (const Magnetometer& sensor : calibrate(run).system.magnetometers) {
        EXPECT_NEAR(sensor.transducer.rate, expected, 1e-9);
    }
}

TEST(Calibrate, UsesTheUnseenSectionsForTheCheckAlone) {
    Recording run = made_up_run(made_up_system());
    for (auto& [time, reading] : run.magnetometers) {
        if (run.sections.back().contains(time) && reading.sensor == SensorId{7}) {
            reading.field.x() += 1e-6;
        }
    }
    for (auto& [end, reading] : run.imu) {
        if (end > run.sections.back().start) {
            reading.motion.angle.x() += 4e-5;     // 4 mrad/s, 8 mrad in 2 s
            reading.motion.velocity.y() += 4e-4;  // 40 mm/s^2
        }
    }
    const auto [system, _, check] = calibrate(run);
    expect_made_up_system(system);
    ASSERT_EQ(check.each.size(), 3);
    EXPECT_LT(check.each[0], 1e-12);
    EXPECT_NEAR(check.each[1], 1e-6 / std::sqrt(3), 1e-9);
    EXPECT_NEAR(check.field, 1e-6 / 3, 1e-9);
    const Vector3d turn = system.imu.gyroscope.response.inverse() * Vector3d(8e-3, 0, 0);
    EXPECT_NEAR(check.turn, turn.norm() / std::sqrt(3), 1e-9);
    EXPECT_NEAR(check.acceleration, 0.04 / std::sqrt(3), 5e-4);
}

TEST(Calibrate, ChecksTheReadingsNearTheMagnetOnTheirOwn) {
    // In the check the field is 2 % too strong near the magnet, elsewhere 5 uT beside the model.
    const System right = made_up_system();
    Recording run = made_up_run(right);
    for (auto& [time, reading] : run.magnetometers) {
        if (run.sections.back().contains(time)) {
            const auto sensor =
                std::ranges::find(right.magnetometers, reading.sensor, &Magnetometer::id);
            const Vector3d field = reading.field - sensor->transducer.offset;
            reading.field += field.norm() > 100e-6 ? Vector3d(0.02 * field) : Vector3d(5e-6, 0, 0);
        }
    }
    const Check check = calibrate(run).check;
    EXPECT_NEAR(check.near, 0.02 / std::sqrt(3), 1e-6);
    EXPECT_GT(check.field, 2e-6);
}

TEST(Calibrate, MeasuresTheNoiseAtRest) {
    const auto [system, _, check] = calibrate(made_up_run(made_up_system(), 1));
    const System right = made_up_system();
    const auto ratio = [](const Transducer& found, const Transducer& truth) {
        return std::sqrt(found.noise.covariance.trace() / truth.noise.covariance.trace());
    };
    // There are 10 readings of each magnetometer at rest, and four seconds of the IMU.
    for (std::size_t i = 0; i < right.magnetometers.size(); ++i) {
        EXPECT_NEAR(ratio(system.magnetometers[i].transducer, right.magnetometers[i].transducer), 1,
                    0.5);
        EXPECT_LT((system.magnetometers[i].pose - right.magnetometers[i].pose).norm(), 0.01);
    }
    EXPECT_NEAR(ratio(system.imu.gyroscope, right.imu.gyroscope), 1, 0.7);
    EXPECT_NEAR(ratio(system.imu.accelerometer, right.imu.accelerometer), 1, 0.7);
    EXPECT_NEAR(check.field, 0.35e-6, 0.1e-6);
}

TEST(Calibrate, TakesTheNoiseOfTheImuFromOneSecondToTheNext) {
    // At rest every other reading is higher. For a magnetometer that is noise. For the IMU it is a
    // trembling, of which nothing is left after a second.
    Recording run = made_up_run(made_up_system());
    const auto [_, start, end] = run.sections.front();
    const auto at_rest = [&](const auto& row) { return start < row.time && row.time < end; };
    for (int n = 0; auto& [_, reading] : run.magnetometers | std::views::filter(at_rest)) {
        reading.field.x() += n++ / 3 % 2 == 0 ? 1e-6 : -1e-6;
    }
    for (int n = 0; auto& [_, reading] : run.imu | std::views::filter(at_rest)) {
        const double sign = n++ % 2 == 0 ? 1 : -1;
        reading.motion.angle.y() += sign * 1e-5;
        reading.motion.velocity.z() += sign * 1e-4;
    }
    const System system = calibrate(run).system;
    const auto variance = [](const Transducer& sensor) {
        return Vector3d(sensor.noise.covariance.diagonal());
    };
    EXPECT_NEAR(variance(system.magnetometers[1].transducer).x(), 2e-12, 0.3e-12);
    EXPECT_LT(variance(system.imu.gyroscope).y(), 1e-12);
    EXPECT_LT(variance(system.imu.accelerometer).z(), 1e-10);
}

TEST(Calibrate, SaysWhatARecordingLacks) {
    const Recording run = made_up_run(made_up_system());
    const auto refused = [&](const auto& spoil, const char* why) {
        Recording spoiled = run;
        spoil(spoiled);
        EXPECT_THAT([&] { calibrate(spoiled); }, ThrowsMessage<std::runtime_error>(HasSubstr(why)));
    };
    refused([](Recording& r) { r.sections.front().name = "start"; }, "no section \"rest\"");
    refused([](Recording& r) { r.sections.pop_back(); }, "no section \"check\"");
    refused([](Recording& r) { r.magnetometers.clear(); }, "no readings");
    refused([](Recording& r) { r.imu.clear(); }, "no readings");
    refused([](Recording& r) { r.magnetometers.resize(18); }, "magnetometer 3 has only 6 readings");
    refused([](Recording& r) { r.robot.clear(); }, "magnetometer 3 has only 0 readings");
    refused([](Recording& r) { r.sections.front().end = r.sections.front().start + 1s; },
            "too few readings at rest");
}

}  // namespace
}  // namespace mipe
