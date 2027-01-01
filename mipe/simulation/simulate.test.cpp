#include <mipe/simulation/simulate.hpp>

#include <mipe/geometry/numerical_derivative.hpp>
#include <mipe/simulation/curve.hpp>
#include <mipe/testing/made_up_rig.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <ranges>
#include <stdexcept>
#include <vector>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using namespace std::chrono_literals;
using testing::HasSubstr;
using testing::ThrowsMessage;

/// The made-up path in points of 20 ms, as mipe-plan writes one: 4 s of rest, and then on.
Path winding(int seconds) {
    const auto waypoint = [](int i) { return Stamped{Time(i * 20ms), made_up_path(i * 0.02)}; };
    return {.flange = std::views::iota(0, 50 * seconds + 1) | std::views::transform(waypoint) |
                      std::ranges::to<std::vector>(),
            .sections = {{"rest", Time(0s), Time(4s)}, {"move", Time(4s), Time(1s * seconds)}}};
}

Path resting(Duration duration) {
    return {.flange = {{Time(0s), made_up_path(0)}, {Time(duration), made_up_path(0)}},
            .sections = {}};
}

void for_each_transducer(System& system, const std::function<void(Transducer&)>& change) {
    change(system.imu.gyroscope);
    change(system.imu.accelerometer);
    for (Magnetometer& sensor : system.magnetometers) {
        change(sensor.transducer);
    }
}

/// The made-up rig without anything that is left to chance.
System quiet_system() {
    System system = made_up_system();
    for_each_transducer(system, [](Transducer& sensor) {
        sensor.noise = {.covariance = Matrix3d::Zero(), .random_walk = Vector3d::Zero()};
    });
    return system;
}

std::map<SensorId, std::vector<Stamped<MagnetometerReading>>> by_sensor(const Recording& run) {
    std::map<SensorId, std::vector<Stamped<MagnetometerReading>>> sensors;
    for (const auto& row : run.magnetometers) {
        sensors[row.value.sensor].push_back(row);
    }
    return sensors;
}

/// What each sensor says, along its own axes and as if it said it of one moment: 0 is the gyroscope,
/// 1 the accelerometer, and then come the magnetometers.
std::vector<std::vector<Vector3d>> each(const Recording& run) {
    std::vector<std::vector<Vector3d>> all(2);
    for (const auto& [_, reading] : run.imu) {
        const double seconds = Seconds(reading.motion.duration).count();
        all[0].emplace_back(reading.motion.angle / seconds);
        all[1].emplace_back(reading.motion.velocity / seconds);
    }
    for (const auto& [id, rows] : by_sensor(run)) {
        all.push_back(rows |
                      std::views::transform([](const auto& row) { return row.value.field; }) |
                      std::ranges::to<std::vector>());
    }
    return all;
}

/// All that the sensors say in a run.
std::vector<Vector3d> numbers(const Recording& run) {
    return each(run) | std::views::join | std::ranges::to<std::vector>();
}

/// The covariance of vectors around their mean.
Matrix3d covariance(const std::vector<Vector3d>& vectors) {
    const auto count = static_cast<double>(vectors.size());
    Vector3d mean = Vector3d::Zero();
    for (const Vector3d& v : vectors) {
        mean += v / count;
    }
    Matrix3d sum = Matrix3d::Zero();
    for (const Vector3d& v : vectors) {
        sum += (v - mean) * (v - mean).transpose();
    }
    return sum / (count - 1);
}

/// Where the flange is on a path in points of 20 ms, at a time in s.
Curve<SE3d> along(const Path& path) {
    return {path.flange | std::views::transform(&Stamped<SE3d>::value) |
                std::ranges::to<std::vector>(),
            20ms};
}

double in_seconds(Time time) {
    return Seconds(time.time_since_epoch()).count();
}

TEST(Simulate, SaysThatTheRobotIsWhereItWasToldToBe) {
    const Path path = winding(10);
    const Recording run = simulate(path, quiet_system(), 1);
    ASSERT_EQ(run.robot.size(), path.flange.size());
    for (const auto& [row, waypoint] : std::views::zip(run.robot, path.flange)) {
        EXPECT_EQ(row.time, waypoint.time);
        EXPECT_EQ(row.value.translation, waypoint.value.translation);
        EXPECT_EQ(row.value.rotation.quaternion().coeffs(),
                  waypoint.value.rotation.quaternion().coeffs());
    }
    ASSERT_EQ(run.sections.size(), 2);
    EXPECT_EQ(run.sections[1].name, "move");
    EXPECT_EQ(run.sections[1].start, Time(4s));
}

TEST(Simulate, NeedsNoRowsWhereThePathGoesOnEvenly) {
    Path sparse = winding(6);
    sparse.flange.erase(sparse.flange.begin() + 1, sparse.flange.begin() + 200);
    const std::vector<Vector3d> expected = numbers(simulate(winding(6), quiet_system(), 1));
    const std::vector<Vector3d> found = numbers(simulate(sparse, quiet_system(), 1));
    ASSERT_EQ(found.size(), expected.size());
    for (const auto& [one, other] : std::views::zip(found, expected)) {
        EXPECT_LT((one - other).norm(), 1e-10);
    }
}

TEST(Simulate, EndsWithThePath) {
    // Which lasts neither for whole 20 ms nor for whole readings
    const SE3d from = made_up_path(0);
    const Tangent<SE3d> way{0, 0, 0, 0.1, 0, 0};
    const Path path{.flange = {{Time(0s), from}, {Time(39ms), from + way}}, .sections = {}};
    System system = quiet_system();
    for_each_transducer(system, [](Transducer& sensor) { sensor.rate = 125; });
    const Recording run = simulate(path, system, 1);
    EXPECT_EQ(run.imu.back().time, Time(32ms));
    const auto& [time, said] = run.magnetometers.back();
    EXPECT_EQ(time, Time(32ms));
    const Curve<SE3d> flange({from, from + Tangent<SE3d>(20.0 / 39 * way), from + way}, 20ms);
    const Magnetd magnet = flange(0.032) * system.capsule * system.magnet;
    EXPECT_LT((said.field - reading(system.magnetometers.back(), magnet)).norm(), 1e-15);
}

TEST(Simulate, CanBeginAtAnyTime) {
    const Path path = winding(6);
    Path later = path;
    for (auto& [time, _] : later.flange) {
        time += 3s;
    }
    const Recording expected = simulate(path, made_up_system(), 1);
    const Recording found = simulate(later, made_up_system(), 1);
    ASSERT_EQ(found.imu.size(), expected.imu.size());
    for (const auto& [one, other] : std::views::zip(found.imu, expected.imu)) {
        EXPECT_EQ(one.time, other.time + 3s);
        EXPECT_EQ(one.value.motion.velocity, other.value.motion.velocity);
    }
    ASSERT_EQ(found.magnetometers.size(), expected.magnetometers.size());
    for (const auto& [one, other] : std::views::zip(found.magnetometers, expected.magnetometers)) {
        EXPECT_EQ(one.time, other.time + 3s);
        EXPECT_EQ(one.value.field, other.value.field);
    }
}

TEST(Simulate, GivesTheImuMotionsThatLeadAlongThePath) {
    const System system = quiet_system();
    const Path path = winding(36);
    const Curve<SE3d> flange = along(path);
    const Recording run = simulate(path, system, 1);
    ASSERT_EQ(run.imu.size(), 3600);
    const SE3d on_flange = system.capsule * system.imu.pose;
    State<double> state{.pose = path.flange.front().value * on_flange};
    Time time = path.flange.front().time;
    // Not to the very end, where the path stops at full speed.
    for (const auto& [end, reading] : run.imu | std::views::take(3590)) {
        ASSERT_EQ(end - reading.motion.duration, time);
        state = moved(state, truth(system.imu, reading.motion), system.earth);
        time = end;
        const Tangent<SE3d> off = state.pose - flange(in_seconds(time)) * on_flange;
        ASSERT_LT(off.head<3>().norm(), 1e-11);
        ASSERT_LT(off.tail<3>().norm(), 1e-5);
    }
}

TEST(Simulate, AddsUpWhatTheImuFeelsInEveryMoment) {
    // As a chip does it that measures 100 times during a motion: how fast it turns and how it is
    // pushed, each in the axes of that moment, turned back into those at the beginning
    const System system = quiet_system();
    const Path path = winding(8);
    const Curve<SE3d> flange = along(path);
    const Recording run = simulate(path, system, 1);
    const auto pose = [&](const Eigen::Vector<double, 1>& seconds) {
        return flange(seconds[0]) * system.capsule * system.imu.pose;
    };
    const auto speed = [&](const Eigen::Vector<double, 1>& seconds) {
        return Tangent<SE3d>(numerical_derivative(pose, seconds));
    };
    for (const auto& [time, reading] : run.imu | std::views::drop(450) | std::views::stride(50)) {
        const double begin = in_seconds(time - reading.motion.duration);
        const double piece = Seconds(reading.motion.duration).count() / 100;
        SO3d turned;
        Vector3d gained = Vector3d::Zero();
        for (int i = 0; i < 100; ++i) {
            const Eigen::Vector<double, 1> middle(begin + (i + 0.5) * piece);
            const SO3d to_base = pose(middle).rotation;
            const Vector3d rate = speed(middle).head<3>() + to_base.inverse() * system.earth.rate;
            const Vector3d push = numerical_derivative(speed, middle).bottomRows<3>();
            const Vector3d force = to_base.inverse() * Vector3d(push - system.earth.gravity);
            gained += (turned + Vector3d(piece / 2 * rate)) * Vector3d(piece * force);
            turned = turned + Vector3d(piece * rate);
        }
        const Motiond found = truth(system.imu, reading.motion);
        EXPECT_LT((found.angle - turned.log()).norm(), 1e-9);
        EXPECT_LT((found.velocity - gained).norm(), 1e-6);
    }
}

TEST(Simulate, GivesEachMagnetometerTheFieldOfItsPlace) {
    const System system = quiet_system();
    const Path path = winding(36);
    const Curve<SE3d> flange = along(path);
    const Recording run = simulate(path, system, 1);
    ASSERT_EQ(run.magnetometers.size(), 3 * 91);
    for (const auto& [time, said] : run.magnetometers) {
        const auto sensor = std::ranges::find(system.magnetometers, said.sensor, &Magnetometer::id);
        const Magnetd magnet = flange(in_seconds(time)) * system.capsule * system.magnet;
        EXPECT_LT((said.field - reading(*sensor, magnet)).norm(), 1e-15);
    }
}

TEST(Simulate, ReadsEachMagnetometerAtItsRate) {
    System system = quiet_system();
    const std::map<SensorId, double> rates{
        {SensorId{3}, 38.4}, {SensorId{7}, 40.0}, {SensorId{40}, 41.05}};
    for (Magnetometer& sensor : system.magnetometers) {
        sensor.transducer.rate = rates.at(sensor.id);
    }
    const Recording run = simulate(resting(200s), system, 1);
    EXPECT_TRUE(std::ranges::is_sorted(run.magnetometers, {}, &Stamped<MagnetometerReading>::time));
    const auto sensors = by_sensor(run);
    ASSERT_EQ(sensors.size(), 3);
    for (const auto& [id, rows] : sensors) {
        EXPECT_EQ(rows.front().time, Time(0s));
        EXPECT_NEAR(static_cast<double>(rows.size()), 200 * rates.at(id), 1);
        for (const auto& [row, next] : rows | std::views::pairwise) {
            ASSERT_NEAR(Seconds(next.time - row.time).count(), 1 / rates.at(id), 1e-9);
        }
    }
}

TEST(Simulate, ScattersAsTheSystemSays) {
    System system = quiet_system();
    std::vector<Matrix3d> expected;
    double size = 1e-6;
    for_each_transducer(system, [&](Transducer& sensor) {
        size *= 1.5;  // another one for each, with axes that go together
        const Matrix3d root = size * Matrix3d{{1, 0, 0}, {0.8, 0.5, 0}, {-0.3, 0.4, 2}};
        sensor.noise.covariance = root * root.transpose();
        sensor.rate = 40;
        expected.push_back(sensor.noise.covariance);
    });
    const auto found = each(simulate(resting(250s), system, 1));
    ASSERT_EQ(found.size(), expected.size());
    for (std::size_t i = 0; i < found.size(); ++i) {
        EXPECT_GT(found[i].size(), 9990);
        EXPECT_LT((covariance(found[i]) - expected[i]).norm(), 0.05 * expected[i].norm()) << i;
    }
}

TEST(Simulate, LetsTheOffsetsWander) {
    System system = quiet_system();
    const Vector3d per_second(1e-12, 4e-12, 9e-12);  // U^2/s
    for_each_transducer(system, [&](Transducer& sensor) {
        sensor.noise.random_walk = per_second;
        sensor.rate = 40;
    });
    for (const std::vector<Vector3d>& said : each(simulate(resting(1000s), system, 1))) {
        // Over 25 ms and over 100 times as long: the variance grows with the time.
        for (const int apart : {1, 100}) {
            const auto steps =
                said | std::views::stride(apart) |
                std::views::pairwise_transform(
                    [](const Vector3d& from, const Vector3d& to) { return Vector3d(to - from); }) |
                std::ranges::to<std::vector>();
            const Vector3d found = covariance(steps).diagonal() / (apart * 0.025);
            const double chance = 4 * std::sqrt(2.0 / static_cast<double>(steps.size()));
            EXPECT_LT((found.cwiseQuotient(per_second) - Vector3d::Ones()).cwiseAbs().maxCoeff(),
                      chance);
        }
    }
}

TEST(Simulate, MarksEveryAxisBeyondItsRange) {
    // The capsule lies flat, its magnet is far away.
    System system = quiet_system();
    system.capsule = {};
    system.magnet.position = {0, 0, 100};
    system.imu.pose = {};
    system.earth = {.gravity = {0, 0, -9.8}, .rate = Vector3d::Zero()};
    const auto sensor = [](const Vector3d& offset, double range) {
        return Transducer{.response = Matrix3d::Identity(),
                          .offset = offset,
                          .noise = quiet_system().imu.gyroscope.noise,
                          .range = range,
                          .rate = 40};
    };
    system.imu.gyroscope = sensor({-0.3, 0, 0.1}, 0.2);
    system.imu.accelerometer = sensor({-7, 0, 0}, 6);
    system.magnetometers.front().transducer = sensor({400e-6, 339e-6, -350e-6}, 340e-6);
    const Path path{.flange = {{Time(0s), SE3d{}}, {Time(1s), SE3d{}}}, .sections = {}};
    const Recording run = simulate(path, system, 1);

    ASSERT_EQ(run.imu.size(), 40);
    for (const auto& [_, reading] : run.imu) {
        EXPECT_EQ(reading.clipped, 1 | 8 | 32);
        EXPECT_LT((reading.motion.angle - 0.025 * Vector3d(-0.2, 0, 0.1)).norm(), 1e-15);
        EXPECT_LT((reading.motion.velocity - 0.025 * Vector3d(-6, 0, 6)).norm(), 1e-15);
    }
    for (const auto& [_, reading] : run.magnetometers) {
        if (reading.sensor == system.magnetometers.front().id) {
            EXPECT_EQ(reading.clipped, 1 | 4);
            EXPECT_LT((reading.field - Vector3d(340e-6, 339e-6, -340e-6)).norm(), 1e-10);
        } else {
            EXPECT_EQ(reading.clipped, 0);
        }
    }
}

TEST(Simulate, GivesTheSameRunForTheSameSeed) {
    const Path path = winding(5);
    const System system = made_up_system();
    const std::vector<Vector3d> run = numbers(simulate(path, system, 1));
    EXPECT_EQ(numbers(simulate(path, system, 1)), run);
    for (const auto& [one, other] : std::views::zip(numbers(simulate(path, system, 2)), run)) {
        EXPECT_NE(one, other);
    }
}

TEST(Simulate, GivesEachSensorANoiseOfItsOwn) {
    const Path path = resting(5s);
    System system = made_up_system();
    const auto all = by_sensor(simulate(path, system, 1));
    system.magnetometers.erase(system.magnetometers.begin());
    const auto without = by_sensor(simulate(path, system, 1));
    ASSERT_EQ(without.size(), 2);
    for (const auto& [id, rows] : without) {
        ASSERT_EQ(rows.size(), all.at(id).size());
        for (const auto& [one, other] : std::views::zip(rows, all.at(id))) {
            EXPECT_EQ(one.value.field, other.value.field);
        }
    }
    // Nor does one say what another says.
    system.magnetometers.back() = system.magnetometers.front();
    system.magnetometers.back().id = SensorId{8};
    system.imu.accelerometer = system.imu.gyroscope;
    system.earth = {.gravity = Vector3d::Zero(), .rate = Vector3d::Zero()};
    const auto twins = each(simulate(path, system, 1));
    EXPECT_NE(twins[0].front(), twins[1].front());
    EXPECT_NE(twins[2].front(), twins[3].front());
}

TEST(Simulate, NeedsARateForEachSensorAndOneForTheImu) {
    const auto expect_refused = [](const System& system, const char* why) {
        EXPECT_THAT([&] { simulate(resting(1s), system, 1); },
                    ThrowsMessage<std::runtime_error>(HasSubstr(why)));
    };
    System system = made_up_system();
    system.imu.gyroscope.rate = 400;
    system.imu.accelerometer.rate = 100;
    expect_refused(system, "one rate for both");
    system.imu.gyroscope.rate = system.imu.accelerometer.rate = 0;
    expect_refused(system, "not above 0");
    system = made_up_system();
    system.magnetometers.back().transducer.rate = 0;
    expect_refused(system, "not above 0");
}

}  // namespace
}  // namespace mipe
