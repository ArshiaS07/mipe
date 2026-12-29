#include <mipe/calibration/made_up_rig.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <random>
#include <utility>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using namespace std::chrono_literals;

constexpr Duration kPeriod = 10ms;      // of the IMU
constexpr int kMotionsPerReading = 40;  // so each magnetometer has a reading every 0.4 s
constexpr double kRest = 4;             // s

Matrix3d symmetric(const Vector3d& diagonal, double xy, double xz, double yz) {
    return Matrix3d{{diagonal.x(), xy, xz}, {xy, diagonal.y(), yz}, {xz, yz, diagonal.z()}};
}

Transducer transducer(const Matrix3d& response, const Vector3d& offset, const Vector3d& noise,
                      double range, double rate) {
    return {.response = response,
            .offset = offset,
            .noise = {.covariance = noise.cwiseAbs2().asDiagonal(), .random_walk = 1e-3 * noise},
            .range = range,
            .rate = rate};
}

/// The path as if it had always been moving.
SE3d moving(double seconds) {
    const auto wave = [&](double size, double frequency) {
        return size * std::sin(frequency * seconds);
    };
    const SO3d turn(Eigen::AngleAxisd(3.1, Vector3d::UnitX()) *
                    Eigen::AngleAxisd(wave(0.5, 1.1), Vector3d::UnitX()) *
                    Eigen::AngleAxisd(wave(0.6, 0.8), Vector3d::UnitY()) *
                    Eigen::AngleAxisd(wave(0.8, 0.5), Vector3d::UnitZ()));
    const Vector3d tip(0.025 + wave(0.05, 0.9), 0.03 + wave(0.05, 1.3), 0.11 + wave(0.015, 0.7));
    return {turn, tip - turn * Vector3d(0.04, 0, 0.3)};
}

Time at(double seconds) {
    return Time(std::chrono::round<Duration>(Seconds(seconds)));
}

}  // namespace

System made_up_system() {
    const Vector3d field_noise(0.36e-6, 0.38e-6, 0.30e-6);
    const double period = Seconds(kPeriod).count();
    const auto magnetometer = [&](int id, const SE3d& pose, const Matrix3d& response,
                                  const Vector3d& offset) {
        return Magnetometer{
            SensorId(id), pose,
            transducer(response, offset, field_noise, 340e-6, 1 / (period * kMotionsPerReading))};
    };
    return {
        .magnetometers =
            {magnetometer(3, {SO3d::exp({3.1, 0.1, -0.05}), {0, 0, 0.05}},
                          symmetric({0.95, 0.97, 0.99}, 0.02, -0.01, 0.03), {20e-6, -35e-6, 40e-6}),
             magnetometer(7, {SO3d::exp({0.02, -0.03, 1.5}), {0.06, 0.01, 0.052}},
                          symmetric({1.02, 1.00, 0.98}, -0.03, 0.01, 0), {-15e-6, 25e-6, 30e-6}),
             magnetometer(40, {SO3d::exp({-0.1, 0.05, -2.0}), {0.01, 0.07, 0.049}},
                          symmetric({1.01, 1.05, 1.03}, 0, 0.02, -0.02), {5e-6, 40e-6, -20e-6})},
        .capsule = {SO3d::exp({0.1, -0.2, 0.3}), {0.01, -0.02, 0.25}},
        .magnet = {.position = {0.03, 0.01, 0.05}, .moment = {-0.15, 0.02, -0.05}},
        .imu = {.pose = {SO3d::exp({1.2, -0.4, 2.0}), {0.015, -0.01, 0.03}},
                .gyroscope =
                    transducer(symmetric({1.01, 0.99, 1.003}, 0.002, -0.001, 0.003),
                               {0.01, -0.02, 0.005}, {1e-3, 1.2e-3, 0.8e-3}, 17.4533, 1 / period),
                .accelerometer = transducer(
                    Matrix3d{{0.998, 0.004, 0.003}, {-0.003, 0.997, 0.001}, {0.002, -0.001, 1.002}},
                    {0.05, -0.08, 0.1}, {0.012, 0.014, 0.013}, 78.4532, 1 / period)},
        .earth = {.gravity = 9.80665 * Vector3d(0.01, -0.02, -1).normalized(),
                  .rate = {3e-5, 1e-5, 5e-5}},
    };
}

SE3d made_up_path(double seconds) {
    const double t = std::max(0.0, seconds - kRest);
    return moving(t < 1 ? t * t * (2 - t) : t);  // the first second begins without a velocity
}

State<double> made_up_state(double seconds, const SE3d& on_flange) {
    constexpr double kStep = 1e-5;
    const auto place = [&](double t) { return (made_up_path(t) * on_flange).translation; };
    return {.pose = made_up_path(seconds) * on_flange,
            .velocity = (place(seconds + kStep) - place(seconds - kStep)) / (2 * kStep)};
}

Recording made_up_run(const System& system, double noise) {
    std::mt19937_64 random(1);
    std::normal_distribution<double> normal;
    const auto scatter = [&](const Transducer& sensor) {
        const Vector3d sd = sensor.noise.covariance.diagonal().cwiseSqrt();
        return Vector3d(noise *
                        sd.cwiseProduct(Vector3d(normal(random), normal(random), normal(random))));
    };

    Recording run;
    run.sections = {{"rest", at(0), at(4)}, {"move", at(4), at(28)}, {"check", at(28), at(36)}};
    const double period = Seconds(kPeriod).count();
    const auto& [_, gyroscope, accelerometer] = system.imu;
    const auto imu = [&](double seconds) {
        return made_up_state(seconds, system.capsule * system.imu.pose);
    };
    State<double> before = imu(0);
    for (int i = 0; at(0) + i * kPeriod <= at(36); ++i) {
        const Time time = at(0) + i * kPeriod;
        const SE3d flange = made_up_path(i * period);
        run.robot.push_back({time, flange});
        if (i > 0) {
            const State<double> now = imu(i * period);
            Motiond said = reading(
                system.imu, motion_between(std::exchange(before, now), now, kPeriod, system.earth));
            said.angle += period * scatter(gyroscope);
            said.velocity += period * scatter(accelerometer);
            run.imu.push_back({time, {.motion = said, .clipped = 0}});
        }
        if (i % kMotionsPerReading == 0) {
            const Magnetd magnet = flange * system.capsule * system.magnet;
            for (const Magnetometer& sensor : system.magnetometers) {
                run.magnetometers.push_back(
                    {time,
                     {.sensor = sensor.id,
                      .field = reading(sensor, magnet) + scatter(sensor.transducer),
                      .clipped = 0}});
            }
        }
    }
    return run;
}

}  // namespace mipe
