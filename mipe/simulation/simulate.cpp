#include <mipe/simulation/simulate.hpp>

#include <mipe/geometry/derivative.hpp>
#include <mipe/samples/interpolate.hpp>
#include <mipe/simulation/curve.hpp>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <random>
#include <ranges>
#include <stdexcept>
#include <utility>

namespace mipe {
namespace {

using Eigen::Vector3d;
using namespace std::chrono_literals;

constexpr Duration kSpacing = 20ms;  // of the points that the robot goes along

// The noise of a sensor belongs to a number: that of a magnetometer is its id, which is a byte.
constexpr std::uint32_t kGyroscope = 256;
constexpr std::uint32_t kAccelerometer = 257;

/// From one reading of a sensor to the next.
Duration period(const Transducer& sensor) {
    if (!(sensor.rate > 0)) {
        throw std::runtime_error("a sensor has a rate that is not above 0");
    }
    return std::chrono::round<Duration>(Seconds(1 / sensor.rate));
}

/// The start of a path, and then every `step` until its end.
auto every(Duration step, const Path& path) {
    const Time start = path.flange.front().time;
    const Time end = path.flange.back().time;
    return std::views::iota(Duration::rep{0}, (end - start) / step + 1) |
           std::views::transform([=](Duration::rep i) { return start + i * step; });
}

/// The robot on its way along a path.
class Drive {
public:
    explicit Drive(const Path& path)
        : start_(path.flange.front().time), flange_(points(path), kSpacing) {}

    SE3d flange(Time time) const { return flange_(Seconds(time - start_).count()); }

    /// Something that sits there on the flange.
    State<double> state(const SE3d& on_flange, Time time) const {
        const auto pose = [&]<class T>(const Eigen::Vector<T, 1>& seconds) {
            return flange_(seconds[0]) * on_flange.cast<T>();
        };
        const Eigen::Vector<double, 1> now(Seconds(time - start_).count());
        return {.pose = pose(now), .velocity = derivative(pose, now).bottomRows<3>()};
    }

private:
    static std::vector<SE3d> points(const Path& path) {
        auto points = every(kSpacing, path) | std::views::transform([&](Time time) {
                          return interpolate<SE3d>(path.flange, time).value();
                      }) |
                      std::ranges::to<std::vector>();
        points.push_back(path.flange.back().value);  // the path can end between two of them
        return points;
    }

    Time start_;
    Curve<SE3d> flange_;
};

/// The part of chance in what a sensor says.
class Chance {
public:
    Chance(const Noise& noise, std::uint32_t seed, std::uint32_t sensor)
        : scatter_(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(noise.covariance).operatorSqrt()),
          walk_(noise.random_walk.cwiseSqrt()) {
        std::seed_seq seeds{seed, sensor};
        random_.seed(seeds);
    }

    /// How far a reading is from what it should be.
    Vector3d scatter() { return scatter_ * normal(); }

    /// How far the offset wanders in so many seconds.
    Vector3d walk(double seconds) { return std::sqrt(seconds) * walk_.cwiseProduct(normal()); }

private:
    Vector3d normal() {
        return Vector3d::NullaryExpr([&] { return normal_(random_); });
    }

    Eigen::Matrix3d scatter_;
    Vector3d walk_;
    std::mt19937_64 random_;
    std::normal_distribution<double> normal_;
};

/// What a sensor with this range makes of a reading, and a bit for each axis that was beyond it.
std::pair<Vector3d, int> within(double range, const Vector3d& reading) {
    const Eigen::Vector3i beyond = (reading.array().abs() > range).cast<int>();
    return {reading.cwiseMin(range).cwiseMax(-range), beyond.dot(Eigen::Vector3i(1, 2, 4))};
}

/// The IMU says how it has moved since it said something last.
std::vector<Stamped<ImuReading>> imu_readings(const Path& path, const Drive& drive,
                                              const System& system, std::uint32_t seed) {
    Imu imu = system.imu;  // its offsets wander
    auto& [pose, gyroscope, accelerometer] = imu;
    if (gyroscope.rate != accelerometer.rate) {
        throw std::runtime_error("the gyroscope and the accelerometer need one rate for both");
    }
    const Duration duration = period(gyroscope);
    const double seconds = Seconds(duration).count();
    const SE3d on_flange = system.capsule * pose;
    Chance turning(gyroscope.noise, seed, kGyroscope);
    Chance pushing(accelerometer.noise, seed, kAccelerometer);

    std::vector<Stamped<ImuReading>> rows;
    State<double> before = drive.state(on_flange, path.flange.front().time);
    for (const Time time : every(duration, path) | std::views::drop(1)) {
        const State<double> now = drive.state(on_flange, time);
        const Motiond said =
            reading(imu, motion_between(std::exchange(before, now), now, duration, system.earth));
        const auto [angle, turned] =
            within(seconds * gyroscope.range, said.angle + seconds * turning.scatter());
        const auto [velocity, pushed] =
            within(seconds * accelerometer.range, said.velocity + seconds * pushing.scatter());
        rows.push_back({time,
                        {.motion = {.duration = duration, .angle = angle, .velocity = velocity},
                         .clipped = static_cast<std::uint8_t>(turned | (pushed << 3))}});
        gyroscope.offset += turning.walk(seconds);
        accelerometer.offset += pushing.walk(seconds);
    }
    return rows;
}

/// Each magnetometer says at its rate which field there is.
std::vector<Stamped<MagnetometerReading>> magnetometer_readings(const Path& path,
                                                                const Drive& drive,
                                                                const System& system,
                                                                std::uint32_t seed) {
    std::vector<Stamped<MagnetometerReading>> rows;
    for (Magnetometer sensor : system.magnetometers) {  // a copy, its offset wanders
        Transducer& transducer = sensor.transducer;
        const Duration duration = period(transducer);
        Chance chance(transducer.noise, seed, std::to_underlying(sensor.id));
        for (const Time time : every(duration, path)) {
            const Magnetd magnet = drive.flange(time) * system.capsule * system.magnet;
            const auto [field, clipped] =
                within(transducer.range, reading(sensor, magnet) + chance.scatter());
            rows.push_back({time,
                            {.sensor = sensor.id,
                             .field = field,
                             .clipped = static_cast<std::uint8_t>(clipped)}});
            transducer.offset += chance.walk(Seconds(duration).count());
        }
    }
    std::ranges::stable_sort(rows, {}, &Stamped<MagnetometerReading>::time);
    return rows;
}

}  // namespace

Recording simulate(const Path& path, const System& system, std::uint32_t seed) {
    const Drive drive(path);
    return {.imu = imu_readings(path, drive, system, seed),
            .magnetometers = magnetometer_readings(path, drive, system, seed),
            .robot = path.flange,
            .sections = path.sections};
}

}  // namespace mipe
