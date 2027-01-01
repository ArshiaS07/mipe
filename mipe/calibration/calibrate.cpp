#include <mipe/calibration/calibrate.hpp>

#include <mipe/calibration/imu.hpp>
#include <mipe/calibration/magnetometer.hpp>
#include <mipe/calibration/noise.hpp>
#include <mipe/samples/interpolate.hpp>

#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <iterator>
#include <map>
#include <ranges>
#include <stdexcept>
#include <utility>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kNear = 100e-6;            // T, the check is strictest for fields above this
constexpr std::size_t kFewestReadings = 7;  // of a magnetometer: 3 numbers each, for 20 unknowns
constexpr double kMissing = 1.75;           // see rate()

/// Everything that one magnetometer measured.
struct Sensor {
    std::vector<Observation> used;
    std::vector<Observation> unseen;
    std::vector<Vector3d> at_rest;
    std::vector<Duration> intervals;  ///< from each reading to the next
};

std::map<SensorId, Sensor> by_sensor(const Recording& recording, std::span<const Section> used,
                                     std::span<const Section> unseen, const Section& rest,
                                     double range) {
    const auto in = [](std::span<const Section> sections, Time time) {
        return std::ranges::any_of(sections, [&](const Section& s) { return s.contains(time); });
    };
    std::map<SensorId, Sensor> sensors;
    std::map<SensorId, Time> last;
    for (const auto& [time, reading] : recording.magnetometers) {
        Sensor& sensor = sensors[reading.sensor];
        if (const auto [before, first] = last.try_emplace(reading.sensor, time); !first) {
            sensor.intervals.push_back(time - std::exchange(before->second, time));
        }
        const auto flange = interpolate<SE3d>(recording.robot, time);
        if (!flange || reading.clipped != 0 || reading.field.cwiseAbs().maxCoeff() > range) {
            continue;
        }
        if (in(used, time)) {
            sensor.used.push_back({*flange, reading.field});
        }
        if (in(unseen, time)) {
            sensor.unseen.push_back({*flange, reading.field});
        }
        if (rest.contains(time)) {
            sensor.at_rest.push_back(reading.field);
        }
    }
    return sensors;
}

/// How often a sensor has a new reading, in Hz: the mean, without the intervals in which one is
/// missing. A real interval can be 1.5 times the middle one, as a board reads its sensors in scans.
/// With a reading missing it is 2 times.
double rate(std::vector<Duration> intervals) {
    if (intervals.empty()) {
        throw std::runtime_error("a sensor was read only once");
    }
    const auto middle = intervals.begin() + std::ssize(intervals) / 2;
    std::ranges::nth_element(intervals, middle);
    const Seconds missing = kMissing * Seconds(*middle);
    std::erase_if(intervals, [&](Duration interval) { return interval > missing; });
    const Seconds all = std::ranges::fold_left(intervals, Duration::zero(), std::plus{});
    return static_cast<double>(intervals.size()) / all.count();
}

/// gain = response * turn, with a symmetric response and a turn into the axes of the sensor.
struct Split {
    Matrix3d response;
    SO3d turn;
};

Split split(const Matrix3d& gain) {
    Matrix3d response;
    Matrix3d turn;
    Eigen::Affine3d(gain).computeScalingRotation(&response, &turn);
    return {response, SO3d(Eigen::Quaterniond(turn))};
}

/// In A m^2, if the mean gain of this magnetometer is 1.
double magnet_strength(const MagnetometerFit& x) {
    return split(x.gain).response.trace() / 3;
}

Transducer transducer(const Matrix3d& response, const Vector3d& offset, const Vector3d& variance,
                      const Known::Kind& kind, double rate) {
    return {.response = response,
            .offset = offset,
            .noise = {.covariance = variance.asDiagonal(), .random_walk = kind.random_walk},
            .range = kind.range,
            .rate = rate};
}

/// Each magnetometer alone, from the rough place of the magnet on the flange.
std::vector<MagnetometerFit> fit_each(const std::map<SensorId, Sensor>& sensors,
                                      const Vector3d& magnet) {
    std::vector<MagnetometerFit> fits;
    for (const auto& [id, sensor] : sensors) {
        const int number = std::to_underlying(id);
        if (sensor.used.size() < kFewestReadings) {
            throw std::runtime_error(std::format("magnetometer {} has only {} readings to fit",
                                                 number, sensor.used.size()));
        }
        try {
            fits.push_back(fit(sensor.used, search(sensor.used, magnet)));
        } catch (const std::runtime_error& error) {
            throw std::runtime_error(std::format("magnetometer {}: {}", number, error.what()));
        }
    }
    return fits;
}

/// The IMU in the capsule's frame, with its noise at rest.
Imu in_capsule(const ImuFit& fit, std::span<const Stamped<ImuReading>> readings,
               const Section& rest, const Known& known) {
    std::vector<Duration> durations;
    std::vector<Vector3d> rates;
    std::vector<Vector3d> forces;
    for (const auto& [time, reading] : readings) {
        const auto& [motion, clipped] = reading;
        durations.push_back(motion.duration);
        if (rest.contains(time) && clipped == 0) {
            const double seconds = Seconds(motion.duration).count();
            rates.emplace_back(motion.angle / seconds);
            forces.emplace_back(motion.velocity / seconds);
        }
    }
    // A trembling of the arm comes back within a second, the noise of the sensor adds up.
    const double hertz = rate(durations);
    const int second = static_cast<int>(std::lround(hertz));

    const auto [response, turn] = split(fit.gyroscope);
    return {.pose = known.capsule.inverse() * SE3d{turn.inverse(), fit.position},
            .gyroscope = transducer(response, fit.gyroscope_offset, white_noise(rates, second),
                                    known.gyroscope, hertz),
            .accelerometer =
                transducer(fit.accelerometer * turn.inverse().matrix(), fit.accelerometer_offset,
                           white_noise(forces, second), known.accelerometer, hertz)};
}

/// Sums of squares over some readings.
struct Squares {
    double error = 0;
    double field = 0;
    double readings = 0;

    void add(const Vector3d& e, const Vector3d& f) {
        error += e.squaredNorm();
        field += f.squaredNorm();
        ++readings;
    }
    double rms() const { return std::sqrt(error / 3 / readings); }
    double part() const { return std::sqrt(error / 3 / field); }
};

Check check(const System& system, const std::map<SensorId, Sensor>& sensors,
            const Recording& recording, std::span<const Section> unseen) {
    std::vector<double> of_each;
    Squares all;
    Squares near;
    for (const auto& [magnetometer, sensor] :
         std::views::zip(system.magnetometers, sensors | std::views::values)) {
        Squares each;
        for (const auto& [flange, said] : sensor.unseen) {
            const Vector3d expected =
                reading(magnetometer, flange * system.capsule * system.magnet);
            const Vector3d of_the_magnet = expected - magnetometer.transducer.offset;
            for (Squares* sum : {&all, &each}) {
                sum->add(said - expected, of_the_magnet);
            }
            if (of_the_magnet.norm() > kNear) {
                near.add(said - expected, of_the_magnet);
            }
        }
        of_each.push_back(each.rms());
    }
    const auto [turn, acceleration] = error_of(system, recording, unseen);
    return {.field = all.rms(),
            .each = of_each,
            .near = near.part(),
            .turn = turn,
            .acceleration = acceleration};
}

}  // namespace

Calibration calibrate(const Recording& recording, const Known& known, const Vector3d& magnet,
                      std::span<const std::string> unseen) {
    const auto find = [&](std::string_view name) {
        const auto found = std::ranges::find(recording.sections, name, &Section::name);
        if (found == recording.sections.end()) {
            throw std::runtime_error(std::format("there is no section \"{}\"", name));
        }
        return *found;
    };
    const Section rest = find("rest");
    std::vector<Section> used;
    std::vector<Section> left_out;
    std::ranges::for_each(unseen, find);
    std::ranges::partition_copy(
        recording.sections, std::back_inserter(left_out), std::back_inserter(used),
        [&](const Section& section) { return std::ranges::contains(unseen, section.name); });

    const auto sensors = by_sensor(recording, used, left_out, rest, known.magnetometer.range);
    if (sensors.empty() || recording.imu.empty()) {
        throw std::runtime_error("there are no readings of the magnetometers or of the IMU");
    }

    const auto count = static_cast<double>(sensors.size());
    const SE3d to_capsule = known.capsule.inverse();
    Calibration result;

    // 1. Each magnetometer alone
    std::vector<MagnetometerFit> fits = fit_each(sensors, magnet);

    // 2. One magnet
    Magnetd mean{.position = Vector3d::Zero(), .moment = Vector3d::Zero()};
    for (const MagnetometerFit& x : fits) {
        mean.position += x.magnet.position / count;
        mean.moment += x.magnet.moment;
        result.magnets.push_back(to_capsule *
                                 Magnetd{x.magnet.position, magnet_strength(x) * x.magnet.moment});
    }
    mean.moment.normalize();

    // 3. Each magnetometer again. The strength of the magnet is what makes their mean gain 1.
    double strength = 0;
    for (const auto& [x, sensor] : std::views::zip(fits, sensors | std::views::values)) {
        x.magnet = mean;
        x = fit_to_magnet(sensor.used, x);
        strength += magnet_strength(x) / count;
    }

    System& system = result.system;
    for (const auto& [x, entry] : std::views::zip(fits, sensors)) {
        const auto& [id, sensor] = entry;
        const auto [gain, turn] = split(x.gain);
        system.magnetometers.push_back(
            {.id = id,
             .pose = {turn.inverse(), x.position},
             .transducer = transducer(gain / strength, x.offset, white_noise(sensor.at_rest, 1),
                                      known.magnetometer, rate(sensor.intervals))});
    }
    system.capsule = known.capsule;
    system.magnet = to_capsule * Magnetd{mean.position, strength * mean.moment};

    // 4. The IMU
    const ImuFit imu = fit_imu(recording, used, known.earth_rate);
    system.imu = in_capsule(imu, recording.imu, rest, known);
    system.earth = {.gravity = imu.gravity, .rate = known.earth_rate};

    result.check = check(system, sensors, recording, left_out);
    return result;
}

}  // namespace mipe
