#include <mipe/calibration/imu.hpp>

#include <mipe/calibration/solve.hpp>
#include <mipe/geometry/derivative.hpp>
#include <mipe/samples/interpolate.hpp>

#include <Eigen/LU>
#include <Eigen/QR>
#include <ceres/autodiff_cost_function.h>
#include <ceres/problem.h>
#include <ceres/sphere_manifold.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <ranges>
#include <stdexcept>
#include <vector>

namespace mipe {
namespace {

using Eigen::Map;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using namespace std::chrono_literals;

constexpr Duration kStretch = 2s;
constexpr Duration kHalfWindow = 200ms;
constexpr double kGravity = 9.80665;  // m/s^2, the standard value, 3rd CGPM (1901)

/// A motion of the IMU, and what the robot says of it.
struct Step {
    Time end;
    Motiond said;
    SE3d before;
    SE3d after;
    Vector3d turn;  ///< from before to after, as a gyroscope without errors adds it up
};

/// The motions within some sections, without those that are clipped or for which there is no robot.
/// `on_flange` is what the robot moves: the IMU, or the flange itself while nobody knows yet where
/// on it the IMU is.
std::vector<Step> steps(const Recording& recording, std::span<const Section> sections,
                        const SE3d& on_flange, const Vector3d& earth_rate) {
    std::vector<Step> result;
    for (const auto& [end, reading] : recording.imu) {
        const auto& [said, clipped] = reading;
        const Time start = end - said.duration;
        const auto has_it = [&](const Section& s) { return s.start <= start && end <= s.end; };
        if (clipped != 0 || std::ranges::none_of(sections, has_it)) {
            continue;
        }
        const auto flange = interpolate<SE3d>(recording.robot, start);
        const auto flange_after = interpolate<SE3d>(recording.robot, end);
        if (flange && flange_after) {
            const SE3d before = *flange * on_flange;
            const SE3d after = *flange_after * on_flange;
            result.push_back(
                {end, said, before, after,
                 turn_between(before.rotation, after.rotation, said.duration, earth_rate)});
        }
    }
    return result;
}

bool in_a_row(const Step& one, const Step& next) {
    return one.end == next.end - next.said.duration;
}

/// Steps in a row.
using Piece = std::span<const Step>;

double seconds(Piece piece) {
    return Seconds(piece.back().end - piece.front().end + piece.front().said.duration).count();
}

Vector3d sum(Piece piece, const auto& of) {
    return std::ranges::fold_left(piece, Vector3d(Vector3d::Zero()),
                                  [&](const Vector3d& sum, const Step& step) -> Vector3d {
                                      return sum + std::invoke(of, step);
                                  });
}

/// Pieces of one length. What is left over beside a gap is not used.
std::vector<Piece> pieces(std::span<const Step> steps, Duration length) {
    std::vector<Piece> result;
    for (const Piece run : steps | std::views::chunk_by(in_a_row)) {
        const auto count =
            std::max(1L, std::lround(Seconds(length) / Seconds(run.front().said.duration)));
        result.append_range(run | std::views::chunk(count) |
                            std::views::filter([&](Piece p) { return std::ssize(p) == count; }));
    }
    return result;
}

/// Two pieces of 0.2 s, one right after the other.
struct Window {
    Piece first;
    Piece second;
};

std::vector<Window> windows(std::span<const Step> steps) {
    std::vector<Window> result;
    for (const auto& [first, second] : pieces(steps, kHalfWindow) | std::views::pairwise) {
        if (in_a_row(first.back(), second.front())) {
            result.push_back({first, second});
        }
    }
    return result;
}

/// By how much the mean velocity grows from the first piece to the second, in m/s^2, of something
/// that is at these places at the beginning, in between and at the end. A velocity that it has at
/// the beginning makes no difference.
auto growth(const Window& window, const auto& start, const auto& middle, const auto& end) {
    const double a = seconds(window.first);
    const double b = seconds(window.second);
    return (2 / (a + b) * ((end - middle) / b - (middle - start) / a)).eval();
}

/// Of what the robot moves. `place` takes that from its pose.
auto by_robot(const Window& window, const auto& place) {
    return growth(window, std::invoke(place, window.first.front().before),
                  std::invoke(place, window.second.front().before),
                  std::invoke(place, window.second.back().after));
}

/// Of the IMU, followed from rest with the step of a filter. It turns as the robot says, and `push`
/// takes what it said of a motion to the velocity that it truly gained.
template <class T>
Eigen::Vector3<T> by_imu(const Window& window, const Earth& earth, const auto& push) {
    const auto follow = [&](Piece piece, const State<T>& start) {
        return std::ranges::fold_left(piece, start, [&](const State<T>& state, const Step& step) {
            return moved(state,
                         Motion<T>{.duration = step.said.duration,
                                   .angle = step.turn.cast<T>(),
                                   .velocity = push(step.said)},
                         earth);
        });
    };
    const State<T> start{.pose = {.rotation = window.first.front().before.rotation.cast<T>()}};
    const State<T> middle = follow(window.first, start);
    const State<T> end = follow(window.second, middle);
    return growth(window, start.pose.translation, middle.pose.translation, end.pose.translation);
}

/// The accelerometer of a flange. Its correction takes the velocity that it said, and the time, to
/// the velocity that the flange truly gained, along the axes of the flange: 3 x 4 numbers, taken by
/// columns.
constexpr int kCorrection = 12;

/// What is left over in a window, in m/s^2.
struct AccelerationError {
    /// By the IMU without gravity. That is linear in the correction, so its derivative is all that
    /// there is to know.
    Eigen::Matrix<double, 3, kCorrection> imu;
    Vector3d robot;  ///< of the middle of the flange
    Matrix3d lever;  ///< 1/s^2, from a place on the flange to how much more it is there

    template <class T>
    bool operator()(const T* correction, const T* position, const T* down, T* error) const {
        using Vector = Eigen::Vector3<T>;
        const Vector by_imu = imu * Map<const Eigen::Vector<T, kCorrection>>(correction) +
                              kGravity * Map<const Vector>(down);
        const Vector by_robot = lever * Map<const Vector>(position) + robot;
        Map<Vector>{error} = by_imu - by_robot;
        return true;
    }
};

AccelerationError acceleration_error(const Window& window, const Vector3d& earth_rate) {
    const auto corrected = [&]<class T>(const Eigen::Vector<T, kCorrection>& correction) {
        const Earth earth{.gravity = Vector3d::Zero(), .rate = earth_rate};
        return by_imu<T>(window, earth, [&](const Motiond& said) -> Eigen::Vector3<T> {
            Eigen::Vector4d velocity_and_time;
            velocity_and_time << said.velocity, Seconds(said.duration).count();
            return correction.reshaped(Eigen::fix<3>, Eigen::fix<4>) * velocity_and_time;
        });
    };
    return {.imu = derivative(corrected, Eigen::Vector<double, kCorrection>::Zero().eval()),
            .robot = by_robot(window, &SE3d::translation),
            .lever = by_robot(window, [](const SE3d& pose) { return pose.rotation.matrix(); })};
}

double rms(std::span<const Vector3d> errors) {
    const double squares = std::ranges::fold_left(
        errors, 0.0, [](double sum, const Vector3d& error) { return sum + error.squaredNorm(); });
    return std::sqrt(squares / (3 * static_cast<double>(errors.size())));
}

}  // namespace

ImuFit fit_imu(const Recording& recording, std::span<const Section> sections,
               const Vector3d& earth_rate) {
    const std::vector<Step> all = steps(recording, sections, SE3d{}, earth_rate);
    const std::vector<Piece> stretches = pieces(all, kStretch);
    const auto errors = windows(all) | std::views::transform([&](const Window& window) {
                            return acceleration_error(window, earth_rate);
                        }) |
                        std::ranges::to<std::vector>();
    if (stretches.size() < 4 || errors.size() < 6) {
        throw std::runtime_error("the sections are too short to find the IMU");
    }

    // (turn^T, seconds) * (gain, offset)^T = angle^T, a row for each stretch
    Eigen::MatrixX4d known(stretches.size(), 4);
    Eigen::MatrixX3d said(stretches.size(), 3);
    for (const auto& [i, stretch] : std::views::enumerate(stretches)) {
        known.row(i) << sum(stretch, &Step::turn).transpose(), seconds(stretch);
        said.row(i) = sum(stretch, [](const Step& step) { return step.said.angle; });
    }
    const Eigen::Matrix<double, 4, 3> gain_and_offset = known.colPivHouseholderQr().solve(said);
    const Matrix3d gyroscope = gain_and_offset.topRows<3>().transpose();

    // The accelerometer begins without an offset, in the middle of the flange, with the axes of the
    // gyroscope. These have to be about right: with all signs the other way round only the
    // acceleration of the flange does not fit, which is small.
    Eigen::Matrix<double, 3, 4> correction;
    correction << gyroscope.inverse(), Vector3d::Zero();
    Vector3d position = Vector3d::Zero();
    Vector3d up = Vector3d::Zero();
    for (const AccelerationError& error : errors) {
        up += error.imu * correction.reshaped();
    }
    Vector3d down = -up.normalized();

    using Cost = ceres::AutoDiffCostFunction<AccelerationError, 3, kCorrection, 3, 3>;
    ceres::Problem problem;
    for (const AccelerationError& error : errors) {
        problem.AddResidualBlock(new Cost(new AccelerationError(error)), nullptr, correction.data(),
                                 position.data(), down.data());
    }
    problem.SetManifold(down.data(), new ceres::SphereManifold<3>);
    solve(problem);

    const Matrix3d accelerometer = correction.leftCols<3>().inverse();
    return {.gyroscope = gyroscope,
            .gyroscope_offset = gain_and_offset.row(3),
            .accelerometer = accelerometer,
            .accelerometer_offset = -accelerometer * correction.col(3),
            .position = position,
            .gravity = kGravity * down};
}

ImuError error_of(const System& system, const Recording& recording,
                  std::span<const Section> sections) {
    std::vector<Step> all =
        steps(recording, sections, system.capsule * system.imu.pose, system.earth.rate);
    for (Step& step : all) {
        step.said = truth(system.imu, step.said);
    }
    const auto turns = pieces(all, kStretch) | std::views::transform([](Piece stretch) {
                           return sum(stretch, [](const Step& step) -> Vector3d {
                               return step.said.angle - step.turn;
                           });
                       }) |
                       std::ranges::to<std::vector>();
    const auto accelerations =
        windows(all) | std::views::transform([&](const Window& window) -> Vector3d {
            const auto velocity = [](const Motiond& motion) { return motion.velocity; };
            return by_imu<double>(window, system.earth, velocity) -
                   by_robot(window, &SE3d::translation);
        }) |
        std::ranges::to<std::vector>();
    return {.turn = rms(turns), .acceleration = rms(accelerations)};
}

}  // namespace mipe
