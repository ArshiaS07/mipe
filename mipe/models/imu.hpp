// An IMU: what it says of a motion, and where a motion leads.
#pragma once

#include <mipe/geometry/se3.hpp>
#include <mipe/models/transducer.hpp>
#include <mipe/samples/recording.hpp>
#include <mipe/time/time.hpp>

namespace mipe {

struct Imu {
    SE3d pose;  ///< in the capsule's frame. Its axes are those of the gyroscope
    Transducer gyroscope;
    Transducer accelerometer;  ///< its response also holds the small turn against the gyroscope
};

/// What the Earth does to everything on it, in the robot's base.
struct Earth {
    Eigen::Vector3d gravity;  ///< m/s^2
    Eigen::Vector3d rate;     ///< rad/s, how it turns the base
};

/// Where something is and how fast it moves, in the robot's base. A step is one of the pose, and
/// then one of the velocity.
template <class T>
struct State {
    SE3<T> pose;
    Eigen::Vector3<T> velocity = Eigen::Vector3<T>::Zero();  ///< m/s

    template <class U>
    State<U> cast() const {
        return {.pose = pose.template cast<U>(), .velocity = velocity.template cast<U>()};
    }

    friend State operator+(const State& state, const Eigen::Vector<T, 9>& step) {
        return {.pose = state.pose + step.template head<6>(),
                .velocity = state.velocity + step.template tail<3>()};
    }
    friend Eigen::Vector<T, 9> operator-(const State& to, const State& from) {
        Eigen::Vector<T, 9> step;
        step << to.pose - from.pose, to.velocity - from.velocity;
        return step;
    }
};

/// How far something turns from one attitude to another, in its first axes, against the stars: the
/// Earth has turned the base in the meantime. A gyroscope without errors adds up just that.
template <class T>
Eigen::Vector3<T> turn_between(const SO3<T>& from, const SO3<T>& to, Duration duration,
                               const Eigen::Vector3d& earth_rate) {
    return to - SO3d::exp(-Seconds(duration).count() * earth_rate).cast<T>() * from;
}

/// The motion of an IMU from one state to another: what it says if it has no errors. The
/// accelerometer feels what pushes it and not gravity, so at rest it says that it is pushed up.
///
/// It is for motions of some milliseconds. The Coriolis force of the Earth, 15 um/s^2 at 0.1 m/s,
/// is left out.
template <class T>
Motion<T> motion_between(const State<T>& from, const State<T>& to, Duration duration,
                         const Earth& earth) {
    const double seconds = Seconds(duration).count();
    const Eigen::Vector3<T> gained = to.velocity - from.velocity - seconds * earth.gravity;
    return {.duration = duration,
            .angle = turn_between(from.pose.rotation, to.pose.rotation, duration, earth.rate),
            .velocity = from.pose.rotation.inverse() * gained};
}

/// The state of an IMU after a motion: the other way round, and what a filter does with every
/// motion. In between the velocity changes evenly.
template <class T>
State<T> moved(const State<T>& from, const Motion<T>& motion, const Earth& earth) {
    const double seconds = Seconds(motion.duration).count();
    const Eigen::Vector3<T> gained = from.pose.rotation * motion.velocity + seconds * earth.gravity;
    return {.pose = {SO3d::exp(-seconds * earth.rate).cast<T>() * from.pose.rotation + motion.angle,
                     from.pose.translation + seconds * (from.velocity + gained / 2.0)},
            .velocity = from.velocity + gained};
}

/// What an IMU says to a motion of its own, without noise. Its offsets add up over the time.
///
/// If the sensor itself turns what it adds up, it does so with the offset of its gyroscope too. That
/// is left out: at 0.01 rad/s and 2.5 ms it turns a push by 13 urad, or 0.13 mm/s^2 of gravity.
template <class T>
Motion<T> reading(const Imu& imu, const Motion<T>& truth) {
    const double seconds = Seconds(truth.duration).count();
    const auto& [_, gyroscope, accelerometer] = imu;
    return {.duration = truth.duration,
            .angle = reading(gyroscope.response, Eigen::Vector3d(seconds * gyroscope.offset),
                             truth.angle),
            .velocity = reading(accelerometer.response,
                                Eigen::Vector3d(seconds * accelerometer.offset), truth.velocity)};
}

/// The other way round: the motion that an IMU says something of.
template <class T>
Motion<T> truth(const Imu& imu, const Motion<T>& reading) {
    const double seconds = Seconds(reading.duration).count();
    const auto& [_, gyroscope, accelerometer] = imu;
    return {.duration = reading.duration,
            .angle = truth(gyroscope.response, Eigen::Vector3d(seconds * gyroscope.offset),
                           reading.angle),
            .velocity = truth(accelerometer.response,
                              Eigen::Vector3d(seconds * accelerometer.offset), reading.velocity)};
}

}  // namespace mipe
