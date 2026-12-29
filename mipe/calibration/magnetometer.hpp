// Where a magnetometer is and what it makes of the field, found with a magnet that a robot carries
// around it.
#pragma once

#include <mipe/geometry/se3.hpp>
#include <mipe/models/magnet.hpp>

#include <span>

namespace mipe {

/// A reading of a magnetometer, and where the flange with the magnet was at that moment.
struct Observation {
    SE3d flange;            ///< in the robot's base
    Eigen::Vector3d field;  ///< T, as the sensor said it
};

/// A magnetometer and the magnet, as the readings of this one sensor show them.
struct MagnetometerFit {
    Eigen::Vector3d position;  ///< of the sensor in the robot's base, m
    /// From the field in the robot's base, for a magnet of 1 A m^2, to the reading. The strength of
    /// the magnet, the response and the turn of the sensor in one: the readings show only their
    /// product.
    Eigen::Matrix3d gain;
    Eigen::Vector3d offset;  ///< T
    Magnetd magnet;          ///< on the flange. Of its moment only the direction, of length 1
};

/// A start for the fits, from the rough place of the magnet on the flange alone.
///
/// If the place of the sensor is given, its reading is linear in the products of gain and moment, so
/// least squares finds them without a start. That is done at every place of a grid around the
/// magnet's place at the strongest reading, and the place where least is left over wins.
MagnetometerFit search(std::span<const Observation> observations, const Eigen::Vector3d& magnet);

/// Least squares over all readings, from a start. Finds everything, 20 unknowns.
MagnetometerFit fit(std::span<const Observation> observations, const MagnetometerFit& start);

/// The same for a magnet that is known: it stays as in the start. 15 unknowns.
MagnetometerFit fit_to_magnet(std::span<const Observation> observations,
                              const MagnetometerFit& start);

}  // namespace mipe
