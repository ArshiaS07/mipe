#include <mipe/calibration/magnetometer.hpp>

#include <mipe/calibration/solve.hpp>
#include <mipe/models/transducer.hpp>

#include <Eigen/QR>
#include <Eigen/SVD>
#include <ceres/autodiff_cost_function.h>
#include <ceres/problem.h>
#include <ceres/sphere_manifold.h>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <limits>
#include <ranges>

namespace mipe {
namespace {

using Eigen::Map;
using Eigen::Matrix3d;
using Eigen::Vector3d;

/// How many readings the search looks at, spread evenly over the run. It has 10 unknowns for each
/// axis.
constexpr std::ptrdiff_t kSearched = 200;

/// The grid of the search: its step in m, and how many steps it reaches to each side. A magnet of
/// 0.16 A m^2 that reads 150 uT is at most 60 mm away; the rest is for a magnet that is not quite
/// where it was said to be. The fit finds its way from the nearest place of the grid;
/// docs/calibration.md has the trials.
constexpr double kStep = 0.030;
constexpr int kReach = 3;

/// The noise of one axis of a sensor at rest, T. The errors are divided by it to be near 1. As it
/// is the same for all, it does not change the answer.
constexpr double kNoise = 0.35e-6;

/// How far a reading is from what the model says.
class FieldError {
public:
    explicit FieldError(const Observation& seen) : seen_(seen) {}

    template <class T>
    bool operator()(const T* position, const T* gain, const T* offset, const T* place,
                    const T* moment, T* error) const {
        using Vector = Eigen::Vector3<T>;
        const Magnet<T> magnet = seen_.flange * Magnet<T>{Vector(place), Vector(moment)};
        const Vector expected =
            reading(Eigen::Matrix3<T>(gain), Vector(offset), field(magnet, Vector(position)));
        Map<Vector>{error} = (expected - seen_.field) / kNoise;
        return true;
    }

private:
    Observation seen_;
};

enum class MagnetIs { unknown, known };

MagnetometerFit solved(std::span<const Observation> observations, MagnetometerFit x, MagnetIs is) {
    using Cost = ceres::AutoDiffCostFunction<FieldError, 3, 3, 9, 3, 3, 3>;
    ceres::Problem problem;
    for (const Observation& seen : observations) {
        problem.AddResidualBlock(new Cost(new FieldError(seen)), nullptr, x.position.data(),
                                 x.gain.data(), x.offset.data(), x.magnet.position.data(),
                                 x.magnet.moment.data());
    }
    problem.SetManifold(x.magnet.moment.data(), new ceres::SphereManifold<3>);
    if (is == MagnetIs::known) {
        problem.SetParameterBlockConstant(x.magnet.position.data());
        problem.SetParameterBlockConstant(x.magnet.moment.data());
    }
    solve(problem);
    return x;
}

}  // namespace

MagnetometerFit search(std::span<const Observation> observations, const Vector3d& magnet) {
    const auto stride = std::max<std::ptrdiff_t>(1, std::ssize(observations) / kSearched);
    const auto some = observations | std::views::stride(stride);

    // A row for each reading. Everything is taken relative to its mean, and the offset is what the
    // means leave over.
    Eigen::MatrixX3d readings(std::ranges::ssize(some), 3);
    for (const auto& [i, seen] : std::views::enumerate(some)) {
        readings.row(i) = seen.field;
    }
    const Eigen::RowVector3d mean_reading = readings.colwise().mean();
    readings.rowwise() -= mean_reading;

    // reading_i = sum over a, b of field_ab gain_ia moment_b + offset_i, where field_ab is component
    // a of the field of a magnet that points along axis b of the flange.
    struct Guess {
        double left = std::numeric_limits<double>::infinity();
        Vector3d position = Vector3d::Zero();
        Eigen::Matrix<double, 9, 3> products =  // a runs faster than b
            Eigen::Matrix<double, 9, 3>::Zero();
        Vector3d offset = Vector3d::Zero();
    };
    Eigen::Matrix<double, Eigen::Dynamic, 9> fields(readings.rows(), 9);
    const auto at = [&](const Vector3d& position) {
        for (const auto& [i, seen] : std::views::enumerate(some)) {
            for (Eigen::Index b = 0; b < 3; ++b) {
                fields.block<1, 3>(i, 3 * b) =
                    field(seen.flange * Magnetd{magnet, Vector3d::Unit(b)}, position);
            }
        }
        const Eigen::RowVector<double, 9> mean_field = fields.colwise().mean();
        fields.rowwise() -= mean_field;
        const Eigen::Matrix<double, 9, 3> products = fields.colPivHouseholderQr().solve(readings);
        return Guess{.left = (readings - fields * products).squaredNorm(),
                     .position = position,
                     .products = products,
                     .offset = mean_reading - mean_field * products};
    };

    const Observation& strongest =
        *std::ranges::max_element(observations, {}, [&](const Observation& seen) {
            return (seen.field.transpose() - mean_reading).squaredNorm();
        });
    const Vector3d middle = strongest.flange * magnet;
    const auto steps = std::views::iota(-kReach, kReach + 1);
    Guess best;
    for (const auto [x, y, z] : std::views::cartesian_product(steps, steps, steps)) {
        // Where the magnet itself has been, the field is infinite, and what is left is no number.
        if (const Guess guess = at(middle + kStep * Vector3d(x, y, z)); guess.left < best.left) {
            best = guess;
        }
    }

    // For each axis of the magnet the products are a column of nine: the gain times one number. So
    // gain * moment^T, with the gain written as a column. The nearest matrix of this form is the
    // first term of the singular value decomposition.
    const Eigen::Matrix<double, 3, 9> by_axis = best.products.transpose();
    const Eigen::Matrix<double, 9, 3> products = by_axis.reshaped(Eigen::fix<9>, Eigen::fix<3>);
    const Eigen::JacobiSVD<Eigen::Matrix<double, 9, 3>, Eigen::ComputeThinU | Eigen::ComputeThinV>
        svd(products);
    const Matrix3d gain =
        svd.singularValues()[0] * svd.matrixU().col(0).reshaped(Eigen::fix<3>, Eigen::fix<3>);
    // Turned around, gain and moment have the same product. The axes of a sensor are right-handed.
    const double sign = gain.determinant() < 0 ? -1 : 1;
    return {.position = best.position,
            .gain = sign * gain,
            .offset = best.offset,
            .magnet = {.position = magnet, .moment = sign * svd.matrixV().col(0)}};
}

MagnetometerFit fit(std::span<const Observation> observations, const MagnetometerFit& start) {
    return solved(observations, start, MagnetIs::unknown);
}

MagnetometerFit fit_to_magnet(std::span<const Observation> observations,
                              const MagnetometerFit& start) {
    return solved(observations, start, MagnetIs::known);
}

}  // namespace mipe
