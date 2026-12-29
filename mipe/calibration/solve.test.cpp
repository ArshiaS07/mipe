#include <mipe/calibration/solve.hpp>

#include <ceres/autodiff_cost_function.h>
#include <gtest/gtest.h>

#include <stdexcept>

namespace mipe {
namespace {

/// The squares of x + 1 and 0.7 x^2 + x - 1 are least at 0. As much is left over there, a step
/// only takes off about 0.3 of what is missing, so one that stops too early is far beside it.
struct Bent {
    template <class T>
    bool operator()(const T* x, T* error) const {
        error[0] = x[0] + 1.0;
        error[1] = 0.7 * x[0] * x[0] + x[0] - 1.0;
        return true;
    }
};

struct Impossible {
    template <class T>
    bool operator()(const T* /*x*/, T* /*error*/) const {
        return false;
    }
};

TEST(Solve, GoesToWhereTheSumIsLeast) {
    double x = 0.5;
    ceres::Problem problem;
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Bent, 2, 1>(new Bent), nullptr, &x);
    solve(problem);
    EXPECT_NEAR(x, 0, 1e-5);
}

TEST(Solve, SaysWhenItCannot) {
    double x = 0.5;
    ceres::Problem problem;
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Impossible, 1, 1>(new Impossible),
                             nullptr, &x);
    EXPECT_THROW(solve(problem), std::runtime_error);
}

}  // namespace
}  // namespace mipe
