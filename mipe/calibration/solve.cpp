#include <mipe/calibration/solve.hpp>

#include <ceres/solver.h>

#include <stdexcept>

namespace mipe {

void solve(ceres::Problem& problem) {
    ceres::Solver::Options options;  // Levenberg-Marquardt, one thread
    options.linear_solver_type = ceres::DENSE_QR;
    options.function_tolerance = 1e-12;  // 1e-6, the default, stops up to 1 um beside the answer
    options.max_num_iterations = 200;
    options.logging_type = ceres::SILENT;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (summary.termination_type != ceres::CONVERGENCE) {
        throw std::runtime_error("the fit does not come to an end: " + summary.message);
    }
}

}  // namespace mipe
