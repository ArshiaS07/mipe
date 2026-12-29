// How the fits of the calibration that need a solver are solved.
#pragma once

#include <ceres/problem.h>

namespace mipe {

/// Moves the unknowns of the problem to where the sum of squares is least. Throws
/// std::runtime_error if that does not come to an end.
void solve(ceres::Problem& problem);

}  // namespace mipe
