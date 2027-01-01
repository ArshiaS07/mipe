// A run that never took place: what the devices of a rig would record on a path.
#pragma once

#include <mipe/geometry/se3.hpp>
#include <mipe/models/system.hpp>
#include <mipe/samples/recording.hpp>
#include <mipe/time/time.hpp>

#include <cstdint>
#include <vector>

namespace mipe {

/// Where the robot is to be, and when.
struct Path {
    std::vector<Stamped<SE3d>> flange;  ///< in its base. One row or more, in the order of time
    std::vector<Section> sections;
};

/// What the devices say if the robot drives a path, on one time like every recording. Every sensor
/// reads at its rate. The robot takes the path smoothly, and says of it what the path says: as in a
/// real run, where it was told to be. docs/simulation.md says what is left out.
///
/// The same seed gives the same recording. Every sensor has a noise of its own, so without one of
/// them the others say what they said before.
Recording simulate(const Path& path, const System& system, std::uint32_t seed);

}  // namespace mipe
