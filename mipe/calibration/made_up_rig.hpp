// For the tests: a rig of which everything is known, and what its sensors say while the flange
// moves.
#pragma once

#include <mipe/models/system.hpp>
#include <mipe/samples/recording.hpp>

#include <vector>

namespace mipe {

/// Three magnetometers, each turned and stretched in its own way, on a flat board, and a capsule
/// that hangs 30 cm below the flange. The mean gain of the magnetometers is 1.
System made_up_system();

/// The flange at a time in s. The tip of the capsule goes to and fro over the board, 4 to 8 cm
/// above it, while the flange turns about all axes. All stands still for 4 s and takes one more to
/// get going.
SE3d made_up_path(double seconds);

/// Something that sits there on this flange.
State<double> made_up_state(double seconds, const SE3d& on_flange);

/// What the sensors say of this path. It stands still in the section "rest", from 0 to 4 s, and
/// moves in "move", to 28 s, and "check", to 36 s. The rows of the robot are at the times of the
/// IMU, so between them nothing is guessed. `noise` times that of the system is added to every
/// reading.
Recording made_up_run(const System& system, double noise = 0);

}  // namespace mipe
