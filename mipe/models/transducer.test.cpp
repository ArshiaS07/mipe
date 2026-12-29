#include <mipe/models/transducer.hpp>

#include <gtest/gtest.h>

namespace mipe {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

TEST(Transducer, MixesTheAxesAndAddsItsOffset) {
    // Its x axis leans towards y, so it reads a part of what is along y. Its y axis does not lean.
    const Matrix3d response{{2, 0.5, 0}, {0, 1, 0}, {0, 0, 1}};
    const Vector3d offset(10, 20, 30);
    EXPECT_EQ(reading(response, offset, Vector3d(1, 0, 0)), Vector3d(12, 20, 30));
    EXPECT_EQ(reading(response, offset, Vector3d(0, 1, 0)), Vector3d(10.5, 21, 30));
}

TEST(Transducer, SaysWhatTheTruthWas) {
    const Matrix3d response{{2, 0.5, 0}, {0, 1, 0}, {0, 0, 4}};
    const Vector3d offset(10, 20, 30);
    EXPECT_EQ(truth(response, offset, Vector3d(12, 20, 30)), Vector3d(1, 0, 0));
    EXPECT_EQ(truth(response, offset, Vector3d(10.5, 21, 38)), Vector3d(0, 1, 2));
}

}  // namespace
}  // namespace mipe
