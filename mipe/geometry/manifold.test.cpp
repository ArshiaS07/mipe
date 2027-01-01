#include <mipe/geometry/manifold.hpp>
#include <mipe/geometry/se3.hpp>

#include <gtest/gtest.h>

#include <concepts>
#include <random>

namespace mipe {
namespace {

using Eigen::Vector3d;

static_assert(std::same_as<Tangent<Vector3d>, Vector3d>);
static_assert(std::same_as<Tangent<SO3d>, Vector3d>);
static_assert(std::same_as<Tangent<SE3d>, Eigen::Vector<double, 6>>);
static_assert(Manifold<Eigen::VectorXd>);
static_assert(!Manifold<Eigen::Quaterniond>);
static_assert(!Manifold<int*>);
static_assert(std::same_as<Cast<Vector3d, float>, Eigen::Vector3f>);
static_assert(std::same_as<Cast<SE3d, float>, SE3<float>>);

template <class T>
class ManifoldOf : public testing::Test {};
using Types = testing::Types<Vector3d, SO3d, SE3d>;
TYPED_TEST_SUITE(ManifoldOf, Types);

TYPED_TEST(ManifoldOf, StepsLeadFromOnePointToAnother) {
    static_assert(Manifold<TypeParam>);
    using Step = Tangent<TypeParam>;
    const TypeParam zero = [] {
        if constexpr (std::same_as<TypeParam, Vector3d>) {
            return Vector3d::Zero().eval();
        } else {
            return TypeParam{};
        }
    }();
    std::mt19937_64 rng(1);
    std::uniform_real_distribution<double> uniform(-1, 1);
    const auto random_step = [&] { return Step(Step::NullaryExpr([&] { return uniform(rng); })); };
    for (int i = 0; i < 100; ++i) {
        const TypeParam x = zero + random_step() + random_step();
        const TypeParam y = zero + random_step() + random_step();
        const Step step = random_step();
        EXPECT_LT((x + (y - x) - y).norm(), 4e-15);
        EXPECT_LT((x + step - x - step).norm(), 4e-15);
    }
}

}  // namespace
}  // namespace mipe
