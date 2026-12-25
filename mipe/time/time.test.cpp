#include <mipe/time/time.hpp>

#include <gtest/gtest.h>

namespace mipe {
namespace {

using namespace std::chrono_literals;

TEST(Time, DifferenceIsANumberOfSecondsInFormulas) {
    const Time start{10s};
    const Seconds passed = start + 12'500us - start;
    EXPECT_DOUBLE_EQ(passed.count(), 0.0125);
}

TEST(Stamped, IsMadeFromATimeAndAnyValue) {
    const Stamped reading{Time{3ms}, 30e-6};
    const auto& [time, value] = reading;
    EXPECT_EQ(time, Time{3ms});
    EXPECT_EQ(value, 30e-6);
}

}  // namespace
}  // namespace mipe
