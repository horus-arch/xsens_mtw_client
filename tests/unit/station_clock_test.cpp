/**
 * @file station_clock_test.cpp
 * @brief Tests the time of the samples of several sensors.
 */

#include "timing/station_clock.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>

namespace xsens_mtw_client::test
{
namespace
{

using std::chrono::milliseconds;

constexpr int kRate = 100; /**< samples per second */

/** @brief A clock, and the arrivals as milliseconds from its start. */
class StationClockTest : public testing::Test
{
protected:
  /**
   * @brief Gives one sample to the clock.
   * @param counter Its counter, that begins again at 0 after 65535.
   * @param arrival When it arrives [ms].
   * @return Its time [ms].
   */
  double timeOf(int counter, int arrival)
  {
    const Clock::time_point time =
      clock_.stamp(static_cast<std::uint16_t>(counter), start_ + milliseconds(arrival));
    return std::chrono::duration<double, std::milli>(time - start_).count();
  }

  StationClock clock_{kRate, TimeSource::ESTIMATE}; /**< the clock */
  Clock::time_point start_{std::chrono::hours(1)};  /**< when the first sample arrives */
};

TEST_F(StationClockTest, AllSensorsHaveTheSameTimeAtOneMoment)
{
  EXPECT_EQ(timeOf(5, 0), 0.0);
  EXPECT_EQ(timeOf(5, 3), 0.0) << "another sensor";
  EXPECT_EQ(timeOf(6, 10), 10.0);
  EXPECT_EQ(timeOf(5, 12), 0.0) << "it came late";
  EXPECT_EQ(timeOf(6, 13), 10.0);
}

TEST_F(StationClockTest, ALateArrivalDoesNotCount)
{
  timeOf(0, 0);
  EXPECT_NEAR(timeOf(1, 25), 10.0, 1.0);
  EXPECT_NEAR(timeOf(2, 25), 20.0, 1.5);
  EXPECT_EQ(timeOf(3, 30), 30.0);
}

TEST_F(StationClockTest, TheStepOfTheCounterIsLearnedAlsoWhenItStartsAgainAt0)
{
  EXPECT_EQ(timeOf(65532, 0), 0.0);
  EXPECT_EQ(timeOf(65532, 1), 0.0) << "the step is not known yet";
  EXPECT_EQ(timeOf(65534, 10), 10.0);
  EXPECT_EQ(timeOf(65536, 20), 20.0);
  EXPECT_NEAR(timeOf(65538, 60), 30.0, 1.0) << "2 is one step, not two";
}

TEST_F(StationClockTest, StartsAgainAfterALongPause)
{
  timeOf(0, 0);
  timeOf(1, 10);
  EXPECT_EQ(timeOf(65000, 60000), 60000.0) << "the counter says nothing then";
}

TEST_F(StationClockTest, OrItIsTheTimeOfTheArrival)
{
  clock_ = StationClock(kRate, TimeSource::ARRIVAL);
  EXPECT_EQ(timeOf(5, 0), 0.0);
  EXPECT_EQ(timeOf(5, 3), 3.0);
  EXPECT_EQ(timeOf(6, 25), 25.0);
}

}  // namespace
}  // namespace xsens_mtw_client::test
