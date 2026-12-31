/**
 * @file sample_grouper_test.cpp
 * @brief Tests how the samples of single sensors become frames.
 */

#include "timing/sample_grouper.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace xsens_mtw_client::test
{
namespace
{

using std::chrono::milliseconds;

constexpr std::size_t kA = 0; /**< the first sensor */
constexpr std::size_t kB = 1; /**< the second sensor */

/** @brief A grouper for two sensors, and what came out of it. */
class SampleGrouperTest : public testing::Test
{
protected:
  /**
   * @brief Gives a sample to the grouper.
   * @param sensor Whose it is.
   * @param counter Its sample counter; it begins again at 0 after 65535.
   * @return How many frames are ready after it.
   */
  std::size_t add(std::size_t sensor, int counter)
  {
    Sample sample;
    sample.sensor = sensor;
    sample.time = now_ + milliseconds(sensor) - milliseconds(20);
    grouper_.add(static_cast<std::uint16_t>(counter), now_ + milliseconds(sensor), sample, ready_);
    return ready_.size();
  }

  static constexpr int kPatience = 5;         /**< frames that a sensor may miss */
  SampleGrouper grouper_{2, 2, kPatience};    /**< closes after two newer frames */
  std::vector<Frame> ready_;                  /**< what came out */
  Clock::time_point now_{milliseconds(1000)}; /**< when the first sensor arrives */
};

TEST_F(SampleGrouperTest, AFrameIsReadyWithItsLastSensor)
{
  EXPECT_EQ(add(kB, 7), 0U);
  ASSERT_EQ(add(kA, 7), 1U);
  EXPECT_TRUE(ready_[0].sensors[kA].has_value());
  EXPECT_EQ(ready_[0].sensors[kB]->sensor, kB);
  EXPECT_EQ(ready_[0].time, now_ - milliseconds(20)) << "that of the first";
}

TEST_F(SampleGrouperTest, ALostSampleHoldsAFrameBackOnlyForAShortTime)
{
  add(kA, 1);
  add(kA, 2);
  EXPECT_EQ(add(kB, 2), 0U); /* 1 still waits for B, and 2 must not come before it */
  ASSERT_EQ(add(kA, 3), 2U);
  EXPECT_FALSE(ready_[0].sensors[kB].has_value());
  EXPECT_TRUE(ready_[1].sensors[kB].has_value());
  EXPECT_GT(ready_[1].time, ready_[0].time);
}

TEST_F(SampleGrouperTest, ALateSampleDoesNotCount)
{
  add(kA, 1);
  add(kA, 2);
  add(kA, 3);
  ASSERT_EQ(ready_.size(), 1U);
  EXPECT_EQ(add(kB, 1), 1U) << "its frame is closed";
}

TEST_F(SampleGrouperTest, NobodyWaitsForASilentSensorUntilItIsBack)
{
  add(kA, 0);
  add(kB, 0);
  int counter = 1;
  for (int i = 0; i < kPatience + 2; ++i) {
    add(kA, counter++);
  }
  ready_.clear();
  EXPECT_EQ(add(kA, counter++), 1U); /* at once */
  EXPECT_EQ(add(kB, counter), 1U);   /* B is back, and A is waited for as always */
  EXPECT_EQ(add(kA, counter++), 2U);
  EXPECT_EQ(add(kA, counter), 2U); /* from now on B is waited for again */
  EXPECT_EQ(add(kB, counter), 3U);
}

TEST_F(SampleGrouperTest, TheCounterStartsAgainAt0)
{
  for (const int counter : {65534, 65535, 65536, 65537}) {
    add(kA, counter);
    add(kB, counter);
  }
  ASSERT_EQ(ready_.size(), 4U);
}

TEST_F(SampleGrouperTest, AfterMinutesOfSilenceItGoesOn)
{
  add(kA, 10);
  add(kB, 10);
  add(kA, 11);
  now_ += std::chrono::minutes(7);
  EXPECT_EQ(add(kA, 40010), 2U) << "what waited is closed";
  EXPECT_EQ(add(kB, 40010), 3U) << "the counter alone would look like an old one";
}

TEST_F(SampleGrouperTest, FlushGivesWhatStillWaits)
{
  add(kA, 1);
  add(kA, 2);
  grouper_.flush(ready_);
  EXPECT_EQ(ready_.size(), 2U);
}

}  // namespace
}  // namespace xsens_mtw_client::test
