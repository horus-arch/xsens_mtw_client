/**
 * @file sensor_test.cpp
 * @brief Tests the calculations of one sensor: gaps, calibration, orientation and units.
 */

#include "sensors/sensor.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "packets.hpp"

namespace xsens_mtw_client::test
{
namespace
{

using std::chrono::milliseconds;

/**
 * @brief Settings with one filter.
 * @param filter Who calculates the orientation.
 * @return The settings.
 */
Settings with(Filter filter)
{
  Settings settings;
  settings.sensors = {{"pelvis", "00B4A1C2"}, {"right_foot", "00B4A1C3"}};
  settings.filter = filter;
  return settings;
}

/**
 * @brief Finds the heading of a sensor that lies flat.
 * @param q Its orientation.
 * @return The turn about the vertical [rad].
 */
double headingOf(const Quaternion & q)
{
  return 2.0 * std::atan2(q[3], q[0]);
}

/**
 * @brief Makes an orientation out of three turns.
 * @param heading About the vertical, done last [rad].
 * @param pitch About y [rad].
 * @param roll About x, done first [rad].
 * @return The orientation.
 */
Quaternion turned(double heading, double pitch, double roll)
{
  const double cy = std::cos(heading / 2);
  const double sy = std::sin(heading / 2);
  const double cp = std::cos(pitch / 2);
  const double sp = std::sin(pitch / 2);
  const double cr = std::cos(roll / 2);
  const double sr = std::sin(roll / 2);
  return {
    cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr, cy * sp * cr + sy * cp * sr,
    sy * cp * cr - cy * sp * sr};
}

/** @brief Finds how far the vertical of a sensor is from up [rad]. */
double tiltOf(const Quaternion & q)
{
  return 2.0 * std::atan2(std::hypot(q[1], q[2]), std::hypot(q[0], q[3]));
}

/**
 * @brief Checks that two orientations are the same.
 * @param a One.
 * @param b The other; q and -q are the same.
 */
void expectSame(const Quaternion & a, const Quaternion & b)
{
  const double together = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  EXPECT_NEAR(std::abs(together), 1.0, 1e-9);
}

/**
 * @brief Checks that two vectors are the same.
 * @param a One.
 * @param b The other.
 */
void expectSame(const Vector3 & a, const Vector3 & b)
{
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_NEAR(a[i], b[i], 1e-9) << "axis " << i;
  }
}

/** @brief A sensor, and the number of its last packet. */
class SensorTest : public testing::Test
{
protected:
  /**
   * @brief Makes the sensor.
   * @param settings The settings.
   */
  void make(const Settings & settings) { sensor_ = std::make_unique<Sensor>(settings, 1); }

  /**
   * @brief Sends packets with the same values.
   * @param count How many.
   * @param angular_velocity What the gyroscope shows [rad/s].
   * @param up What the accelerometer shows [g].
   * @return The values after the last one.
   */
  Sample send(int count, const Vector3 & angular_velocity, const Vector3 & up = {0.0, 0.0, 1.0})
  {
    Sample sample;
    for (int i = 0; i < count; ++i) {
      Packet next = packet(kA, 0);
      next.angular_velocity = angular_velocity;
      next.acceleration = {9.81 * up[0], 9.81 * up[1], 9.81 * up[2]};
      sample = give(next);
    }
    return sample;
  }

  /**
   * @brief Sends one packet, with the next counter and 10 ms after the last one.
   * @param next The packet.
   * @return The values.
   */
  Sample give(Packet next)
  {
    ++number_;
    next.counter = static_cast<std::uint16_t>(number_);
    next.arrival = start_ + number_ * milliseconds(10);
    next.time = next.arrival;
    return sensor_->calculate(next).value();
  }

  /**
   * @brief Sends one packet with an orientation of the filter of Xsens.
   * @param orientation The orientation.
   * @param acceleration What the accelerometer shows [m/s^2].
   * @return The values.
   */
  Sample sendOrientation(
    const Quaternion & orientation, const Vector3 & acceleration = {0.0, 0.0, 9.81})
  {
    Packet next = packet(kA, 0);
    next.orientation = orientation;
    next.acceleration = acceleration;
    return give(next);
  }

  /** @brief Calibrates, with the sensor still for 3 s. */
  void calibrate(const Vector3 & offset)
  {
    sensor_->chips().beginCalibration();
    send(300, offset);
    const Error error = sensor_->chips().finishCalibration(150);
    ASSERT_FALSE(error) << error.message;
  }

  std::unique_ptr<Sensor> sensor_; /**< the sensor */
  std::int64_t number_{0};         /**< number of the last packet; a gap in it: they are lost */
  Clock::time_point start_{std::chrono::hours(1)}; /**< when the first packet arrives */
};

/* -- The order of the packets ------------------------------------------------------------------ */

TEST_F(SensorTest, ASampleSaysOfWhomAndWhenItIs)
{
  make(with(Filter::NONE));
  Packet next = packet(kA, 7);
  Sample sample = sensor_->calculate(next).value();
  EXPECT_EQ(sample.sensor, 1U);
  EXPECT_EQ(sample.time, next.time);

  next.counter = 8;
  next.arrival += milliseconds(10);
  next.time = next.arrival - milliseconds(4);
  sample = sensor_->calculate(next).value();
  EXPECT_EQ(sample.time, next.time);

  const Clock::time_point before = sample.time;
  next.counter = 9;
  next.time = before - milliseconds(1); /* it came late */
  EXPECT_GT(sensor_->calculate(next).value().time, before) << "the time never goes back";
}

TEST_F(SensorTest, ADoubleOrOldPacketDoesNotCount)
{
  make(with(Filter::VQF));
  EXPECT_TRUE(sensor_->calculate(packet(kA, 5)));
  EXPECT_TRUE(sensor_->calculate(packet(kA, 6)));
  EXPECT_FALSE(sensor_->calculate(packet(kA, 6)));
  EXPECT_FALSE(sensor_->calculate(packet(kA, 5)));
  EXPECT_TRUE(sensor_->calculate(packet(kA, 7)));
}

TEST_F(SensorTest, TheStepOfTheCounterIsLearnedAlsoWhenItStartsAgainAt0)
{
  make(with(Filter::VQF));
  Packet next = packet(kA, 0);
  next.angular_velocity = {0.0, 0.0, 1.0};
  Sample sample;
  for (int counter = 65400; counter < 65400 + 2 * 101; counter += 2) { /* it counts in twos */
    next.counter = static_cast<std::uint16_t>(counter);
    next.arrival += milliseconds(10);
    sample = sensor_->calculate(next).value();
  }
  EXPECT_NEAR(headingOf(sample.orientation), 1.01, 0.02) << "101 samples, and none was lost";
}

TEST_F(SensorTest, AfterMinutesOfSilenceItGoesOn)
{
  make(with(Filter::VQF));
  calibrate({});
  number_ += 40000; /* 400 s: the counter alone would look like an old packet */
  EXPECT_NEAR(send(1, {}).orientation[0], 1.0, 1e-6);
  EXPECT_EQ(sensor_->chips().problem().code, ErrorCode::CALIBRATION_LOST);
}

/* -- The filter -------------------------------------------------------------------------------- */

TEST_F(SensorTest, TheOrientationComesFromWhomTheSettingsSay)
{
  const Quaternion of_xsens{0.0, 1.0, 0.0, 0.0};
  make(with(Filter::XSENS_HUMAN));
  expectSame(sendOrientation(of_xsens).orientation, of_xsens);
  make(with(Filter::VQF));
  EXPECT_NEAR(sendOrientation(of_xsens).orientation[0], 1.0, 1e-6);
  make(with(Filter::NONE));
  EXPECT_TRUE(std::isnan(sendOrientation(of_xsens).orientation[0]));
}

TEST_F(SensorTest, LostPacketsAreFilledIn)
{
  for (const Filter filter : {Filter::VQF, Filter::COMPLEMENTARY}) {
    make(with(filter));
    send(21, {0.0, 0.0, 1.0});
    number_ += 19; /* lost */
    /* Each of the 101 samples turned it, also those that were lost. */
    EXPECT_NEAR(headingOf(send(61, {0.0, 0.0, 1.0}).orientation), 1.01, 0.02);
  }
}

TEST_F(SensorTest, LostPacketsTurnItAsTheSensorSays)
{
  make(with(Filter::VQF));
  const Vector3 offset{0.0, 0.0, 0.03};
  calibrate(offset);
  const double before = headingOf(send(1, offset).orientation);

  Packet next = packet(kA, 0);
  next.angular_velocity = offset;
  next.turn_counts = 30;
  next.turn = {0.0, 0.0, 1.0 + 0.03 * 0.30}; /* with the offset of these 0.3 s */
  number_ += 29;
  const double after = headingOf(give(next).orientation);
  EXPECT_NEAR(after, before + 1.0, 1e-3) << "nobody saw it turn, only the sensor";
}

TEST_F(SensorTest, AfterALongerGapItIsNotCalibratedAndBeginsAgain)
{
  make(with(Filter::VQF));
  calibrate({0.0, 0.0, 0.03});
  const Clock::time_point start = send(100, {0.0, 0.0, 1.03}).start;
  number_ += 29; /* 0.29 s: not too long */
  Sample sample = send(1, {0.0, 0.0, 0.03});
  EXPECT_TRUE(sensor_->chips().calibration().is_done);
  EXPECT_EQ(sample.start, start);
  EXPECT_GT(headingOf(sample.orientation), 0.9);

  /* It comes back after 0.4 s, on its side: its y axis points up. */
  number_ += 40;
  Packet next = packet(kA, 0);
  next.acceleration = {0.0, 9.81, 0.0};
  next.angular_velocity = {0.0, 0.0, 0.03};
  sample = give(next);
  const Quaternion & q = sample.orientation;
  EXPECT_NEAR(2.0 * (q[2] * q[3] + q[0] * q[1]), 1.0, 1e-6) << "the tilt is right";
  EXPECT_NE(sample.start, start);
  EXPECT_FALSE(sensor_->chips().calibration().is_done);
  EXPECT_EQ(sample.angular_velocity[2], 0.03) << "the old offset is gone too";
  EXPECT_EQ(
    sensor_->chips().problem().message,
    "The sensor right_foot is not calibrated any more: its data stopped.");
}

TEST_F(SensorTest, OneMissingValueDoesNotStayInTheFilter)
{
  make(with(Filter::VQF));
  send(1, {});
  EXPECT_TRUE(std::isnan(send(1, {0.0, kNaN, 0.0}).orientation[0]));
  EXPECT_NEAR(send(1, {}).orientation[0], 1.0, 1e-6);
}

TEST_F(SensorTest, TheMagnetometerGivesTheHeading)
{
  Settings settings = with(Filter::VQF);
  settings.magnetometer = true;
  make(settings);
  /* x of the sensor points north: in the frame of VQF north is y. */
  EXPECT_NEAR(headingOf(send(2000, {}).orientation), M_PI / 2.0, 0.02);
}

TEST_F(SensorTest, TheComplementaryFilterPullsTheTiltToTheAccelerometer)
{
  make(with(Filter::COMPLEMENTARY));
  EXPECT_NEAR(tiltOf(send(1, {}).orientation), 0.0, 1e-6);
  const Vector3 tilted{0.0, std::sin(0.2), std::cos(0.2)};
  EXPECT_NEAR(tiltOf(send(1, {}, tilted).orientation), 0.02 * 0.2, 1e-4) << "0.01 s of 0.5 s";
  EXPECT_NEAR(tiltOf(send(300, {}, tilted).orientation), 0.2, 1e-3);
  EXPECT_NEAR(headingOf(send(100, {0.0, 0.0, 1.0}).orientation), 1.0, 0.02)
    << "the gyroscope alone";
}

TEST_F(SensorTest, TheComplementaryFilterIsAsFastAtEachRate)
{
  const Vector3 flat{0.0, 0.0, 9.81};
  const Vector3 tilted{0.0, 9.81 * std::sin(0.2), 9.81 * std::cos(0.2)};
  for (const double rate : {50.0, 148.0, 963.0}) {
    const auto filter = makeOrientationFilter(Filter::COMPLEMENTARY, false, rate);
    filter->update({{}, flat, {}});
    for (int i = 0; i < std::lround(0.5 * rate); ++i) {
      filter->update({{}, tilted, {}});
    }
    EXPECT_NEAR(tiltOf(filter->orientation()), 0.2 * (1.0 - std::exp(-1.0)), 1e-3) << rate << " Hz";
  }
}

TEST_F(SensorTest, TheComplementaryFilterIgnoresAStrongShake)
{
  make(with(Filter::COMPLEMENTARY));
  send(1, {});
  EXPECT_NEAR(tiltOf(send(50, {}, {1.0, 0.0, 1.0}).orientation), 0.0, 1e-6);
  EXPECT_NEAR(tiltOf(send(1, {}, {0.0, 0.0, 0.0}).orientation), 0.0, 1e-6) << "it falls";
}

TEST_F(SensorTest, TheComplementaryFilterNeedsTheCalibration)
{
  make(with(Filter::COMPLEMENTARY));
  const Vector3 offset{0.0, 0.0, 0.0175}; /* one degree per second about the vertical */
  EXPECT_NEAR(headingOf(send(3000, offset).orientation), 0.525, 0.01) << "it does not learn it";
  calibrate(offset);
  EXPECT_NEAR(headingOf(send(3000, offset).orientation), 0.0, 1e-3) << "it does not drift";
}

TEST_F(SensorTest, TheFilterKnowsWhenItIsStill)
{
  make(with(Filter::VQF));
  EXPECT_FALSE(send(10, {}).is_at_rest);
  EXPECT_TRUE(send(300, {}).is_at_rest);
  EXPECT_FALSE(send(1, {}).is_disturbed) << "nobody uses the magnetometer";
}

/* -- The calibration --------------------------------------------------------------------------- */

TEST_F(SensorTest, ACalibrationTakesTheOffsetOffAndBeginsTheHeadingAgain)
{
  make(with(Filter::VQF));
  EXPECT_FALSE(sensor_->chips().calibration().is_done);
  EXPECT_GT(headingOf(send(100, {0.0, 0.0, 1.0}).orientation), 0.9);
  calibrate({0.01, 0.0, 0.03});
  expectSame(sensor_->chips().calibration().offset, {0.01, 0.0, 0.03});
  const Sample sample = send(1, {0.01, 0.0, 0.03});
  expectSame(sample.angular_velocity, {0.0, 0.0, 0.0});
  EXPECT_NEAR(headingOf(sample.orientation), 0.0, 1e-6);
}

TEST_F(SensorTest, TheFiltersOfXsensKeepTheirHeading)
{
  make(with(Filter::XSENS_VRU));
  calibrate({});
  const Quaternion q = turned(1.2, 0.4, -0.3);
  expectSame(sendOrientation(q).orientation, q);
}

/* -- The units --------------------------------------------------------------------------------- */

TEST_F(SensorTest, TheFreeAccelerationHasNoGravity)
{
  Settings settings = with(Filter::XSENS_HUMAN);
  settings.gravity = 9.8;
  make(settings);
  /* The sensor hangs with its x axis down, and is pushed towards x of the room with 2 m/s^2. */
  const Sample sample = sendOrientation(turned(0.0, M_PI / 2.0, 0.0), {-9.8, 0.0, 2.0});
  expectSame(sample.free_acceleration, Vector3{2.0, 0.0, 0.0});
  expectSame(sample.acceleration, Vector3{-9.8, 0.0, 2.0});
}

TEST_F(SensorTest, TheMagneticFieldNeedsItsUnit)
{
  Settings settings = with(Filter::NONE);
  make(settings);
  EXPECT_TRUE(std::isnan(send(1, {}).magnetic_field[0]));
  settings.magnetic_unit = 5e-5;
  make(settings);
  EXPECT_NEAR(send(1, {}).magnetic_field[0], 2.5e-5, 1e-12);
}

/* -- The packet -------------------------------------------------------------------------------- */

TEST(PacketTest, ANumberIsReadAsItIsPrinted)
{
  EXPECT_EQ(toNumber("00B4A1C2"), 0xB4A1C2U);
  EXPECT_EQ(toNumber("b4a1c2"), 0xB4A1C2U);
  for (const char * const wrong : {"", "left", "00B4A1C2 ", "0x12", "00000000"}) {
    EXPECT_EQ(toNumber(wrong), 0U) << wrong;
  }
}

TEST(PacketTest, ATurnHasAnAxisAndAnAngle)
{
  expectSame(turnVector({1.0, 0.0, 0.0, 0.0}), {0.0, 0.0, 0.0});
  expectSame(turnVector({std::cos(0.6), 0.0, 0.0, std::sin(0.6)}), {0.0, 0.0, 1.2});
  expectSame(turnVector({-std::cos(0.6), 0.0, 0.0, -std::sin(0.6)}), {0.0, 0.0, 1.2});
}

}  // namespace
}  // namespace xsens_mtw_client::test
