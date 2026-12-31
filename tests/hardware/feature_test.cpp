/**
 * @file feature_test.cpp
 * @brief Tests each feature with a real station. Lay all sensors flat and still on a table.
 *
 *   feature_test                                  all sensors that are switched on
 *   feature_test 00B4A1C2 00B4A1C3                only these two
 *   feature_test --gtest_filter=-Interactive*     without the tests that ask you to do something
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <future>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "sensors.hpp"
#include "xsens_mtw_client/client.hpp"

namespace xsens_mtw_client::test
{
namespace
{

using namespace std::chrono_literals;

constexpr double kGravity = 9.81;    /**< [m/s^2] */
constexpr double kSmallAngle = 0.05; /**< two directions are the same: 3 degrees [rad] */
constexpr double kSmallAccel = 0.5;  /**< two accelerations are the same [m/s^2] */
constexpr double kEnoughData = 0.9;  /**< part of the samples that must arrive */

Settings the_settings; /**< the sensors that main() has found, and what all tests use */

/* -- Calculations ------------------------------------------------------------------------------ */

/**
 * @brief Gives the length of a vector.
 * @param v The vector.
 * @return Its length.
 */
double lengthOf(const Vector3 & v)
{
  return std::hypot(v[0], v[1], v[2]);
}

/**
 * @brief Turns a vector of the sensor into the fixed frame.
 * @param q The orientation of the sensor.
 * @param v The vector, along the axes of the sensor.
 * @return The same vector, along the axes of the fixed frame.
 */
Vector3 rotate(const Quaternion & q, const Vector3 & v)
{
  const auto & [w, x, y, z] = q;
  return {
    (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
    2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
    2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]};
}

/* -- The connection of all tests --------------------------------------------------------------- */

/** @brief What the client called back during FeatureTest::record(). */
struct Recording
{
  std::vector<std::vector<Sample>> samples; /**< for each sensor */
  std::vector<Frame> frames;                /**< all sensors together */
  std::vector<Trigger> triggers;            /**< the pulses */
};

/** @brief One connection to the station, for all tests of a group. */
class FeatureTest : public testing::Test
{
protected:
  /** @brief Connects, and gives the filters some seconds to find the vertical. */
  static void SetUpTestSuite()
  {
    client_ = std::make_unique<Client>();
    client_->onData(
      [](const Sample & sample) { recording_.samples.at(sample.sensor).push_back(sample); });
    client_->onFrame([](const Frame & frame) { recording_.frames.push_back(frame); });
    client_->onTrigger([](const Trigger & trigger) { recording_.triggers.push_back(trigger); });
    client_->onError([](const Error & error) { last_error_ = error.code; });
    connect(the_settings);
  }

  /** @brief Disconnects. */
  static void TearDownTestSuite() { client_.reset(); }

  /**
   * @brief Connects with other settings.
   * @param settings The settings.
   */
  static void connect(const Settings & settings)
  {
    client_->disconnect();
    last_error_ = ErrorCode::NONE;
    std::puts("Waiting for the sensors. Move them, then lay them flat and still on the table.");
    const Error error = client_->connect(settings);
    ASSERT_FALSE(error) << error.message;
    std::this_thread::sleep_for(8s);
  }

  /**
   * @brief Turns the data on for some time. Nobody writes the recording when it is off.
   * @param duration How long.
   * @return All that came.
   */
  static Recording record(std::chrono::milliseconds duration)
  {
    recording_ = {};
    recording_.samples.resize(the_settings.sensors.size());
    const Error error = client_->startStreaming();
    EXPECT_FALSE(error) << error.message;
    std::this_thread::sleep_for(duration);
    EXPECT_FALSE(client_->stopStreaming());
    return std::exchange(recording_, {});
  }

  /** @brief Expects that the orientation of each sensor turns its acceleration upright. */
  static void expectThatUpIsUp()
  {
    const Recording recording = record(1s);
    for (std::size_t i = 0; i < recording.samples.size(); ++i) {
      ASSERT_FALSE(recording.samples[i].empty()) << nameOf(i);
      const Sample & sample = recording.samples[i].back();
      const Vector3 up = rotate(sample.orientation, sample.acceleration);
      EXPECT_NEAR(up[0], 0.0, kSmallAccel) << nameOf(i);
      EXPECT_NEAR(up[1], 0.0, kSmallAccel) << nameOf(i);
      const double measured = lengthOf(sample.acceleration);
      EXPECT_NEAR(up[2], measured, kSmallAccel) << nameOf(i);
      EXPECT_NEAR(lengthOf(sample.free_acceleration), std::abs(measured - kGravity), kSmallAccel)
        << nameOf(i);
    }
  }

  /**
   * @brief Names a sensor, for the message of a test.
   * @param sensor Its place in the settings.
   * @return Its number.
   */
  static std::string nameOf(std::size_t sensor) { return the_settings.sensors.at(sensor).name; }

  static inline std::unique_ptr<Client> client_;                     /**< the connection */
  static inline Recording recording_;                                /**< see record() */
  static inline std::atomic<ErrorCode> last_error_{ErrorCode::NONE}; /**< of onError() */
};

/* -- Without a connection ---------------------------------------------------------------------- */

TEST(StationTest, EachSensorPassesItsSelfTest)
{
  Client client;
  StationInfo found;
  std::puts("Looking for the sensors, 20 s. Move them, that wakes them up.");
  const Error error = client.scan(the_settings, 20s, found, true);
  ASSERT_FALSE(error) << error.message;
  EXPECT_FALSE(found.station.id.empty());
  EXPECT_FALSE(found.rates.empty());
  for (const SensorSettings & wanted : the_settings.sensors) {
    const auto sensor = std::find_if(
      found.sensors.begin(), found.sensors.end(),
      [&wanted](const DeviceInfo & one) { return one.id == wanted.id; });
    ASSERT_NE(sensor, found.sensors.end()) << wanted.id << " was not found";
    if (sensor->self_test == SelfTest::NO_ANSWER) {
      GTEST_SKIP() << wanted.id << " has no self test.";
    }
    EXPECT_EQ(sensor->self_test, SelfTest::PASSED) << wanted.id << ": " << sensor->broken;
  }
}

TEST(StationTest, EachSensorTakesAPowerMode)
{
  Client client;
  std::vector<std::string> done;
  const Error error = client.setPower(the_settings, Power::NORMAL, 30s, done);
  EXPECT_FALSE(error) << error.message;
  EXPECT_EQ(done.size(), the_settings.sensors.size());
}

/* -- Data -------------------------------------------------------------------------------------- */

TEST_F(FeatureTest, IsConnected)
{
  EXPECT_TRUE(client_->isConnected());
  EXPECT_FALSE(client_->info().station.id.empty());
  EXPECT_GE(client_->info().sensors.size(), the_settings.sensors.size());
  EXPECT_EQ(client_->connect(the_settings).code, ErrorCode::ALREADY_CONNECTED);
}

TEST_F(FeatureTest, EachSensorSendsItsSamplesInOrder)
{
  const Recording recording = record(3s);
  for (std::size_t i = 0; i < recording.samples.size(); ++i) {
    const std::vector<Sample> & samples = recording.samples[i];
    EXPECT_GT(static_cast<double>(samples.size()), kEnoughData * 3 * the_settings.rate)
      << nameOf(i);
    for (std::size_t j = 1; j < samples.size(); ++j) {
      ASSERT_GT(samples[j].time, samples[j - 1].time) << nameOf(i);
      ASSERT_LT(samples[j].time - samples[j - 1].time, 500ms) << nameOf(i);
    }
  }
}

TEST_F(FeatureTest, AFrameHasAllSensorsOfOneMoment)
{
  const Recording recording = record(3s);
  std::size_t complete = 0;
  for (const Frame & frame : recording.frames) {
    std::size_t here = 0;
    for (const std::optional<Sample> & sample : frame.sensors) {
      if (sample) {
        ++here;
        ASSERT_LT(sample->time - frame.time, 1ms) << "it is from another moment";
      }
    }
    complete += here == the_settings.sensors.size() ? 1U : 0U;
  }
  EXPECT_GT(static_cast<double>(complete), kEnoughData * 3 * the_settings.rate);

  Frame latest;
  ASSERT_TRUE(client_->getLatest(latest));
  ASSERT_FALSE(recording.frames.empty());
  EXPECT_GE(latest.time, recording.frames.back().time);
}

TEST_F(FeatureTest, GoesOnMeasuringWhileTheDataIsOff)
{
  Sample before;
  Sample after;
  ASSERT_TRUE(client_->getLatest(0, before));
  std::this_thread::sleep_for(500ms);
  ASSERT_TRUE(client_->getLatest(0, after));
  EXPECT_GT(after.time, before.time);
  EXPECT_EQ(client_->report().callback_errors, 0U) << "nothing may come while the data is off";
}

TEST_F(FeatureTest, ThePressureOfTheAirIsThere)
{
  const Recording recording = record(1s);
  for (std::size_t i = 0; i < recording.samples.size(); ++i) {
    int with_pressure = 0; /* at 100 Hz not each sample has one */
    for (const Sample & sample : recording.samples[i]) {
      if (!std::isnan(sample.pressure)) {
        ++with_pressure;
        EXPECT_GT(sample.pressure, 50000.0) << nameOf(i);
        EXPECT_LT(sample.pressure, 110000.0) << nameOf(i);
      }
    }
    EXPECT_GT(with_pressure, 0) << nameOf(i);
    std::printf(
      "%s: in %d of %zu samples.\n", nameOf(i).c_str(), with_pressure, recording.samples[i].size());
  }
}

TEST_F(FeatureTest, TheOrientationOfVqfKnowsWhereUpIs)
{
  expectThatUpIsUp();
}

/* -- Calibration ------------------------------------------------------------------------------- */

TEST_F(FeatureTest, ACalibrationTakesTheOffsetAway)
{
  const Error error = client_->calibrate();
  ASSERT_FALSE(error) << error.message;
  for (const Calibration & calibration : client_->calibration()) {
    EXPECT_TRUE(calibration.is_done);
  }
  std::this_thread::sleep_for(200ms); /* it counts from the next sample on */
  const Recording recording = record(3s);
  for (std::size_t i = 0; i < recording.samples.size(); ++i) {
    Vector3 mean{};
    for (const Sample & sample : recording.samples[i]) {
      for (std::size_t axis = 0; axis < mean.size(); ++axis) {
        mean[axis] +=
          sample.angular_velocity[axis] / static_cast<double>(recording.samples[i].size());
      }
    }
    EXPECT_LT(lengthOf(mean), 0.005) << nameOf(i);
    ASSERT_FALSE(recording.samples[i].empty()) << nameOf(i);
    const Vector3 x = rotate(recording.samples[i].back().orientation, {1.0, 0.0, 0.0});
    EXPECT_NEAR(std::atan2(x[1], x[0]), 0.0, kSmallAngle) << nameOf(i) << ": does it lie flat?";
  }
}

TEST_F(FeatureTest, OnlyOneCalibrationAtATime)
{
  std::future<Error> first = std::async(std::launch::async, [] { return client_->calibrate(); });
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(client_->calibrate().code, ErrorCode::CALIBRATING);
  const Error error = first.get();
  EXPECT_FALSE(error) << error.message;
}

/* -- Sync -------------------------------------------------------------------------------------- */

TEST_F(FeatureTest, ATriggerGivesOnePulseAndTheDataGoesOn)
{
  Error error;
  Clock::time_point called;
  Clock::time_point answered;
  std::thread sender([&] {
    std::this_thread::sleep_for(1s);
    called = Clock::now();
    error = client_->sendTrigger();
    answered = Clock::now();
  });
  const Recording recording = record(5s);
  sender.join();
  ASSERT_FALSE(error) << error.message;
  EXPECT_LT(answered - called, 3s);
  ASSERT_EQ(recording.triggers.size(), 1U);
  EXPECT_EQ(recording.triggers.front().input, 0);
  EXPECT_GE(recording.triggers.front().time, called - 100ms);
  EXPECT_LE(recording.triggers.front().time, answered);

  Trigger latest;
  ASSERT_TRUE(client_->getLatest(latest));
  EXPECT_EQ(latest.time, recording.triggers.front().time);
  for (std::size_t i = 0; i < recording.samples.size(); ++i) {
    const std::vector<Sample> & samples = recording.samples[i];
    EXPECT_GT(static_cast<double>(samples.size()), kEnoughData * 5 * the_settings.rate)
      << nameOf(i);
    for (std::size_t j = 1; j < samples.size(); ++j) {
      ASSERT_LT(samples[j].time - samples[j - 1].time, 500ms) << nameOf(i) << " stopped";
    }
  }
}

/* -- Report and another filter ----------------------------------------------------------------- */

TEST_F(FeatureTest, TheReportKnowsEachSensor)
{
  ASSERT_FALSE(client_->askBattery()); /* one sensor per second, and time for the answers */
  std::this_thread::sleep_for(the_settings.sensors.size() * 1s);
  std::this_thread::sleep_for(5s);
  const Report report = client_->report();
  EXPECT_NE(report.health, Health::ERROR) << report.message;
  ASSERT_EQ(report.sensors.size(), the_settings.sensors.size());
  for (const SensorReport & sensor : report.sensors) {
    EXPECT_TRUE(sensor.is_connected) << sensor.name;
    EXPECT_GT(sensor.rate, kEnoughData * the_settings.rate) << sensor.name;
    EXPECT_GT(sensor.battery, 0.0) << sensor.name;
    EXPECT_LE(sensor.battery, 1.0) << sensor.name;
    EXPECT_LT(sensor.radio_strength, 0.0) << sensor.name;
  }
}

TEST_F(FeatureTest, CanConnectAgainWithEachFilterOfXsens)
{
  for (const Filter filter : {Filter::XSENS_HUMAN, Filter::XSENS_VRU}) {
    EXPECT_FALSE(client_->disconnect());
    EXPECT_FALSE(client_->isConnected());
    Settings settings = the_settings;
    settings.filter = filter;
    ASSERT_NO_FATAL_FAILURE(connect(settings));
    expectThatUpIsUp();
  }
}

/* -- With a person ----------------------------------------------------------------------------- */

/** @brief Tests that ask you to do something, with a new connection. */
class InteractiveTest : public FeatureTest
{
protected:
  /**
   * @brief Asks the person to do something.
   * @param what What to do.
   * @return False when the person does not want to, or nobody is there.
   */
  static bool ask(const std::string & what)
  {
    std::cout << "\n" << what << " Then press ENTER, or s and ENTER to leave this test out: ";
    std::string answer;
    return std::getline(std::cin, answer) && answer != "s";
  }
};

TEST_F(InteractiveTest, ASyncInputHearsTheOwnPulse)
{
  if (!ask("Connect the first sync output of the station to its first sync input.")) {
    GTEST_SKIP();
  }
  Settings settings = the_settings;
  settings.sync.input.use_1 = true;
  ASSERT_NO_FATAL_FAILURE(connect(settings));
  Error error;
  std::thread sender([&error] {
    std::this_thread::sleep_for(1s);
    error = client_->sendTrigger();
  });
  const Recording recording = record(5s);
  sender.join();
  ASSERT_FALSE(error) << error.message;
  const auto heard = std::count_if(
    recording.triggers.begin(), recording.triggers.end(),
    [](const Trigger & trigger) { return trigger.input == 1 && trigger.is_rising; });
  EXPECT_EQ(heard, 1);
}

TEST_F(InteractiveTest, AStationThatIsGoneIsNoticed)
{
  if (!ask("With the power supply of the station: pull its USB cable out.")) {
    GTEST_SKIP();
  }
  for (int i = 0; i < 50 && client_->isConnected(); ++i) {
    std::this_thread::sleep_for(100ms);
  }
  EXPECT_FALSE(client_->isConnected());
  EXPECT_EQ(last_error_, ErrorCode::LINK_LOST);
  if (!ask("Plug the cable in again.")) {
    GTEST_SKIP();
  }
  std::this_thread::sleep_for(3s);
  ASSERT_NO_FATAL_FAILURE(connect(the_settings));
  EXPECT_TRUE(client_->isConnected());
}

}  // namespace
}  // namespace xsens_mtw_client::test

/**
 * @brief Finds the sensors and runs the tests.
 * @param argc Number of words of the command.
 * @param argv The words: options of GoogleTest, and the numbers of the sensors.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  using namespace xsens_mtw_client;
  testing::InitGoogleTest(&argc, argv); /* takes its own options out */
  if (testing::GTEST_FLAG(list_tests)) {
    return RUN_ALL_TESTS();
  }
  if (!test::findSensors({argv + 1, argv + argc}, test::the_settings)) {
    return 1;
  }
  test::the_settings.sync.output_1.event = SyncEvent::REQUEST;
  return RUN_ALL_TESTS();
}
