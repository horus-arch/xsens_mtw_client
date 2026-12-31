/**
 * @file performance_test.cpp
 * @brief Measures how fast and how regularly the data comes from a real station.
 *
 *   performance_test                                all sensors that are switched on, for 30 s
 *   performance_test 00B4A1C2 00B4A1C3              only these two
 *   performance_test --rate 60 --seconds 300        another rate, and for longer
 *   performance_test --save /tmp/results            another folder than performance_results
 *
 * The way of a sample has two layers here, and each one is measured:
 *
 *   sensor --[radio and library of Xsens]--> computer --[this library]--> your callback
 *
 * The limits are at the top of this file. They are for a station near the sensors.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "results.hpp"
#include "sensors.hpp"
#include "xsens_mtw_client/client.hpp"

namespace xsens_mtw_client::test
{
namespace
{

using Milliseconds = std::chrono::duration<double, std::milli>; /**< a time as a number */

/* The limits. Four sensors near the station stay below them. */
constexpr double kRateError = 0.02;       /**< part that the rate may be wrong */
constexpr double kLatency = 100.0;        /**< p95 from Sample::time to your callback [ms] */
constexpr double kLibrary = 5.0;          /**< p99 of the time that this library needs [ms] */
constexpr double kTriggerAnswer = 3000.0; /**< longest time of sendTrigger() [ms] */

Settings the_settings;                          /**< what all tests use */
int the_duration = 30;                          /**< how long it measures [s] */
std::string the_folder = "performance_results"; /**< where the results go */

/** @brief One sample, and when the callback got it. */
struct Arrival
{
  std::size_t sensor{0};    /**< which one */
  Clock::time_point time;   /**< Sample::time */
  Clock::time_point called; /**< when the callback was called */
};

/** @brief One frame, and when the callback got it. */
struct Group
{
  std::size_t sensors{0};   /**< how many are in it */
  Clock::time_point first;  /**< the time of the first of them */
  Clock::time_point last;   /**< the time of the last of them */
  Clock::time_point called; /**< when the callback was called */
};

/** @brief What came during one connection. */
struct Recording
{
  std::vector<Arrival> samples; /**< of all sensors */
  std::vector<Group> frames;    /**< all sensors together */
};

/**
 * @brief Gives the time between two moments.
 * @param from The first.
 * @param to The second.
 * @return The time [ms].
 */
double between(Clock::time_point from, Clock::time_point to)
{
  return Milliseconds(to - from).count();
}

/**
 * @brief Two recordings, that all tests look at: one with the time as the library finds it, and one
 * with the time of the arrival.
 */
class PerformanceTest : public testing::Test
{
protected:
  /** @brief Connects and records, twice. */
  static void SetUpTestSuite()
  {
    results_ = std::make_unique<Results>(the_folder, "xsens_mtw_client");
    results_->print(
      "XSENS MTW PERFORMANCE TEST\n  Sensors: %zu\n  Rate: %d Hz\n  Duration: %d s",
      the_settings.sensors.size(), the_settings.rate, the_duration);
    client_ = std::make_unique<Client>();
    ASSERT_NO_FATAL_FAILURE(record(TimeSource::ESTIMATE, estimates_));
    ASSERT_NO_FATAL_FAILURE(record(TimeSource::ARRIVAL, arrivals_));
  }

  /**
   * @brief Connects, and records for half of the time. The connection stays.
   * @param source How the time of a sample is found.
   * @param recording Gets all that comes.
   */
  static void record(TimeSource source, Recording & recording)
  {
    client_->disconnect();
    client_->onData([&recording](const Sample & sample) {
      recording.samples.push_back({sample.sensor, sample.time, Clock::now()});
    });
    client_->onFrame([&recording](const Frame & frame) {
      Group group{0, frame.time, frame.time, Clock::now()};
      for (const std::optional<Sample> & sample : frame.sensors) {
        group.sensors += sample ? 1U : 0U;
        group.last = sample ? std::max(group.last, sample->time) : group.last;
      }
      recording.frames.push_back(group);
    });
    Settings settings = the_settings;
    settings.time_source = source;
    const Clock::time_point start = Clock::now();
    const Error error = client_->connect(settings);
    ASSERT_FALSE(error) << error.message;
    results_->print(
      "  Station: %s\n  Connecting took: %.0f ms", client_->info().station.id.c_str(),
      between(start, Clock::now()));
    std::this_thread::sleep_for(std::chrono::seconds(2));

    ASSERT_FALSE(client_->startStreaming());
    const std::clock_t load = std::clock();
    std::this_thread::sleep_for(std::chrono::milliseconds(500 * the_duration));
    results_->print(
      "  Load: %.1f %% of one processor core",
      200.0 * static_cast<double>(std::clock() - load) / CLOCKS_PER_SEC / the_duration);
    ASSERT_FALSE(client_->stopStreaming()); /* after it, nobody writes the lists any more */
    ASSERT_FALSE(recording.samples.empty());
  }

  /** @brief Disconnects, and saves the results. */
  static void TearDownTestSuite()
  {
    client_.reset();
    results_.reset();
  }

  /**
   * @brief Gives what came from one sensor.
   * @param recording The recording.
   * @param sensor Its place in the settings.
   * @return Its samples, in order.
   */
  static std::vector<Arrival> samplesOf(const Recording & recording, std::size_t sensor)
  {
    std::vector<Arrival> all;
    std::copy_if(
      recording.samples.begin(), recording.samples.end(), std::back_inserter(all),
      [sensor](const Arrival & sample) { return sample.sensor == sensor; });
    return all;
  }

  /**
   * @brief Finds how long each sample was on its way, from its time to the callback.
   * @param recording The recording.
   * @return The times of all sensors [ms].
   */
  static std::vector<double> agesOf(const Recording & recording)
  {
    std::vector<double> all;
    all.reserve(recording.samples.size());
    for (const Arrival & sample : recording.samples) {
      all.push_back(between(sample.time, sample.called));
    }
    return all;
  }

  /** @brief Gives the time between two samples, as it should be [ms]. */
  static double period() { return 1000.0 / the_settings.rate; }

  static inline std::unique_ptr<Client> client_;   /**< the connection */
  static inline std::unique_ptr<Results> results_; /**< the screen and the files */
  static inline Recording estimates_;              /**< with the time as the library finds it */
  static inline Recording arrivals_;               /**< with the time of the arrival */
};

TEST_F(PerformanceTest, Rate)
{
  results_->begin("RATE", "samples that arrived, in both recordings");
  for (const Recording * const recording : {&estimates_, &arrivals_}) {
    for (std::size_t i = 0; i < the_settings.sensors.size(); ++i) {
      const std::string & name = the_settings.sensors[i].name;
      const std::vector<Arrival> samples = samplesOf(*recording, i);
      ASSERT_GT(samples.size(), 1U) << name;
      const double rate = 1000.0 * static_cast<double>(samples.size() - 1) /
                          between(samples.front().called, samples.back().called);
      results_->print("  %s: %.2f of %d samples per second", name.c_str(), rate, the_settings.rate);
      EXPECT_NEAR(rate, the_settings.rate, kRateError * the_settings.rate) << name;
    }
  }
}

TEST_F(PerformanceTest, JitterOfTheRadio)
{
  results_->begin("JITTER OF THE RADIO", "time between two arrivals of a sensor at the computer");
  std::vector<double> intervals;
  for (std::size_t i = 0; i < the_settings.sensors.size(); ++i) {
    const std::vector<Arrival> samples = samplesOf(arrivals_, i);
    for (std::size_t j = 1; j < samples.size(); ++j) {
      intervals.push_back(between(samples[j - 1].time, samples[j].time));
    }
  }
  const Statistics all =
    results_->add("arrival_interval", intervals, {0.5 * period(), 1.5 * period()});
  EXPECT_NEAR(all.mean, period(), period() / 4);
}

TEST_F(PerformanceTest, AgeOfTheData)
{
  results_->begin(
    "AGE OF THE DATA", "from Sample::time to your callback: the radio and this library");
  EXPECT_LT(results_->add("age", agesOf(estimates_)).p95, kLatency);
}

TEST_F(PerformanceTest, LayerOfThisLibrary)
{
  results_->begin("THIS LIBRARY", "computer to callback: queue, filter and calibration");
  EXPECT_LT(results_->add("library", agesOf(arrivals_)).p99, kLibrary);
}

TEST_F(PerformanceTest, SpreadOfTheSensors)
{
  if (the_settings.sensors.size() < 2) {
    GTEST_SKIP() << "It needs two sensors.";
  }
  results_->begin("SPREAD OF THE SENSORS", "arrival of the first to the last sensor of one moment");
  std::vector<double> spread;
  for (const Group & frame : arrivals_.frames) {
    spread.push_back(between(frame.first, frame.last));
  }
  EXPECT_LT(results_->add("spread", spread).p95, period());
}

TEST_F(PerformanceTest, Frames)
{
  results_->begin("FRAMES", "from the arrival of the first sensor to your callback");
  ASSERT_FALSE(arrivals_.frames.empty());
  std::size_t complete = 0;
  std::vector<double> waited;
  for (const Group & frame : arrivals_.frames) {
    complete += frame.sensors == the_settings.sensors.size() ? 1U : 0U;
    waited.push_back(between(frame.first, frame.called));
  }
  results_->print(
    "  %zu frames, %.2f %% with all sensors", waited.size(),
    100.0 * static_cast<double>(complete) / static_cast<double>(waited.size()));
  EXPECT_LT(results_->add("frame_wait", waited).p95, (the_settings.frame_wait + 1) * period());
}

TEST_F(PerformanceTest, TimeOfATrigger)
{
  results_->begin("TRIGGER", "from the call of sendTrigger() to its answer");
  std::vector<double> answered;
  for (int i = 0; i < 5; ++i) {
    const Clock::time_point start = Clock::now();
    const Error error = client_->sendTrigger();
    ASSERT_FALSE(error) << error.message;
    answered.push_back(between(start, Clock::now()));
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  EXPECT_LT(results_->add("trigger", answered).max, kTriggerAnswer);
}

/**
 * @brief Reads the command.
 * @param words The words of it, without the options of GoogleTest.
 * @return False when something is wrong: then it has printed what.
 */
bool readCommand(const std::vector<std::string> & words)
{
  std::vector<std::string> ids;
  std::string rate;
  std::string seconds;
  const std::map<std::string, std::string *> options{
    {"--rate", &rate}, {"--seconds", &seconds}, {"--save", &the_folder}};
  for (std::size_t i = 0; i < words.size(); ++i) {
    const auto option = options.find(words[i]);
    if (option != options.end() && i + 1 < words.size()) {
      *option->second = words[++i];
    } else if (words[i].front() == '-') {
      std::fprintf(
        stderr, "%s: only --rate, --seconds and --save, with a value.\n", words[i].c_str());
      return false;
    } else {
      ids.push_back(words[i]);
    }
  }
  if (!seconds.empty()) {
    the_duration = std::max(1, std::atoi(seconds.c_str()));
  }
  if (!findSensors(ids, the_settings)) {
    return false;
  }
  if (!rate.empty()) {
    the_settings.rate = std::atoi(rate.c_str()); /* connect() says what the station offers */
  }
  return true;
}

}  // namespace
}  // namespace xsens_mtw_client::test

/**
 * @brief Finds the sensors, measures and prints the results.
 * @param argc Number of words of the command.
 * @param argv The words, see the top of this file.
 * @return 0 when all is within the limits.
 */
int main(int argc, char ** argv)
{
  using namespace xsens_mtw_client;
  testing::InitGoogleTest(&argc, argv); /* takes its own options out */
  if (testing::GTEST_FLAG(list_tests)) {
    return RUN_ALL_TESTS();
  }
  if (!test::readCommand({argv + 1, argv + argc})) {
    return 1;
  }
  test::the_settings.sync.output_1.event = SyncEvent::REQUEST;
  return RUN_ALL_TESTS();
}
