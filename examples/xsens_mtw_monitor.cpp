/**
 * @file xsens_mtw_monitor.cpp
 * @brief Lists the sensors, or prints their data. An example to start from.
 *
 *   xsens_mtw_monitor                      which sensors are there?
 *   xsens_mtw_monitor 00B4A1C2 00B4A1C3    prints the data of these two, until Ctrl-C
 */

#include <chrono>
#include <csignal>
#include <cstdio>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include <xsens_mtw_client/client.hpp>

namespace
{

using namespace std::chrono_literals;
namespace mtw = xsens_mtw_client;

volatile std::sig_atomic_t stop = 0; /**< Ctrl-C was pressed */

/**
 * @brief Prints an error.
 * @param error The error.
 * @return The number for the end of the program: 0 without an error.
 */
int finish(const mtw::Error & error)
{
  if (!error) {
    return 0;
  }
  std::fprintf(stderr, "%s\n", error.message.c_str());
  return 1;
}

/**
 * @brief Lists the station and all sensors that join it in 10 seconds.
 * @param client The client.
 * @return The number for the end of the program.
 */
int list(mtw::Client & client)
{
  std::puts("Looking for sensors, 10 s. Move them, that wakes them up.");
  mtw::StationInfo found;
  const mtw::Error error = client.scan({}, 10s, found);
  if (!error) {
    std::printf(
      "Station %s, library of Xsens %s\n", found.station.id.c_str(), found.library.c_str());
    for (const mtw::DeviceInfo & sensor : found.sensors) {
      std::printf("  %s  %s\n", sensor.id.c_str(), sensor.product.c_str());
    }
    std::printf("%zu sensors\n", found.sensors.size());
  }
  return finish(error);
}

/**
 * @brief Prints one sample of one sensor.
 * @param name The name of the sensor.
 * @param sample The sample.
 */
void print(const std::string & name, const mtw::Sample & sample)
{
  const auto & [w, x, y, z] = sample.orientation;
  const auto & gyr = sample.angular_velocity;
  const auto & acc = sample.acceleration;
  std::printf(
    "%s  orientation %6.3f %6.3f %6.3f %6.3f  rad/s %6.2f %6.2f %6.2f  m/s^2 %6.2f %6.2f "
    "%6.2f\n",
    name.c_str(), w, x, y, z, gyr[0], gyr[1], gyr[2], acc[0], acc[1], acc[2]);
}

/**
 * @brief Connects, calibrates, and prints one sample of each sensor per second until Ctrl-C.
 * @param client The client.
 * @param settings The settings.
 * @return The number for the end of the program.
 */
int monitor(mtw::Client & client, const mtw::Settings & settings)
{
  /* Each sensor by itself, as it comes. For all sensors of one moment together: onFrame(). */
  std::vector<int> counts(settings.sensors.size(), 0);
  client.onData([&settings, &counts](const mtw::Sample & sample) {
    if (counts[sample.sensor]++ % settings.rate == 0) { /* not all: a callback must be quick */
      print(settings.sensors[sample.sensor].name, sample);
    }
  });
  client.onError([](const mtw::Error & error) { finish(error); });
  client.onWarning([](const std::string & text) { std::fprintf(stderr, "%s\n", text.c_str()); });

  /* In another thread, so that Ctrl-C can end the waiting. */
  std::puts("Waiting for the sensors. Move them, that wakes them up.");
  std::future<mtw::Error> connecting =
    std::async(std::launch::async, [&] { return client.connect(settings); });
  while (connecting.wait_for(100ms) != std::future_status::ready) {
    if (stop != 0) {
      client.disconnect();
    }
  }
  if (const mtw::Error error = connecting.get(); error) {
    return finish(error);
  }

  std::puts("Keep them still, 3 s.");
  std::this_thread::sleep_for(1s);
  finish(client.calibrate());  /* it also goes on without a calibration */
  finish(client.askBattery()); /* one sensor per second */

  /* The library only says how well it works. What to do then is up to your program: this one shows
   * who needs to be charged, and ends when the station is gone. */
  mtw::Error error = client.startStreaming();
  while (!error && stop == 0 && client.isConnected()) {
    std::this_thread::sleep_for(1s);
    const mtw::Report report = client.report();
    std::puts(report.message.c_str());
    for (const mtw::SensorReport & sensor : report.sensors) {
      if (sensor.battery < 0.15) { /* not known is NaN, and never smaller */
        std::printf("%s must be charged.\n", sensor.name.c_str());
      }
    }
  }
  client.disconnect();
  return finish(error);
}

}  // namespace

/**
 * @brief The program.
 * @param argc Number of words of the command.
 * @param argv The words: the numbers of the sensors.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  std::signal(SIGINT, [](int) { stop = 1; });
  mtw::Client client;
  if (argc < 2) {
    return list(client);
  }
  mtw::Settings settings; /* all of them are explained in types.hpp */
  for (int i = 1; i < argc; ++i) {
    settings.sensors.push_back({argv[i], argv[i]}); /* its name is its number here */
  }
  return monitor(client, settings);
}
