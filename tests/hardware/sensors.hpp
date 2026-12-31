/**
 * @file sensors.hpp
 * @brief Chooses the sensors for a test with hardware.
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include "xsens_mtw_client/client.hpp"

namespace xsens_mtw_client::test
{

/**
 * @brief Finds the highest rate that every station offers for so many sensors, up to 100 Hz.
 * @param sensors How many sensors.
 * @return The rate [Hz].
 */
inline int rateFor(std::size_t sensors)
{
  if (sensors <= 9) {
    return 100;
  }
  if (sensors <= 10) {
    return 80;
  }
  return sensors <= 20 ? 60 : 40;
}

/**
 * @brief Makes the settings for the sensors of the command, or for all that join in 10 s.
 * @param ids The numbers of the sensors; empty: looks for them.
 * @param settings Gets the sensors and a rate for them.
 * @return False without a sensor: then it has printed why.
 */
inline bool findSensors(std::vector<std::string> ids, Settings & settings)
{
  if (ids.empty()) {
    std::puts("Looking for sensors, 10 s. Move them, that wakes them up.");
    StationInfo found;
    Client client;
    if (const Error error = client.scan({}, std::chrono::seconds(10), found); error) {
      std::fprintf(stderr, "%s\n", error.message.c_str());
      return false;
    }
    for (const DeviceInfo & sensor : found.sensors) {
      ids.push_back(sensor.id);
    }
  }
  std::printf("%zu sensors:", ids.size());
  for (const std::string & id : ids) {
    settings.sensors.push_back({id, id}); /* its name is its number here */
    std::printf(" %s", id.c_str());
  }
  std::puts("");
  settings.rate = rateFor(ids.size());
  return !ids.empty();
}

}  // namespace xsens_mtw_client::test
