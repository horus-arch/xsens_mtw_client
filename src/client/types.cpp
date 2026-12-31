/**
 * @file types.cpp
 * @brief The check of the settings.
 */

#include "xsens_mtw_client/types.hpp"

#include <cmath>
#include <set>
#include <utility>

#include "client/critical.hpp"
#include "connection/packet.hpp"

namespace xsens_mtw_client
{
namespace
{

using std::chrono::milliseconds;

constexpr int kMostSamples = 65536; /**< the station counts samples with 16 bits */

/**
 * @brief Makes the error of a setting.
 * @param text Its name, and what is possible.
 * @return The error.
 */
Error bad(std::string text)
{
  return {ErrorCode::BAD_SETTINGS, std::move(text)};
}

/**
 * @brief Checks a number.
 * @param value The number.
 * @return True when it is more than 0; false also for NaN and infinity.
 */
bool isPositive(double value)
{
  return value > 0.0 && std::isfinite(value);
}

/**
 * @brief Checks the list of sensors.
 * @param sensors The list.
 * @return An error, or nothing.
 */
Error checkSensors(const std::vector<SensorSettings> & sensors)
{
  std::set<std::string> names;
  std::set<std::uint64_t> numbers;
  for (const SensorSettings & sensor : sensors) {
    if (sensor.name.empty()) {
      return bad("sensors: each sensor needs a name.");
    }
    const std::uint64_t number = toNumber(sensor.id);
    if (number == 0) {
      return bad(
        "sensors: the id of " + sensor.name + " is \"" + sensor.id +
        "\". It must be the number printed on the sensor, as 00B4A1C2.");
    }
    if (!names.insert(sensor.name).second) {
      return bad("sensors: the name " + sensor.name + " is there twice.");
    }
    if (!numbers.insert(number).second) {
      return bad("sensors: the id " + sensor.id + " is there twice.");
    }
    if (sensor.radio_priority < -1 || sensor.radio_priority > 255) {
      return bad("sensors: the radio_priority of " + sensor.name + " must be -1 to 255.");
    }
  }
  return {};
}

/**
 * @brief Checks which triggers or pulses count.
 * @param name Name of the input or output in the settings.
 * @param every Its setting of this name.
 * @param skip_first Its setting of this name.
 * @return An error, or nothing.
 */
Error checkCounts(const std::string & name, int every, int skip_first)
{
  if (every < 1 || every > kMostSamples) {
    return bad(name + ".every must be 1 to 65536.");
  }
  if (skip_first < 0 || skip_first >= kMostSamples) {
    return bad(name + ".skip_first must be 0 to 65535.");
  }
  return {};
}

/**
 * @brief Checks the sync connectors.
 * @param sync The settings.
 * @return An error, or nothing.
 */
Error checkSync(const SyncSettings & sync)
{
  if (Error error = checkCounts("sync.input", sync.input.every, sync.input.skip_first); error) {
    return error;
  }
  const SyncOutputSettings & one = sync.output_1;
  const SyncOutputSettings & two = sync.output_2;
  for (const auto & [name, output] :
       {std::pair{"sync.output_1", one}, std::pair{"sync.output_2", two}}) {
    if (output.pulse.count() < 1 || output.pulse > std::chrono::seconds(1)) {
      return bad(std::string(name) + ".pulse must be more than 0, and 1 s at most.");
    }
    if (Error error = checkCounts(name, output.every, output.skip_first); error) {
      return error;
    }
  }
  const bool are_same = one.is_falling == two.is_falling && one.pulse == two.pulse &&
                        one.every == two.every && one.skip_first == two.skip_first &&
                        one.only_once == two.only_once;
  if (one.event != SyncEvent::NONE && one.event == two.event && !are_same) {
    return bad("The two sync outputs have the same event: all else must be the same.");
  }
  return {};
}

/**
 * @brief Checks what is calculated from the data.
 * @param settings The settings.
 * @return An error, or nothing.
 */
Error checkCalculations(const Settings & settings)
{
  const milliseconds duration = settings.calibration_duration;
  if (duration < milliseconds(500) || duration > milliseconds(30000)) {
    return bad("calibration_duration must be 0.5 to 30 s.");
  }
  if (settings.magnetometer && settings.filter == Filter::COMPLEMENTARY) {
    return bad("magnetometer needs the filter VQF.");
  }
  if (settings.magnetic_unit != 0.0 && !isPositive(settings.magnetic_unit)) {
    return bad("magnetic_unit must be 0 or more.");
  }
  if (!(settings.gravity >= 9.7 && settings.gravity <= 9.9)) {
    return bad("gravity must be 9.7 to 9.9 m/s^2.");
  }
  return {};
}

/**
 * @brief Checks how the data is received.
 * @param settings The settings.
 * @return An error, or nothing.
 */
Error checkData(const Settings & settings)
{
  if (settings.frame_wait < 1) {
    return bad("frame_wait must be 1 or more.");
  }
  if (settings.queue_size < 1) {
    return bad("queue_size must be 1 or more.");
  }
  return {};
}

}  // namespace

Error check(const Settings & settings)
{
  if (settings.rate < 1) {
    return bad("rate must be 1 or more.");
  }
  if (!settings.station.empty() && toNumber(settings.station) == 0) {
    return bad("station must be the number printed on the station, or empty.");
  }
  if (settings.radio_channel < 11 || settings.radio_channel > 25) {
    return bad("radio_channel must be 11 to 25.");
  }
  if (settings.connect_timeout <= milliseconds(0)) {
    return bad("connect_timeout must be more than 0.");
  }
  if (settings.lost_timeout <= milliseconds(0)) {
    return bad("lost_timeout must be more than 0.");
  }
  std::vector<std::string> names;
  for (const SensorSettings & sensor : settings.sensors) {
    names.push_back(sensor.name);
  }
  Error error = checkSensors(settings.sensors);
  if (!error) {
    error = checkCritical(settings.critical, names);
  }
  if (!error) {
    error = checkData(settings);
  }
  if (!error) {
    error = checkSync(settings.sync);
  }
  if (!error) {
    error = checkCalculations(settings);
  }
  return error;
}

}  // namespace xsens_mtw_client
