/**
 * @file station.hpp
 * @brief The station, through the library of Xsens. No other file knows that library.
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "connection/packet.hpp"
#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/**
 * @brief One station, and the sensors that have joined it.
 *
 * Xsens calls a listener on its own thread. The listener copies what it hears into a queue, and
 * take() gives it out. All other functions are calls into the library of Xsens: some take seconds,
 * and they cannot be broken off. Use them from one thread at a time.
 */
class Station
{
public:
  /** @brief What has happened since the last take(). */
  struct News
  {
    std::deque<Packet> packets;        /**< the packets of all sensors, the oldest first */
    std::vector<Trigger> triggers;     /**< what the sync inputs heard, and the own pulses */
    std::vector<std::string> warnings; /**< what Xsens says, for a person */
    std::uint64_t dropped{0};          /**< packets that had no more room in the queue */
    bool have_sensors_changed{false};  /**< one has joined or left, see joined() */
    bool is_lost{false};               /**< the station is gone */
  };

  /** @brief What the station says about one of its sensors. */
  struct Condition
  {
    double battery{kNaN};        /**< part of a full battery; NaN: not known yet */
    double radio_strength{kNaN}; /**< of its signal [dBm] */
  };

  Station();

  /** @brief Closes the station. */
  ~Station();

  Station(const Station &) = delete;
  Station & operator=(const Station &) = delete;
  Station(Station &&) = delete;
  Station & operator=(Station &&) = delete;

  /**
   * @brief Finds the station and opens it. What it did before is stopped.
   * @param settings The settings.
   * @return An error, or nothing.
   */
  Error open(const Settings & settings);

  /**
   * @brief Sets the rate, which sensors may join, and the sync connectors.
   * @param settings The settings.
   * @return An error, or nothing.
   */
  Error configure(const Settings & settings);

  /**
   * @brief Switches the radio on. From now on sensors can join.
   * @param channel The radio channel.
   * @return An error, or nothing.
   */
  Error startRadio(int channel);

  /**
   * @brief Sets up the sensors that have joined, and starts to measure.
   * @param settings The settings.
   * @return An error, or nothing. With ErrorCode::STATION_REFUSED try it again: the station refuses
   * while a sensor is just joining.
   */
  Error measure(const Settings & settings);

  /**
   * @brief Listens to the packets of the sensors. A sensor that has come back can be a new device
   * for Xsens, then call it again; one that is listened to already does not count twice.
   * @param sensors The sensors. One that is not here does not count.
   */
  void listen(const std::vector<SensorSettings> & sensors);

  /**
   * @brief Takes what is in the queue. It may be called from any thread.
   * @param wait Longest wait for the first thing.
   * @return All of it; empty when nothing came.
   */
  News take(std::chrono::milliseconds wait);

  /**
   * @brief Lists the sensors that are here. It may be called from any thread.
   * @return Their numbers.
   */
  [[nodiscard]] std::set<std::uint64_t> joined() const;

  /**
   * @brief Lets the outputs with SyncEvent::REQUEST give a pulse. When it was comes with take(), as
   * a trigger of the input 0. Then, or when nothing comes, call endPulse().
   * @return An error, or nothing.
   */
  Error startPulse();

  /** @brief Ends what startPulse() has started. */
  void endPulse();

  /**
   * @brief Asks a sensor for its battery. The answer comes some time later, in condition().
   * @param id The number of the sensor.
   */
  void askBattery(std::uint64_t id);

  /**
   * @brief Gives what is known about a sensor.
   * @param id The number of the sensor.
   * @return The last values.
   */
  [[nodiscard]] Condition condition(std::uint64_t id) const;

  /**
   * @brief Asks the station and its sensors what they are.
   * @return The answers.
   */
  [[nodiscard]] StationInfo info() const;

  /**
   * @brief Lets a sensor test itself. It takes some tenths of a second.
   * @param sensor Has its number; gets the result.
   */
  void test(DeviceInfo & sensor);

  /**
   * @brief Tells a sensor what to do with its power.
   * @param id The number of the sensor.
   * @param power What to do.
   * @return False when it does not do it, or is not here.
   */
  bool setPower(std::uint64_t id, Power power);

  /** @brief Stops the sensors, switches the radio off, puts back what was changed, and closes. */
  void close();

private:
  struct Xsens;
  std::unique_ptr<Xsens> xsens_; /**< keeps the library of Xsens out of this header */
};

}  // namespace xsens_mtw_client
