/**
 * @file sensor.hpp
 * @brief One MTw: from its packets to its finished values.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "connection/packet.hpp"
#include "sensors/inertial_sensor.hpp"
#include "timing/rate_meter.hpp"
#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/**
 * @brief Calculates the values of one sensor. It needs no other sensor.
 *
 * How much the counter of the station grows from one sample to the next is not in the manual of
 * Xsens, so it is learned: it is the smallest step that was seen.
 *
 * It is not safe for two threads at once: the client has a mutex for all its sensors.
 */
class Sensor
{
public:
  /**
   * @brief Makes the calculations of one sensor.
   * @param settings The settings, checked before.
   * @param index The place of the sensor in Settings::sensors.
   */
  Sensor(const Settings & settings, std::size_t index);

  /**
   * @brief Calculates the values of one packet. Every packet of the sensor must come here.
   * @param packet The packet.
   * @return The values; nothing when it comes twice, or after a newer one.
   */
  std::optional<Sample> calculate(const Packet & packet);

  /**
   * @brief Gives its inertial chips, for the calibration.
   * @return The chips.
   */
  [[nodiscard]] InertialSensor & chips() { return chips_; }

  /**
   * @brief Gives its inertial chips, to look at the calibration.
   * @return The chips.
   */
  [[nodiscard]] const InertialSensor & chips() const { return chips_; }

  /**
   * @brief Counts its samples.
   * @param now The time.
   * @return Samples per second, see RateMeter.
   */
  [[nodiscard]] double rate(Clock::time_point now) const { return rate_.rate(now); }

private:
  /**
   * @brief Counts the samples from the last packet to this one, and learns how the counter grows.
   * @param packet The packet.
   * @return 1 when none is lost; 0 or less when it comes twice, or after a newer one.
   */
  std::int64_t samplesTo(const Packet & packet);

  /**
   * @brief Fills a short gap: the sensor says how far it has turned since its last packet.
   * @param packet The first packet after the gap.
   * @param samples The samples since the last one.
   */
  void fillGap(const Packet & packet, std::int64_t samples);

  Settings settings_;
  std::size_t index_;    /**< see Sample::sensor */
  double period_;        /**< time between two samples [s] */
  InertialSensor chips_; /**< the calibration, and the filter */
  RateMeter rate_;

  /* The last packet */
  bool has_packet_{false}; /**< false before the first one */
  std::uint16_t counter_{0};
  int counter_step_{0}; /**< from one sample to the next; 0: not known yet */
  Clock::time_point last_arrival_;
  Clock::time_point last_time_; /**< Sample::time of it */
  std::uint64_t number_{0};     /**< counts the samples, also those that are lost */
  Vector3 last_acceleration_{}; /**< what it has measured [m/s^2] */
};

}  // namespace xsens_mtw_client
