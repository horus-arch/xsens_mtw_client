/**
 * @file packet.hpp
 * @brief One packet of one sensor, without a type of the library of Xsens.
 */

#pragma once

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <system_error>

#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/** @brief After a longer pause the counter of 16 bits may have gone round: it says nothing then. */
inline constexpr std::chrono::seconds kLongPause{10};

/**
 * @brief Reads the number that is printed on a device.
 * @param id The text, as "00B4A1C2".
 * @return The number, or 0 when it is not one.
 */
inline std::uint64_t toNumber(const std::string & id)
{
  constexpr int kHexadecimal = 16;
  std::uint64_t number = 0;
  const char * const end = id.data() + id.size();
  const auto result = std::from_chars(id.data(), end, number, kHexadecimal);
  return result.ec == std::errc() && result.ptr == end ? number : 0;
}

/**
 * @brief Finds the axis and the angle of a turn.
 * @param turn The turn, as a quaternion.
 * @return The axis with the angle as its length, the short way round [rad].
 */
inline Vector3 turnVector(const Quaternion & turn)
{
  const double sine = std::hypot(turn[1], turn[2], turn[3]);
  const double scale = sine > 0.0 ? 2.0 * std::atan(sine / turn[0]) / sine : 0.0;
  return {scale * turn[1], scale * turn[2], scale * turn[3]};
}

/** @brief What one sensor sent at one moment. */
struct Packet
{
  std::uint64_t id{0};      /**< number of the sensor, see toNumber() */
  std::uint16_t counter{0}; /**< sample counter; the same for all sensors */
  Clock::time_point time;   /**< when it was measured, see StationClock */
  Clock::time_point arrival;
  Vector3 acceleration{kNaN, kNaN, kNaN};         /**< [m/s^2] */
  Vector3 angular_velocity{kNaN, kNaN, kNaN};     /**< with its offset [rad/s] */
  Vector3 magnetic_field{kNaN, kNaN, kNaN};       /**< in the unit of the sensor */
  Vector3 turn{};                                 /**< since its last packet, with offset [rad] */
  int turn_counts{0};                             /**< what the counter grew in it; 0: not known */
  Quaternion orientation{kNaN, kNaN, kNaN, kNaN}; /**< from the filter of Xsens */
  double pressure{kNaN};                          /**< of the air [Pa] */
  bool is_clipped{false};                         /**< a value was at the end of its range */
};

}  // namespace xsens_mtw_client
