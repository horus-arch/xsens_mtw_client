/**
 * @file packets.hpp
 * @brief Makes packets as the sensors send them.
 */

#pragma once

#include <chrono>
#include <cstdint>

#include "connection/packet.hpp"

namespace xsens_mtw_client::test
{

inline constexpr std::uint64_t kA = 0x00B4A1C2; /**< number of a sensor */

/**
 * @brief Makes a packet of a sensor that lies still.
 * @param id Number of the sensor.
 * @param counter Its sample counter.
 * @return The packet.
 */
inline Packet packet(std::uint64_t id, std::uint16_t counter)
{
  Packet packet;
  packet.id = id;
  packet.counter = counter;
  packet.arrival = Clock::time_point(std::chrono::hours(1));
  packet.time = packet.arrival;
  packet.acceleration = {0.0, 0.0, 9.81};
  packet.angular_velocity = {0.0, 0.0, 0.0};
  packet.magnetic_field = {0.5, 0.0, -0.8};
  packet.orientation = {1.0, 0.0, 0.0, 0.0};
  return packet;
}

}  // namespace xsens_mtw_client::test
