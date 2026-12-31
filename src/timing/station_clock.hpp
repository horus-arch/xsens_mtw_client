/**
 * @file station_clock.hpp
 * @brief Finds the time of each sample from the counter of the station.
 */

#pragma once

#include <cstdint>
#include <optional>

#include "timing/sample_clock.hpp"
#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/**
 * @brief One clock for all sensors: what was measured at the same moment has the same counter, and
 * gets the same time.
 */
class StationClock
{
public:
  /**
   * @brief Makes the clock.
   * @param rate Samples per second [Hz].
   * @param source How the time is found.
   */
  StationClock(int rate, TimeSource source);

  /**
   * @brief Finds the time of a sample.
   * @param counter Its counter. It begins again at 0 after 65535.
   * @param arrival When it arrived.
   * @return The time. It can be before the last one: a sample of another sensor can come late.
   */
  Clock::time_point stamp(std::uint16_t counter, Clock::time_point arrival);

private:
  Clock::duration period_;
  TimeSource source_;
  SampleClock clock_;
  std::optional<std::uint16_t> counter_; /**< of the newest sample */
  int step_{0};                          /**< what it grows from one to the next; 0: not known */
  Clock::time_point time_;               /**< of the newest sample */
  Clock::time_point last_arrival_;       /**< of the last sample */
};

}  // namespace xsens_mtw_client
