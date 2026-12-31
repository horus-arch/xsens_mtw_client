/**
 * @file station_clock.cpp
 * @brief Finds the time of each sample from the counter of the station.
 */

#include "timing/station_clock.hpp"

#include <algorithm>

#include "connection/packet.hpp"

namespace xsens_mtw_client
{

StationClock::StationClock(int rate, TimeSource source)
: period_(Clock::duration(std::chrono::seconds(1)) / rate), source_(source), clock_(source)
{
}

Clock::time_point StationClock::stamp(std::uint16_t counter, Clock::time_point arrival)
{
  if (source_ == TimeSource::ARRIVAL) {
    return arrival;
  }
  const bool is_first = !counter_ || arrival - last_arrival_ > kLongPause;
  last_arrival_ = arrival;
  if (is_first) {
    counter_ = counter;
    time_ = clock_.stamp({}, arrival);
    return time_;
  }
  const int grown = static_cast<std::int16_t>(static_cast<std::uint16_t>(counter - *counter_));
  if (grown > 0) {
    step_ = step_ == 0 ? grown : std::min(step_, grown);
    counter_ = counter;
    time_ = clock_.stamp(grown / step_ * period_, arrival);
    return time_;
  }
  return time_ + grown / std::max(step_, 1) * period_; /* another sensor, or it came late */
}

}  // namespace xsens_mtw_client
