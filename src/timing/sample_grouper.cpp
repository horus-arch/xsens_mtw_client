/**
 * @file sample_grouper.cpp
 * @brief Puts the samples of single sensors together to frames, for who wants that.
 */

#include "timing/sample_grouper.hpp"

#include <algorithm>
#include <utility>

namespace xsens_mtw_client
{

SampleGrouper::SampleGrouper(std::size_t sensors, int longest_wait, int patience)
: longest_wait_(static_cast<std::size_t>(longest_wait)), patience_(patience), missed_(sensors, 0)
{
}

void SampleGrouper::add(
  std::uint16_t counter, Clock::time_point arrival, const Sample & sample,
  std::vector<Frame> & ready)
{
  if (arrival - last_arrival_ > kLongPause) {
    flush(ready);
    closed_.reset();
  }
  last_arrival_ = arrival;
  const std::int64_t number = unwrap(counter);
  if (closed_ && number <= *closed_) {
    return; /* too late: its frame is closed */
  }
  Frame & frame = open_[number];
  frame.sensors.resize(missed_.size());
  frame.sensors[sample.sensor] = sample;
  missed_[sample.sensor] = 0; /* it is back: from now on it is waited for */

  while (!open_.empty() && (open_.size() > longest_wait_ || isReady(open_.begin()->second))) {
    close(ready);
  }
}

void SampleGrouper::flush(std::vector<Frame> & ready)
{
  while (!open_.empty()) {
    close(ready);
  }
}

std::int64_t SampleGrouper::unwrap(std::uint16_t counter) const
{
  if (!closed_ && open_.empty()) {
    return counter;
  }
  const std::int64_t near = closed_ ? *closed_ : open_.begin()->first;
  const auto forward = static_cast<std::uint16_t>(counter - static_cast<std::uint16_t>(near));
  return near + static_cast<std::int16_t>(forward); /* half of its range forward, half back */
}

bool SampleGrouper::isReady(const Frame & frame) const
{
  for (std::size_t i = 0; i < missed_.size(); ++i) {
    if (!frame.sensors[i] && missed_[i] < patience_) {
      return false;
    }
  }
  return true;
}

void SampleGrouper::close(std::vector<Frame> & ready)
{
  const auto oldest = open_.begin();
  closed_ = oldest->first;
  Frame frame = std::move(oldest->second);
  open_.erase(oldest);

  frame.time = Clock::time_point::max();
  for (std::size_t i = 0; i < missed_.size(); ++i) {
    const std::optional<Sample> & sample = frame.sensors[i];
    if (!sample) {
      ++missed_[i];
      continue;
    }
    frame.time = std::min(frame.time, sample->time);
  }
  frame.time = std::max(frame.time, last_time_ + std::chrono::nanoseconds(1));
  last_time_ = frame.time;
  ready.push_back(std::move(frame));
}

}  // namespace xsens_mtw_client
