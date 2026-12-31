/**
 * @file sensor.cpp
 * @brief One MTw: from its packets to its finished values.
 */

#include "sensors/sensor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace xsens_mtw_client
{
namespace
{

using Seconds = std::chrono::duration<double>; /**< a time as a number */

/**
 * @brief Checks that no value is missing: one NaN would stay in the filter for ever.
 * @param vector The values.
 * @return True when all are numbers.
 */
bool isWhole(const Vector3 & vector)
{
  return std::all_of(
    vector.begin(), vector.end(), [](double value) { return std::isfinite(value); });
}

/**
 * @brief Multiplies two orientations.
 * @param a The one that turns last.
 * @param b The one that turns first.
 * @return Both together.
 */
Quaternion multiply(const Quaternion & a, const Quaternion & b)
{
  return {
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

/**
 * @brief The turn back.
 * @param q An orientation.
 * @return Its opposite.
 */
Quaternion inverse(const Quaternion & q)
{
  return {q[0], -q[1], -q[2], -q[3]};
}

/**
 * @brief Turns a vector.
 * @param q From the axes of the vector to the new ones.
 * @param v The vector.
 * @return The vector in the new axes.
 */
Vector3 rotate(const Quaternion & q, const Vector3 & v)
{
  const Quaternion turned = multiply(multiply(q, {0.0, v[0], v[1], v[2]}), inverse(q));
  return {turned[1], turned[2], turned[3]};
}

}  // namespace

Sensor::Sensor(const Settings & settings, std::size_t index)
: settings_(settings),
  index_(index),
  period_(1.0 / settings.rate),
  chips_(
    "sensor " + settings.sensors.at(index).name, true, settings.filter, settings.magnetometer,
    settings.rate)
{
}

std::optional<Sample> Sensor::calculate(const Packet & packet)
{
  const std::int64_t samples = samplesTo(packet);
  if (samples < 1) {
    return std::nullopt;
  }
  Sample sample;
  sample.sensor = index_;
  /* always later than the one before */
  sample.time = std::max(packet.time, last_time_ + std::chrono::nanoseconds(1));
  if (isWhole(packet.angular_velocity) && isWhole(packet.acceleration)) {
    fillGap(packet, samples);
    sample.angular_velocity = packet.angular_velocity;
    sample.acceleration = packet.acceleration;
  }
  if (isWhole(packet.magnetic_field)) {
    sample.magnetic_field = packet.magnetic_field;
  }
  if (settings_.filter == Filter::XSENS_HUMAN || settings_.filter == Filter::XSENS_VRU) {
    sample.orientation = packet.orientation;
  }
  number_ += static_cast<std::uint64_t>(samples);
  chips_.finish(number_, sample);

  for (double & value : sample.magnetic_field) {
    value = settings_.magnetic_unit > 0.0 ? value * settings_.magnetic_unit : kNaN;
  }
  sample.free_acceleration = rotate(sample.orientation, sample.acceleration);
  sample.free_acceleration[2] -= settings_.gravity;
  sample.pressure = packet.pressure;
  sample.is_clipped = packet.is_clipped;

  has_packet_ = true;
  counter_ = packet.counter;
  last_arrival_ = packet.arrival;
  last_time_ = sample.time;
  last_acceleration_ = sample.acceleration;
  rate_.add(packet.arrival, 1);
  return sample;
}

std::int64_t Sensor::samplesTo(const Packet & packet)
{
  if (!has_packet_) {
    return 1;
  }
  const Clock::duration passed = packet.arrival - last_arrival_;
  if (passed > kLongPause) {
    return std::llround(Seconds(passed).count() * settings_.rate);
  }
  /* the counter begins again at 0 after 65535 */
  const auto forward = static_cast<std::uint16_t>(packet.counter - counter_);
  const int grown = static_cast<std::int16_t>(forward);
  if (grown > 0) {
    counter_step_ = counter_step_ == 0 ? grown : std::min(counter_step_, grown);
    return grown / counter_step_;
  }
  return 0;
}

void Sensor::fillGap(const Packet & packet, std::int64_t samples)
{
  const bool has_turn = packet.turn_counts == samples * counter_step_;
  if (samples < 2 || !has_turn || Seconds(static_cast<double>(samples) * period_) > kLongestGap) {
    return; /* nothing is lost, or it is not known how it has turned */
  }
  for (std::int64_t i = 1; i < samples; ++i) {
    const double part = static_cast<double>(i) / static_cast<double>(samples);
    Inertial lost;
    for (std::size_t axis = 0; axis < packet.turn.size(); ++axis) {
      const double turn = packet.turn[axis] - packet.angular_velocity[axis] * period_;
      lost.angular_velocity[axis] = turn / (static_cast<double>(samples - 1) * period_);
      lost.acceleration[axis] =
        last_acceleration_[axis] + (packet.acceleration[axis] - last_acceleration_[axis]) * part;
    }
    chips_.finish(number_ + static_cast<std::uint64_t>(i), lost);
  }
}

}  // namespace xsens_mtw_client
