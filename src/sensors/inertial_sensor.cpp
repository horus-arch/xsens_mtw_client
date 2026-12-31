/**
 * @file inertial_sensor.cpp
 * @brief One inertial chip: its calibration, and the filter for its orientation.
 */

#include "sensors/inertial_sensor.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace xsens_mtw_client
{
namespace
{

constexpr double kStill = 0.01; /**< a still gyroscope varies less than this [rad/s] */

/**
 * @brief Finds a vector between two others.
 * @param from The first.
 * @param to The second.
 * @param part 0 is the first, 1 the second.
 * @return The vector.
 */
Vector3 between(const Vector3 & from, const Vector3 & to, double part)
{
  Vector3 result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] = from[i] + (to[i] - from[i]) * part;
  }
  return result;
}

}  // namespace

InertialSensor::InertialSensor(
  std::string name, bool is_on, Filter filter, bool magnetic_heading, double rate)
: name_(std::move(name)), is_on_(is_on), magnetic_heading_(magnetic_heading), rate_(rate)
{
  if (is_on) {
    filter_ = makeOrientationFilter(filter, magnetic_heading, rate);
  }
  restart();
}

void InertialSensor::finish(std::uint64_t number, Inertial & values)
{
  if (!is_on_) {
    return;
  }
  if (last_number_) {
    const auto lost = static_cast<double>(number - *last_number_ - 1);
    if (std::chrono::duration<double>(lost / rate_) > kLongestGap) {
      interrupt();
    }
  }
  const bool is_missing = std::isnan(values.angular_velocity[0]);
  is_silent_ = is_missing && !last_number_;
  if (is_missing) {
    return;
  }
  measureOffset(values.angular_velocity);
  for (std::size_t i = 0; i < values.angular_velocity.size(); ++i) {
    values.angular_velocity[i] -= calibration_.offset[i];
  }
  if (filter_) {
    FilterInput input{values.angular_velocity, values.acceleration, {kNaN, kNaN, kNaN}};
    if (magnetic_heading_) {
      input.magnetic_field = values.magnetic_field;
    }
    filter(number, input);
    values.orientation = filter_->orientation();
    values.is_at_rest = filter_->isAtRest();
    values.is_disturbed = filter_->isDisturbed();
  }
  values.start = start_;
  last_number_ = number;
}

void InertialSensor::interrupt()
{
  if (!last_number_) {
    return; /* there was no data since the last time */
  }
  last_number_.reset();
  is_lost_ = is_lost_ || calibration_.is_done;
  calibration_ = {};
  restart();
}

Error InertialSensor::problem() const
{
  if (is_silent_) {
    return {ErrorCode::NO_SIGNAL, "The " + name_ + " gives no values."};
  }
  if (is_lost_) {
    return {
      ErrorCode::CALIBRATION_LOST,
      "The " + name_ + " is not calibrated any more: its data stopped."};
  }
  if (is_on_ && !calibration_.is_done) {
    return {ErrorCode::NOT_CALIBRATED, "The " + name_ + " is not calibrated."};
  }
  return {};
}

/* -- The calibration --------------------------------------------------------------------------- */

void InertialSensor::beginCalibration()
{
  is_calibrating_ = true;
  count_ = 0;
  mean_.fill(0.0);
  squares_.fill(0.0);
}

void InertialSensor::measureOffset(const Vector3 & angular_velocity)
{
  if (!is_calibrating_) {
    return;
  }
  ++count_;
  for (std::size_t i = 0; i < mean_.size(); ++i) { /* the method of Welford */
    const double before = angular_velocity[i] - mean_[i];
    mean_[i] += before / static_cast<double>(count_);
    squares_[i] += before * (angular_velocity[i] - mean_[i]);
  }
}

Error InertialSensor::finishCalibration(std::size_t least)
{
  if (!is_on_) {
    return {};
  }
  is_calibrating_ = false;
  const std::string text =
    calibration_.is_done ? " has kept its old calibration: " : " is not calibrated: ";
  if (count_ < std::max<std::size_t>(least, 2)) {
    return {
      ErrorCode::TOO_FEW_SAMPLES,
      "The " + name_ + text + "only " + std::to_string(count_) + " samples came."};
  }
  for (const double squares : squares_) {
    if (std::sqrt(squares / static_cast<double>(count_ - 1)) > kStill) {
      return {ErrorCode::MOVED, "The " + name_ + text + "it moved."};
    }
  }
  calibration_ = {true, mean_, std::chrono::system_clock::now()};
  is_lost_ = false;
  restart();
  return {};
}

/* -- The orientation --------------------------------------------------------------------------- */

void InertialSensor::restart()
{
  start_ = Clock::now();
  if (filter_) {
    filter_->restart();
  }
}

void InertialSensor::filter(std::uint64_t number, const FilterInput & input)
{
  /* What the radio has lost is put on a line from the last sample to this one. */
  const std::uint64_t steps = last_number_ ? number - *last_number_ : 1;
  for (std::uint64_t i = 1; i < steps; ++i) {
    const double part = static_cast<double>(i) / static_cast<double>(steps);
    FilterInput filled = input;
    filled.angular_velocity = between(last_.angular_velocity, input.angular_velocity, part);
    filled.acceleration = between(last_.acceleration, input.acceleration, part);
    filter_->update(filled);
  }
  filter_->update(input);
  last_ = input;
}

}  // namespace xsens_mtw_client
