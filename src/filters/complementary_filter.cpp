/**
 * @file complementary_filter.cpp
 * @brief A complementary filter, that of imu_tools. No other file knows it.
 */

#include "filters/complementary_filter.hpp"

#include <imu_complementary_filter/complementary_filter.h>

#include <cmath>

namespace xsens_mtw_client
{
namespace
{

constexpr double kTauAcc = 0.5; /**< smaller: trusts the accelerometer more [s] */

/**
 * @brief Makes a filter that has seen nothing yet.
 * @param period Time between two samples [s].
 * @return The filter.
 */
std::unique_ptr<imu_tools::ComplementaryFilter> makeFilter(double period)
{
  auto filter = std::make_unique<imu_tools::ComplementaryFilter>();
  filter->setGainAcc(1.0 - std::exp(-period / kTauAcc)); /* its part of each sample */
  filter->setDoAdaptiveGain(true);
  filter->setDoBiasEstimation(false); /* it takes a slow turn for an offset */
  return filter;
}

}  // namespace

ComplementaryFilter::ComplementaryFilter(double rate)
: period_(1.0 / rate), filter_(makeFilter(period_))
{
}

ComplementaryFilter::~ComplementaryFilter() = default;

void ComplementaryFilter::update(const FilterInput & input)
{
  const auto & [ax, ay, az] = input.acceleration;
  const auto & [wx, wy, wz] = input.angular_velocity;
  if (ax == 0.0 && ay == 0.0 && az == 0.0) {
    return; /* it divides by the length, and would be NaN from here on */
  }
  filter_->update(ax, ay, az, wx, wy, wz, period_);
}

Quaternion ComplementaryFilter::orientation() const
{
  Quaternion result{};
  filter_->getOrientation(result[0], result[1], result[2], result[3]);
  return result;
}

void ComplementaryFilter::restart()
{
  filter_ = makeFilter(period_);
}

}  // namespace xsens_mtw_client
