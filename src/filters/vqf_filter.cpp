/**
 * @file vqf_filter.cpp
 * @brief The filter VQF. No other file knows it.
 */

#include "filters/vqf_filter.hpp"

#include <cmath>

#include <vqf.hpp>

namespace xsens_mtw_client
{
namespace
{

/* The gains, as the author of VQF gives them. third_party/vqf/vqf.hpp explains them and all others,
 * under VQFParams. */
constexpr double kTauAcc = 3.0;          /**< smaller: trusts the accelerometer more [s] */
constexpr double kBiasSigmaInit = 0.5;   /**< how wrong the gyroscope can be at first [deg/s] */
constexpr double kBiasClip = 2.0;        /**< the largest offset that it learns [deg/s] */
constexpr double kBiasSigmaMotion = 0.1; /**< smaller: learns faster in a movement [deg/s] */
constexpr double kBiasSigmaRest = 0.03;  /**< smaller: learns faster at rest [deg/s] */

/**
 * @brief Gives the gains to VQF.
 * @return All its settings.
 */
VQFParams makeParams()
{
  VQFParams params;
  params.tauAcc = kTauAcc;
  params.biasSigmaInit = kBiasSigmaInit;
  params.biasClip = kBiasClip;
  params.biasSigmaMotion = kBiasSigmaMotion;
  params.biasSigmaRest = kBiasSigmaRest;
  return params;
}

}  // namespace

VqfFilter::VqfFilter(bool magnetic_heading, double rate)
: magnetic_heading_(magnetic_heading), vqf_(std::make_unique<VQF>(makeParams(), 1.0 / rate))
{
}

VqfFilter::~VqfFilter() = default;

void VqfFilter::update(const FilterInput & input)
{
  const double * const gyr = input.angular_velocity.data();
  const double * const acc = input.acceleration.data();
  if (std::isnan(input.magnetic_field[0])) {
    vqf_->update(gyr, acc);
  } else {
    vqf_->update(gyr, acc, input.magnetic_field.data());
  }
}

Quaternion VqfFilter::orientation() const
{
  Quaternion result{};
  if (magnetic_heading_) {
    vqf_->getQuat9D(result.data());
  } else {
    vqf_->getQuat6D(result.data());
  }
  return result;
}

void VqfFilter::restart()
{
  vqf_->resetState();
}

bool VqfFilter::isAtRest() const
{
  return vqf_->getRestDetected();
}

bool VqfFilter::isDisturbed() const
{
  return magnetic_heading_ && vqf_->getMagDistDetected();
}

}  // namespace xsens_mtw_client
