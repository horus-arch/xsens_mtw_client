/**
 * @file vqf_filter.hpp
 * @brief The filter VQF. No other file knows it.
 */

#pragma once

#include <memory>

#include "filters/orientation_filter.hpp"

class VQF;

namespace xsens_mtw_client
{

/** @brief Calculates the orientation of one sensor with VQF. */
class VqfFilter : public OrientationFilter
{
public:
  /**
   * @brief Makes the filter.
   * @param magnetic_heading The heading comes from the magnetometer.
   * @param rate Samples per second [Hz].
   */
  VqfFilter(bool magnetic_heading, double rate);
  ~VqfFilter() override;
  VqfFilter(const VqfFilter &) = delete;
  VqfFilter & operator=(const VqfFilter &) = delete;
  VqfFilter(VqfFilter &&) = delete;
  VqfFilter & operator=(VqfFilter &&) = delete;

  void update(const FilterInput & input) override;
  [[nodiscard]] Quaternion orientation() const override;
  void restart() override;
  [[nodiscard]] bool isAtRest() const override;
  [[nodiscard]] bool isDisturbed() const override;

private:
  bool magnetic_heading_;
  std::unique_ptr<VQF> vqf_; /**< the filter; its header stays out of this one */
};

}  // namespace xsens_mtw_client
