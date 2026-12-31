/**
 * @file complementary_filter.hpp
 * @brief A complementary filter, that of imu_tools. No other file knows it.
 */

#pragma once

#include <memory>

#include "filters/orientation_filter.hpp"

namespace imu_tools
{
class ComplementaryFilter;
}

namespace xsens_mtw_client
{

/**
 * @brief Adds the gyroscope up, and pulls the tilt slowly to the accelerometer, equally fast at each
 * rate.
 *
 * While the sensor is shaken it trusts the accelerometer less, or not at all. It does not learn the
 * offset of the gyroscope: only a calibration measures it.
 */
class ComplementaryFilter : public OrientationFilter
{
public:
  /**
   * @brief Makes the filter.
   * @param rate Samples per second [Hz].
   */
  explicit ComplementaryFilter(double rate);
  ~ComplementaryFilter() override;
  ComplementaryFilter(const ComplementaryFilter &) = delete;
  ComplementaryFilter & operator=(const ComplementaryFilter &) = delete;
  ComplementaryFilter(ComplementaryFilter &&) = delete;
  ComplementaryFilter & operator=(ComplementaryFilter &&) = delete;

  void update(const FilterInput & input) override;
  [[nodiscard]] Quaternion orientation() const override;
  void restart() override;

private:
  double period_; /**< between two samples [s] */
  std::unique_ptr<imu_tools::ComplementaryFilter> filter_;
};

}  // namespace xsens_mtw_client
