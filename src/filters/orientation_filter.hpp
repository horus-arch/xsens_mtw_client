/**
 * @file orientation_filter.hpp
 * @brief What a filter must do to calculate the orientation of a chip.
 *
 * To add one: a class with these functions in a new file, its name in the enum Filter, and one line
 * in makeOrientationFilter().
 */

#pragma once

#include <memory>

#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/** @brief What a filter gets, one sample after the other without a gap. */
struct FilterInput
{
  Vector3 angular_velocity{}; /**< without the offset, see Calibration [rad/s] */
  Vector3 acceleration{};     /**< [m/s^2] */
  Vector3 magnetic_field{};   /**< in any unit; NaN: do not use it */
};

/** @brief Calculates the orientation of one sensor. */
class OrientationFilter
{
public:
  OrientationFilter() = default;
  virtual ~OrientationFilter() = default;
  OrientationFilter(const OrientationFilter &) = delete;
  OrientationFilter & operator=(const OrientationFilter &) = delete;
  OrientationFilter(OrientationFilter &&) = delete;
  OrientationFilter & operator=(OrientationFilter &&) = delete;

  /**
   * @brief Takes the next sample.
   * @param input The sample. Only its magnetic field may be NaN.
   */
  virtual void update(const FilterInput & input) = 0;

  /**
   * @brief Gives the orientation after the last sample.
   * @return From the axes of the sensor to a fixed frame with z up.
   */
  [[nodiscard]] virtual Quaternion orientation() const = 0;

  /** @brief Forgets all, as if it was new: the next sample gives the tilt, and the heading is 0. */
  virtual void restart() = 0;

  /**
   * @brief Says if the sensor is still.
   * @return True when it is; false also when the filter does not look at that.
   */
  [[nodiscard]] virtual bool isAtRest() const { return false; }

  /**
   * @brief Says if something disturbs the magnetic field.
   * @return True when it does; false also when the filter does not look at that.
   */
  [[nodiscard]] virtual bool isDisturbed() const { return false; }
};

/**
 * @brief Makes a filter.
 * @param filter Which one.
 * @param magnetic_heading The heading comes from the magnetometer, only with VQF.
 * @param rate Samples per second [Hz].
 * @return The filter; empty when the orientation is not calculated here.
 */
std::unique_ptr<OrientationFilter> makeOrientationFilter(
  Filter filter, bool magnetic_heading, double rate);

}  // namespace xsens_mtw_client
