/**
 * @file inertial_sensor.hpp
 * @brief One inertial chip: its calibration, and the filter for its orientation.
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "filters/orientation_filter.hpp"
#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/** @brief Without data for longer the calibration is lost: nobody knows how the chip has turned. */
inline constexpr std::chrono::milliseconds kLongestGap{300};

/** @brief Calculates the finished values of one inertial chip, one sample after the other. */
class InertialSensor
{
public:
  /**
   * @brief Makes the sensor.
   * @param name Of the chip, for the messages.
   * @param is_on The device sends this chip. Without it every function here does nothing.
   * @param filter Who calculates its orientation.
   * @param magnetic_heading The heading comes from its magnetometer.
   * @param rate Samples per second [Hz].
   */
  InertialSensor(std::string name, bool is_on, Filter filter, bool magnetic_heading, double rate);

  /**
   * @brief Finishes one sample: takes the offset off, and calculates the orientation.
   * @param number Of the sample. What it jumps over was lost.
   * @param values What the chip has measured. Gets the finished values.
   */
  void finish(std::uint64_t number, Inertial & values);

  /** @brief Says that no data came for longer than kLongestGap: the calibration is lost. */
  void interrupt();

  /**
   * @brief Says what is wrong with the chip.
   * @return NO_SIGNAL, CALIBRATION_LOST, NOT_CALIBRATED, or nothing.
   */
  [[nodiscard]] Error problem() const;

  /** @brief Starts a calibration. The old one stays in use. */
  void beginCalibration();

  /**
   * @brief Ends the calibration. From the next sample on the mean is the offset of the gyroscope, and
   * the orientation begins again.
   * @param least So many samples are needed.
   * @return Why there is no new calibration, or nothing. The old one then stays in use.
   */
  [[nodiscard]] Error finishCalibration(std::size_t least);

  /**
   * @brief Gives the calibration that is in use.
   * @return The last one that worked, or an empty one after it was lost.
   */
  [[nodiscard]] const Calibration & calibration() const { return calibration_; }

private:
  /** @brief Begins the orientation again: the next sample gives the tilt, and the heading is 0. */
  void restart();

  /**
   * @brief Takes one value of the gyroscope for the calibration.
   * @param angular_velocity What the gyroscope shows [rad/s].
   */
  void measureOffset(const Vector3 & angular_velocity);

  /**
   * @brief Gives one sample to the filter, and fills the gap before it.
   * @param number Its number.
   * @param input Its values.
   */
  void filter(std::uint64_t number, const FilterInput & input);

  std::string name_;
  bool is_on_; /**< the device sends it */
  bool magnetic_heading_;
  double rate_; /**< samples per second [Hz] */

  /* The data */
  std::optional<std::uint64_t> last_number_; /**< of the last sample with values, without a gap */
  bool is_silent_{false};                    /**< it sends only zeros */

  /* The calibration */
  Calibration calibration_;
  bool is_lost_{false};        /**< there was one, and it was lost */
  bool is_calibrating_{false}; /**< true between beginCalibration() and finishCalibration() */
  std::size_t count_{0};       /**< values of this calibration */
  Vector3 mean_{};             /**< their mean [rad/s] */
  Vector3 squares_{};          /**< sum of the squares of what they differ from it */

  /* The orientation */
  std::unique_ptr<OrientationFilter> filter_; /**< empty: there is no orientation */
  Clock::time_point start_;                   /**< see Inertial::start */
  FilterInput last_;
};

}  // namespace xsens_mtw_client
