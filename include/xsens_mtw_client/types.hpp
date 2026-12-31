/**
 * @file types.hpp
 * @brief What goes in and out of the client: settings, samples, errors, reports.
 *
 * All values are in SI units and rad. A value that is missing is NaN.
 */

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace xsens_mtw_client
{

using Clock = std::chrono::steady_clock;  /**< the clock of all samples */
using Vector3 = std::array<double, 3>;    /**< x, y, z */
using Quaternion = std::array<double, 4>; /**< w, x, y, z */

inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< a missing value */

/* -- Errors ------------------------------------------------------------------------------------ */

/** @brief What went wrong. */
enum class ErrorCode : std::uint8_t
{
  NONE,

  /* connect(), scan() and setPower() */
  BAD_SETTINGS,     /**< a setting has a value that is not possible */
  NO_STATION,       /**< there is no station, or not the wanted one */
  STATION_REFUSED,  /**< the station did not do what it was told */
  RATE_NOT_OFFERED, /**< the station does not have this rate, or not for so many sensors */
  SENSORS_MISSING,  /**< not all sensors have joined the station */
  NO_DATA,          /**< the station measures, but no sensor sends anything */

  /* while it measures, see Client::onError() */
  SILENT,    /**< a critical sensor, or all of them, send nothing any more; it can come back */
  LINK_LOST, /**< the station is gone: connect again */

  /* a call that is not possible now */
  NOT_CONNECTED,     /**< it needs a connection */
  ALREADY_CONNECTED, /**< it needs a station that is free: call disconnect() first */
  WRONG_THREAD,      /**< it waits for the thread of the callbacks, so not inside a callback */
  CANCELLED,         /**< disconnect() ended it */

  /* the calibration of a sensor; an error only when it is critical, see Settings */
  NO_SIGNAL,        /**< its data has no values */
  CALIBRATION_LOST, /**< no data came for a while, so calibrate it again */
  NOT_CALIBRATED,   /**< it was never calibrated; this is never an error */

  /* calibrate() */
  CALIBRATING,     /**< a calibration runs already */
  MOVED,           /**< a sensor was not still */
  TOO_FEW_SAMPLES, /**< a sensor sent too little */
};

/** @brief An error, or nothing. As a condition it is true when there is an error. */
struct Error
{
  ErrorCode code{ErrorCode::NONE}; /**< for a program */
  std::string message;             /**< for a person: what is wrong, and what to do */

  /** @brief True when there is an error. */
  explicit operator bool() const { return code != ErrorCode::NONE; }
};

/* -- Settings ---------------------------------------------------------------------------------- */

/** @brief One sensor that is used. */
struct SensorSettings
{
  std::string name;       /**< your own, as "pelvis" */
  std::string id;         /**< the number printed on the sensor, as "00B4A1C2" */
  int radio_priority{-1}; /**< its "wireless priority" at Xsens, 0 to 255; -1: as it is */
};

/**
 * @brief Who calculates the orientation. Those of Xsens start with the heading of the magnetometer: 0
 * is north. The others start at 0; for VQF with its magnetometer on, 0 is east. The gains of a filter
 * are at the top of its .cpp file.
 */
enum class Filter : std::uint8_t
{
  VQF,           /**< the filter VQF: it learns the offset of the gyroscope by itself */
  COMPLEMENTARY, /**< a complementary filter: simple, and it learns nothing */
  XSENS_HUMAN,   /**< the filter of Xsens with its profile "human" */
  XSENS_VRU,     /**< the filter of Xsens with its profile "VRU" */
  NONE,          /**< nobody: the orientation is NaN */
};

/** @brief How the time of a sample is found. The station has a counter, but no time. */
enum class TimeSource : std::uint8_t
{
  ESTIMATE, /**< when it was measured, as well as the counter and the arrivals tell it */
  ARRIVAL,  /**< when it arrived */
};

/** @brief Which change of the voltage on a sync input counts. */
enum class SyncEdge : std::uint8_t
{
  RISING,  /**< up */
  FALLING, /**< down */
  BOTH,    /**< up and down */
};

/** @brief When a sync output gives a pulse. */
enum class SyncEvent : std::uint8_t
{
  NONE,    /**< never: the output stays as it is */
  SAMPLE,  /**< with the samples */
  READY,   /**< once the radio of the station is on */
  REQUEST, /**< each time that Client::sendTrigger() is called */
};

/** @brief What the sync inputs hear. The station wants it to be the same for both. */
struct SyncInputSettings
{
  bool use_1{false};               /**< onTrigger() hears the first input */
  bool use_2{false};               /**< onTrigger() hears the second input */
  SyncEdge edge{SyncEdge::RISING}; /**< what counts */
  int every{1};                    /**< only every n-th counts, 1 to 65536 */
  int skip_first{0};               /**< the first n do not count, 0 to 65535 */
  bool only_once{false};           /**< one trigger, then no more */
};

/** @brief What one sync output does. Two with the same event must be the same in all else. */
struct SyncOutputSettings
{
  SyncEvent event{SyncEvent::NONE};      /**< when it gives a pulse */
  bool is_falling{false};                /**< the pulse goes down, not up */
  std::chrono::microseconds pulse{1000}; /**< length of the pulse, up to 1 s */
  int every{1};                          /**< a pulse only with every n-th sample, 1 to 65536 */
  int skip_first{0};                     /**< no pulse for the first n samples, 0 to 65535 */
  bool only_once{false};                 /**< one pulse, then no more */
};

/** @brief The sync connectors of the station. */
struct SyncSettings
{
  SyncInputSettings input;
  SyncOutputSettings output_1;
  SyncOutputSettings output_2;
};

/** @brief All settings of the client. */
struct Settings
{
  std::vector<SensorSettings> sensors; /**< the sensors that are used; one is enough */
  int rate{100};                       /**< samples per second [Hz]; the station offers some */

  std::string station;    /**< the number printed on it, when there are two; empty: the only one */
  int radio_channel{25};  /**< 11 to 25 */
  bool only_listed{true}; /**< other sensors cannot join: with more sensors the rate is lower */

  std::chrono::milliseconds connect_timeout{30000}; /**< longest wait for the sensors to join */
  std::chrono::milliseconds lost_timeout{1000}; /**< a sensor is lost after so long without data */

  /**
   * @brief What must work: "all", "none", or the names of some sensors.
   *
   * Without such a sensor connect() fails. When it is lost later, or its calibration, it is an error.
   * What is not critical is only a warning in report(). Without any sensor it is always an error.
   */
  std::vector<std::string> critical{"all"};

  TimeSource time_source{TimeSource::ESTIMATE}; /**< how the time of a sample is found */
  int frame_wait{2}; /**< only for onFrame(): it waits for a sensor until n newer ones have begun */
  int queue_size{2000}; /**< packets that wait while a callback is slow; then the oldest go */

  double magnetic_unit{0.0}; /**< what 1 of the magnetometer is [T]; 0: magnetic_field is NaN */
  double gravity{9.81};      /**< where you are, for free_acceleration [m/s^2] */

  std::chrono::milliseconds calibration_duration{3000}; /**< how long it measures, 0.5 to 30 s */
  Filter filter{Filter::VQF};                           /**< who calculates the orientation */
  bool magnetometer{false}; /**< only for VQF: heading from the magnetometer */

  SyncSettings sync; /**< the sync connectors of the station */
};

/**
 * @brief Finds a setting with a value that is not possible. connect() does this too.
 * @param settings The settings. An empty list of sensors is no error here, only for connect().
 * @return BAD_SETTINGS with the name of the setting and what is possible, or nothing.
 */
[[nodiscard]] Error check(const Settings & settings);

/* -- Data -------------------------------------------------------------------------------------- */

/** @brief What one inertial sensor measured, along the axes printed on it. A missing value is NaN. */
struct Inertial
{
  Vector3 acceleration{kNaN, kNaN, kNaN};     /**< with gravity: up when at rest [m/s^2] */
  Vector3 angular_velocity{kNaN, kNaN, kNaN}; /**< without the offset, see Calibration [rad/s] */
  Vector3 magnetic_field{kNaN, kNaN, kNaN};   /**< needs Settings::magnetic_unit [T] */
  Quaternion orientation{kNaN, kNaN, kNaN, kNaN}; /**< of the sensor in a fixed frame, z up */
  Clock::time_point start;  /**< when this orientation began. A new one begins with heading 0 */
  bool is_at_rest{false};   /**< the filter says that it is still; only VQF does */
  bool is_disturbed{false}; /**< the filter ignores the magnetometer now; only VQF says it */
};

/** @brief One sample of one sensor. */
struct Sample : Inertial
{
  std::size_t sensor{0};  /**< which one: its place in Settings::sensors */
  Clock::time_point time; /**< see TimeSource; each one is later than the last of this sensor */

  Vector3 free_acceleration{kNaN, kNaN, kNaN}; /**< in the fixed frame, no gravity [m/s^2] */
  double pressure{kNaN};                       /**< of the air [Pa]; not in each sample */
  bool is_clipped{false}; /**< a value was at the end of its range, the real one was larger */
};

/** @brief All sensors at one moment, for who wants them together: see Client::onFrame(). */
struct Frame
{
  Clock::time_point time;                     /**< of the first of them, see TimeSource */
  std::vector<std::optional<Sample>> sensors; /**< as Settings::sensors; empty: it is missing */
};

/** @brief A change of the voltage on a sync input, or the pulse of Client::sendTrigger(). */
struct Trigger
{
  Clock::time_point time; /**< that of the sample at this moment */
  int input{0};           /**< which input, 1 or 2; 0: it was sent, not heard */
  bool is_rising{false};  /**< the voltage went up */
};

/**
 * @brief The calibration of one sensor, from calibrate(). After 0.3 s without data it is lost, and
 * this is empty again.
 */
struct Calibration
{
  bool is_done{false};                        /**< false: it is not calibrated */
  Vector3 offset{};                           /**< what the still gyroscope showed [rad/s] */
  std::chrono::system_clock::time_point time; /**< when it was measured */
};

/* -- State of the station and of the sensors --------------------------------------------------- */

/** @brief How well it works. */
enum class Health : std::uint8_t
{
  GOOD,    /**< it works */
  WARNING, /**< it works, but a person should look at it */
  ERROR,   /**< there is no data, or something critical does not work */
};

/** @brief How well one sensor works. The numbers count since connect(). */
struct SensorReport
{
  std::string name;            /**< your own */
  std::string id;              /**< the number printed on it */
  bool is_connected{false};    /**< it sends data */
  double rate{kNaN};           /**< its samples per second, over the last 2 s; NaN before [Hz] */
  double age{kNaN};            /**< time since its last sample arrived [s] */
  double battery{kNaN};        /**< part of a full battery, 0 to 1; see askBattery() */
  double radio_strength{kNaN}; /**< of its signal at the station [dBm] */
  std::uint64_t received{0};   /**< its samples that arrived */
  std::uint64_t clipped{0};    /**< its samples with a value at the end of the range */
};

/** @brief How well all of it works. The numbers count since connect(). */
struct Report
{
  Health health{Health::ERROR};      /**< good, or not */
  std::string message;               /**< why, in a short sentence */
  std::string warning;               /**< the part of it that a person should look at, or nothing */
  double rate{kNaN};                 /**< the lowest one of the sensors that send [Hz] */
  std::uint64_t dropped{0};          /**< packets thrown away because a callback was too slow */
  std::uint64_t callback_errors{0};  /**< exceptions that came out of your callbacks */
  std::string callback_error;        /**< text of the last one */
  std::vector<SensorReport> sensors; /**< in the order of Settings::sensors */
};

/** @brief The result of the test that a sensor does on itself. */
enum class SelfTest : std::uint8_t
{
  NOT_DONE,  /**< nobody asked */
  NO_ANSWER, /**< it was asked, but does not say, as an MTw with firmware 4.14 */
  PASSED,    /**< all of it works */
  FAILED,    /**< see DeviceInfo::broken */
};

/** @brief What the station or a sensor says about itself. */
struct DeviceInfo
{
  std::string id;                         /**< the number printed on it */
  std::string product;                    /**< its name at Xsens */
  std::string firmware;                   /**< version of the program in it */
  std::string hardware;                   /**< version of the device */
  double acceleration_range{kNaN};        /**< the most that it can measure [m/s^2] */
  double angular_velocity_range{kNaN};    /**< the most that it can measure [rad/s] */
  SelfTest self_test{SelfTest::NOT_DONE}; /**< only scan() can ask for it */
  std::string broken;                     /**< what failed in the test, as "gyroscope x" */
};

/** @brief The station and all that has joined it. */
struct StationInfo
{
  std::string library;             /**< version of the library of Xsens */
  DeviceInfo station;              /**< the station; its id is empty when none was opened */
  std::vector<int> rates;          /**< samples per second that it offers now [Hz] */
  std::vector<DeviceInfo> sensors; /**< all sensors that have joined, also those not listed */
};

/* -- Commands ---------------------------------------------------------------------------------- */

/** @brief What setPower() does with a sensor. */
enum class Power : std::uint8_t
{
  OFF,       /**< off, until somebody presses its button */
  TRANSPORT, /**< asleep: moving it does not wake it up, only plugging it in */
  NORMAL,    /**< moving it wakes it up */
};

}  // namespace xsens_mtw_client
