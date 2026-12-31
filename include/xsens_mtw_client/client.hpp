/**
 * @file client.hpp
 * @brief Reads Xsens MTw sensors through their Awinda Station.
 *
 * Threads:
 *  - connect(), disconnect(), scan() and setPower() call the library of Xsens in your thread, one
 *    after the other. They can take seconds.
 *  - From connect() to disconnect() the client has one thread of its own. It calculates the samples
 *    and calls all your callbacks: return quickly from them.
 *  - Every function may be called from any thread. Only connect(), disconnect(), scan(),
 *    setPower(), startStreaming(), stopStreaming(), sendTrigger() and calibrate() are not possible
 *    inside a callback: they wait for its thread, so there they only return WRONG_THREAD.
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client
{

/** @brief The connection to one station and its sensors. */
class Client
{
public:
  using DataCallback = std::function<void(const Sample &)>;
  using FrameCallback = std::function<void(const Frame &)>;
  using TriggerCallback = std::function<void(const Trigger &)>;
  using ErrorCallback = std::function<void(const Error &)>;
  using WarningCallback = std::function<void(const std::string &)>;

  Client();

  /** @brief Disconnects. Do not destroy a client inside one of its own callbacks. */
  ~Client();

  Client(const Client &) = delete;
  Client & operator=(const Client &) = delete;
  Client(Client &&) = delete;
  Client & operator=(Client &&) = delete;

  /* -- Callbacks: set them before connect() ---------------------------------------------------- */

  /**
   * @brief Sets who gets the data of each sensor by itself, as soon as it comes. No sensor waits
   * for another one.
   * @param callback Called once for each sample of each sensor, after startStreaming().
   */
  void onData(DataCallback callback);

  /**
   * @brief Sets who gets the data of all sensors together: what they measured at one moment is one
   * frame. A frame is ready when the last sensor is in, see Settings::frame_wait.
   * @param callback Called once for each frame, after startStreaming().
   */
  void onFrame(FrameCallback callback);

  /**
   * @brief Sets who hears the sync inputs, see SyncInputSettings, and the pulses of sendTrigger().
   * @param callback Called once for each trigger, after startStreaming().
   */
  void onTrigger(TriggerCallback callback);

  /**
   * @brief Sets who hears about an error while the sensors measure: SILENT, NO_SIGNAL,
   * CALIBRATION_LOST or LINK_LOST. Only after LINK_LOST the connection has ended. The errors of a
   * call do not come here.
   * @param callback Called once for each error.
   */
  void onError(ErrorCallback callback);

  /**
   * @brief Sets who hears what the station says while the data goes on, as a sensor that it does not
   * take. What is wrong with a sensor is in report().
   * @param callback Called once for each warning.
   */
  void onWarning(WarningCallback callback);

  /* -- Connection ------------------------------------------------------------------------------ */

  /**
   * @brief Opens the station, waits for the sensors, and starts to measure.
   *
   * It waits for the sensors for Settings::connect_timeout at most, and needs some seconds more for
   * the rest. The sensors measure until disconnect(), so the filters know the orientation when the
   * data is turned on.
   * @param settings All settings.
   * @return An error that says what to do, or nothing. After an error the station is closed again.
   */
  [[nodiscard]] Error connect(const Settings & settings);

  /**
   * @brief Stops the sensors, switches the radio off, and closes the station. It is allowed at any
   * time, also twice. It ends a connect(), scan(), setPower(), sendTrigger() or calibrate() of another thread.
   * @return WRONG_THREAD inside a callback, otherwise nothing.
   */
  Error disconnect();

  /**
   * @brief Says if there is a connection.
   * @return True from connect() until disconnect() or LINK_LOST.
   */
  [[nodiscard]] bool isConnected() const;

  /* -- Data ------------------------------------------------------------------------------------ */

  /**
   * @brief Turns onData(), onFrame() and onTrigger() on.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error startStreaming();

  /**
   * @brief Turns onData(), onFrame() and onTrigger() off. The sensors go on measuring. It waits for
   * a callback that is running: after it, no more data comes.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error stopStreaming();

  /**
   * @brief Copies the last sample of one sensor. It works also without startStreaming().
   * @param sensor Its place in Settings::sensors.
   * @param sample Gets it.
   * @return False without a connection, or when it has sent nothing: then `sample` is as before.
   */
  [[nodiscard]] bool getLatest(std::size_t sensor, Sample & sample) const;

  /**
   * @brief Copies the last frame, for example in a loop with its own rate. It works also without
   * onFrame() and startStreaming(). Frame::time says if it is a new one.
   * @param frame Gets it.
   * @return False without a connection, or before the first frame: then `frame` is as before.
   */
  [[nodiscard]] bool getLatest(Frame & frame) const;

  /**
   * @brief Copies the last trigger. It works also without onTrigger() and startStreaming().
   * Trigger::time says if it is a new one.
   * @param trigger Gets it.
   * @return False without a connection, or before the first trigger: then `trigger` is as before.
   */
  [[nodiscard]] bool getLatest(Trigger & trigger) const;

  /**
   * @brief Gives one pulse on each sync output that has SyncEvent::REQUEST, for example when another
   * system has started to record. onTrigger() hears when it was, before this returns. The data goes
   * on.
   *
   * The station gives a pulse with the first sample of a recording. So this starts one, into a
   * temporary file, and ends it at once.
   * @return An error, or nothing. STATION_REFUSED also when the last pulse is not finished yet.
   */
  [[nodiscard]] Error sendTrigger();

  /* -- Calibration ----------------------------------------------------------------------------- */

  /**
   * @brief Calibrates each sensor: keep all of them still. It takes `calibration_duration`, and the
   * data goes on.
   *
   * It measures the offset of the gyroscope, and begins the orientation again: with the tilt of now
   * and heading 0. The filters of Xsens go on. Without data for 0.3 s the calibration of a sensor is
   * lost. A sensor that moved keeps its old one, the others get their new one.
   * @return An error with the names of the sensors without a new calibration, or nothing.
   */
  [[nodiscard]] Error calibrate();

  /**
   * @brief Gives the calibrations that are in use.
   * @return One for each of Settings::sensors, or nothing before connect().
   */
  [[nodiscard]] std::vector<Calibration> calibration() const;

  /* -- State ----------------------------------------------------------------------------------- */

  /**
   * @brief Asks each sensor for its battery, one per second. It does not wait: the answers are in
   * report(). Each question costs a sensor one sample. While they are asked, it does nothing.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error askBattery();

  /**
   * @brief Says how well the station and each sensor work. Call it regularly, for example each
   * second: a callback that was too slow or failed is a warning only in the next report.
   * @return The report.
   */
  [[nodiscard]] Report report();

  /**
   * @brief Says what the station and its sensors are, also after a connect() that failed.
   * @return What they said about themselves.
   */
  [[nodiscard]] StationInfo info() const;

  /* -- Without a connection -------------------------------------------------------------------- */

  /**
   * @brief Looks which sensors there are, for the numbers that Settings::sensors needs.
   * @param settings Only `station` and `radio_channel` count.
   * @param duration How long it waits for sensors.
   * @param found Gets the station and its sensors.
   * @param self_test True: each sensor also tests itself. Keep them still.
   * @return An error, or nothing. It is no error when there is no sensor, or a broken one.
   */
  [[nodiscard]] Error scan(
    const Settings & settings, std::chrono::milliseconds duration, StationInfo & found,
    bool self_test = false);

  /**
   * @brief Switches sensors off, or changes when they wake up.
   * @param settings Only `station`, `radio_channel` and `sensors` count. With an empty list of
   * sensors it is for all that join.
   * @param power What the sensors do.
   * @param duration Longest wait for them.
   * @param done Gets the numbers of the sensors that do it now.
   * @return An error with the sensors that do not do it, or nothing.
   */
  [[nodiscard]] Error setPower(
    const Settings & settings, Power power, std::chrono::milliseconds duration,
    std::vector<std::string> & done);

private:
  class Impl;
  std::unique_ptr<Impl> impl_; /**< keeps the thread and the station out of this header */
};

}  // namespace xsens_mtw_client
