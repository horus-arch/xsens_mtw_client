/**
 * @file client.cpp
 * @brief The calls, the thread, the callbacks and the report.
 */

#include "xsens_mtw_client/client.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <mutex>
#include <optional>
#include <set>
#include <thread>
#include <utility>

#include "client/critical.hpp"
#include "connection/packet.hpp"
#include "connection/station.hpp"
#include "sensors/sensor.hpp"
#include "timing/sample_grouper.hpp"

namespace xsens_mtw_client
{
namespace
{

using std::chrono::milliseconds;
using Seconds = std::chrono::duration<double>; /**< a time as a number */

constexpr milliseconds kLongestWait{100}; /**< longest wait for the queue */
constexpr milliseconds kStart{5000}; /**< longest time in which the station may refuse to start */
constexpr milliseconds kNextStart{250};    /**< wait between two tries to start */
constexpr milliseconds kFirstData{5000};   /**< longest time from the start to the first sample */
constexpr milliseconds kLookEvery{1000};   /**< battery and radio are read so often */
constexpr milliseconds kNextBattery{1000}; /**< wait between two questions for the battery */
constexpr milliseconds kPulse{2500};       /**< longest time until a pulse is out */
constexpr double kEnough = 0.5;            /**< part of the samples that a calibration needs */

/** @brief What can be wrong with a sensor, and how a sentence about it begins. */
constexpr std::pair<ErrorCode, const char *> kProblems[]{
  {ErrorCode::SILENT, "No data from: "},
  {ErrorCode::NO_SIGNAL, "No values from: "},
  {ErrorCode::CALIBRATION_LOST, "Not calibrated any more, because the data stopped: "},
  {ErrorCode::NOT_CALIBRATED, "Not calibrated: "},
};

/**
 * @brief Writes a list for a person.
 * @param list The list until now, or nothing.
 * @param next What comes next in it.
 */
void append(std::string & list, const std::string & next)
{
  list += (list.empty() ? "" : ", ") + next;
}

/** @brief The error of a call without a connection. */
Error notConnected()
{
  return {ErrorCode::NOT_CONNECTED, "There is no connection to a station."};
}

/** @brief The error of a call inside a callback. */
Error wrongThread()
{
  return {ErrorCode::WRONG_THREAD, "This is not possible inside a callback."};
}

/** @brief The error of a call that disconnect() has ended. */
Error cancelled()
{
  return {ErrorCode::CANCELLED, "disconnect() was called."};
}

/** @brief The error when the station is gone. */
Error linkLost()
{
  return {ErrorCode::LINK_LOST, "The station is gone. Look at its USB cable, then connect again."};
}

/**
 * @brief Copies one of the last values.
 * @param latest The value, or nothing.
 * @param data Gets it.
 * @return False when there is nothing.
 */
template <typename Data>
bool copy(const std::optional<Data> & latest, Data & data)
{
  if (latest) {
    data = *latest;
  }
  return latest.has_value();
}

}  // namespace

/** @brief All of the client. */
class Client::Impl
{
public:
  /** @brief Who hears what. */
  struct Callbacks
  {
    DataCallback on_data;       /**< see Client::onData() */
    FrameCallback on_frame;     /**< see Client::onFrame() */
    TriggerCallback on_trigger; /**< see Client::onTrigger() */
    ErrorCallback on_error;     /**< see Client::onError() */
    WarningCallback on_warning; /**< see Client::onWarning() */
  };

  Impl() = default;
  ~Impl() { disconnect(); }
  Impl(const Impl &) = delete;
  Impl & operator=(const Impl &) = delete;
  Impl(Impl &&) = delete;
  Impl & operator=(Impl &&) = delete;

  /**
   * @brief Changes one of the callbacks.
   * @param member Which one.
   * @param callback The new one.
   */
  template <typename Callback>
  void setCallback(Callback Callbacks::*member, Callback callback)
  {
    const std::lock_guard lock(mutex_);
    callbacks_.*member = std::move(callback);
  }

  /* For the next functions see Client. */

  Error connect(const Settings & settings);
  Error disconnect();
  bool isConnected() const;
  Error setStreaming(bool is_on);
  bool getLatest(std::size_t sensor, Sample & sample) const;
  bool getLatest(Frame & frame) const;
  bool getLatest(Trigger & trigger) const;
  Error sendTrigger();
  Error calibrate();
  std::vector<Calibration> calibration() const;
  Error askBattery();
  Report report();
  StationInfo info() const;
  Error scan(const Settings & settings, milliseconds duration, StationInfo & found, bool self_test);
  Error setPower(
    const Settings & settings, Power power, milliseconds duration, std::vector<std::string> & done);

private:
  /** @brief How far a sendTrigger() is. */
  enum class Pulse : std::uint8_t
  {
    NONE,    /**< there is none, or it is done */
    WANTED,  /**< the thread must start it */
    STARTED, /**< the station gives it with its next sample */
  };

  /** @brief What the thread tells the callbacks, next to the triggers. */
  struct Output
  {
    std::vector<Sample> samples;       /**< for onData() */
    std::vector<Frame> frames;         /**< for onFrame() */
    std::vector<std::string> warnings; /**< for onWarning() */
    Error error;                       /**< for onError() */
  };

  /* -- Parts of connect(), scan() and setPower(), in the thread of the caller -- */

  /**
   * @brief Checks if the station can be opened now, and closes what is left after LINK_LOST.
   * @param settings The settings.
   * @return BAD_SETTINGS or ALREADY_CONNECTED, or nothing.
   */
  Error prepare(const Settings & settings);

  /**
   * @brief Forgets everything of the last connection.
   * @param settings The new settings.
   */
  void begin(const Settings & settings);

  /** @brief Ends the thread and closes the station, if there is something to end. */
  void end();

  /** @brief Ends the thread. */
  void endThread();

  /**
   * @brief Opens the station and switches its radio on.
   * @param settings The settings.
   * @param is_connect False: without what only connect() needs.
   * @return An error, or nothing.
   */
  Error openStation(const Settings & settings, bool is_connect);

  /**
   * @brief Waits while sensors join.
   * @param longest Longest wait.
   * @param all When all of these are here it does not wait any more; empty: it waits to the end.
   * @return CANCELLED or LINK_LOST, or nothing. It is no error when some are missing.
   */
  Error waitForSensors(milliseconds longest, const std::vector<SensorSettings> & all);

  /**
   * @brief Checks that the sensors of connect() are here.
   * @return SENSORS_MISSING, or nothing.
   */
  Error checkSensors();

  /**
   * @brief Starts to measure, and waits for the first sample.
   * @return An error, or nothing.
   */
  Error startToMeasure();

  /**
   * @brief Lists the sensors that are not here.
   * @param sensors The sensors.
   * @return Their names and numbers, or nothing.
   */
  std::string missingOf(const std::vector<SensorSettings> & sensors) const;

  /** @brief Asks the station and the sensors what they are. */
  void updateInfo();

  /* -- The thread -- */

  /** @brief The thread: from the queue to the callbacks. */
  void run();

  /**
   * @brief Calculates everything that is new.
   * @param news What the queue had.
   * @param now The time.
   * @return What the callbacks must hear.
   */
  Output process(const Station::News & news, Clock::time_point now);

  /**
   * @brief Calculates one packet, and counts it.
   * @param packet The packet.
   * @return Its sample; nothing when it is of another sensor, or an old one.
   */
  std::optional<Sample> calculate(const Packet & packet);

  /**
   * @brief Checks if a sensor has sent something, within the silence limit.
   * @param now The time.
   * @return False when all are silent.
   */
  bool isAnyHere(Clock::time_point now) const;

  /**
   * @brief Finds the sensors with a problem.
   * @param code Which problem, see kProblems.
   * @param only_critical Leaves out those that are not critical.
   * @return Their names, or nothing.
   */
  std::string sensorsWith(ErrorCode code, bool only_critical) const;

  /**
   * @brief Finds out if something critical does not work.
   * @return SILENT, NO_SIGNAL, CALIBRATION_LOST, or nothing.
   */
  Error findTrouble() const;

  /**
   * @brief Looks which sensors are here, and if there is a new error.
   * @param is_lost The station is gone.
   * @param now The time.
   * @return The error, once; nothing while connect() runs, which returns it.
   */
  Error updateTrouble(bool is_lost, Clock::time_point now);

  /**
   * @brief Does what sendTrigger() waits for.
   * @param news What the queue had.
   * @param now The time.
   */
  void givePulse(const Station::News & news, Clock::time_point now);

  /**
   * @brief Asks the next sensor for its battery, and reads what is known about all of them.
   * @param now The time.
   */
  void askSensors(Clock::time_point now);

  /**
   * @brief Calls a callback. When it throws, that is only counted.
   * @param callback The callback; can be empty.
   * @param argument What it gets.
   */
  template <typename Argument>
  void call(const std::function<void(const Argument &)> & callback, const Argument & argument);

  /** @brief True in the thread of the callbacks. */
  bool isOwnThread() const { return std::this_thread::get_id() == thread_id_.load(); }

  /* The calls of Xsens. The thread makes them while it runs, and the caller of connect(),
   * disconnect(), scan() and setPower() when it does not: never both. */
  std::mutex command_mutex_; /**< one of these four at a time */
  Station station_;          /**< the station */

  std::thread thread_;                     /**< the thread */
  std::atomic<std::thread::id> thread_id_; /**< its number while it runs */
  std::atomic<bool> is_ending_{false};     /**< it must end */

  /* Only for the thread, from its start on */
  Callbacks active_;                         /**< the callbacks as they were at connect() */
  std::optional<SampleGrouper> grouper_;     /**< samples to frames; empty before connect() */
  std::vector<std::uint64_t> ids_;           /**< the numbers of the sensors */
  std::vector<Clock::time_point> last_seen_; /**< arrival of the last packet of each sensor */
  Clock::time_point next_battery_;           /**< when the next sensor is asked */
  Clock::time_point next_look_;              /**< when battery and radio are read */
  Clock::time_point pulse_end_;              /**< the pulse must be out by then */

  std::mutex streaming_mutex_; /**< held while samples are made and go out: see stopStreaming() */
  bool is_streaming_{false};   /**< they are on */

  /* For all threads. No callback runs and nobody calls Xsens while this mutex is held. */
  mutable std::mutex mutex_;          /**< protects everything below */
  std::condition_variable changed_;   /**< the first sample, a pulse, the end, or disconnect() */
  Callbacks callbacks_;               /**< who hears what, from the next connect() on */
  Settings settings_;                 /**< the settings; they change only without the thread */
  int cancels_{0};                    /**< calls of disconnect() that wait */
  bool is_connected_{false};          /**< see isConnected() */
  std::size_t batteries_left_{0};     /**< so many sensors are still asked for their battery */
  std::vector<Sensor> sensors_;       /**< the calculations, in the order of the settings */
  bool is_calibrating_{false};        /**< calibrate() runs */
  Pulse pulse_{Pulse::NONE};          /**< of sendTrigger() */
  Error pulse_error_;                 /**< why the last one did not work */
  Error trouble_;                     /**< the last error: see findTrouble(), or LINK_LOST */
  std::vector<std::string> warnings_; /**< for the next round of the thread */
  std::vector<std::optional<Sample>> latest_; /**< the last sample of each sensor */
  std::optional<Frame> latest_frame_;         /**< the last frame */
  std::optional<Trigger> latest_trigger_;     /**< the last trigger */
  Report report_;                             /**< the numbers since connect() */
  Report last_report_;                        /**< the same at the last report() */
  StationInfo info_;                          /**< see info() */
};

/* -- Connection -------------------------------------------------------------------------------- */

Error Client::Impl::connect(const Settings & settings)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  if (settings.sensors.empty()) {
    return {ErrorCode::BAD_SETTINGS, "sensors: there must be one or more."};
  }
  const std::lock_guard command(command_mutex_);
  if (Error error = prepare(settings); error) {
    return error;
  }
  begin(settings);

  Error error = openStation(settings, true);
  if (!error) {
    error = waitForSensors(settings.connect_timeout, settings.sensors);
  }
  if (!error) {
    error = checkSensors();
  }
  if (!error) {
    error = startToMeasure();
  }
  if (error) {
    endThread();
    if (error.code != ErrorCode::LINK_LOST) {
      updateInfo();
    }
    {
      const std::lock_guard lock(mutex_);
      for (const std::string & warning : warnings_) { /* nobody else would hear them */
        error.message += " " + warning;
      }
    }
    end();
  }
  return error;
}

Error Client::Impl::disconnect()
{
  if (isOwnThread()) {
    return wrongThread();
  }
  {
    const std::lock_guard lock(mutex_);
    ++cancels_;
  }
  changed_.notify_all();
  const std::lock_guard command(command_mutex_); /* waits for the call that it has ended */
  end();
  const std::lock_guard lock(mutex_);
  --cancels_;
  return {};
}

bool Client::Impl::isConnected() const
{
  const std::lock_guard lock(mutex_);
  return is_connected_;
}

Error Client::Impl::prepare(const Settings & settings)
{
  if (Error error = check(settings); error) {
    return error;
  }
  if (isConnected()) {
    return {ErrorCode::ALREADY_CONNECTED, "There is a connection already: disconnect first."};
  }
  end();
  return {};
}

void Client::Impl::begin(const Settings & settings)
{
  ids_.clear();
  for (const SensorSettings & sensor : settings.sensors) {
    ids_.push_back(toNumber(sensor.id));
  }

  const std::lock_guard lock(mutex_);
  batteries_left_ = 0;
  active_ = callbacks_;
  const double patience = Seconds(settings.lost_timeout).count() * settings.rate;
  grouper_.emplace(ids_.size(), settings.frame_wait, std::max(1, static_cast<int>(patience)));
  settings_ = settings;
  sensors_.clear();
  report_ = {};
  for (const SensorSettings & sensor : settings.sensors) {
    sensors_.emplace_back(settings, sensors_.size());
    SensorReport & report = report_.sensors.emplace_back();
    report.name = sensor.name;
    report.id = sensor.id;
  }
  trouble_ = {};
  pulse_ = Pulse::NONE;
  latest_.assign(ids_.size(), std::nullopt);
  latest_frame_.reset();
  latest_trigger_.reset();
  warnings_.clear();
  info_ = {};
}

void Client::Impl::end()
{
  {
    const std::lock_guard lock(mutex_);
    is_connected_ = false;
    trouble_ = {};
  }
  changed_.notify_all();
  endThread();
  station_.close();
  const std::lock_guard lock(streaming_mutex_);
  is_streaming_ = false;
}

void Client::Impl::endThread()
{
  if (thread_.joinable()) {
    is_ending_ = true;
    thread_.join();
    is_ending_ = false;
  }
}

Error Client::Impl::openStation(const Settings & settings, bool is_connect)
{
  Error error = station_.open(settings);
  if (!error && is_connect) {
    error = station_.configure(settings);
  }
  if (!error) {
    error = station_.startRadio(settings.radio_channel);
  }
  return error;
}

Error Client::Impl::waitForSensors(milliseconds longest, const std::vector<SensorSettings> & all)
{
  const Clock::time_point until = Clock::now() + longest;
  while ((all.empty() || !missingOf(all).empty()) && Clock::now() < until) {
    const Station::News news = station_.take(kLongestWait);
    const std::lock_guard lock(mutex_);
    warnings_.insert(warnings_.end(), news.warnings.begin(), news.warnings.end());
    if (cancels_ > 0) {
      return cancelled();
    }
    if (news.is_lost) {
      return linkLost();
    }
  }
  return {};
}

Error Client::Impl::checkSensors()
{
  const std::string missing = missingOf(settings_.sensors);
  if (missing.empty()) {
    return {};
  }
  const std::set<std::uint64_t> joined = station_.joined();
  bool is_any_here = false;
  bool is_enough = true;
  for (std::size_t i = 0; i < ids_.size(); ++i) {
    const bool is_here = joined.count(ids_[i]) > 0;
    is_any_here = is_any_here || is_here;
    is_enough =
      is_enough && (is_here || !isCritical(settings_.critical, settings_.sensors[i].name));
  }
  if (is_any_here && is_enough) {
    const std::lock_guard lock(mutex_);
    warnings_.push_back("It goes on without: " + missing + ".");
    return {};
  }
  std::string others;
  for (const DeviceInfo & sensor : station_.info().sensors) {
    if (std::find(ids_.begin(), ids_.end(), toNumber(sensor.id)) == ids_.end()) {
      append(others, sensor.id);
    }
  }
  if (!others.empty()) {
    others = " These have joined, but are not in the settings: " + others + ".";
  }
  return {
    ErrorCode::SENSORS_MISSING, "Not here: " + missing +
                                  ". Are they charged and near the station? Move them, that wakes "
                                  "them up." +
                                  others};
}

Error Client::Impl::startToMeasure()
{
  const Clock::time_point until = Clock::now() + kStart;
  Error error = station_.measure(settings_);
  while (error.code == ErrorCode::STATION_REFUSED && Clock::now() < until) {
    std::unique_lock lock(mutex_);
    if (changed_.wait_for(lock, kNextStart, [this] { return cancels_ > 0; })) {
      return cancelled();
    }
    lock.unlock();
    error = station_.measure(settings_);
  }
  if (error) {
    return error;
  }
  updateInfo();
  const Clock::time_point now = Clock::now();
  next_battery_ = now;
  next_look_ = now + kLookEvery;
  const std::set<std::uint64_t> joined = station_.joined();
  last_seen_.clear();
  std::unique_lock lock(mutex_);
  for (std::size_t i = 0; i < ids_.size(); ++i) { /* who has joined must send something soon */
    report_.sensors[i].is_connected = joined.count(ids_[i]) > 0;
    last_seen_.push_back(report_.sensors[i].is_connected ? now : now - settings_.lost_timeout);
  }
  thread_ = std::thread([this] { run(); });

  const auto has_sent = [](const std::optional<Sample> & latest) { return latest.has_value(); };
  changed_.wait_for(
    lock, kFirstData,
    [&] { /* until all that have joined send something */
          const auto expected = static_cast<std::ptrdiff_t>(
            std::count_if(ids_.begin(), ids_.end(), [&](auto id) { return joined.count(id) > 0; }));
          return cancels_ > 0 || trouble_.code == ErrorCode::LINK_LOST ||
                 std::count_if(latest_.begin(), latest_.end(), has_sent) >= expected;
    });
  if (cancels_ > 0) {
    return cancelled();
  }
  if (trouble_.code == ErrorCode::LINK_LOST) {
    return trouble_;
  }
  if (std::none_of(latest_.begin(), latest_.end(), has_sent)) {
    return {ErrorCode::NO_DATA, "The station measures, but no sensor sends anything."};
  }
  is_connected_ = true;
  last_report_ = report_;
  return {};
}

std::string Client::Impl::missingOf(const std::vector<SensorSettings> & sensors) const
{
  const std::set<std::uint64_t> joined = station_.joined();
  std::string missing;
  for (const SensorSettings & sensor : sensors) {
    if (joined.count(toNumber(sensor.id)) == 0) {
      append(missing, sensor.name + " (" + sensor.id + ")");
    }
  }
  return missing;
}

void Client::Impl::updateInfo()
{
  StationInfo info = station_.info();
  const std::lock_guard lock(mutex_);
  info_ = std::move(info);
}

/* -- The thread -------------------------------------------------------------------------------- */

void Client::Impl::run()
{
  thread_id_ = std::this_thread::get_id();
  bool is_lost = false;
  while (!is_ending_ && !is_lost) {
    const Station::News news = station_.take(kLongestWait);
    const Clock::time_point now = Clock::now();
    is_lost = news.is_lost;
    Output output;
    {
      const std::lock_guard lock(streaming_mutex_); /* also for process(): see stopStreaming() */
      output = process(news, now);
      for (const std::string & warning : output.warnings) {
        call(active_.on_warning, warning);
      }
      for (std::size_t i = 0; is_streaming_ && i < output.samples.size(); ++i) {
        call(active_.on_data, output.samples[i]);
      }
      for (std::size_t i = 0; is_streaming_ && i < output.frames.size(); ++i) {
        call(active_.on_frame, output.frames[i]);
      }
      for (std::size_t i = 0; is_streaming_ && i < news.triggers.size(); ++i) {
        call(active_.on_trigger, news.triggers[i]);
      }
    }
    if (!is_lost) {
      if (news.have_sensors_changed) {
        station_.listen(settings_.sensors); /* one that is back can be a new device for Xsens */
        updateInfo();
      }
      givePulse(news, now);
      askSensors(now);
    }
    if (output.error) {
      call(active_.on_error, output.error);
    }
  }
  thread_id_ = std::thread::id();
}

Client::Impl::Output Client::Impl::process(const Station::News & news, Clock::time_point now)
{
  Output output;
  const std::lock_guard lock(mutex_);
  for (const Packet & packet : news.packets) {
    if (const std::optional<Sample> sample = calculate(packet); sample) {
      output.samples.push_back(*sample);
      grouper_->add(packet.counter, packet.arrival, *sample, output.frames);
    }
  }
  if (!isAnyHere(now)) {
    grouper_->flush(output.frames); /* nothing more comes for the ones that wait */
  }
  if (!output.frames.empty()) {
    latest_frame_ = output.frames.back();
  }
  if (!news.triggers.empty()) {
    latest_trigger_ = news.triggers.back();
  }
  report_.dropped += news.dropped;
  output.warnings = std::exchange(warnings_, {});
  output.warnings.insert(output.warnings.end(), news.warnings.begin(), news.warnings.end());
  output.error = updateTrouble(news.is_lost, now);
  changed_.notify_all();
  return output;
}

std::optional<Sample> Client::Impl::calculate(const Packet & packet)
{
  const auto found = std::find(ids_.begin(), ids_.end(), packet.id);
  if (found == ids_.end()) {
    return std::nullopt;
  }
  const auto i = static_cast<std::size_t>(found - ids_.begin());
  SensorReport & report = report_.sensors[i];
  const std::optional<Sample> sample = sensors_[i].calculate(packet);
  if (!sample) {
    return sample;
  }
  last_seen_[i] = packet.arrival;
  latest_[i] = sample;
  ++report.received;
  report.clipped += sample->is_clipped ? 1U : 0U;
  return sample;
}

bool Client::Impl::isAnyHere(Clock::time_point now) const
{
  return std::any_of(last_seen_.begin(), last_seen_.end(), [this, now](Clock::time_point seen) {
    return now - seen < settings_.lost_timeout;
  });
}

std::string Client::Impl::sensorsWith(ErrorCode code, bool only_critical) const
{
  std::string names;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const std::string & name = settings_.sensors[i].name;
    const ErrorCode problem =
      report_.sensors[i].is_connected ? sensors_[i].chips().problem().code : ErrorCode::SILENT;
    if (problem == code && (!only_critical || isCritical(settings_.critical, name))) {
      append(names, name);
    }
  }
  return names;
}

Error Client::Impl::findTrouble() const
{
  const bool is_any_here = std::any_of(
    report_.sensors.begin(), report_.sensors.end(),
    [](const SensorReport & sensor) { return sensor.is_connected; });
  if (!is_any_here) {
    return {ErrorCode::SILENT, "No sensor sends anything any more."};
  }
  for (const auto & [code, sentence] : kProblems) {
    const std::string names = sensorsWith(code, true);
    if (code != ErrorCode::NOT_CALIBRATED && !names.empty()) {
      return {code, sentence + names + "."};
    }
  }
  return {};
}

Error Client::Impl::updateTrouble(bool is_lost, Clock::time_point now)
{
  for (std::size_t i = 0; i < last_seen_.size(); ++i) {
    report_.sensors[i].is_connected = now - last_seen_[i] < settings_.lost_timeout;
    if (now - last_seen_[i] > kLongestGap + Seconds(1.0 / settings_.rate)) {
      sensors_[i].chips().interrupt();
    }
  }
  const ErrorCode before = trouble_.code;
  trouble_ = is_lost ? linkLost() : findTrouble();
  const bool is_new = is_connected_ && trouble_.code != before;
  is_connected_ = is_connected_ && !is_lost;
  return is_new ? trouble_ : Error{};
}

void Client::Impl::askSensors(Clock::time_point now)
{
  std::size_t left = 0;
  if (now >= next_battery_) {
    const std::lock_guard lock(mutex_);
    left = batteries_left_;
    batteries_left_ -= left > 0 ? 1U : 0U;
  }
  if (left > 0) { /* one after the other: when all are asked together, not all answer */
    station_.askBattery(ids_[ids_.size() - left]);
    next_battery_ = now + kNextBattery;
  }
  if (now < next_look_) {
    return;
  }
  next_look_ = now + kLookEvery;
  for (std::size_t i = 0; i < ids_.size(); ++i) {
    const Station::Condition condition = station_.condition(ids_[i]);
    const std::lock_guard lock(mutex_);
    report_.sensors[i].battery = condition.battery;
    report_.sensors[i].radio_strength = condition.radio_strength;
  }
}

template <typename Argument>
void Client::Impl::call(
  const std::function<void(const Argument &)> & callback, const Argument & argument)
{
  if (!callback) {
    return;
  }
  std::string reason;
  try {
    callback(argument);
    return;
  } catch (const std::exception & error) {
    reason = error.what();
  } catch (...) {
    reason = "not a std::exception";
  }
  const std::lock_guard lock(mutex_);
  ++report_.callback_errors;
  report_.callback_error = reason;
}

/* -- Data and calibration ---------------------------------------------------------------------- */

Error Client::Impl::setStreaming(bool is_on)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard lock(streaming_mutex_);
  if (!isConnected()) {
    return notConnected();
  }
  is_streaming_ = is_on;
  return {};
}

bool Client::Impl::getLatest(std::size_t sensor, Sample & sample) const
{
  const std::lock_guard lock(mutex_);
  return is_connected_ && sensor < latest_.size() && copy(latest_[sensor], sample);
}

bool Client::Impl::getLatest(Frame & frame) const
{
  const std::lock_guard lock(mutex_);
  return is_connected_ && copy(latest_frame_, frame);
}

bool Client::Impl::getLatest(Trigger & trigger) const
{
  const std::lock_guard lock(mutex_);
  return is_connected_ && copy(latest_trigger_, trigger);
}

void Client::Impl::givePulse(const Station::News & news, Clock::time_point now)
{
  Pulse pulse = Pulse::NONE;
  {
    const std::lock_guard lock(mutex_);
    pulse = pulse_;
  }
  Error error;
  if (pulse == Pulse::WANTED) {
    error = station_.startPulse();
    pulse_end_ = now + kPulse;
    pulse = error ? Pulse::NONE : Pulse::STARTED;
  } else if (pulse == Pulse::STARTED) {
    const bool is_out = std::any_of(
      news.triggers.begin(), news.triggers.end(),
      [](const Trigger & trigger) { return trigger.input == 0; });
    if (!is_out && now < pulse_end_) {
      return;
    }
    station_.endPulse();
    if (!is_out) {
      error = {ErrorCode::STATION_REFUSED, "The station did not say that it gave the trigger."};
    }
    pulse = Pulse::NONE;
  } else {
    return;
  }
  const std::lock_guard lock(mutex_);
  pulse_ = pulse;
  pulse_error_ = error;
  changed_.notify_all();
}

Error Client::Impl::sendTrigger()
{
  if (isOwnThread()) {
    return wrongThread();
  }
  std::unique_lock lock(mutex_);
  if (!is_connected_) {
    return notConnected();
  }
  const SyncSettings & sync = settings_.sync;
  if (sync.output_1.event != SyncEvent::REQUEST && sync.output_2.event != SyncEvent::REQUEST) {
    return {ErrorCode::BAD_SETTINGS, "No sync output has the event `request`."};
  }
  if (pulse_ != Pulse::NONE) {
    return {ErrorCode::STATION_REFUSED, "The last trigger is not finished yet."};
  }
  pulse_ = Pulse::WANTED;
  changed_.wait(lock, [this] { return pulse_ == Pulse::NONE || cancels_ > 0 || !is_connected_; });
  if (pulse_ != Pulse::NONE) {
    return trouble_.code == ErrorCode::LINK_LOST ? trouble_ : cancelled();
  }
  return pulse_error_;
}

Error Client::Impl::calibrate()
{
  if (isOwnThread()) {
    return wrongThread();
  }
  std::unique_lock lock(mutex_);
  if (!is_connected_) {
    return notConnected();
  }
  if (is_calibrating_) {
    return {ErrorCode::CALIBRATING, "A calibration runs already."};
  }
  is_calibrating_ = true;
  for (Sensor & sensor : sensors_) {
    sensor.chips().beginCalibration();
  }
  changed_.wait_for(
    lock, settings_.calibration_duration, [this] { return cancels_ > 0 || !is_connected_; });
  is_calibrating_ = false;
  if (cancels_ > 0 || !is_connected_) {
    return trouble_.code == ErrorCode::LINK_LOST ? trouble_ : cancelled();
  }

  Error error;
  std::string silent;
  std::size_t good = 0;
  const double least = kEnough * Seconds(settings_.calibration_duration).count() * settings_.rate;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const std::string & name = settings_.sensors[i].name;
    const Error problem = sensors_[i].chips().finishCalibration(static_cast<std::size_t>(least));
    if (!problem) {
      ++good;
    } else if (!report_.sensors[i].is_connected && !isCritical(settings_.critical, name)) {
      append(silent, name);
    } else {
      error.code = error ? error.code : problem.code;
      error.message += (error.message.empty() ? "" : " ") + problem.message;
    }
  }
  if (!error && good == 0) {
    return {ErrorCode::TOO_FEW_SAMPLES, "Not calibrated: no sensor sends anything."};
  }
  if (!silent.empty()) {
    warnings_.push_back("The calibration is without: " + silent + ".");
  }
  error.message += error && good > 0 ? " The others are calibrated now." : "";
  return error;
}

std::vector<Calibration> Client::Impl::calibration() const
{
  const std::lock_guard lock(mutex_);
  std::vector<Calibration> result;
  std::transform(
    sensors_.begin(), sensors_.end(), std::back_inserter(result),
    [](const Sensor & sensor) { return sensor.chips().calibration(); });
  return result;
}

/* -- State ------------------------------------------------------------------------------------- */

Error Client::Impl::askBattery()
{
  const std::lock_guard lock(mutex_);
  if (!is_connected_) {
    return notConnected();
  }
  if (batteries_left_ == 0) {
    batteries_left_ = ids_.size();
  }
  return {};
}

Report Client::Impl::report()
{
  const std::lock_guard lock(mutex_);
  Report report = report_;
  if (!is_connected_) {
    for (SensorReport & sensor : report.sensors) {
      sensor.is_connected = false;
    }
    report.message = trouble_ ? trouble_.message : notConnected().message;
    return report;
  }
  const Clock::time_point now = Clock::now();
  for (std::size_t i = 0; i < report.sensors.size(); ++i) {
    SensorReport & sensor = report.sensors[i];
    sensor.rate = sensors_[i].rate(now);
    sensor.age = latest_[i] ? Seconds(now - last_seen_[i]).count() : kNaN;
    if (sensor.is_connected) {
      report.rate = std::fmin(report.rate, sensor.rate); /* NaN does not count */
    }
  }
  const Report before = std::exchange(last_report_, report_);
  if (trouble_) {
    report.message = trouble_.message;
    return report;
  }

  for (const auto & [code, sentence] : kProblems) {
    if (const std::string names = sensorsWith(code, false); !names.empty()) {
      report.warning += (report.warning.empty() ? "" : " ") + std::string(sentence) + names + ".";
    }
  }
  if (report.dropped > before.dropped) {
    report.warning +=
      std::string(report.warning.empty() ? "" : " ") + "A callback is too slow, packets are lost.";
  }
  if (report.callback_errors > before.callback_errors) {
    report.warning += std::string(report.warning.empty() ? "" : " ") +
                      "A callback failed: " + report.callback_error + ".";
  }
  report.health = report.warning.empty() ? Health::GOOD : Health::WARNING;
  report.message = std::isnan(report.rate)
                     ? "The data comes."
                     : std::to_string(std::lround(report.rate)) + " samples per second.";
  report.message += (report.warning.empty() ? "" : " ") + report.warning;
  return report;
}

StationInfo Client::Impl::info() const
{
  const std::lock_guard lock(mutex_);
  return info_;
}

/* -- Without a connection ---------------------------------------------------------------------- */

Error Client::Impl::scan(
  const Settings & settings, milliseconds duration, StationInfo & found, bool self_test)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard command(command_mutex_);
  if (Error error = prepare(settings); error) {
    return error;
  }
  Error error = openStation(settings, false);
  if (!error) {
    error = waitForSensors(duration, {});
  }
  if (error.code != ErrorCode::LINK_LOST) {
    found = station_.info();
  }
  for (std::size_t i = 0; self_test && !error && i < found.sensors.size(); ++i) {
    station_.test(found.sensors[i]);
  }
  end();
  return error;
}

Error Client::Impl::setPower(
  const Settings & settings, Power power, milliseconds duration, std::vector<std::string> & done)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard command(command_mutex_);
  if (Error error = prepare(settings); error) {
    return error;
  }
  done.clear();
  Error error = openStation(settings, false);
  if (!error) {
    error = waitForSensors(duration, settings.sensors);
  }
  if (!error) {
    const std::string missing = missingOf(settings.sensors);
    std::string refused;
    for (const DeviceInfo & sensor : station_.info().sensors) {
      const std::uint64_t id = toNumber(sensor.id);
      const bool is_wanted =
        settings.sensors.empty() ||
        std::any_of(
          settings.sensors.begin(), settings.sensors.end(),
          [id](const SensorSettings & wanted) { return toNumber(wanted.id) == id; });
      if (is_wanted && station_.setPower(id, power)) {
        done.push_back(sensor.id);
      } else if (is_wanted) {
        append(refused, sensor.id);
      }
    }
    if (!refused.empty()) {
      error = {ErrorCode::STATION_REFUSED, "These sensors do not do it: " + refused + "."};
    } else if (!missing.empty()) {
      error = {ErrorCode::SENSORS_MISSING, "Not here: " + missing + "."};
    } else if (done.empty()) {
      error = {ErrorCode::SENSORS_MISSING, "No sensor has joined the station."};
    }
  }
  end();
  return error;
}

/* -- Client ------------------------------------------------------------------------------------ */

Client::Client() : impl_(std::make_unique<Impl>())
{
}

Client::~Client() = default;

void Client::onData(DataCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_data, std::move(callback));
}

void Client::onFrame(FrameCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_frame, std::move(callback));
}

void Client::onTrigger(TriggerCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_trigger, std::move(callback));
}

void Client::onError(ErrorCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_error, std::move(callback));
}

void Client::onWarning(WarningCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_warning, std::move(callback));
}

Error Client::connect(const Settings & settings)
{
  return impl_->connect(settings);
}

Error Client::disconnect()
{
  return impl_->disconnect();
}

bool Client::isConnected() const
{
  return impl_->isConnected();
}

Error Client::startStreaming()
{
  return impl_->setStreaming(true);
}

Error Client::stopStreaming()
{
  return impl_->setStreaming(false);
}

bool Client::getLatest(std::size_t sensor, Sample & sample) const
{
  return impl_->getLatest(sensor, sample);
}

bool Client::getLatest(Frame & frame) const
{
  return impl_->getLatest(frame);
}

bool Client::getLatest(Trigger & trigger) const
{
  return impl_->getLatest(trigger);
}

Error Client::sendTrigger()
{
  return impl_->sendTrigger();
}

Error Client::calibrate()
{
  return impl_->calibrate();
}

std::vector<Calibration> Client::calibration() const
{
  return impl_->calibration();
}

Error Client::askBattery()
{
  return impl_->askBattery();
}

Report Client::report()
{
  return impl_->report();
}

StationInfo Client::info() const
{
  return impl_->info();
}

Error Client::scan(
  const Settings & settings, milliseconds duration, StationInfo & found, bool self_test)
{
  return impl_->scan(settings, duration, found, self_test);
}

Error Client::setPower(
  const Settings & settings, Power power, milliseconds duration, std::vector<std::string> & done)
{
  return impl_->setPower(settings, power, duration, done);
}

}  // namespace xsens_mtw_client
