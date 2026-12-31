/**
 * @file station.cpp
 * @brief The station, through the library of Xsens. No other file knows that library.
 */

#include "connection/station.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <xsensdeviceapi.h>
#include <xstypes.h>
/* the headers of Xsens define it as nothing, and then the compiler checks nothing */
#undef override

#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <filesystem>
#include <iterator>
#include <mutex>
#include <optional>
#include <system_error>
#include <tuple>
#include <utility>

#include "timing/station_clock.hpp"

namespace xsens_mtw_client
{
namespace
{

using std::chrono::milliseconds;

constexpr int kScan{100};                /**< longest wait for the answer of one port [ms] */
constexpr double kPercent{100.0};        /**< in the whole of something */
constexpr double kDegrees{180.0 / M_PI}; /**< in one rad */

/** @brief What Xsens reports, and a person should know. The rest shows in the data. */
constexpr XsResultValue kProblems[] = {
  XRV_WIRELESSFAIL,
  XRV_DEVICEERROR,
  XRV_DATAOVERFLOW,
  XRV_BUFFEROVERFLOW,
  XRV_EXTTRIGGERERROR,
  XRV_POWER_DIP,
  XRV_POWER_OVERCURRENT,
  XRV_OVERHEATING,
  XRV_BATTERYLOW,
  XRV_RADIO_CHANNEL_IN_USE,
  XRV_TOO_MANY_CONNECTED_TRACKERS,
  XRV_PERFORMANCE_WARNING,
  XRV_DEVICEID_COLLISION,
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

/**
 * @brief Writes the number of a device as it is printed on it.
 * @param device The device.
 * @return The number.
 */
std::string idOf(const XsDevice & device)
{
  return device.deviceId().toString().toStdString();
}

/* -- From Xsens to our types ------------------------------------------------------------------- */

/**
 * @brief Copies three values.
 * @param from The values.
 * @return The same; NaN when there are not three.
 */
Vector3 vectorOf(const XsVector & from)
{
  Vector3 result{kNaN, kNaN, kNaN};
  if (from.size() == result.size()) {
    std::copy(from.data(), from.data() + from.size(), result.begin());
  }
  return result;
}

/**
 * @brief Copies a packet.
 * @param from The packet of a sensor.
 * @param id The number of the sensor.
 * @param arrival When it arrived.
 * @param time When it was measured.
 * @return The same; nothing when it has no counter, or when nobody has measured it.
 */
std::optional<Packet> packetOf(
  const XsDataPacket & from, std::uint64_t id, Clock::time_point arrival, Clock::time_point time)
{
  constexpr std::uint32_t kClipped = XSF_ClippingDetected | XSF_ClipAccX | XSF_ClipAccY |
                                     XSF_ClipAccZ | XSF_ClipGyrX | XSF_ClipGyrY | XSF_ClipGyrZ |
                                     XSF_ClipMagX | XSF_ClipMagY | XSF_ClipMagZ;
  const std::uint32_t status = from.containsStatus() ? from.status() : 0;
  if (!from.containsPacketCounter() || (status & XSF_Interpolated) != 0) {
    return std::nullopt;
  }
  Packet packet;
  packet.id = id;
  packet.counter = from.packetCounter();
  packet.time = time;
  packet.arrival = arrival;
  packet.is_clipped = (status & kClipped) != 0;
  if (from.containsCalibratedAcceleration()) {
    packet.acceleration = vectorOf(from.calibratedAcceleration());
  }
  if (from.containsCalibratedGyroscopeData()) {
    packet.angular_velocity = vectorOf(from.calibratedGyroscopeData());
  }
  if (from.containsCalibratedMagneticField()) {
    packet.magnetic_field = vectorOf(from.calibratedMagneticField());
  }
  if (from.containsSdiData() && from.containsFrameRange()) {
    const XsQuaternion turn = from.sdiData().orientationIncrement();
    const XsRange samples = from.frameRange();
    packet.turn = turnVector({turn.w(), turn.x(), turn.y(), turn.z()});
    /* this counter has 16 bits and begins again at 0 */
    packet.turn_counts = static_cast<std::uint16_t>(samples.last() - samples.first());
  }
  if (from.containsOrientation()) {
    const XsQuaternion q = from.orientationQuaternion();
    if (!q.empty()) {
      packet.orientation = {q.w(), q.x(), q.y(), q.z()};
    }
  }
  if (from.containsPressure()) {
    packet.pressure = from.pressure().m_pressure;
  }
  return packet;
}

/**
 * @brief Asks a device what it is.
 * @param device The device.
 * @return What it says.
 */
DeviceInfo infoOf(const XsDevice & device)
{
  constexpr double kUnknown{10000.0}; /* Xsens gives this for a range that it does not know */
  DeviceInfo info;
  info.id = idOf(device);
  info.product = device.productCode().toStdString();
  info.firmware = device.firmwareVersion().toString().toStdString();
  info.hardware = device.hardwareVersion().toString().toStdString();
  if (const double range = device.accelerometerRange(); range > 0.0 && range < kUnknown) {
    info.acceleration_range = range;
  }
  if (const double range = device.gyroscopeRange(); range > 0.0 && range < kUnknown) {
    info.angular_velocity_range = range / kDegrees;
  }
  return info;
}

/* -- From our settings to Xsens ---------------------------------------------------------------- */

/**
 * @brief Gives the name that Xsens has for one of its filters.
 * @param filter The filter.
 * @return The name of its profile; empty when the filter is not one of Xsens.
 */
std::string profileOf(Filter filter)
{
  switch (filter) {
    case Filter::XSENS_HUMAN:
      return "human";
    case Filter::XSENS_VRU:
      return "VRU";
    case Filter::VQF:
    case Filter::COMPLEMENTARY:
    case Filter::NONE:
      break;
  }
  return {};
}

/**
 * @brief Finds what the sync inputs must do.
 * @param line The input.
 * @param input The settings.
 * @return The same for Xsens.
 */
XsSyncSetting inputOf(XsSyncLine line, const SyncInputSettings & input)
{
  constexpr std::uint32_t kPulse = 1000; /* the default of Xsens; an input gives no pulse */
  XsSyncPolarity edge = XSP_Both;
  if (input.edge != SyncEdge::BOTH) {
    edge = input.edge == SyncEdge::RISING ? XSP_RisingEdge : XSP_FallingEdge;
  }
  return XsSyncSetting(
    line, XSF_TriggerIndication, edge, kPulse, 0, static_cast<std::uint16_t>(input.skip_first),
    static_cast<std::uint16_t>(input.every - 1), 0, input.only_once ? 1 : 0);
}

/**
 * @brief Finds what a sync output must do.
 * @param line The output.
 * @param output The settings; not SyncEvent::NONE.
 * @return The same for Xsens.
 */
XsSyncSetting outputOf(XsSyncLine line, const SyncOutputSettings & output)
{
  XsSyncFunction function = XSF_IntervalTransitionMeasurement;
  if (output.event != SyncEvent::SAMPLE) {
    function = output.event == SyncEvent::READY ? XSF_GotoOperational : XSF_StartRecordingOut;
  }
  return XsSyncSetting(
    line, function, output.is_falling ? XSP_FallingEdge : XSP_RisingEdge,
    static_cast<std::uint32_t>(output.pulse.count()), 0,
    static_cast<std::uint16_t>(output.skip_first), static_cast<std::uint16_t>(output.every - 1), 0,
    output.only_once ? 1 : 0);
}

/**
 * @brief Lets the USB port pass the data on at once. By itself it waits up to 16 ms for more, and
 * then the samples come in groups. It stays so until the station is unplugged.
 * @param port The port, as /dev/ttyUSB0. When it does not take it, everything works as before.
 */
void removePortDelay(const std::string & port)
{
  /* NOLINTBEGIN(cppcoreguidelines-pro-type-vararg): open() and ioctl() of Linux are so */
  const int file = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (file < 0) {
    return; /* Xsens says why, when it opens the port */
  }
  serial_struct settings{};
  if (::ioctl(file, TIOCGSERIAL, &settings) == 0) {
    settings.flags |= static_cast<int>(ASYNC_LOW_LATENCY);
    ::ioctl(file, TIOCSSERIAL, &settings);
  }
  ::close(file);
  /* NOLINTEND(cppcoreguidelines-pro-type-vararg) */
}

/* -- The listener ------------------------------------------------------------------------------ */

/** @brief Hears Xsens, on its threads: copies everything into the queue, and returns. */
class Listener : public XsCallback
{
public:
  /**
   * @brief Empties the queue for a new station. Call it before the listener is given to a device.
   * @param station The number of the station.
   * @param settings The settings.
   */
  void begin(std::uint64_t station, const Settings & settings)
  {
    const std::lock_guard lock(mutex_);
    station_ = station;
    queue_size_ = static_cast<std::size_t>(settings.queue_size);
    use_input_ = {settings.sync.input.use_1, settings.sync.input.use_2};
    last_trigger_ = {};
    is_pulse_expected_ = false;
    clock_ = StationClock(settings.rate, settings.time_source);
    news_ = {};
    has_news_ = false;
    joined_.clear();
    refusable_.clear();
    for (const SensorSettings & sensor : settings.sensors) {
      refusable_.insert(toNumber(sensor.id));
    }
  }

  /**
   * @brief See Station::take().
   * @param wait Longest wait.
   * @return What is in the queue.
   */
  Station::News take(milliseconds wait)
  {
    std::unique_lock lock(mutex_);
    changed_.wait_for(lock, wait, [this] { return has_news_; });
    has_news_ = false;
    return std::exchange(news_, {});
  }

  /**
   * @brief See Station::joined().
   * @return The numbers of the sensors.
   */
  std::set<std::uint64_t> joined() const
  {
    const std::lock_guard lock(mutex_);
    return joined_;
  }

  /** @brief From now on the next sample that is recorded is the one of the pulse. */
  void expectPulse()
  {
    const std::lock_guard lock(mutex_);
    is_pulse_expected_ = true;
  }

protected:
  /**
   * @brief A device has sent something.
   * @param device The device.
   * @param packet What it has sent.
   */
  void onLiveDataAvailable(XsDevice * device, const XsDataPacket * packet) override
  {
    const Clock::time_point arrival = Clock::now();
    const std::uint64_t id = device->deviceId().toInt();

    const std::lock_guard lock(mutex_);
    const Clock::time_point time = timeOf(*packet, arrival);
    const std::optional<Packet> values = packetOf(*packet, id, arrival, time);
    addTriggers(*packet, time);
    if (values && id != station_) {
      news_.packets.push_back(*values);
      if (news_.packets.size() > queue_size_) {
        news_.packets.pop_front();
        ++news_.dropped;
      }
    }
    announce();
  }

  /**
   * @brief A sample was recorded: only between startPulse() and endPulse().
   * @param packet What it measured.
   */
  void onRecordedDataAvailable(XsDevice * /*device*/, const XsDataPacket * packet) override
  {
    const Clock::time_point arrival = Clock::now();
    const std::lock_guard lock(mutex_);
    if (!std::exchange(is_pulse_expected_, false)) {
      return;
    }
    Trigger & pulse = news_.triggers.emplace_back();
    pulse.time = timeOf(*packet, arrival);
    announce();
  }

  /**
   * @brief A sensor has joined or left, or the station is gone.
   * @param device The device.
   * @param state How it is connected now.
   */
  void onConnectivityChanged(XsDevice * device, XsConnectivityState state) override
  {
    const std::uint64_t id = device->deviceId().toInt();
    const XsRejectReason reason =
      state == XCS_Rejected ? device->rejectReason() : XRR_Blacklisted; /* our own list says no */

    const std::lock_guard lock(mutex_);
    if (id == station_) {
      news_.is_lost = news_.is_lost || state == XCS_Disconnected;
    } else if (device->deviceId().isMtw()) {
      if (state == XCS_Wireless) {
        joined_.insert(id);
      } else {
        joined_.erase(id);
      }
      news_.have_sensors_changed = true;
      if (reason != XRR_Blacklisted && refusable_.erase(id) > 0) {
        news_.warnings.push_back(
          "The station does not take the sensor " + idOf(*device) + ": " +
          XsRejectReason_toString(reason) + ".");
      }
    }
    announce();
  }

  /**
   * @brief Xsens reports an error.
   * @param device The device; can be empty.
   * @param error The error.
   */
  void onError(XsDevice * device, XsResultValue error) override
  {
    if (std::find(std::begin(kProblems), std::end(kProblems), error) == std::end(kProblems)) {
      return;
    }
    const bool is_sensor = device != nullptr && device->deviceId().isMtw();
    const std::string who = is_sensor ? "The sensor " + idOf(*device) : "The station";

    const std::lock_guard lock(mutex_);
    news_.warnings.push_back(who + ": " + XsResultValue_toString(error) + ".");
    announce();
  }

private:
  /** @brief What makes a trigger another one: its counter, its time at the station, its edge. */
  using TriggerId = std::tuple<int, std::uint32_t, int>;

  /**
   * @brief Finds when a packet was measured.
   * @param packet The packet.
   * @param arrival When it arrived.
   * @return The time; the arrival when the packet has no counter.
   */
  Clock::time_point timeOf(const XsDataPacket & packet, Clock::time_point arrival)
  {
    return packet.containsPacketCounter() ? clock_.stamp(packet.packetCounter(), arrival) : arrival;
  }

  /**
   * @brief Adds what a packet says about the sync inputs.
   * @param packet The packet.
   * @param time When it was measured.
   */
  void addTriggers(const XsDataPacket & packet, Clock::time_point time)
  {
    constexpr std::array<XsDataIdentifier, 2> kInputs{XDI_TriggerIn1, XDI_TriggerIn2};
    for (std::size_t i = 0; i < kInputs.size(); ++i) {
      if (!use_input_[i] || !packet.containsTriggerIndication(kInputs[i])) {
        continue;
      }
      const XsTriggerIndicationData data = packet.triggerIndication(kInputs[i]);
      /* The station and each sensor can tell the same one. */
      const TriggerId id{data.m_frameNumber, data.m_timestamp, data.m_polarity};
      if (std::exchange(last_trigger_[i], id) == id) {
        continue;
      }
      Trigger & trigger = news_.triggers.emplace_back();
      trigger.time = time;
      trigger.input = static_cast<int>(i) + 1;
      trigger.is_rising = data.m_polarity == XSP_RisingEdge;
    }
  }

  /** @brief Wakes up take(). */
  void announce()
  {
    has_news_ = true;
    changed_.notify_one();
  }

  mutable std::mutex mutex_;                             /**< protects everything below */
  std::condition_variable changed_;                      /**< there is something in the queue */
  std::uint64_t station_{0};                             /**< the number of the station */
  std::size_t queue_size_{1};                            /**< packets that have room */
  std::array<bool, 2> use_input_{};                      /**< the sync inputs that count */
  std::array<std::optional<TriggerId>, 2> last_trigger_; /**< the last one of each input */
  bool is_pulse_expected_{false};                        /**< see expectPulse() */
  StationClock clock_{Settings().rate, Settings().time_source}; /**< the times of the samples */
  Station::News news_;                                          /**< the queue */
  bool has_news_{false};                                        /**< something is in it */
  std::set<std::uint64_t> joined_;                              /**< the sensors that are here */
  std::set<std::uint64_t> refusable_; /**< our sensors; each one gets one warning at most */
};

}  // namespace

/* -- The station ------------------------------------------------------------------------------- */

/** @brief All that needs the library of Xsens. */
struct Station::Xsens
{
  Listener listener;            /**< hears Xsens */
  XsPortInfo port;              /**< where the station is */
  XsControl * control{nullptr}; /**< the library of Xsens; has the station and the sensors */
  XsDevice * station{nullptr};  /**< the station */
  bool has_list{false};         /**< only some sensors may join: see takeOnly() */
  std::optional<XsSyncSettingArray> old_sync; /**< the sync connectors before; empty: as they are */
  std::filesystem::path recording;            /**< the file of startPulse(); empty: there is none */

  /**
   * @brief Makes the error of something that the station did not do.
   * @param what What it did not do, as "did not answer".
   * @return The error.
   */
  [[nodiscard]] Error refused(const std::string & what) const
  {
    const XsString answer =
      station != nullptr ? station->lastResultText() : control->lastResultText();
    return {ErrorCode::STATION_REFUSED, "The station " + what + ": " + answer.toStdString() + "."};
  }

  /**
   * @brief Finds a sensor that is here.
   * @param id Its number.
   * @return The sensor, or nullptr.
   */
  [[nodiscard]] XsDevice * sensor(std::uint64_t id) const
  {
    for (XsDevice * child : station->children()) {
      if (child->deviceId().toInt() == id) {
        return child;
      }
    }
    return nullptr;
  }

  /**
   * @brief Finds the station.
   * @param wanted Its number; empty: the only one.
   * @return An error, or nothing.
   */
  Error find(const std::string & wanted)
  {
    for (const XsPortInfo & something : XsScanner::enumerateSerialPorts(true)) {
      removePortDelay(something.portName().toStdString()); /* not later: openPort() then fails */
    }
    std::string all;
    int found = 0;
    for (const XsPortInfo & candidate : XsScanner::scanPorts(XBR_Invalid, kScan)) {
      if (!candidate.deviceId().isWirelessMaster()) {
        continue;
      }
      append(all, candidate.deviceId().toString().toStdString());
      if (wanted.empty() || candidate.deviceId().toInt() == toNumber(wanted)) {
        port = candidate;
        ++found;
      }
    }
    if (found == 1) {
      return {};
    }
    if (found > 1) {
      return {
        ErrorCode::NO_STATION,
        "There is more than one station: " + all + ". Choose one with the setting `station`."};
    }
    if (!all.empty()) {
      return {
        ErrorCode::NO_STATION, "The station " + wanted + " is not here, but this is: " + all + "."};
    }
    return explainNoStation();
  }

  /**
   * @brief Finds out why there is no station.
   * @return The error.
   */
  static Error explainNoStation()
  {
    for (const XsPortInfo & something : XsScanner::enumerateSerialPorts(true)) {
      const std::string name = something.portName().toStdString();
      if (::access(name.c_str(), R_OK | W_OK) != 0) {
        return {
          ErrorCode::NO_STATION, "This user may not open " + name +
                                   ", where something of Xsens is. Is the user in the group "
                                   "dialout?"};
      }
      return {
        ErrorCode::NO_STATION, "Something of Xsens is at " + name +
                                 ", but no station answers there. Does another program use it?"};
    }
    return {ErrorCode::NO_STATION, "There is no station. Is its USB cable plugged in?"};
  }

  /**
   * @brief Checks if the station has a rate. It can depend on how many sensors have joined.
   * @param rate The rate [Hz].
   * @return An error, or nothing.
   */
  [[nodiscard]] Error checkRate(int rate) const
  {
    const XsIntArray rates = station->supportedUpdateRates();
    if (rates.empty() || std::find(rates.begin(), rates.end(), rate) != rates.end()) {
      return {}; /* with an empty list the station itself says no */
    }
    std::string list;
    for (const int offered : rates) {
      append(list, std::to_string(offered));
    }
    return {
      ErrorCode::RATE_NOT_OFFERED, "The station does not offer " + std::to_string(rate) +
                                     " Hz now. It offers: " + list + " Hz."};
  }

  /**
   * @brief Lets only some sensors join. The station keeps this list, also when the program dies.
   * @param sensors The sensors.
   * @return An error, or nothing.
   */
  Error takeOnly(const std::vector<SensorSettings> & sensors)
  {
    XsDeviceIdArray list;
    for (const SensorSettings & wanted : sensors) {
      list.push_back(XsDeviceId(toNumber(wanted.id)));
    }
    if (!station->setAccessControlMode(XACM_WhiteList, list)) {
      return refused("did not take the list of the sensors that may join");
    }
    has_list = true;
    return {};
  }

  /** @brief Lets all sensors join again. */
  void takeAll()
  {
    station->setAccessControlMode(XACM_BlackList, XsDeviceIdArray());
    has_list = false;
  }

  /**
   * @brief Sets the sync connectors that are in the settings. The others stay as they are.
   * @param sync The settings.
   * @return An error, or nothing.
   */
  Error setSync(const SyncSettings & sync)
  {
    XsSyncSettingArray wanted;
    if (sync.input.use_1) {
      wanted.push_back(inputOf(XSL_In1, sync.input));
    }
    if (sync.input.use_2) {
      wanted.push_back(inputOf(XSL_In2, sync.input));
    }
    if (sync.output_1.event != SyncEvent::NONE) {
      wanted.push_back(outputOf(XSL_Out1, sync.output_1));
    }
    if (sync.output_2.event != SyncEvent::NONE) {
      wanted.push_back(outputOf(XSL_Out2, sync.output_2));
    }
    if (wanted.empty()) {
      return {};
    }
    const XsSyncSettingArray before = station->syncSettings();
    for (const XsSyncSetting & setting : before) {
      const auto is_same = [&setting](const XsSyncSetting & other) {
        return other.m_line == setting.m_line;
      };
      if (std::none_of(wanted.begin(), wanted.end(), is_same)) {
        wanted.push_back(setting);
      }
    }
    if (!station->setSyncSettings(wanted)) {
      return refused("did not take the settings of the sync connectors");
    }
    old_sync = before;
    return {};
  }
};

Station::Station() : xsens_(std::make_unique<Xsens>())
{
}

Station::~Station()
{
  close();
}

Error Station::open(const Settings & settings)
{
  close();
  if (Error error = xsens_->find(settings.station); error) {
    return error;
  }
  xsens_->control = XsControl::construct();
  if (xsens_->control == nullptr) {
    return {ErrorCode::STATION_REFUSED, "The library of Xsens does not start."};
  }
  if (!xsens_->control->openPort(xsens_->port)) {
    return {
      ErrorCode::NO_STATION,
      "The station at " + xsens_->port.portName().toStdString() + " cannot be opened: " +
        xsens_->control->lastResultText().toStdString() + ". Does another program use it?"};
  }
  xsens_->station = xsens_->control->device(xsens_->port.deviceId());
  if (xsens_->station == nullptr) {
    return xsens_->refused("did not answer");
  }
  if (!xsens_->station->gotoConfig()) {
    return xsens_->refused("did not stop what it did before");
  }
  if (xsens_->station->isRadioEnabled() && !xsens_->station->disableRadio()) {
    return xsens_->refused("did not switch its radio off"); /* while it is on, no sync settings */
  }
  if (xsens_->station->accessControlMode() == XACM_WhiteList) {
    xsens_->takeAll(); /* a program that died has left its list */
  }
  xsens_->listener.begin(xsens_->station->deviceId().toInt(), settings);
  xsens_->station->addCallbackHandler(&xsens_->listener);
  return {};
}

Error Station::configure(const Settings & settings)
{
  if (Error error = xsens_->checkRate(settings.rate); error) {
    return error;
  }
  if (!xsens_->station->setUpdateRate(settings.rate)) {
    return xsens_->refused("did not take the rate");
  }
  if (settings.only_listed) {
    if (Error error = xsens_->takeOnly(settings.sensors); error) {
      return error;
    }
  }
  return xsens_->setSync(settings.sync);
}

Error Station::startRadio(int channel)
{
  if (!xsens_->station->enableRadio(channel)) {
    return xsens_->refused("did not switch its radio on, on channel " + std::to_string(channel));
  }
  return {};
}

Error Station::measure(const Settings & settings)
{
  if (Error error = xsens_->checkRate(settings.rate); error) {
    return error;
  }
  const std::string profile = profileOf(settings.filter);
  for (const SensorSettings & wanted : settings.sensors) {
    XsDevice * const sensor = xsens_->sensor(toNumber(wanted.id));
    if (sensor == nullptr) {
      continue;
    }
    if (wanted.radio_priority >= 0 && !sensor->setWirelessPriority(wanted.radio_priority)) {
      return xsens_->refused("did not take the radio_priority of " + wanted.name);
    }
    if (!profile.empty() && !sensor->setXdaFilterProfile(XsString(profile))) {
      return {
        ErrorCode::BAD_SETTINGS,
        "The library of Xsens has no filter profile " + profile + " for " + wanted.name + "."};
    }
  }
  if (!xsens_->station->gotoMeasurement()) {
    return xsens_->refused("did not start to measure");
  }
  /* With too many sensors for the rate the station takes another one, and does not say so. */
  if (const int rate = xsens_->station->updateRate(); rate != settings.rate) {
    xsens_->station->gotoConfig();
    std::string text = "The station cannot give " + std::to_string(settings.rate) + " Hz for the " +
                       std::to_string(joined().size()) + " sensors that have joined: it took " +
                       std::to_string(rate) + " Hz. Choose a lower rate";
    text += settings.only_listed ? "." : ", or only_listed, so that no other sensors join.";
    return {ErrorCode::RATE_NOT_OFFERED, text};
  }
  listen(settings.sensors); /* after the start, as in the example of Xsens */
  return {};
}

void Station::listen(const std::vector<SensorSettings> & sensors)
{
  for (const SensorSettings & wanted : sensors) {
    if (XsDevice * const sensor = xsens_->sensor(toNumber(wanted.id)); sensor != nullptr) {
      sensor->addCallbackHandler(&xsens_->listener);
    }
  }
}

Station::News Station::take(milliseconds wait)
{
  News news = xsens_->listener.take(wait);
  if (news.packets.empty() && !std::filesystem::exists(xsens_->port.portName().toStdString())) {
    news.is_lost = true; /* the USB cable is out: Xsens does not say it */
  }
  return news;
}

std::set<std::uint64_t> Station::joined() const
{
  return xsens_->listener.joined();
}

Error Station::startPulse()
{
  if (xsens_->station->deviceState() != XDS_Measurement) {
    return {
      ErrorCode::STATION_REFUSED,
      "The station is not ready for a trigger. Try it again in a second."};
  }
  std::error_code ignored;
  xsens_->recording = std::filesystem::temp_directory_path(ignored) /
                      ("xsens_mtw_trigger_" + std::to_string(::getpid()) + ".mtb");
  Error error;
  if (xsens_->station->createLogFile(XsString(xsens_->recording.string())) != XRV_OK) {
    error = xsens_->refused("could not make the file " + xsens_->recording.string());
  } else {
    xsens_->listener.expectPulse();
    if (!xsens_->station->startRecording()) {
      error = xsens_->refused("did not give the trigger");
    }
  }
  if (error) {
    endPulse();
  }
  return error;
}

void Station::endPulse()
{
  if (xsens_->recording.empty()) {
    return;
  }
  xsens_->station->stopRecording();
  xsens_->station->abortFlushing(); /* nobody needs what is still on its way into the file */
  xsens_->station->closeLogFile();
  std::error_code ignored;
  std::filesystem::remove(xsens_->recording, ignored);
  xsens_->recording.clear();
}

void Station::askBattery(std::uint64_t id)
{
  if (XsDevice * const sensor = xsens_->sensor(id); sensor != nullptr) {
    sensor->requestBatteryLevel();
  }
}

Station::Condition Station::condition(std::uint64_t id) const
{
  Condition condition;
  const XsDevice * const sensor = xsens_->sensor(id);
  if (sensor == nullptr) {
    return condition;
  }
  if (const int battery = sensor->batteryLevel(); battery > 0) { /* 0: it was not asked yet */
    condition.battery = battery / kPercent;
  }
  if (const int strength = sensor->lastKnownRssi(); strength != XS_RSSI_UNKNOWN) {
    condition.radio_strength = strength;
  }
  return condition;
}

StationInfo Station::info() const
{
  StationInfo info;
  XsVersion version;
  xdaVersion(&version);
  info.library = version.toString().toStdString();
  if (xsens_->station == nullptr) {
    return info;
  }
  info.station = infoOf(*xsens_->station);
  const XsIntArray rates = xsens_->station->supportedUpdateRates();
  info.rates.assign(rates.begin(), rates.end());
  for (const std::uint64_t id : joined()) {
    if (const XsDevice * const sensor = xsens_->sensor(id); sensor != nullptr) {
      info.sensors.push_back(infoOf(*sensor));
    }
  }
  return info;
}

void Station::test(DeviceInfo & sensor)
{
  constexpr std::pair<XsSelfTestFlag, const char *> kParts[] = {
    {XSTF_AccX, "acceleration x"}, {XSTF_AccY, "acceleration y"}, {XSTF_AccZ, "acceleration z"},
    {XSTF_GyrX, "gyroscope x"},    {XSTF_GyrY, "gyroscope y"},    {XSTF_GyrZ, "gyroscope z"},
    {XSTF_MagX, "magnetometer x"}, {XSTF_MagY, "magnetometer y"}, {XSTF_MagZ, "magnetometer z"},
  };
  sensor.self_test = SelfTest::NO_ANSWER;
  XsDevice * const device = xsens_->sensor(toNumber(sensor.id));
  const int passed = device == nullptr ? 0 : device->runSelfTest().m_flags;
  if (passed == 0) {
    return; /* so Xsens answers for a device that has no test */
  }
  for (const auto & [flag, name] : kParts) {
    if ((passed & flag) == 0) {
      append(sensor.broken, name);
    }
  }
  sensor.self_test = sensor.broken.empty() ? SelfTest::PASSED : SelfTest::FAILED;
}

bool Station::setPower(std::uint64_t id, Power power)
{
  XsDevice * const sensor = xsens_->sensor(id);
  if (sensor == nullptr) {
    return false;
  }
  if (power == Power::OFF) {
    return sensor->powerDown();
  }
  const bool wanted = power == Power::TRANSPORT;
  return sensor->transportMode() == wanted || sensor->setTransportMode(wanted);
}

void Station::close()
{
  if (xsens_->control == nullptr) {
    return;
  }
  xsens_->control->clearCallbackHandlers(); /* from here on nobody hears anything */
  if (XsDevice * const station = xsens_->station; station != nullptr) {
    endPulse();
    station->gotoConfig();
    station->disableRadio();
    if (xsens_->has_list) {
      xsens_->takeAll();
    }
    if (const auto & old = xsens_->old_sync; old) {
      station->setSyncSettings(*old);
    }
  }
  xsens_->old_sync.reset();
  xsens_->station = nullptr;
  xsens_->control->close();
  xsens_->control->destruct();
  xsens_->control = nullptr;
}

}  // namespace xsens_mtw_client
