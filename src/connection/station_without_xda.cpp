/**
 * @file station_without_xda.cpp
 * @brief Stands in for station.cpp in a build without the library of Xsens (WITH_XDA is OFF). It
 * never finds a station. So all other code can be built and tested on a computer without it.
 */

#include "connection/station.hpp"

namespace xsens_mtw_client
{

/** @brief Nothing: there is no library. */
struct Station::Xsens
{
};

/* NOLINTBEGIN(readability-convert-member-functions-to-static): they are as in station.cpp */

Station::Station() = default;

Station::~Station() = default;

Error Station::open(const Settings & /*settings*/)
{
  return {ErrorCode::NO_STATION, "This was built without the library of Xsens (WITH_XDA is OFF)."};
}

/* open() always fails, so nobody calls what follows. */

Error Station::configure(const Settings & /*settings*/)
{
  return {};
}

Error Station::startRadio(int /*channel*/)
{
  return {};
}

Error Station::measure(const Settings & /*settings*/)
{
  return {};
}

void Station::listen(const std::vector<SensorSettings> & /*sensors*/)
{
}

Station::News Station::take(std::chrono::milliseconds /*wait*/)
{
  return {};
}

std::set<std::uint64_t> Station::joined() const
{
  return {};
}

Error Station::startPulse()
{
  return {};
}

void Station::endPulse()
{
}

void Station::askBattery(std::uint64_t /*id*/)
{
}

Station::Condition Station::condition(std::uint64_t /*id*/) const
{
  return {};
}

StationInfo Station::info() const
{
  return {};
}

void Station::test(DeviceInfo & /*sensor*/)
{
}

bool Station::setPower(std::uint64_t /*id*/, Power /*power*/)
{
  return false;
}

void Station::close()
{
}

/* NOLINTEND(readability-convert-member-functions-to-static) */

}  // namespace xsens_mtw_client
