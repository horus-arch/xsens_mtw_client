/**
 * @file settings_test.cpp
 * @brief Tests that a wrong setting is found, and named.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <string>
#include <vector>

#include "xsens_mtw_client/types.hpp"

namespace xsens_mtw_client::test
{
namespace
{

using std::chrono::milliseconds;

/**
 * @brief Settings with two sensors, all else as it is by itself.
 * @return The settings.
 */
Settings good()
{
  Settings settings;
  settings.sensors = {{"pelvis", "00B4A1C2"}, {"foot", "00B4A1C3"}};
  return settings;
}

TEST(Check, TheDefaultsAreGood)
{
  EXPECT_FALSE(check(good())) << check(good()).message;
  EXPECT_FALSE(check({})) << "scan() needs no sensor";
}

TEST(Check, EachWrongSettingIsNamed)
{
  struct Case
  {
    std::string name;                       /**< must be in the message */
    std::function<void(Settings &)> change; /**< makes it wrong */
  };
  const std::vector<Case> cases{
    {"needs a name", [](Settings & s) { s.sensors[0].name.clear(); }},
    {"id of pelvis", [](Settings & s) { s.sensors[0].id.clear(); }},
    {"id of pelvis", [](Settings & s) { s.sensors[0].id = "left"; }},
    {"id of pelvis", [](Settings & s) { s.sensors[0].id = "00B4A1C2 "; }},
    {"twice", [](Settings & s) { s.sensors[1].name = "pelvis"; }},
    {"twice", [](Settings & s) { s.sensors[1].id = "b4a1c2"; }},
    {"radio_priority", [](Settings & s) { s.sensors[1].radio_priority = 256; }},
    {"rate", [](Settings & s) { s.rate = 0; }},
    {"station", [](Settings & s) { s.station = "my station"; }},
    {"radio_channel", [](Settings & s) { s.radio_channel = 10; }},
    {"radio_channel", [](Settings & s) { s.radio_channel = 26; }},
    {"connect_timeout", [](Settings & s) { s.connect_timeout = milliseconds(0); }},
    {"frame_wait", [](Settings & s) { s.frame_wait = 0; }},
    {"lost_timeout", [](Settings & s) { s.lost_timeout = milliseconds(0); }},
    {"critical", [](Settings & s) { s.critical = {"head"}; }},
    {"critical", [](Settings & s) { s.critical = {"none", "pelvis"}; }},
    {"critical", [](Settings & s) { s.critical.clear(); }},
    {"queue_size", [](Settings & s) { s.queue_size = 0; }},
    {"magnetic_unit", [](Settings & s) { s.magnetic_unit = -1.0; }},
    {"gravity", [](Settings & s) { s.gravity = 1.0; }},
    {"gravity", [](Settings & s) { s.gravity = kNaN; }},
    {"sync.input.every", [](Settings & s) { s.sync.input.every = 0; }},
    {"sync.input.skip_first", [](Settings & s) { s.sync.input.skip_first = -1; }},
    {"sync.output_1.pulse", [](Settings & s) { s.sync.output_1.pulse = milliseconds(0); }},
    {"sync.output_2.pulse", [](Settings & s) { s.sync.output_2.pulse = milliseconds(1001); }},
    {"sync.output_2.every", [](Settings & s) { s.sync.output_2.every = 65537; }},
    {"the same event",
     [](Settings & s) {
       s.sync.output_1.event = SyncEvent::SAMPLE;
       s.sync.output_2.event = SyncEvent::SAMPLE;
       s.sync.output_2.every = 2;
     }},
    {"calibration_duration", [](Settings & s) { s.calibration_duration = milliseconds(0); }},
    {"calibration_duration", [](Settings & s) { s.calibration_duration = milliseconds(31000); }},
    {"needs the filter VQF",
     [](Settings & s) {
       s.magnetometer = true;
       s.filter = Filter::COMPLEMENTARY;
     }},
  };
  for (const Case & one : cases) {
    Settings settings = good();
    one.change(settings);
    const Error error = check(settings);
    EXPECT_EQ(error.code, ErrorCode::BAD_SETTINGS) << one.name;
    EXPECT_NE(error.message.find(one.name), std::string::npos) << error.message;
  }
}

TEST(Check, WhatLooksWrongButIsPossible)
{
  Settings settings = good();
  settings.critical = {"foot"};
  settings.sync.output_1.event = SyncEvent::SAMPLE;
  settings.sync.output_2.event = SyncEvent::READY; /* another event may have other settings */
  settings.sync.output_2.every = 2;
  EXPECT_FALSE(check(settings)) << check(settings).message;
}

}  // namespace
}  // namespace xsens_mtw_client::test
