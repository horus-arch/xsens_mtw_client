/**
 * @file client_test.cpp
 * @brief Tests what the client says without a station. It opens no port.
 */

#include "xsens_mtw_client/client.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <vector>

namespace xsens_mtw_client::test
{
namespace
{

TEST(ClientTest, RefusesWrongSettingsBeforeItLooksForAStation)
{
  Client client;
  Settings settings;
  EXPECT_EQ(client.connect(settings).code, ErrorCode::BAD_SETTINGS) << "it needs a sensor";
  settings.radio_channel = 1;
  StationInfo found;
  std::vector<std::string> done;
  const std::chrono::milliseconds wait(1);
  EXPECT_EQ(client.scan(settings, wait, found).code, ErrorCode::BAD_SETTINGS);
  EXPECT_EQ(client.setPower(settings, Power::OFF, wait, done).code, ErrorCode::BAD_SETTINGS);
}

TEST(ClientTest, SaysThatItIsNotConnected)
{
  Client client;
  Sample sample;
  Frame frame;
  Trigger trigger;
  EXPECT_FALSE(client.isConnected());
  EXPECT_EQ(client.startStreaming().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.stopStreaming().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.sendTrigger().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.askBattery().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.calibrate().code, ErrorCode::NOT_CONNECTED);
  EXPECT_FALSE(client.getLatest(0, sample));
  EXPECT_FALSE(client.getLatest(frame));
  EXPECT_FALSE(client.getLatest(trigger));
  EXPECT_TRUE(client.calibration().empty());
  EXPECT_TRUE(client.info().station.id.empty());
  EXPECT_EQ(client.report().health, Health::ERROR);
  EXPECT_FALSE(client.report().message.empty());
}

TEST(ClientTest, CanBeDisconnectedAtAnyTime)
{
  Client client;
  EXPECT_FALSE(client.disconnect());
  EXPECT_FALSE(client.disconnect());
}

}  // namespace
}  // namespace xsens_mtw_client::test
