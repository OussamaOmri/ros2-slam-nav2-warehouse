// Unit test for the station table and mission parsing used by mission_executor (no ROS needed).
#include <gtest/gtest.h>

#include "amr_nav/stations.hpp"

TEST(Stations, LoadsTheRealStationFile)
{
  const auto s = amr_nav::load_stations(STATIONS_YAML);
  ASSERT_EQ(s.size(), 4u);
  EXPECT_DOUBLE_EQ(s.at("loading").x, 16.5);
  EXPECT_DOUBLE_EQ(s.at("loading").y, 5.5);
  EXPECT_DOUBLE_EQ(s.at("charging").yaw, 3.14);
}

TEST(Stations, ParsesMissionInOrder)
{
  const auto s = amr_nav::load_stations(STATIONS_YAML);
  const auto m = amr_nav::parse_mission("  loading dropoff   home ", s);
  EXPECT_EQ(m, (std::vector<std::string>{"loading", "dropoff", "home"}));
  EXPECT_TRUE(amr_nav::parse_mission("", s).empty());
}

TEST(Stations, RejectsUnknownStation)
{
  const auto s = amr_nav::load_stations(STATIONS_YAML);
  EXPECT_THROW(amr_nav::parse_mission("loading kitchen", s), std::invalid_argument);
}
