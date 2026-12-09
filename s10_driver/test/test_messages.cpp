// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// The JSON of the requests and reports as the Software Development Guides of the Lynx S10
// (V1.0.3-0) and the Lynx M20 S (V1.0.5-0) print them.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <regex>
#include <string>

#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"
#include "deep_protocol/state.hpp"

namespace dp = deep_protocol;
using nlohmann::json;

namespace
{

json device_of(const dp::Request & request)
{
  return json::parse(dp::serialize(request))["PatrolDevice"];
}

dp::Message message(const std::string & body)
{
  std::string error;
  const auto parsed = dp::parse_message(body, &error);
  EXPECT_TRUE(parsed.has_value()) << error;
  return parsed.value_or(dp::Message{});
}

}  // namespace

TEST(Requests, CodesMatchTheGuide)
{
  auto d = device_of(dp::heartbeat());
  EXPECT_EQ(d["Type"], 1048676);
  EXPECT_EQ(d["Command"], 5);
  EXPECT_TRUE(d["Items"].is_object());
  EXPECT_TRUE(d["Items"].empty());

  d = device_of(dp::set_usage_mode(dp::usage_mode::kNavigation));
  EXPECT_EQ(d["Type"], 1048578);
  EXPECT_EQ(d["Command"], 5242882);
  EXPECT_EQ(d["Items"]["Mode"], 1);

  d = device_of(dp::set_motion_state(-2));
  EXPECT_EQ(d["Type"], 1048577);
  EXPECT_EQ(d["Command"], 2097154);
  EXPECT_EQ(d["Items"]["MotionParam"], -2);

  d = device_of(dp::set_gait(dp::gait::kFlatNavigation));
  EXPECT_EQ(d["Type"], 1048577);
  EXPECT_EQ(d["Command"], 3145730);
  EXPECT_EQ(d["Items"]["GaitParam"], 12290);
  EXPECT_EQ(device_of(dp::set_gait(dp::gait::kStairNavigation))["Items"]["GaitParam"], 12291);

  const auto v = dp::velocity(0.5, -0.2, 0.3);
  EXPECT_FALSE(v.expects_response);
  d = device_of(v);
  EXPECT_EQ(d["Type"], 1048577);
  EXPECT_EQ(d["Command"], 1114114);
  EXPECT_DOUBLE_EQ(d["Items"]["X"], 0.5);
  EXPECT_DOUBLE_EQ(d["Items"]["Y"], -0.2);
  EXPECT_DOUBLE_EQ(d["Items"]["Yaw"], 0.3);
  for (const char * key : {"Z", "Roll", "Pitch"}) {
    EXPECT_DOUBLE_EQ(d["Items"][key], 0.0) << key;
  }

  d = device_of(dp::autonomous_charge(dp::charge::kStart));
  EXPECT_EQ(d["Type"], 1048580);
  EXPECT_EQ(d["Command"], 1048578);
  EXPECT_EQ(d["Items"]["Charge"], 1);
}

TEST(Requests, TimeFormat)
{
  const auto text = dp::format_time(std::chrono::system_clock::now());
  EXPECT_TRUE(std::regex_match(text, std::regex(R"(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})")))
    << text;
}

TEST(Parse, RejectsWhatIsNotAMessage)
{
  EXPECT_FALSE(dp::parse_message("not json").has_value());
  EXPECT_FALSE(dp::parse_message("{\"Other\":{}}").has_value());
  EXPECT_FALSE(dp::parse_message("{\"PatrolDevice\":{\"Type\":1}}").has_value());
}

TEST(Parse, AcceptsHexCodesAsWritten)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":"0x0010 0064","Command":"0x00f0 0000","Items":{}}})");
  EXPECT_EQ(m.type, dp::type::kHeartbeat);
  EXPECT_EQ(m.command, dp::command::kStatusReport);
}

TEST(Parse, CallStatusResponse)
{
  const auto ok = message(
    R"({"PatrolDevice":{"Type":1048577,"Command":2097154,"Time":"2026-01-01 00:00:00.000",
        "Items":{"ErrorCode":0,"ErrorMessage":"Success"}}})");
  const auto r = dp::as_response(ok);
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(r->type, 1048577u);
  EXPECT_EQ(r->command, 2097154u);
  EXPECT_EQ(r->error_code, 0);
  EXPECT_EQ(r->error_message, "Success");

  const auto denied = message(
    R"({"PatrolDevice":{"Type":1048578,"Command":5242882,"Items":{"ErrorCode":57351}}})");
  EXPECT_EQ(dp::as_response(denied)->error_code, 0xE007);
  EXPECT_EQ(dp::error_code_text(0xE007), "no operation permission");
  EXPECT_EQ(dp::error_code_text(0x1234), "error 0x1234");
}

TEST(Reports, BasicStatusS10)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048676,"Command":15728640,"Time":"2026-01-01 00:00:00",
        "Items":{"BasicStatus":{"MotionState":1,"Gait":12290,"HES":0,"ControlUsageMode":1,
        "PowerManagement":0,"Sleep":false,"Model":"CD1","Version":"PRO","Charge":2}}}})");
  EXPECT_FALSE(dp::as_response(m).has_value());
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, s), dp::Report::kBasic);
  EXPECT_TRUE(s.have_basic);
  EXPECT_EQ(s.motion_state, 1);
  EXPECT_EQ(s.gait, 0x3002);
  EXPECT_EQ(s.usage_mode, 1);
  EXPECT_EQ(s.sleep, 0);
  EXPECT_EQ(s.model, "CD1");
  EXPECT_EQ(s.version, "PRO");
  EXPECT_EQ(dp::charge_state_text(s.charge), "charging");
}

TEST(Reports, MotionStatusWithJoints)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048577,"Command":15728640,"Items":{
        "MotionStatus":{"AccX":0.1,"AccY":0,"AccZ":9.8,"AngularZ":0.25,"Gait":12290,
        "Height":0.35,"LinearX":0.5,"LinearY":-0.1,"MotionState":17,"OmegaX":0,"OmegaY":0,
        "OmegaZ":0.25,"Payload":0,"Pitch":0.01,"RemainMile":3.2,"Roll":0,"Yaw":1.5},
        "MotorStatus":{"Joint":[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15]}}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, s), dp::Report::kMotion);
  EXPECT_DOUBLE_EQ(s.linear_x, 0.5);
  EXPECT_DOUBLE_EQ(s.linear_y, -0.1);
  EXPECT_DOUBLE_EQ(s.angular_z, 0.25);
  EXPECT_DOUBLE_EQ(s.yaw, 1.5);
  EXPECT_DOUBLE_EQ(s.acceleration[2], 9.8);
  EXPECT_EQ(s.motion_state, 17);
  ASSERT_EQ(s.joints.size(), 16u);
  EXPECT_DOUBLE_EQ(s.joints[15], 15.0);
}

TEST(Reports, DeviceStatusBatteries)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048578,"Command":15728640,"Items":{
        "BatteryList":[{"Voltage":76.5,"BatteryLevel":80,"battery_temperature":31.0,
        "charge":false,"serial":"A1"},{"Voltage":76.1,"BatteryLevel":78,
        "battery_temperature":30.0,"charge":true,"serial":"A2"}],
        "DeviceTemperature":{"Motor":[40,41],"Driver":[30,31]},
        "DevEnable":{"Lidar":1,"Video":1},"CPU":{"AOS":{"AvgUtil":25}}}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, s), dp::Report::kDevice);
  ASSERT_EQ(s.batteries.size(), 2u);
  EXPECT_DOUBLE_EQ(s.batteries[0].voltage, 76.5);
  EXPECT_DOUBLE_EQ(s.batteries[0].level, 80.0);
  EXPECT_FALSE(s.batteries[0].charging);
  EXPECT_TRUE(s.batteries[1].charging);
  EXPECT_EQ(s.batteries[1].serial, "A2");
  EXPECT_EQ(s.motor_temperatures.size(), 2u);
}

TEST(Reports, AbnormalStatusKeepsActiveFaults)
{
  const auto m = message(
    R"({"PatrolDevice":{"Type":1048703,"Command":15728640,"Items":{"ErrorList":[
        {"Code":32783,"Details":"","Grouped":false,"Name":"joint_position_over_limit",
         "Resources":["11","13"],"Severities":[4,4],"Source":["rl_deploy","rl_deploy"],
         "SourceIds":[11,13],"Timestamp":{"Nanosec":969825624,"Sec":1774507557},"Type":1},
        {"Code":33025,"Name":"low_battery","Severities":[3],"Type":1},
        {"Code":32789,"Name":"joint_data_update_error","Severities":[4],"Type":2}]}}})");
  dp::RobotState s;
  EXPECT_EQ(dp::apply_report(m, s), dp::Report::kAbnormal);
  ASSERT_EQ(s.faults.size(), 2u);
  EXPECT_EQ(s.faults[0].code, 0x800F);
  EXPECT_EQ(s.faults[0].severity, 4);
  EXPECT_EQ(
    dp::faults_text(s.faults),
    "0x800F joint_position_over_limit (ERROR), 0x8101 low_battery (WARN)");

  const auto clear = message(
    R"({"PatrolDevice":{"Type":1048703,"Command":15728640,"Items":{"ErrorList":[]}}})");
  dp::apply_report(clear, s);
  EXPECT_TRUE(s.faults.empty());
  EXPECT_EQ(dp::faults_text(s.faults), "");
}

TEST(Reports, NavigationAndUnknownReports)
{
  dp::RobotState s;
  EXPECT_EQ(
    dp::apply_report(
      message(R"({"PatrolDevice":{"Type":1048579,"Command":15728640,"Items":{}}})"), s),
    dp::Report::kNavigation);
  EXPECT_EQ(
    dp::apply_report(
      message(R"({"PatrolDevice":{"Type":1048677,"Command":15728640,"Items":{}}})"), s),
    dp::Report::kNone);
  EXPECT_EQ(
    dp::apply_report(
      message(R"({"PatrolDevice":{"Type":1048676,"Command":5,"Items":{"ErrorCode":0}}})"), s),
    dp::Report::kNone);
}

TEST(Reports, ChargeStates)
{
  EXPECT_EQ(dp::charge_state_text(0), "idle");
  EXPECT_EQ(dp::charge_state_text(1), "docking");
  EXPECT_EQ(dp::charge_state_text(2), "charging");
  EXPECT_EQ(dp::charge_state_text(3), "undocking");
  EXPECT_EQ(dp::charge_state_text(4), "error");
  EXPECT_EQ(dp::charge_state_text(5), "error");
  EXPECT_EQ(dp::charge_state_text(6), "line_charging");  // a cable: never the dock
  EXPECT_EQ(dp::charge_state_text(-1), "");
}

TEST(Reports, ChargePowered)
{
  for (int charge : {-1, 0, 1, 3, 4, 5, 7}) {
    EXPECT_FALSE(dp::charge_powered(charge)) << charge;
  }
  EXPECT_TRUE(dp::charge_powered(2));  // on the dock
  EXPECT_TRUE(dp::charge_powered(6));  // by cable
}

TEST(Models, Table)
{
  const auto * s10 = dp::find_model("s10");
  const auto * m20s = dp::find_model("m20s");
  ASSERT_NE(s10, nullptr);
  ASSERT_NE(m20s, nullptr);
  EXPECT_EQ(dp::find_model("x30"), nullptr);
  EXPECT_EQ(s10->soft_estop, -2);
  EXPECT_EQ(m20s->soft_estop, 2);
  EXPECT_TRUE(dp::model_matches(*s10, "CD1"));
  EXPECT_TRUE(dp::model_matches(*m20s, "CA9C"));
  EXPECT_FALSE(dp::model_matches(*s10, "CA9C"));
  EXPECT_DOUBLE_EQ(s10->max_vx, 1.67);
  EXPECT_DOUBLE_EQ(s10->max_vy, 0.4);
  EXPECT_DOUBLE_EQ(s10->max_wz, 1.0);
  EXPECT_EQ(m20s->lidars, 2);
  ASSERT_EQ(s10->joint_names.size(), 16u);
  EXPECT_EQ(s10->joint_names.front(), "fl_hipx_joint");
  EXPECT_EQ(s10->joint_names[3], "fl_wheel_joint");
  EXPECT_EQ(s10->joint_names.back(), "hr_wheel_joint");
  EXPECT_EQ(dp::motion_state_text(17), "RL control");
  EXPECT_EQ(dp::gait_text(0x3003), "stair (navigation)");
  EXPECT_EQ(dp::usage_mode_text(1), "navigation");
}

TEST(Models, Standing)
{
  const auto * s10 = dp::find_model("s10");
  const auto * m20s = dp::find_model("m20s");
  ASSERT_NE(s10, nullptr);
  ASSERT_NE(m20s, nullptr);
  EXPECT_TRUE(dp::is_standing(*s10, 1));    // stand
  EXPECT_TRUE(dp::is_standing(*s10, 17));   // RL control, entered by itself after the stand
  EXPECT_TRUE(dp::is_standing(*m20s, 17));
  EXPECT_FALSE(dp::is_standing(*s10, 4));   // sit
  EXPECT_FALSE(dp::is_standing(*s10, -2));  // soft emergency stop: stand_up stands it again
  EXPECT_FALSE(dp::is_standing(*s10, 0));   // idle, also before the first Basic Status
}
