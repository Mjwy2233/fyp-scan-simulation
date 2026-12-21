// Minimal DrDDS CLI helper for DeepRobotics M20 Pro factory navigation (runs on NOS 10.21.31.106)
// Subcommands:
//   m20_v0_goal_cli goal <x> <y> <yaw_rad> [planner_mode:0|1]
//   m20_v0_goal_cli cancel
//   m20_v0_goal_cli mode <0|1>
//   m20_v0_goal_cli check

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "drdds/core/drdds_core.h"
#include "drdds/msg/StdMsgInt32.h"
#include "drdds/msg/StdMsgInt32PubSubTypes.h"
#include "drdds/srv/PoseStampedToInt32.h"
#include "drdds/srv/PoseStampedToInt32PubSubTypes.h"
#include "drdds/srv/StdSrvInt32.h"
#include "drdds/srv/StdSrvInt32PubSubTypes.h"

static void publish_planner_mode(int mode_val) {
  DrDDSChannel<drdds::msg::StdMsgInt32PubSubType> pub("/planner_mode", 0, false, "rt");
  drdds::msg::StdMsgInt32 msg;
  msg.value(mode_val);
  for (int i = 0; i < 6; ++i) {
    pub.Write(&msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
  }
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "{\"ok\":false,\"error\":\"usage: goal <x> <y> <yaw> [mode] | cancel | mode <0|1> | check\"}\n";
    return 2;
  }

  std::string cmd = argv[1];
  DrDDSManager::Init(0);

  if (cmd == "check") {
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    std::cout << "{\"ok\":true,\"drdds\":\"initialized\"}\n";
    return 0;
  }

  if (cmd == "mode") {
    if (argc < 3) {
      std::cout << "{\"ok\":false,\"error\":\"missing mode 0 or 1\"}\n";
      return 2;
    }
    int mode_val = std::atoi(argv[2]);
    publish_planner_mode(mode_val);
    std::cout << "{\"ok\":true,\"mode\":" << mode_val << "}\n";
    return 0;
  }

  if (cmd == "cancel") {
    DrDDSClientChannel<drdds::srv::StdSrvInt32_RequestPubSubType,
                       drdds::srv::StdSrvInt32_ResponsePubSubType>
        global_cancel("/CANCEL_NAV_GLOBAL", "", 0);
    DrDDSClientChannel<drdds::srv::StdSrvInt32_RequestPubSubType,
                       drdds::srv::StdSrvInt32_ResponsePubSubType>
        planner_cancel("/CANCEL_NAV_PLANNER", "", 0);
    global_cancel.mWriteListener_.wait_for_match(1500);
    planner_cancel.mWriteListener_.wait_for_match(1500);

    drdds::srv::StdSrvInt32_Request req;
    req.command(1);
    drdds::srv::StdSrvInt32_Response g_res;
    drdds::srv::StdSrvInt32_Response p_res;

    bool g_ok = global_cancel.Call(req, g_res, 2500);
    bool p_ok = planner_cancel.Call(req, p_res, 2500);

    std::cout << "{\"ok\":" << ((g_ok || p_ok) ? "true" : "false")
              << ",\"global_ok\":" << (g_ok ? "true" : "false")
              << ",\"global_result\":" << g_res.result()
              << ",\"planner_ok\":" << (p_ok ? "true" : "false")
              << ",\"planner_result\":" << p_res.result() << "}\n"
              << std::flush;
    return (g_ok || p_ok) ? 0 : 1;
  }

  if (cmd == "goal") {
    if (argc < 5) {
      std::cout << "{\"ok\":false,\"error\":\"usage: goal <x> <y> <yaw> [mode]\"}\n";
      return 2;
    }
    double x = std::atof(argv[2]);
    double y = std::atof(argv[3]);
    double yaw = std::atof(argv[4]);
    int mode_val = (argc >= 6) ? std::atoi(argv[5]) : 1;

    publish_planner_mode(mode_val);

    // Note: DrDDSClientChannel constructor already invokes Init() internally;
    // calling Init() again fails with "Topic already exists".
    // DeepRobotics factory stack requires BOTH /GOAL_GLOBAL (astar_node) and
    // /GOAL_PLANNER (localPlanner) to receive the target PoseStamped.
    DrDDSClientChannel<drdds::srv::PoseStampedToInt32_RequestPubSubType,
                       drdds::srv::PoseStampedToInt32_ResponsePubSubType>
        global_client("/GOAL_GLOBAL", "", 0);
    DrDDSClientChannel<drdds::srv::PoseStampedToInt32_RequestPubSubType,
                       drdds::srv::PoseStampedToInt32_ResponsePubSubType>
        planner_client("/GOAL_PLANNER", "", 0);

    bool g_matched = global_client.mWriteListener_.wait_for_match(3000);
    bool p_matched = planner_client.mWriteListener_.wait_for_match(3000);
    if (!g_matched && !p_matched) {
      std::cout << "{\"ok\":false,\"error\":\"/GOAL_GLOBAL and /GOAL_PLANNER not matched within 3s\"}\n"
                << std::flush;
      return 1;
    }

    drdds::srv::PoseStampedToInt32_Request req;
    req.pose().header().frame_id("map");
    req.pose().header().stamp(DrDDSManager::Now(false));
    req.pose().pose().position().x(x);
    req.pose().pose().position().y(y);
    req.pose().pose().position().z(0.0);
    req.pose().pose().orientation().x(0.0);
    req.pose().pose().orientation().y(0.0);
    req.pose().pose().orientation().z(std::sin(yaw * 0.5));
    req.pose().pose().orientation().w(std::cos(yaw * 0.5));

    drdds::srv::PoseStampedToInt32_Response g_res;
    drdds::srv::PoseStampedToInt32_Response p_res;
    bool g_ok = g_matched && global_client.Call(req, g_res, 4000);
    bool p_ok = p_matched && planner_client.Call(req, p_res, 4000);
    bool call_ok = (mode_val == 0) ? p_ok : (g_ok && p_ok);
    std::cout << "{\"ok\":" << (call_ok ? "true" : "false")
              << ",\"global_ok\":" << (g_ok ? "true" : "false")
              << ",\"global_result\":" << (g_res.result() ? "true" : "false")
              << ",\"planner_ok\":" << (p_ok ? "true" : "false")
              << ",\"planner_result\":" << (p_res.result() ? "true" : "false")
              << ",\"x\":" << x << ",\"y\":" << y << ",\"yaw\":" << yaw
              << ",\"mode\":" << mode_val << "}\n"
              << std::flush;
    return call_ok ? 0 : 1;
  }

  std::cout << "{\"ok\":false,\"error\":\"unknown command\"}\n";
  return 2;
}
