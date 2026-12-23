// Native DrDDS CLI helper for DeepRobotics M20 Pro factory navigation (runs on NOS 10.21.31.106)
// Must be invoked with sudo so FastDDS SHM segments owned by root services are accessible.
// Subcommands:
//   m20_v0_goal_cli goal <x> <y> <yaw_rad> [planner_mode:0|1] [is_via:0|1] [max_speed_x]
//   m20_v0_goal_cli setparam <planner_mode:0|1> [is_via:0|1] [max_speed_x]
//   m20_v0_goal_cli cancel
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
#include "drdds/srv/set_param.h"
#include "drdds/srv/set_paramPubSubTypes.h"

static void publish_planner_mode(int mode_val) {
  DrDDSChannel<drdds::msg::StdMsgInt32PubSubType> pub("/planner_mode", 0, false, "rt");
  drdds::msg::StdMsgInt32 msg;
  msg.value(mode_val);
  for (int i = 0; i < 4; ++i) {
    pub.Write(&msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
  }
}

static bool call_set_param(int mode_val, bool is_via, double max_speed_x, bool& is_success_out) {
  // Factory defaults from /opt/robot/share/planner/config/localplanner.yaml
  DrDDSClientChannel<drdds::srv::SetParam_RequestPubSubType,
                     drdds::srv::SetParam_ResponsePubSubType>
      param_client("/set_service", "", 0);
  if (!param_client.mWriteListener_.wait_for_match(2000)) {
    is_success_out = false;
    return false;
  }

  drdds::srv::SetParam_Request req;
  // directLine_mode: true = 直线导航, false = 自主避障导航 (Hybrid A* + DWA)
  req.directLine_mode(mode_val == 0);
  req.maxSpeedX(max_speed_x > 0.1 ? max_speed_x : 1.5);
  req.maxSpeedY(0.6);
  req.maxTheta(1.0);
  req.barking_deceleration(1.0);
  req.xy_tolerance(0.1);
  req.yaw_tolerance(0.1);
  req.stop_distance(0.7);
  req.judge_close(is_via ? 1.0 : 0.0);
  req.backward_mode(0.0);
  req.dl_min_yaw(0.7);
  req.dl_min_x(0.25);
  req.dl_min_y(0.25);
  req.dl_line_yaw_min(0.2);

  drdds::srv::SetParam_Response res;
  bool ok = param_client.Call(req, res, 3000);
  is_success_out = ok && res.is_success();
  return ok;
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "{\"ok\":false,\"error\":\"usage: goal <x> <y> <yaw> [mode] [is_via] [max_vx] | setparam <mode> [is_via] [max_vx] | cancel | check\"}\n";
    return 2;
  }

  std::string cmd = argv[1];
  DrDDSManager::Init(0);

  if (cmd == "check") {
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    std::cout << "{\"ok\":true,\"drdds\":\"initialized\"}\n" << std::flush;
    return 0;
  }

  if (cmd == "setparam") {
    int mode_val = (argc >= 3) ? std::atoi(argv[2]) : 1;
    bool is_via = (argc >= 4) ? (std::atoi(argv[3]) != 0) : false;
    double max_vx = (argc >= 5) ? std::atof(argv[4]) : 1.5;
    bool is_succ = false;
    bool ok = call_set_param(mode_val, is_via, max_vx, is_succ);
    publish_planner_mode(mode_val);
    std::cout << "{\"ok\":" << (ok ? "true" : "false")
              << ",\"is_success\":" << (is_succ ? "true" : "false")
              << ",\"mode\":" << mode_val
              << ",\"is_via\":" << (is_via ? "true" : "false") << "}\n"
              << std::flush;
    return ok ? 0 : 1;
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
      std::cout << "{\"ok\":false,\"error\":\"usage: goal <x> <y> <yaw> [mode] [is_via] [max_vx]\"}\n";
      return 2;
    }
    double x = std::atof(argv[2]);
    double y = std::atof(argv[3]);
    double yaw = std::atof(argv[4]);
    int mode_val = (argc >= 6) ? std::atoi(argv[5]) : 1;
    bool is_via = (argc >= 7) ? (std::atoi(argv[6]) != 0) : false;
    double max_vx = (argc >= 8) ? std::atof(argv[7]) : 1.5;

    // 1. 先通过 /set_service 同步设置 localPlanner 的 directLine_mode & judge_close 等原厂参数
    bool param_succ = false;
    bool param_ok = call_set_param(mode_val, is_via, max_vx, param_succ);
    publish_planner_mode(mode_val);

    // 2. 同步下发目标到 /GOAL_GLOBAL (astar_node) 与 /GOAL_PLANNER (localPlanner)
    DrDDSClientChannel<drdds::srv::PoseStampedToInt32_RequestPubSubType,
                       drdds::srv::PoseStampedToInt32_ResponsePubSubType>
        global_client("/GOAL_GLOBAL", "", 0);
    DrDDSClientChannel<drdds::srv::PoseStampedToInt32_RequestPubSubType,
                       drdds::srv::PoseStampedToInt32_ResponsePubSubType>
        planner_client("/GOAL_PLANNER", "", 0);

    bool g_matched = global_client.mWriteListener_.wait_for_match(2500);
    bool p_matched = planner_client.mWriteListener_.wait_for_match(2500);
    if (!g_matched && !p_matched) {
      std::cout << "{\"ok\":false,\"error\":\"/GOAL_GLOBAL and /GOAL_PLANNER not matched within 2.5s\"}\n"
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
              << ",\"param_ok\":" << (param_ok ? "true" : "false")
              << ",\"param_success\":" << (param_succ ? "true" : "false")
              << ",\"global_ok\":" << (g_ok ? "true" : "false")
              << ",\"global_result\":" << (g_res.result() ? "true" : "false")
              << ",\"planner_ok\":" << (p_ok ? "true" : "false")
              << ",\"planner_result\":" << (p_res.result() ? "true" : "false")
              << ",\"x\":" << x << ",\"y\":" << y << ",\"yaw\":" << yaw
              << ",\"mode\":" << mode_val
              << ",\"is_via\":" << (is_via ? "true" : "false") << "}\n"
              << std::flush;
    return call_ok ? 0 : 1;
  }

  std::cout << "{\"ok\":false,\"error\":\"unknown command\"}\n" << std::flush;
  return 2;
}
