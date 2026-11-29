#!/usr/bin/env python3
"""山猫 M20 Pro 底盘控制协议桥接节点：Twist (/cmd_vel) -> drdds/msg/NavCmd (/NAV_CMD)。

Chassis velocity protocol bridge for DeepRobotics Lynx M20 Pro:
  Subscribes to planar `geometry_msgs/msg/Twist` (`/cmd_vel`) from `closed_loop_controller`
  and publishes `drdds/msg/NavCmd` (`/NAV_CMD`) at a fixed 10-20 Hz rate.

核心特性 / Key Features:
  - 定时 10-20 Hz 发布（默认 20 Hz），输入超时（默认 0.40 s < 官方 500 ms）自动归零。
  - 官方步态死区适配（《运动控制(ROS2)》V1.1.7+）:
      敏捷-平地 0x3002: |vx|>=0.15, |vy|>=0.25, |vyaw|>=0.35
      敏捷-楼梯 0x3003: |vx|>=0.15, |vy|>=0.30, |vyaw|>=0.40
    支持订阅 /MOTION_INFO 自动识别当前步态，或按参数 default_gait 指定。
  - 限幅 + 变化率限制 (slew-rate limiting) + NaN/Inf 防护。
  - 软/硬急停监听：订阅 /MOTION_INFO、/MOTION_STATE 与 /HES_STATUS，异常或非 RL(17) 时归零。
  - 空跑开关 (`dryrun=true`)：仅发布至 `/cmd_vel_dryrun`，绝不向 `/NAV_CMD` 下发任何速度。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

try:
    from drdds.msg import MotionInfo, MotionState, NavCmd, StdMsgInt32
    DRDDS_AVAILABLE = True
except ImportError:
    MotionInfo = None
    MotionState = None
    NavCmd = None
    StdMsgInt32 = None
    DRDDS_AVAILABLE = False


# 山猫 M20 Pro 官方步态编码与运动状态常量
GAIT_STANDARD_BASIC = 0x1001
GAIT_STANDARD_STAIR = 0x1003
GAIT_AGILE_FLAT = 0x3002
GAIT_AGILE_STAIR = 0x3003

STATE_IDLE = 0
STATE_STAND = 1
STATE_SOFT_ESTOP = 2
STATE_DAMPING = 3
STATE_LIE_DOWN = 4
STATE_RL_CONTROL = 17

# 官方 V1.1.7+ 各步态有效速度死区 (m/s, m/s, rad/s)
GAIT_DEADZONES = {
    GAIT_STANDARD_BASIC: (0.20, 0.35, 0.50),
    GAIT_STANDARD_STAIR: (0.15, 0.30, 0.40),
    GAIT_AGILE_FLAT: (0.15, 0.25, 0.35),
    GAIT_AGILE_STAIR: (0.15, 0.30, 0.40),
}


def select_gait_deadzones(gait_code, default_gait="stair"):
    """根据当前步态码返回 (dz_x, dz_y, dz_yaw)；未知时按 default_gait 回退。"""
    if gait_code in GAIT_DEADZONES:
        return GAIT_DEADZONES[gait_code]
    if str(default_gait).lower() in ("flat", "0x3002", "12290"):
        return GAIT_DEADZONES[GAIT_AGILE_FLAT]
    return GAIT_DEADZONES[GAIT_AGILE_STAIR]


def apply_deadzone(value, deadzone, stop_epsilon, max_abs, mode="lift"):
    """对单轴速度执行 NaN 保护、死区适配与幅值限幅。

    Args:
      value: 原始期望速度。
      deadzone: M20 当前步态该轴最小有效起动速度。
      stop_epsilon: 判定为“停车/零指令”的微幅阈值（小于该值直接归零）。
      max_abs: 该轴安全上限（正数）。
      mode: "lift" 将 [stop_epsilon, deadzone) 抬升至 deadzone；"zero" 将死区内清零。
    """
    if not math.isfinite(value) or max_abs <= 0.0:
        return 0.0
    abs_v = abs(value)
    if abs_v < max(0.0, stop_epsilon):
        return 0.0
    sign = 1.0 if value >= 0.0 else -1.0
    if abs_v < deadzone:
        if mode == "lift":
            abs_v = min(deadzone, max_abs)
        else:
            return 0.0
    return sign * min(abs_v, max_abs)


def apply_rate_limit(current, target, max_rate, dt):
    """单轴变化率限制（目标归零且 current 同号时同样平滑或立即归零由调用方决定）。"""
    if not math.isfinite(target):
        return 0.0
    if max_rate <= 0.0 or dt <= 0.0:
        return target
    max_delta = max_rate * dt
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + math.copysign(max_delta, delta)


def _extract_motion_info_state_gait(msg):
    """兼容不同字段命名（motion_state / state / data）读取 MotionInfo 中的状态与步态。"""
    state_val = None
    gait_val = None
    data = getattr(msg, "data", None)
    if data is None:
        return state_val, gait_val

    for attr in ("motion_state", "state_data", "motion_state_data"):
        sub = getattr(data, attr, None)
        if sub is not None and hasattr(sub, "state"):
            state_val = int(sub.state)
            break
    if state_val is None and hasattr(data, "state"):
        state_val = int(data.state)

    sub_gait = getattr(data, "gait", None)
    if sub_gait is not None:
        gait_val = int(sub_gait.gait) if hasattr(sub_gait, "gait") else int(sub_gait)

    return state_val, gait_val


class TwistToNavCmdBridge(Node):
    """将 closed_loop_controller 的 /cmd_vel 安全桥接至 M20 /NAV_CMD 的 ROS 2 节点。"""

    def __init__(self):
        super().__init__("twist_to_nav_cmd_bridge")

        self.cmd_vel_topic = str(self.declare_parameter("cmd_vel_topic", "/cmd_vel").value)
        self.nav_cmd_topic = str(self.declare_parameter("nav_cmd_topic", "/NAV_CMD").value)
        self.dryrun_topic = str(self.declare_parameter("dryrun_topic", "/cmd_vel_dryrun").value)
        self.motion_info_topic = str(self.declare_parameter("motion_info_topic", "/MOTION_INFO").value)
        self.motion_state_topic = str(self.declare_parameter("motion_state_topic", "/MOTION_STATE").value)
        self.hes_status_topic = str(self.declare_parameter("hes_status_topic", "/HES_STATUS").value)

        self.dryrun = bool(self.declare_parameter("dryrun", True).value)
        self.publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 20.0).value)
        self.cmd_timeout_sec = float(self.declare_parameter("cmd_timeout_sec", 0.40).value)
        self.default_gait = str(self.declare_parameter("default_gait", "stair").value)
        self.deadzone_mode = str(self.declare_parameter("deadzone_mode", "lift").value)
        self.stop_epsilon_xy = float(self.declare_parameter("stop_epsilon_xy", 0.03).value)
        self.stop_epsilon_yaw = float(self.declare_parameter("stop_epsilon_yaw", 0.05).value)
        self.require_rl_state = bool(self.declare_parameter("require_rl_state", True).value)

        # 安全速度上限（注意需 >= 目标步态死区，否则该轴永远无法起动）
        self.max_vx = float(self.declare_parameter("max_vx", 0.45).value)
        self.max_vy = float(self.declare_parameter("max_vy", 0.35).value)
        self.max_vyaw = float(self.declare_parameter("max_vyaw", 0.65).value)

        # 变化率上限 (m/s^2, rad/s^2)
        self.max_acc_x = float(self.declare_parameter("max_acc_x", 1.0).value)
        self.max_acc_y = float(self.declare_parameter("max_acc_y", 0.8).value)
        self.max_acc_yaw = float(self.declare_parameter("max_acc_yaw", 1.5).value)

        self.latest_cmd = (0.0, 0.0, 0.0)
        self.last_cmd_mono = 0.0
        self.has_cmd = False

        self.current_out = (0.0, 0.0, 0.0)
        self.last_tick_mono = time.monotonic()
        self.frame_seq = 0

        self.motion_state = None
        self.active_gait = None
        self.soft_estop_active = False
        self.hard_estop_active = False

        self.cmd_sub = self.create_subscription(
            Twist, self.cmd_vel_topic, self._cmd_callback, 10
        )
        self.dryrun_pub = self.create_publisher(Twist, self.dryrun_topic, 10)

        self.nav_cmd_pub = None
        if DRDDS_AVAILABLE:
            reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            if not self.dryrun:
                self.nav_cmd_pub = self.create_publisher(NavCmd, self.nav_cmd_topic, reliable_qos)
            self.motion_info_sub = self.create_subscription(
                MotionInfo, self.motion_info_topic, self._motion_info_callback, qos_profile_sensor_data
            )
            self.motion_state_sub = self.create_subscription(
                MotionState, self.motion_state_topic, self._motion_state_callback, qos_profile_sensor_data
            )
            self.hes_sub = self.create_subscription(
                StdMsgInt32, self.hes_status_topic, self._hes_callback, qos_profile_sensor_data
            )
        elif not self.dryrun:
            raise RuntimeError(
                "drdds message package is not available; cannot publish /NAV_CMD. "
                "Build src/drdds or run with dryrun:=true."
            )

        period = 1.0 / max(1.0, self.publish_rate_hz)
        self.timer = self.create_timer(period, self._on_timer)
        self.get_logger().info(
            f"TwistToNavCmdBridge ready: in='{self.cmd_vel_topic}', "
            f"out='{'DRYRUN:' + self.dryrun_topic if self.dryrun else self.nav_cmd_topic}', "
            f"rate={self.publish_rate_hz:.1f}Hz, timeout={self.cmd_timeout_sec:.2f}s, "
            f"default_gait={self.default_gait}, limits=({self.max_vx:.2f}, {self.max_vy:.2f}, {self.max_vyaw:.2f})"
        )

    def _cmd_callback(self, msg):
        vx, vy, vyaw = float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vyaw)):
            self.get_logger().warning("Received non-finite /cmd_vel; forcing zero output", throttle_duration_sec=1.0)
            self.latest_cmd = (0.0, 0.0, 0.0)
            return
        self.latest_cmd = (vx, vy, vyaw)
        self.last_cmd_mono = time.monotonic()
        self.has_cmd = True

    def _motion_info_callback(self, msg):
        state_val, gait_val = _extract_motion_info_state_gait(msg)
        if state_val is not None:
            self.motion_state = state_val
            if state_val == STATE_SOFT_ESTOP:
                self.soft_estop_active = True
            elif state_val == STATE_RL_CONTROL:
                self.soft_estop_active = False
        if gait_val is not None and gait_val != 0:
            self.active_gait = gait_val

    def _motion_state_callback(self, msg):
        data = getattr(msg, "data", None)
        if data is None or not hasattr(data, "state"):
            return
        state_val = int(data.state)
        self.motion_state = state_val
        if state_val == STATE_SOFT_ESTOP:
            self.soft_estop_active = True
            self.get_logger().error(
                "Soft E-stop (state=2) observed on /MOTION_STATE! Zeroing /NAV_CMD.",
                throttle_duration_sec=1.0,
            )
        elif state_val == STATE_RL_CONTROL:
            self.soft_estop_active = False

    def _hes_callback(self, msg):
        triggered = int(msg.data) != 0
        if triggered and not self.hard_estop_active:
            self.get_logger().error("Hardware E-stop (/HES_STATUS=1) triggered! Zeroing /NAV_CMD.")
        self.hard_estop_active = triggered

    def _compute_safe_command(self, now_mono):
        dt = max(0.0, min(0.5, now_mono - self.last_tick_mono))
        self.last_tick_mono = now_mono

        # 1. 硬/软急停或非 RL 控制状态：立即归零（不走斜坡）
        if self.hard_estop_active or self.soft_estop_active:
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().warning(
                "E-stop active (hard=%s, soft=%s); publishing zero velocity"
                % (self.hard_estop_active, self.soft_estop_active),
                throttle_duration_sec=2.0,
            )
            return self.current_out

        if self.require_rl_state and self.motion_state is not None and self.motion_state != STATE_RL_CONTROL:
            self.current_out = (0.0, 0.0, 0.0)
            self.get_logger().warning(
                f"Robot motion_state={self.motion_state} != RL(17); holding zero velocity",
                throttle_duration_sec=2.0,
            )
            return self.current_out

        # 2. 输入超时看门狗：立即归零
        if not self.has_cmd or (now_mono - self.last_cmd_mono) > self.cmd_timeout_sec:
            self.current_out = (0.0, 0.0, 0.0)
            return self.current_out

        # 3. 步态死区适配 + 安全限幅
        dz_x, dz_y, dz_yaw = select_gait_deadzones(self.active_gait, self.default_gait)
        raw_x, raw_y, raw_yaw = self.latest_cmd
        tgt_x = apply_deadzone(raw_x, dz_x, self.stop_epsilon_xy, self.max_vx, self.deadzone_mode)
        tgt_y = apply_deadzone(raw_y, dz_y, self.stop_epsilon_xy, self.max_vy, self.deadzone_mode)
        tgt_yaw = apply_deadzone(raw_yaw, dz_yaw, self.stop_epsilon_yaw, self.max_vyaw, self.deadzone_mode)

        # 4. 变化率限制（目标为 0 时直接归零保证迅速制动）
        out_x = 0.0 if tgt_x == 0.0 else apply_rate_limit(self.current_out[0], tgt_x, self.max_acc_x, dt)
        out_y = 0.0 if tgt_y == 0.0 else apply_rate_limit(self.current_out[1], tgt_y, self.max_acc_y, dt)
        out_yaw = 0.0 if tgt_yaw == 0.0 else apply_rate_limit(self.current_out[2], tgt_yaw, self.max_acc_yaw, dt)

        self.current_out = (out_x, out_y, out_yaw)
        return self.current_out

    def _on_timer(self):
        vx, vy, vyaw = self._compute_safe_command(time.monotonic())

        if self.dryrun:
            twist = Twist()
            twist.linear.x = float(vx)
            twist.linear.y = float(vy)
            twist.angular.z = float(vyaw)
            self.dryrun_pub.publish(twist)
            return

        if self.nav_cmd_pub is not None:
            self.frame_seq += 1
            now_msg = self.get_clock().now().to_msg()
            msg = NavCmd()
            msg.header.frame_id = self.frame_seq
            msg.header.timestamp.sec = int(now_msg.sec)
            msg.header.timestamp.nsec = int(now_msg.nanosec)
            msg.data.x_vel = float(vx)
            msg.data.y_vel = float(vy)
            msg.data.yaw_vel = float(vyaw)
            self.nav_cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TwistToNavCmdBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            # 退出前补发一帧零速度确保底盘平稳停机
            if not node.dryrun and node.nav_cmd_pub is not None:
                zero = NavCmd()
                node.nav_cmd_pub.publish(zero)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
