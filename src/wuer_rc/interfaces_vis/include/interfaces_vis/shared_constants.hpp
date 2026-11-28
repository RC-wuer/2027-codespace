#pragma once

#include <cstdint>

namespace interfaces_vis::constants
{

// ============================================================================
// Topic Names — 跨 package 共享的话题名
// ============================================================================
namespace topic
{
constexpr auto VIS_CONTROL        = "/vis_control";
constexpr auto CONTROL_CALLBACK   = "/control_callback";
constexpr auto LIGHT              = "/light";
constexpr auto STM32              = "/stm32";
constexpr auto BRIDGE_STM32       = "/bridge/stm32";
constexpr auto SIMPLE_CMD_VEL     = "/simple_cmd_vel";
constexpr auto NAV_CMD_VEL        = "/nav_cmd_vel";
constexpr auto VISION_CMD_VEL     = "/vision_cmd_vel";
constexpr auto CAM_2K_IMAGE       = "/cam_2k_image";
constexpr auto CAM_2K_CAMERA_INFO = "/cam_2k/camera_info";
constexpr auto MAP                = "/task/field_map";
constexpr auto MAP_AREA1          = "/map/area1";
constexpr auto MAP_AREA2          = "/map/area2";
constexpr auto MAP_AREA3          = "/map/area3";
constexpr auto MAPPER_STATE       = "/mapper/state";
constexpr auto MAPPER_WAYPOINT    = "/mapper/waypoint";
constexpr auto MAPPER_R1_WAYPOINT = "/mapper/r1_waypoint";
constexpr auto MAPPER_DETAIL_PATH_AREA1            = "/mapper/detail_path_area1";
constexpr auto MAPPER_DETAIL_PATH_AREA2            = "/mapper/detail_path_area2";
constexpr auto MAPPER_DETAIL_PATH_AREA3            = "/mapper/detail_path_area3";
constexpr auto MAPPER_DETAIL_PATH_AREA1_TO_AREA2   = "/mapper/detail_path_area1_to_area2";
constexpr auto MAPPER_DETAIL_PATH_AREA2_TO_AREA3   = "/mapper/detail_path_area2_to_area3";
constexpr auto MAPPER_DETAIL_PATH_AREA3_TO_FINISH  = "/mapper/detail_path_area3_to_finish";
constexpr auto KFS_LOCATER_DEBUG_IMAGE = "/kfs_locater/debug_image";
constexpr auto MAIN_STOP_CONTROL       = "/main/stop_control";
}  // namespace topic

// ============================================================================
// Service Names
// ============================================================================
namespace service
{
constexpr auto NAVIGATE_WAYPOINT = "/navigation/navigate_waypoint";
constexpr auto MAPPER_SET_MAP    = "/mapper/set_map";
constexpr auto MAPPER_START_NAV  = "/mapper/start_nav";
constexpr auto MAPPER_ACTION_DONE = "/mapper/action_done";
constexpr auto ERROR_HANDLE      = "/error_handle";
constexpr auto LIGHT_SET         = "/light/set";
constexpr auto MANAGE_NODE       = "/manage_node";
constexpr auto SET_CHANNEL             = "/bridge/set_channel";
constexpr auto SET_VIS_CONTROL         = "/bridge/set_vis_control";
constexpr auto SEND_CONTROL_CALLBACK   = "/bridge/send_control_callback";
constexpr auto SET_STOP_CONTROL        = "/bridge/set_stop_control";
constexpr auto TRIGGER_ACTION          = "/mapper/trigger_action";
constexpr auto CANCEL_NAV              = "/mapper/cancel_nav";
constexpr auto SKIP_WAYPOINT           = "/mapper/skip_waypoint";
}  // namespace service

// ============================================================================
// CmdVelChannel — bridge 通道选择 (对应 VisControl.cmd_vel_channel)
// ============================================================================
enum class CmdVelChannel : int8_t
{
  NAV2   = 0,  // 使用 nav2 (/nav_cmd_vel)
  SIMPLE = 1,  // 使用 simple_movement (/simple_cmd_vel)
  STOP   = 2,  // 强制停止 (零速度)
  VISION = 3   // 使用 visual_servo (/vision_cmd_vel)
};

// ============================================================================
// ArmAction — 下位机机械臂动作 (对应 VisControl.arm_action)
// ============================================================================
enum class ArmAction : int8_t
{
  GRIP_UP_200   = 1,  // 抓取抬升 200mm
  GRIP_DOWN_200 = 2,  // 抓取下降 200mm
  GRAB_400      = 3,  // 抓取 400mm 块
  GRAB_WEAPON   = 4,  // 抓取武器
  RELEASE_BLOCK = 5   // 放置方块
};

// ============================================================================
// MoveZ — 上/下台阶 (对应 VisControl.move_z)
// ============================================================================
enum class MoveZ : int8_t
{
  UP   = 1,  // 上台阶
  DOWN = 2   // 下台阶
};

// ============================================================================
// ActionCode — 路径点动作码 (DetailPoints.action 字段)
// ============================================================================
enum class ActionCode : int8_t
{
  PASS_THROUGH   = 0,   // 路过点，无动作
  GRIPPER_UP     = 1,   // 夹爪上 200
  GRIPPER_DOWN   = 2,   // 夹爪下 200
  MOVE_Z_UP      = 3,   // 上台阶准备 (不发 arm)
  MOVE_Z_DOWN    = 4,   // 下台阶准备 (不发 arm)
  GRAB_400_BLOCK = 5,   // 抓 400 块
  GRAB_UP        = 6,   // 抓+上 (ack 后 move_z=1)
  GRAB_DOWN      = 7,   // 抓+下 (ack 后 move_z=2)
  PAUSE_WAIT     = 8,   // 暂停等待 (无导航，等 ack)
  GRAB_WEAPON    = 9,   // 抓武器
  RELEASE_BLOCK  = 10,  // 放方块
  CONNECT_R1     = 11,  // 挂载 R1
  CLIMB_R1       = 12,  // 爬上 R1
  SLEEP_90S      = 13,  // 睡眠 90 秒
};

// ============================================================================
// NavMode — 导航模式
// ============================================================================
enum class NavMode : int8_t
{
  NAV2   = 1,  // 使用 nav2
  SIMPLE = 2   // 使用 simple_movement (TF 驱动)
};

}  // namespace interfaces_vis::constants
