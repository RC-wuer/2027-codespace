#pragma once

#include <cstdint>

// ============================================================
// Error node IDs
// ============================================================
constexpr int8_t NODE_BRIDGE          = 0;
constexpr int8_t NODE_STM32           = 1;
constexpr int8_t NODE_VISION_CONTROL  = 2;
constexpr int8_t NODE_KFS_LOCATER     = 3;
constexpr int8_t NODE_KFS_WATCHDOG    = 4;

// ============================================================
// Error codes
// ============================================================
constexpr int8_t ERR_NO_CAMERA_INFO     = 0;
constexpr int8_t ERR_CAMERA_INFO_INVALID = 1;
constexpr int8_t ERR_NO_IMAGE           = 2;
constexpr int8_t ERR_IMAGE_BLANK        = 3;
constexpr int8_t ERR_DETECTION_FAILED   = 4;
constexpr int8_t ERR_POSE_INVALID       = 5;
constexpr int8_t ERR_SYSTEM_OVERLOAD    = 6;
