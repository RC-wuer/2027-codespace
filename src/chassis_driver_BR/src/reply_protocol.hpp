#pragma once
#include <cstddef>
#include <cstdint>

namespace chassis_driver_br
{
// RX tail differs from the TX tail. Source: supplied protocol manual and frame_probe.py.
inline bool is_reply_frame(const uint8_t * data, std::size_t size)
{
  return size >= 5 && data[0] == 0x55 && data[1] == 0xAA &&
         data[3] == 0x0A && data[4] == 0x0D;
}
}
