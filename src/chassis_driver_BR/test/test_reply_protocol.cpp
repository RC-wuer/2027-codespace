#include "reply_protocol.hpp"
#include <array>
#include <iostream>

int main()
{
  const std::array<uint8_t, 5> reply{0x55, 0xAA, 0x00, 0x0A, 0x0D};
  const std::array<uint8_t, 5> reversed_tail{0x55, 0xAA, 0x00, 0x0D, 0x0A};
  const std::array<uint8_t, 5> success{0x55, 0xAA, 0x01, 0x0A, 0x0D};
  const std::array<uint8_t, 5> tx_header{0xAA, 0x55, 0x00, 0x0A, 0x0D};
  using chassis_driver_br::is_reply_frame;
  if (!is_reply_frame(reply.data(), reply.size()) ||
    !is_reply_frame(success.data(), success.size()) ||
    is_reply_frame(reversed_tail.data(), reversed_tail.size()) ||
    is_reply_frame(tx_header.data(), tx_header.size()))
  {
    std::cerr << "BR reply protocol mismatch\n";
    return 1;
  }
  for (std::size_t size = 0; size < reply.size(); ++size) {
    if (is_reply_frame(reply.data(), size)) {
      return 2;
    }
  }
  return 0;
}
