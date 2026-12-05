#pragma once

#include <array>
#include <cstdint>

namespace can_interface
{

struct CanFrame
{
  uint32_t can_id{0};                    // 报文 ID
  uint8_t dlc{8};                        // 数据长度
  std::array<uint8_t, 8> data{};         // 数据字节
};

}  // namespace can_interface
