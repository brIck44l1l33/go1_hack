// Разбор пульта Unitree из LowState.wirelessRemote (40 байт, xRockerBtnDataStruct).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace go1_control
{

struct RemoteState
{
  uint16_t buttons = 0;
  float lx = 0.F;  // левый стик вправо +
  float rx = 0.F;  // правый стик вправо +
  float ry = 0.F;  // правый стик вверх +
  float ly = 0.F;  // левый стик вверх +
};

RemoteState parse_remote(const std::array<uint8_t, 40> & raw);

// Имена: R1 L1 start select R2 L2 F1 F2 A B X Y up right down left.
// Пустой список или "none" -> 0 (комбинация отключена). Неизвестное имя -> исключение.
uint16_t button_mask(const std::vector<std::string> & names);

inline bool combo_pressed(uint16_t buttons, uint16_t mask)
{
  return mask != 0 && (buttons & mask) == mask;
}

}  // namespace go1_control
