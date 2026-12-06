#include "go1_control/remote.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>

namespace go1_control
{

namespace
{

float read_float(const std::array<uint8_t, 40> & raw, size_t offset)
{
  float v = 0.F;
  std::memcpy(&v, raw.data() + offset, sizeof(v));  // little-endian, как на Jetson
  return std::isfinite(v) ? v : 0.F;
}

const char * const kButtons[16] = {
  "R1", "L1", "start", "select", "R2", "L2", "F1", "F2",
  "A", "B", "X", "Y", "up", "right", "down", "left"};

}  // namespace

RemoteState parse_remote(const std::array<uint8_t, 40> & raw)
{
  // head[2], btn (uint16), lx, rx, ry, L2, ly — float32.
  RemoteState s;
  s.buttons = static_cast<uint16_t>(raw[2] | (raw[3] << 8));
  s.lx = read_float(raw, 4);
  s.rx = read_float(raw, 8);
  s.ry = read_float(raw, 12);
  s.ly = read_float(raw, 20);
  return s;
}

uint16_t button_mask(const std::vector<std::string> & names)
{
  uint16_t mask = 0;
  for (const auto & name : names) {
    if (name == "none") {
      return 0;
    }
    bool found = false;
    for (int bit = 0; bit < 16; ++bit) {
      if (name == kButtons[bit]) {
        mask = static_cast<uint16_t>(mask | (1U << bit));
        found = true;
      }
    }
    if (!found) {
      throw std::invalid_argument("unknown remote button: " + name);
    }
  }
  return mask;
}

}  // namespace go1_control
