#pragma once

#include <stdint.h>

// ============================================================================
// 3-Channel IR Line Sensor Array & Pure Pattern Decoder
//
// Bit layout: bit0 = LEFT, bit1 = CENTER, bit2 = RIGHT.
// Pure decoding functions have zero Arduino dependencies and are unit-tested
// on the host via test/test_control_logic.cpp.
// ============================================================================

enum class JunctionDir : uint8_t {
  None = 0,
  Left,
  Right
};

namespace IrDecoder {

// Maps 3-bit sensor state to steering error in [-1.0, +1.0]:
//   Negative => line is to the LEFT  -> steer left  (leftSpeed < rightSpeed)
//   Zero     => centered / ambiguous
//   Positive => line is to the RIGHT -> steer right (leftSpeed > rightSpeed)
inline float computeLineError(uint8_t bits) {
  const bool l = (bits & 0b001) != 0;
  const bool c = (bits & 0b010) != 0;
  const bool r = (bits & 0b100) != 0;

  if (l && !c && !r) return -1.0f;
  if (l &&  c && !r) return -0.5f;
  if (!l && c && !r) return  0.0f;
  if (!l && c &&  r) return  0.5f;
  if (!l && !c && r) return  1.0f;
  return 0.0f;
}

// Early junction latching with left-hand priority (v4_finalir):
//   L+C (0b011), L+R (0b101), or L+C+R (0b111) -> Left
//   C+R (0b110)                                -> Right
inline JunctionDir classifyJunction(uint8_t bits) {
  if (bits == 0b011 || bits == 0b101 || bits == 0b111) {
    return JunctionDir::Left;
  }
  if (bits == 0b110) {
    return JunctionDir::Right;
  }
  return JunctionDir::None;
}

inline bool isCenteredOnly(uint8_t bits) { return bits == 0b010; }
inline bool isLineLost(uint8_t bits)     { return bits == 0b000; }

}  // namespace IrDecoder

class IrArray {
 public:
  IrArray(int leftPin, int centerPin, int rightPin, int activeState = 1);

  void begin();
  uint8_t readBits() const;

 private:
  int leftPin_;
  int centerPin_;
  int rightPin_;
  int activeState_;
};
