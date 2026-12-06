#pragma once

// HID report maps, for gamepads. Freestanding C++17: no NimBLE, no Arduino, no
// FreeRTOS, so the parser and the decoder are host-testable against real
// descriptor bytes.
//
// The existing BleKeyboardHost decodes KEYBOARD reports, where the layout is
// fixed by the boot protocol: one modifier byte, one reserved, six keycodes.
// A gamepad has no such agreement. Every pad lays its buttons, hat and axes out
// differently and the only thing that says where they are is the HID report
// DESCRIPTOR the device publishes. So this parses the descriptor into a
// `GamepadLayout` of bit offsets, and the decoder reads a report through it.
//
// That split is what makes a pad we have never seen work without a per-device
// table. It is also what makes it testable: the descriptor is bytes, the layout
// is numbers, and neither needs a radio.

#include <cstddef>
#include <cstdint>

namespace freeink {

// Sixteen buttons and four axes, which is what PLAN.md's GamepadState asks for
// and comfortably covers a Stadia or an Xbox pad.
constexpr uint8_t kMaxGamepadButtons = 16;
constexpr uint8_t kMaxGamepadAxes = 4;

// The axes, in the order the layout stores them. X/Y are the left stick and
// Z/Rz the right on every pad we care about; naming them by HID usage rather
// than by "left"/"right" keeps the parser honest about what the descriptor
// actually said.
enum GamepadAxis : uint8_t {
  AxisX = 0,
  AxisY = 1,
  AxisZ = 2,
  AxisRz = 3,
};

// One field's position in a report. `bitSize` of 0 means "not present", which
// is the only absent marker: a present field always has a size.
struct HidField {
  uint16_t bitOffset = 0;
  uint8_t bitSize = 0;
  // The descriptor's declared range, needed to centre an axis and to read a
  // hat. Signed because a descriptor may declare -127..127.
  int32_t logicalMin = 0;
  int32_t logicalMax = 0;

  bool present() const { return bitSize != 0; }
};

struct GamepadLayout {
  bool valid = false;
  // The report id the gamepad's Input report carries, or 0 when the descriptor
  // declared none. A report arriving with a different id is not this layout's
  // and the decoder refuses it -- which is what keeps a pad that also publishes
  // a keyboard or a consumer report from being read as axes.
  uint8_t reportId = 0;
  // Total bits the gamepad's Input report occupies, so a short report can be
  // refused rather than read past.
  uint16_t reportBits = 0;

  uint8_t buttonCount = 0;
  HidField buttons[kMaxGamepadButtons];
  HidField axes[kMaxGamepadAxes];
  HidField hat;
};

// Eight directions clockwise from up, or kHatNeutral. A gamepad's hat is
// reported as a value in its own logical range, and the ranges differ: a 0..7
// hat with 8 as neutral, a 1..8 hat with 0 as neutral, and a 0..7 hat with 15
// as neutral all exist. The decoder normalises to this.
constexpr int8_t kHatNeutral = -1;
constexpr int8_t kHatUp = 0;
constexpr int8_t kHatUpRight = 1;
constexpr int8_t kHatRight = 2;
constexpr int8_t kHatDownRight = 3;
constexpr int8_t kHatDown = 4;
constexpr int8_t kHatDownLeft = 5;
constexpr int8_t kHatLeft = 6;
constexpr int8_t kHatUpLeft = 7;

struct GamepadState {
  // Bit n is button n+1 as the descriptor numbered them.
  uint16_t buttons = 0;
  int8_t hat = kHatNeutral;
  // Centred and scaled to kAxisMin..kAxisMax whatever the descriptor's own range
  // was, so an app never learns whether a pad reports 0..255 or -127..127.
  int16_t axes[kMaxGamepadAxes] = {0, 0, 0, 0};
};

// SYMMETRIC on purpose: |min| == |max|, so centre is exactly 0 and a stick
// pushed fully one way reads the same magnitude as fully the other. An
// asymmetric range (-512..511, the natural 10-bit one) makes "fully left"
// numerically larger than "fully right", which turns up as a pad that steers
// slightly harder in one direction and is maddening to diagnose.
constexpr int16_t kAxisMax = 511;
constexpr int16_t kAxisMin = -kAxisMax;

// Parse a HID report descriptor and fill `out` with the first Gamepad or
// Joystick Input report it describes.
//
// Returns false when the descriptor holds no gamepad, is malformed, or ends
// mid-item. A false return leaves `out.valid` false and nothing else is
// promised.
//
// Deliberately tolerant about everything that does not change where the bits
// are: unknown usage pages, vendor collections, Output and Feature reports,
// padding. A descriptor from a real pad is full of all four, and a parser that
// refused them would work on the synthetic test case and nothing else.
bool parseGamepadReportMap(const uint8_t* descriptor, size_t length, GamepadLayout& out);

// Read one Input report through `layout`.
//
// `reportId` is the id the transport knows the report by (0 when the descriptor
// declared none), and `data`/`length` are the report PAYLOAD -- without the id
// byte. Returns false when the layout is invalid, the id is not this layout's,
// or the payload is shorter than the layout needs.
bool decodeGamepadReport(const GamepadLayout& layout, uint8_t reportId, const uint8_t* data, size_t length,
                         GamepadState& out);

// Apply a centred deadzone to one axis value in the kAxisMin..kAxisMax range. Values
// inside `deadzone` of centre become 0; the rest is rescaled so the usable
// range still reaches the ends rather than jumping at the edge of the zone.
int16_t applyAxisDeadzone(int16_t value, int16_t deadzone);

// The hat and the left stick both drive a D-pad, which is PLAN.md's rule. This
// is that merge, in one place so the app does not do it twice: the hat wins
// when it is not neutral, otherwise the stick's X/Y are thresholded.
struct DirectionPad {
  bool up = false;
  bool down = false;
  bool left = false;
  bool right = false;
};

DirectionPad directionsFrom(const GamepadState& state, int16_t deadzone);

}  // namespace freeink
