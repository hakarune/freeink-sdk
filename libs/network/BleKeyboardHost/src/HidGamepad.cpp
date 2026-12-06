#include "HidGamepad.h"

namespace freeink {

namespace {

// HID 1.11 item prefixes. The low two bits are the data size, bits 2-3 the
// type, and the top four the tag; this code matches on (prefix & 0xFC), which
// is tag+type with the size masked off.
constexpr uint8_t kSizeMask = 0x03;
constexpr uint8_t kItemMask = 0xFC;

// Main items
constexpr uint8_t kInput = 0x80;
constexpr uint8_t kOutput = 0x90;
constexpr uint8_t kFeature = 0xB0;
constexpr uint8_t kCollection = 0xA0;
constexpr uint8_t kEndCollection = 0xC0;
// Global items
constexpr uint8_t kUsagePage = 0x04;
constexpr uint8_t kLogicalMinimum = 0x14;
constexpr uint8_t kLogicalMaximum = 0x24;
constexpr uint8_t kReportSize = 0x74;
constexpr uint8_t kReportId = 0x84;
constexpr uint8_t kReportCount = 0x94;
// Local items
constexpr uint8_t kUsage = 0x08;
constexpr uint8_t kUsageMinimum = 0x18;
constexpr uint8_t kUsageMaximum = 0x28;

// Usage pages
constexpr uint32_t kPageGenericDesktop = 0x01;
constexpr uint32_t kPageButton = 0x09;

// Generic Desktop usages
constexpr uint32_t kUsageJoystick = 0x04;
constexpr uint32_t kUsageGamepad = 0x05;
constexpr uint32_t kUsageX = 0x30;
constexpr uint32_t kUsageY = 0x31;
constexpr uint32_t kUsageZ = 0x32;
constexpr uint32_t kUsageRx = 0x33;
constexpr uint32_t kUsageRy = 0x34;
constexpr uint32_t kUsageRz = 0x35;
constexpr uint32_t kUsageHatSwitch = 0x39;

// The Input main item's bit 0: 1 = Constant, which is padding and names no
// usage. Padding still occupies report bits, so it has to advance the offset.
constexpr uint8_t kInputConstant = 0x01;

// At most this many local usages between main items. A real descriptor lists
// one per field; the buttons come as a Usage Minimum/Maximum range instead.
constexpr int kMaxLocalUsages = 32;

// Unsigned item payload, little endian. HID allows 0, 1, 2 or 4 bytes.
uint32_t itemValue(const uint8_t* at, const uint8_t size) {
  uint32_t value = 0;
  for (uint8_t i = 0; i < size; ++i) value |= static_cast<uint32_t>(at[i]) << (8 * i);
  return value;
}

// Signed item payload, sign-extended from its declared width. Logical Minimum
// is routinely negative (-127, or -32768 on a 16-bit axis) and reading it
// unsigned turns a centred axis into one that is pinned at its maximum.
int32_t itemValueSigned(const uint8_t* at, const uint8_t size) {
  const uint32_t raw = itemValue(at, size);
  switch (size) {
    case 1:
      return static_cast<int8_t>(raw & 0xFF);
    case 2:
      return static_cast<int16_t>(raw & 0xFFFF);
    case 4:
      return static_cast<int32_t>(raw);
    default:
      return static_cast<int32_t>(raw);
  }
}

// Which axis slot a Generic Desktop usage fills, or -1.
//
// Rx and Ry map to Z and Rz, which is a deliberate flattening: pads disagree
// about which pair carries the right stick (Z/Rz on a Stadia, Rx/Ry on some
// others) and an app asking for "the other stick" should not have to care. The
// first of the pair to appear wins, so a pad declaring both keeps the one it
// declared first rather than the one later in the enum.
int axisSlotFor(const uint32_t usage) {
  switch (usage) {
    case kUsageX:
      return AxisX;
    case kUsageY:
      return AxisY;
    case kUsageZ:
    case kUsageRx:
      return AxisZ;
    case kUsageRz:
    case kUsageRy:
      return AxisRz;
    default:
      return -1;
  }
}

// Pull `bitSize` bits starting at `bitOffset` out of a little-endian report.
// Returns the raw unsigned value; the caller signs it against the field's
// declared range.
uint32_t readBits(const uint8_t* data, const size_t length, const uint16_t bitOffset, const uint8_t bitSize) {
  uint32_t value = 0;
  for (uint8_t i = 0; i < bitSize; ++i) {
    const uint16_t bit = static_cast<uint16_t>(bitOffset + i);
    const size_t byteIndex = bit / 8u;
    if (byteIndex >= length) break;
    if ((data[byteIndex] >> (bit % 8u)) & 1u) value |= (1u << i);
  }
  return value;
}

// The field's value as the descriptor means it: signed when it declared a
// negative minimum, unsigned otherwise.
int32_t fieldValue(const HidField& field, const uint8_t* data, const size_t length) {
  const uint32_t raw = readBits(data, length, field.bitOffset, field.bitSize);
  if (field.logicalMin >= 0 || field.bitSize >= 32) return static_cast<int32_t>(raw);
  // Sign-extend from bitSize.
  const uint32_t signBit = 1u << (field.bitSize - 1);
  if ((raw & signBit) == 0) return static_cast<int32_t>(raw);
  const uint32_t mask = (field.bitSize >= 32) ? 0xFFFFFFFFu : ((1u << field.bitSize) - 1u);
  return static_cast<int32_t>(raw | ~mask);
}

}  // namespace

bool parseGamepadReportMap(const uint8_t* descriptor, const size_t length, GamepadLayout& out) {
  out = GamepadLayout{};
  if (descriptor == nullptr || length == 0) return false;

  // Global item state, which persists across main items until changed.
  uint32_t usagePage = 0;
  int32_t logicalMin = 0;
  int32_t logicalMax = 0;
  uint32_t reportSize = 0;
  uint32_t reportCount = 0;
  uint32_t reportId = 0;

  // Local item state, cleared after every main item -- that clearing is in the
  // HID spec and forgetting it is why a parser starts attributing one field's
  // usages to the next one.
  uint32_t usages[kMaxLocalUsages];
  int usageCount = 0;
  uint32_t usageMin = 0;
  uint32_t usageMax = 0;
  bool haveUsageRange = false;

  // Whether we are inside a Gamepad or Joystick application collection. Only
  // fields in one of those are taken: a pad that also publishes a keyboard
  // collection must not have its keys read as buttons.
  int collectionDepth = 0;
  int gamepadDepth = -1;

  // The running bit position within the current report id. Each report id has
  // its own offset: a descriptor with three reports does not continue counting
  // from the end of the previous one.
  uint32_t bitPosition = 0;
  uint32_t currentReportId = 0;
  bool found = false;

  size_t at = 0;
  while (at < length) {
    const uint8_t prefix = descriptor[at];
    // Long items (prefix 0xFE) exist in the spec and in nothing we will meet.
    // Refused rather than skipped: guessing their length is how a parser walks
    // off into the middle of a field.
    if (prefix == 0xFE) return false;
    uint8_t size = prefix & kSizeMask;
    if (size == 3) size = 4;                    // the encoding is 0,1,2,4
    if (at + 1u + size > length) return false;  // ends mid-item
    const uint8_t* payload = descriptor + at + 1;
    const uint8_t item = prefix & kItemMask;

    switch (item) {
      case kUsagePage:
        usagePage = itemValue(payload, size);
        break;
      case kLogicalMinimum:
        logicalMin = itemValueSigned(payload, size);
        break;
      case kLogicalMaximum:
        logicalMax = itemValueSigned(payload, size);
        break;
      case kReportSize:
        reportSize = itemValue(payload, size);
        break;
      case kReportCount:
        reportCount = itemValue(payload, size);
        break;
      case kReportId: {
        reportId = itemValue(payload, size);
        // A new report id starts its own bit count.
        if (reportId != currentReportId) {
          currentReportId = reportId;
          bitPosition = 0;
        }
        break;
      }
      case kUsage:
        if (usageCount < kMaxLocalUsages) usages[usageCount++] = itemValue(payload, size);
        break;
      case kUsageMinimum:
        usageMin = itemValue(payload, size);
        haveUsageRange = true;
        break;
      case kUsageMaximum:
        usageMax = itemValue(payload, size);
        haveUsageRange = true;
        break;

      case kCollection: {
        ++collectionDepth;
        // An application collection whose usage is Gamepad or Joystick. The
        // usage was declared by the Usage item just before it.
        if (gamepadDepth < 0 && usagePage == kPageGenericDesktop && usageCount > 0) {
          const uint32_t usage = usages[usageCount - 1];
          if (usage == kUsageGamepad || usage == kUsageJoystick) gamepadDepth = collectionDepth;
        }
        usageCount = 0;
        haveUsageRange = false;
        break;
      }
      case kEndCollection:
        if (gamepadDepth == collectionDepth) gamepadDepth = -1;
        --collectionDepth;
        usageCount = 0;
        haveUsageRange = false;
        break;

      case kOutput:
      case kFeature:
        // Not an Input report, so it occupies no Input bits. Its locals are
        // still cleared.
        usageCount = 0;
        haveUsageRange = false;
        break;

      case kInput: {
        const uint8_t flags = size > 0 ? payload[0] : 0;
        const bool constant = (flags & kInputConstant) != 0;
        const uint32_t fieldBits = reportSize * reportCount;
        const bool inGamepad = gamepadDepth > 0;

        if (inGamepad && !constant && reportSize > 0 && reportCount > 0) {
          if (usagePage == kPageButton) {
            // Buttons come as a Usage Minimum/Maximum range, one bit each.
            const uint32_t count = reportCount;
            for (uint32_t i = 0; i < count && out.buttonCount < kMaxGamepadButtons; ++i) {
              HidField& button = out.buttons[out.buttonCount];
              button.bitOffset = static_cast<uint16_t>(bitPosition + i * reportSize);
              button.bitSize = static_cast<uint8_t>(reportSize);
              button.logicalMin = 0;
              button.logicalMax = 1;
              ++out.buttonCount;
            }
            if (out.buttonCount > 0) {
              found = true;
              out.reportId = static_cast<uint8_t>(currentReportId);
            }
          } else if (usagePage == kPageGenericDesktop) {
            // One usage per field, in order. A descriptor that declared fewer
            // usages than fields repeats the last one, which is the spec's
            // rule and what a pad listing X,Y for a count of 2 relies on.
            for (uint32_t i = 0; i < reportCount; ++i) {
              uint32_t usage = 0;
              if (haveUsageRange && usageMax >= usageMin) {
                const uint32_t span = usageMax - usageMin;
                usage = usageMin + (i <= span ? i : span);
              } else if (usageCount > 0) {
                usage = usages[i < static_cast<uint32_t>(usageCount) ? i : static_cast<uint32_t>(usageCount - 1)];
              }
              const uint16_t offset = static_cast<uint16_t>(bitPosition + i * reportSize);
              if (usage == kUsageHatSwitch) {
                if (!out.hat.present()) {
                  out.hat.bitOffset = offset;
                  out.hat.bitSize = static_cast<uint8_t>(reportSize);
                  out.hat.logicalMin = logicalMin;
                  out.hat.logicalMax = logicalMax;
                  found = true;
                  out.reportId = static_cast<uint8_t>(currentReportId);
                }
                continue;
              }
              const int slot = axisSlotFor(usage);
              if (slot < 0) continue;
              // First declaration wins: see axisSlotFor on why Z and Rx share.
              if (out.axes[slot].present()) continue;
              out.axes[slot].bitOffset = offset;
              out.axes[slot].bitSize = static_cast<uint8_t>(reportSize);
              out.axes[slot].logicalMin = logicalMin;
              out.axes[slot].logicalMax = logicalMax;
              found = true;
              out.reportId = static_cast<uint8_t>(currentReportId);
            }
          }
        }

        // Padding and fields outside the gamepad collection still occupy their
        // bits. Advancing unconditionally is what keeps every later offset
        // right.
        bitPosition += fieldBits;
        if (inGamepad && bitPosition > out.reportBits) out.reportBits = static_cast<uint16_t>(bitPosition);
        usageCount = 0;
        haveUsageRange = false;
        break;
      }

      default:
        // An item this parser does not know. Its payload is skipped by the
        // size the prefix declared, which is the whole reason items carry one.
        break;
    }

    at += 1u + size;
  }

  out.valid = found && (out.buttonCount > 0 || out.hat.present() || out.axes[AxisX].present());
  return out.valid;
}

bool decodeGamepadReport(const GamepadLayout& layout, const uint8_t reportId, const uint8_t* data, const size_t length,
                         GamepadState& out) {
  out = GamepadState{};
  if (!layout.valid || data == nullptr) return false;
  // A report that is not this layout's is refused rather than read: a pad that
  // also publishes a keyboard or a battery report would otherwise have those
  // bytes decoded as axes.
  if (reportId != layout.reportId) return false;
  // Short payloads are refused rather than zero-filled, because a truncated
  // report decodes as "every button released and both sticks centred", which is
  // indistinguishable from the player letting go.
  const size_t needBytes = (layout.reportBits + 7u) / 8u;
  if (length < needBytes) return false;

  for (uint8_t i = 0; i < layout.buttonCount; ++i) {
    if (!layout.buttons[i].present()) continue;
    if (readBits(data, length, layout.buttons[i].bitOffset, layout.buttons[i].bitSize) != 0) {
      out.buttons |= static_cast<uint16_t>(1u << i);
    }
  }

  if (layout.hat.present()) {
    const int32_t raw = fieldValue(layout.hat, data, length);
    const int32_t span = layout.hat.logicalMax - layout.hat.logicalMin;
    // A hat declares eight directions over its range; anything outside is
    // neutral. The ranges really do differ between pads (0..7 with 8 neutral,
    // 1..8 with 0 neutral, 0..7 with 15 neutral), so the test is "is it one of
    // the eight" rather than a magic constant.
    if (span >= 7 && raw >= layout.hat.logicalMin && raw <= layout.hat.logicalMin + 7) {
      out.hat = static_cast<int8_t>(raw - layout.hat.logicalMin);
    } else {
      out.hat = kHatNeutral;
    }
  }

  for (uint8_t slot = 0; slot < kMaxGamepadAxes; ++slot) {
    const HidField& axis = layout.axes[slot];
    if (!axis.present()) continue;
    const int32_t raw = fieldValue(axis, data, length);
    const int32_t min = axis.logicalMin;
    const int32_t max = axis.logicalMax;
    if (max <= min) {
      out.axes[slot] = 0;
      continue;
    }
    // Centre and scale to kAxisMin..kAxisMax, so an app never has to know
    // whether this pad reports 0..255 or -32768..32767.
    const int64_t span = static_cast<int64_t>(max) - min;
    const int64_t centred = (static_cast<int64_t>(raw) - min) * 2 - span;
    int64_t scaled = (centred * kAxisMax) / span;
    if (scaled > kAxisMax) scaled = kAxisMax;
    if (scaled < kAxisMin) scaled = kAxisMin;
    out.axes[slot] = static_cast<int16_t>(scaled);
  }
  return true;
}

int16_t applyAxisDeadzone(const int16_t value, const int16_t deadzone) {
  if (deadzone <= 0) return value;
  const int16_t magnitude = value < 0 ? static_cast<int16_t>(-value) : value;
  if (magnitude <= deadzone) return 0;
  // Rescaled rather than merely offset, so the usable range still reaches the
  // ends: an offset-only deadzone makes a pad that is pushed fully over report
  // less than full travel.
  const int32_t usable = kAxisMax - deadzone;
  if (usable <= 0) return 0;
  const int32_t scaled = static_cast<int32_t>(magnitude - deadzone) * kAxisMax / usable;
  const int32_t clamped = scaled > kAxisMax ? kAxisMax : scaled;
  return static_cast<int16_t>(value < 0 ? -clamped : clamped);
}

DirectionPad directionsFrom(const GamepadState& state, const int16_t deadzone) {
  DirectionPad pad;
  // The hat wins when it is not neutral. PLAN.md: the hat and the left stick
  // both drive the D-pad, and a player holding the hat does not also want the
  // stick's idle drift fighting it.
  if (state.hat != kHatNeutral) {
    switch (state.hat) {
      case kHatUp:
        pad.up = true;
        break;
      case kHatUpRight:
        pad.up = pad.right = true;
        break;
      case kHatRight:
        pad.right = true;
        break;
      case kHatDownRight:
        pad.down = pad.right = true;
        break;
      case kHatDown:
        pad.down = true;
        break;
      case kHatDownLeft:
        pad.down = pad.left = true;
        break;
      case kHatLeft:
        pad.left = true;
        break;
      case kHatUpLeft:
        pad.up = pad.left = true;
        break;
      default:
        break;
    }
    return pad;
  }

  const int16_t x = applyAxisDeadzone(state.axes[AxisX], deadzone);
  const int16_t y = applyAxisDeadzone(state.axes[AxisY], deadzone);
  if (x > 0) pad.right = true;
  if (x < 0) pad.left = true;
  // HID's Y grows DOWNWARD, so a positive Y is down. Getting this backwards is
  // the classic gamepad bug and it is invisible until somebody plays.
  if (y > 0) pad.down = true;
  if (y < 0) pad.up = true;
  return pad;
}

}  // namespace freeink
