#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <vector>
// Inspect private state without adding test-only methods to the SDK API.
#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Ssd1677Driver.h"
#include "src/driver/Uc8179Driver.h"
#include "src/driver/Uc8279X4Driver.h"
#include "src/lut/Ssd1677Luts.h"
#include "src/lut/X4ProTextAaLuts.h"
#include "src/lut/X4ProImageLuts.h"
#undef private

#include "src/lut/Uc8279X3Luts.h"

using namespace freeink;
using Bytes = std::vector<uint8_t>;

static uint8_t lastRegister(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command && !i->bytes.empty()) return i->bytes[0];
  assert(false);
  return 0;
}

static const Bytes& lastPlane(const EpdBus& bus, uint8_t command) {
  for (auto i = bus.writes.rbegin(); i != bus.writes.rend(); ++i)
    if (i->command == command) return i->bytes;
  assert(false);
  static const Bytes empty;
  return empty;
}

static Bytes frame(unsigned seed) {
  Bytes b(48000);
  for (size_t i = 0; i < b.size(); ++i) b[i] = uint8_t((i * 37 + i / 100 * 11 + seed) ^ (i >> 8));
  return b;
}

template <class Driver>
static void testStream(bool reverse, unsigned gateOffset) {
  Driver d;
  EpdBus bus;
  const auto a = frame(3), b = frame(89);
  for (bool invert : {false, true}) {
    bus.clear();
    d.streamPlane(bus, 0x13, a.data(), invert);
    assert(bus.writes.size() == 1);
    const auto& w = bus.writes.front();
    assert(w.transactions == 1 && w.bytes.size() == 60000);
    for (unsigned y = 0; y < 600; ++y)
      for (unsigned x = 0; x < 100; ++x) {
        uint8_t expected = 0xff;
        if (y >= gateOffset && y < gateOffset + 480) {
          unsigned row = y - gateOffset;
          if (reverse) row = 479 - row;
          expected = a[row * 100 + x];
          if (invert) expected = uint8_t(~expected);
        }
        assert(w.bytes[y * 100 + x] == expected);
      }
  }
  bus.clear();
  d.streamPlaneXor(bus, 0x13, a.data(), b.data());
  assert(bus.writes.size() == 1 && bus.writes[0].transactions == 1);
  assert(bus.writes[0].bytes.size() == 60000);
  for (unsigned y = 0; y < 600; ++y)
    for (unsigned x = 0; x < 100; ++x) {
      uint8_t expected = 0xff;
      if (y >= gateOffset && y < gateOffset + 480) {
        unsigned row = y - gateOffset;
        if (reverse) row = 479 - row;
        expected = a[row * 100 + x] ^ b[row * 100 + x];
      }
      assert(bus.writes[0].bytes[y * 100 + x] == expected);
    }
  d._grayRefreshedOnce = true;
  d._oldPlaneValid = true;
  d._needFullClear = false;
  bus.clear();
  d.displayGrayscaleBase(bus, a.data(), RefreshMode::Full, false);
  assert(lastRegister(bus, 0xe5) == 0x1e);  // honor Full even after an AA page
  for (const auto& w : bus.writes)
    if (w.command == 0x10 || w.command == 0x13) assert(w.transactions == 1);
}

static void testSsd() {
  const auto b = frame(33);
  for (auto mode : {RefreshMode::Full, RefreshMode::Half, RefreshMode::Fast}) {
    EpdBus bus;
    Ssd1677Driver d;
    d.begin(bus);
    bus.clear();
    d.display(bus, b.data(), nullptr, mode, false);
    assert(lastRegister(bus, 0x22) == (mode == RefreshMode::Full ? 0xf7 : 0xd7));
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, false);
    assert(lastRegister(bus, 0x22) == 0xfc);
  }
  // The first-paint-after-boot/wake promotion must survive turnOff. A caller that powers
  // the panel down on every refresh (CrossPoint's sunlight fading fix) otherwise never
  // consumes the one-shot, and its differential FAST cannot clear the sleep screen.
  {
    EpdBus bus;
    Ssd1677Driver d;
    d.begin(bus);
    // The activation value is not the LAST 0x22 write here: 0xfc does not self-power-off,
    // so the driver follows it with the separate 0x22=0x03 power-down sequence.
    const auto activated = [&bus](uint8_t seq) {
      for (const auto& w : bus.writes)
        if (w.command == 0x22 && !w.bytes.empty() && w.bytes[0] == seq) return true;
      return false;
    };
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(activated(0xd7) && !activated(0xfc));
    bus.clear();
    d.display(bus, b.data(), nullptr, RefreshMode::Fast, true);
    assert(activated(0xfc) && !activated(0xd7));
  }
  EpdBus bus;
  Ssd1677Driver d;
  d.begin(bus);
  bus.clear();
  d.displayGray(bus, b.data(), false, nullptr, false);
  assert(lastRegister(bus, 0x22) == 0xcc && d._isScreenOn);
  d.deepSleep(bus);
  assert(lastRegister(bus, 0x22) == 3 && !d._isScreenOn);
  bus.clear();
  d.displayGray(bus, b.data(), true, nullptr, false);
  assert(lastRegister(bus, 0x22) == 0xcf && !d._isScreenOn);
}

template <class Driver>
static void testAsyncFrame() {
  Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  const auto submitted = frame(27), redrawn = frame(94);
  std::memcpy(display.getFrameBuffer(), submitted.data(), submitted.size());
  display.displayBufferAsync(FreeInkDisplay::FAST_REFRESH);
  assert(display.isRefreshPending());
  std::memcpy(display.getFrameBuffer(), redrawn.data(), redrawn.size());
  display.completeDisplay();
  // Finish must sync the frame actually submitted, even after the caller draws.
  const auto& old = display._bus.writes.back();
  assert(old.command == 0x10 && old.bytes.size() == 60000);
  for (unsigned y = 0; y < 480; ++y) {
    unsigned dst;
    if constexpr (std::is_same<Driver, Uc8179Driver>::value)
      dst = 479 - y;
    else
      dst = 120 + y;
    assert(std::equal(submitted.begin() + y * 100, submitted.begin() + (y + 1) * 100, old.bytes.begin() + dst * 100));
  }
  assert(!display.isRefreshPending());
  // Shadow-free entry points require the live frame to survive until finish.
  std::memcpy(display.getFrameBuffer(), redrawn.data(), redrawn.size());
  display.triggerDisplay(FreeInkDisplay::FAST_REFRESH, false);
  display.completeDisplay();
  const auto& next = display._bus.writes.back();
  unsigned firstRow = std::is_same<Driver, Uc8179Driver>::value ? 479 : 0;
  unsigned offset = std::is_same<Driver, Uc8179Driver>::value ? 0 : 12000;
  assert(std::equal(redrawn.begin() + firstRow * 100, redrawn.begin() + (firstRow + 1) * 100,
                    next.bytes.begin() + offset));
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  std::memcpy(display.getFrameBuffer(), submitted.data(), submitted.size());
  display.displayAsyncImpl(FreeInkDisplay::FAST_REFRESH, false, true);
  display.completeDisplay();
  const auto& noShadow = display._bus.writes.back();
  assert(std::equal(submitted.begin() + firstRow * 100, submitted.begin() + (firstRow + 1) * 100,
                    noShadow.bytes.begin() + offset));
#endif
  display.releaseBuffers();
  free(driver._grayBase);
}

#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
// cleanupGrayscaleWithPreviousBuffer() only ever runs at the tail (or abort point) of a
// grayscale plane pass, and those passes use the write framebuffer as plane scratch. So
// frameBufferActive is the only thing that can be the displayed B/W frame: with the secondary
// away the driver must be told there is no baseline, never handed the plane. Handing it over
// rebases the controller's previous-frame RAM from the page's own glyph plane.
static void testGrayCleanupBaseline() {
  const auto page = frame(51), planeScratch = frame(77);

  // Secondary resident: the displayed frame is the baseline, and the write buffer is restored
  // from it so the next B/W draw starts from a real frame rather than plane bytes.
  {
    Uc8279X4Driver driver;
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    std::memcpy(display.getFrameBuffer(), page.data(), page.size());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH);  // swaps: frameBufferActive == page
    std::memcpy(display.getFrameBuffer(), planeScratch.data(), planeScratch.size());
    display._bus.clear();
    display.cleanupGrayscaleWithPreviousBuffer();
    assert(std::count_if(display._bus.writes.begin(), display._bus.writes.end(),
                         [](const auto& w) { return w.command == 0x10; }) == 1);
    assert(driver._oldPlaneValid);
    assert(std::equal(page.begin(), page.end(), display.getFrameBuffer()));
    display.releaseBuffers();
    free(driver._grayBase);
  }

  // Secondary released, then lent: in both cases no copy of the displayed frame exists, so
  // nothing may be streamed into controller RAM and the driver must fall back to a clean sync.
  for (bool lend : {false, true}) {
    Uc8279X4Driver driver;
    FreeInkDisplay display(12, 11, 13, 18, 14, 6);
    display._driver = &driver;
    display.begin();
    std::memcpy(display.getFrameBuffer(), page.data(), page.size());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
    assert(driver._oldPlaneValid);
    if (lend)
      assert(display.borrowSecondaryBuffer(nullptr) != nullptr);
    else
      assert(display.releaseSecondaryBuffer());
    std::memcpy(display.getFrameBuffer(), planeScratch.data(), planeScratch.size());
    display._bus.clear();
    display.cleanupGrayscaleWithPreviousBuffer();
    for (const auto& w : display._bus.writes) assert(w.command != 0x10 && w.command != 0x13);
    assert(driver._needFullClear && !driver._oldPlaneValid);
    if (lend) assert(display.returnSecondaryBuffer());
    display.releaseBuffers();
    free(driver._grayBase);
  }
}
#endif

// A driver with no grayscale implementation must never advertise support.
class BwOnlyDriver : public PanelDriver {
 public:
  uint32_t spiHz() const override { return 10000000; }
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveHigh; }
  PanelGeometry geometry() const override { return {800, 480, 100, 48000}; }
  void begin(EpdBus&) override {}
  void deepSleep(EpdBus&) override {}
  void display(EpdBus&, const uint8_t*, const uint8_t*, RefreshMode, bool) override {}
};

class CombinedGrayDriver : public BwOnlyDriver {
 public:
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Combined, true, false, true};
  }
};

static void testCapabilities() {
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  assert(!display.grayscaleCapabilities().supported());
  BwOnlyDriver bw;
  display._driver = &bw;
  assert(!display.grayscaleCapabilities().supported());
  assert(!display.supportsStripGrayscale());

  Ssd1677Driver ssd;
  display._driver = &ssd;
  auto caps = display.grayscaleCapabilities();
  assert(caps.supported() && caps.encoding == GrayscaleEncoding::OverlayMasks);
  assert(caps.stripUploads && caps.asyncBase && !caps.stagingWhileBusy);
  assert(caps.base == GrayscaleBase::Separate);
  assert(display.supportsStripGrayscale() == caps.stripUploads);
  assert(display.supportsAsyncGrayscaleBase() == caps.asyncBase);
  assert(display.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  assert(!display.grayscaleCapabilities(static_cast<GrayscaleMode>(255)).supported());
  display._inversionDirty = true;
  assert(!display.grayscaleCapabilities().asyncBase);
  assert(display.grayscaleCapabilities().stripUploads);
  assert(!display.supportsAsyncGrayscaleBase());
  display._inversionDirty = false;

  CombinedGrayDriver combined;
  display._driver = &combined;
  assert(display.combinesGrayscaleBase());
  assert(display.supportsBusyGrayscaleStaging());
  assert(!display.supportsAsyncGrayscaleBase());
  display._inverted = true;
  caps = display.grayscaleCapabilities();
  assert(!caps.supported() && !caps.stripUploads && !caps.asyncBase && !caps.stagingWhileBusy);
  assert(!display.combinesGrayscaleBase() && !display.supportsBusyGrayscaleStaging());
  assert(!display.supportsStripGrayscale());
  display._inverted = false;

  Uc8179Driver uc8179;
  Uc8279X4Driver uc8279;
  for (PanelDriver* driver : {static_cast<PanelDriver*>(&uc8179), static_cast<PanelDriver*>(&uc8279)}) {
    display._driver = driver;
    caps = display.grayscaleCapabilities();
    assert(caps.supported() && !caps.stripUploads && !caps.asyncBase && !caps.stagingWhileBusy);
    assert(display.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
    assert(!display.grayscaleCapabilities(GrayscaleMode::Absolute).stripUploads);
  }
  // Queries must neither start a refresh nor write the panel bus.
  assert(display._bus.writes.empty() && !display.isRefreshPending());
}

static void testAbsolutePipeline() {
  Ssd1677Driver driver;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto bw = frame(33), lsb = frame(14), msb = frame(29);
  std::memcpy(display.getFrameBuffer(), bw.data(), bw.size());
  const auto absolute = GrayscaleMode::Absolute;
  assert(display.grayscaleCapabilities(absolute).base == GrayscaleBase::Combined);
  for (bool strips : {false, true}) {
    display._bus.clear();
    assert(display.displayGrayscaleBase(absolute));
    assert(display._bus.writes.empty());
    if (strips) {
      for (unsigned y = 0; y < 480; y += 80) {
        display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_LSB, lsb.data() + y * 100, y, 80);
        display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_MSB, msb.data() + y * 100, y, 80);
      }
    } else
      display.copyGrayscaleBuffers(lsb.data(), msb.data());
    Bytes plane0, plane1;
    for (const auto& w : display._bus.writes) {
      if (w.command == 0x24) plane0.insert(plane0.end(), w.bytes.begin(), w.bytes.end());
      if (w.command == 0x26) plane1.insert(plane1.end(), w.bytes.begin(), w.bytes.end());
    }
    assert(plane0.size() == lsb.size() && plane1.size() == msb.size());
    for (size_t i = 0; i < lsb.size(); ++i) {
      assert(plane0[i] == uint8_t(~lsb[i]) && plane1[i] == uint8_t(~msb[i]));
    }
    for (const auto& w : display._bus.writes) assert(w.command != 0x20);
    display.displayGrayBuffer(false);
    assert(std::count_if(display._bus.writes.begin(), display._bus.writes.end(),
                         [](const auto& w) { return w.command == 0x20; }) == 1);
    assert(lastRegister(display._bus, 0x22) == 0xCC);
    assert(driver._isScreenOn && driver._needsGrayClear);
    display.cleanupGrayscaleBuffers(bw.data());
    assert(driver._needsGrayClear);
    display._bus.clear();
    display.displayBufferAsync(FreeInkDisplay::FAST_REFRESH);
    assert(lastRegister(display._bus, 0x22) == 0xD7);
    display.waitRefreshComplete();
    assert(!driver._needsGrayClear);
  }
  // Explicit shutdown must use its own activation after the gray refresh wait.
  assert(display.displayGrayscaleBase(absolute));
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display._bus.clear();
  display.displayGrayBuffer(true);
  std::vector<uint8_t> activations;
  for (const auto& w : display._bus.writes) {
    if (w.command == 0x22) activations.push_back(w.bytes.at(0));
  }
  assert((activations == std::vector<uint8_t>{0xCC, 0x03}));
  assert(!driver._isScreenOn && driver._needsGrayClear);
  for (unsigned failure = 0; failure < 6; ++failure) {
    assert(display.displayGrayscaleBase(absolute));
    display._bus.clear();
    if (failure == 0) display.copyGrayscaleLsbBuffers(lsb.data());  // missing MSB
    if (failure == 1) display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_LSB, lsb.data(), 80, 80);
    if (failure == 2) display.writeGrayscalePlaneStrip(FreeInkDisplay::GRAY_PLANE_LSB, lsb.data(), 0, 481);
    if (failure == 3) display.copyGrayscaleLsbBuffers(nullptr);
    if (failure == 4) {
      display.copyGrayscaleBuffers(lsb.data(), msb.data());
      display.copyGrayscaleLsbBuffers(lsb.data());  // duplicate plane
    }
    if (failure == 5) {
      display.copyGrayscaleMsbBuffers(msb.data());
      display.copyGrayscaleLsbBuffers(lsb.data());
    }
    display.displayGrayBuffer();
    for (const auto& w : display._bus.writes) assert(w.command != 0x20);
    display.cleanupGrayscaleBuffers(nullptr);
    display._bus.clear();
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, true);
    assert(lastRegister(display._bus, 0x22) == 0xD7);
  }
  assert(display.displayGrayscaleBase(absolute));
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.setInverted(true);
  assert(display._grayscaleMode == GrayscaleMode::Overlay);
  assert(!display.displayGrayscaleBase(absolute));
  display.setInverted(false);
  display._bus.clear();
  assert(display.displayGrayscaleBase(absolute));
  assert(display._bus.writes.empty() && display._inversionDirty);
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer();
  assert(!display._inversionDirty);
  assert(display.displayGrayscaleBase(absolute));
  display.deepSleep();
  assert(display._grayscaleMode == GrayscaleMode::Overlay);
  display.releaseBuffers();

  Ssd1677Config unsupported = ssd1677DefaultConfig();
  unsupported.absoluteGrayscale = false;
  Ssd1677Driver other(unsupported);
  FreeInkDisplay noAbsolute(1, 2, 3, 4, 5, 6);
  noAbsolute._driver = &other;
  assert(!noAbsolute.displayGrayscaleBase(absolute));
  assert(noAbsolute._bus.writes.empty());
}

template <class Driver>
static void testUltraChipAbsolute(bool reverse, unsigned gateOffset, bool inverted) {
  for (bool snapshot : {false, true})
    for (bool turnOff : {false, true}) {
      Driver driver;
      FreeInkDisplay display(1, 2, 3, 4, 5, 6);
      display._driver = &driver;
      display.begin();
      if (!snapshot) {
        free(driver._grayBase);
        driver._grayBase = nullptr;
      }
      const auto bw = frame(91), lsb = frame(13), msb = frame(29);
      memcpy(display.getFrameBuffer(), bw.data(), bw.size());
      assert(display.displayGrayscaleBase(GrayscaleMode::Absolute));
      display._bus.clear();
      display.copyGrayscaleBuffers(lsb.data(), msb.data());
      for (unsigned p = 0; p < 2; ++p) {
        const auto& input = p ? msb : lsb;
        const auto command = p ? 0x13 : 0x10;
        const auto it = std::find_if(display._bus.writes.begin(), display._bus.writes.end(),
                                     [command](const auto& w) { return w.command == command; });
        assert(it != display._bus.writes.end() && it->bytes.size() == 60000);
        for (unsigned y = 0; y < 600; ++y)
          for (unsigned x = 0; x < 100; ++x) {
            uint8_t expected = 0xff;
            if (y >= gateOffset && y < gateOffset + 480) {
              unsigned row = y - gateOffset;
              if (reverse) row = 479 - row;
              expected = input[row * 100 + x];
              if (inverted) expected = uint8_t(~expected);
            }
            assert(it->bytes[y * 100 + x] == expected);
          }
      }
      if (snapshot) assert(memcmp(driver._grayBase, bw.data(), bw.size()) == 0);
      display.displayGrayBuffer(turnOff);
      assert(driver._isScreenOn == !turnOff);
      assert(driver._needFullClear && !driver._absoluteInput);
      display.cleanupGrayscaleBuffers(bw.data());
      assert(driver._needFullClear);
      display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
      assert(!driver._needFullClear);
      // Incomplete uploads are canceled without a gray activation and still force a clean.
      assert(display.displayGrayscaleBase(GrayscaleMode::Absolute));
      display.copyGrayscaleLsbBuffers(lsb.data());
      display._bus.clear();
      display.displayGrayBuffer();
      for (const auto& w : display._bus.writes) assert(w.command != 0x12);
      display.cleanupGrayscaleBuffers(bw.data());
      assert(driver._needFullClear && !driver._absoluteInput);
      display.displayGrayscaleBase(FreeInkDisplay::HALF_REFRESH);
      assert(!driver._absoluteInput);
      display.releaseBuffers();
      free(driver._grayBase);
      driver._grayBase = nullptr;
    }
}

static void testUc8179GrayShadeSplit() {
  Uc8179Driver driver;
  freeink::EpdBus bus;
  driver.begin(bus);
  const auto bw = frame(91), lsb = frame(13), msb = frame(29);
  for (auto mode : {GrayscaleMode::Absolute, GrayscaleMode::Overlay}) {
    driver.beginGrayscale(bus, bw.data(), mode, RefreshMode::Half, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    bus.clear();
    driver.displayGray(bus, bw.data(), false, nullptr, mode == GrayscaleMode::Absolute);
    const auto light =
        std::find_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x22; });
    const auto dark =
        std::find_if(bus.writes.begin(), bus.writes.end(), [](const auto& w) { return w.command == 0x23; });
    assert(light != bus.writes.end() && dark != bus.writes.end());
    assert(light->bytes.size() == 42 && dark->bytes.size() == 42);
    assert(light->bytes[0] == 0x20 && light->bytes[1] == 2 && light->bytes[2] == 2);
    auto expected = light->bytes;
    expected[2] = 1;
    expected[3] = 2;
    assert(dark->bytes == expected);
    std::vector<size_t> pllWrites;
    size_t refresh = bus.writes.size();
    for (size_t i = 0; i < bus.writes.size(); ++i) {
      if (bus.writes[i].command == 0x30 && bus.writes[i].bytes.size() == 1) pllWrites.push_back(i);
      if (bus.writes[i].command == 0x12) refresh = i;
    }
    if (mode == GrayscaleMode::Absolute) {
      assert(pllWrites.size() == 2);
      assert(bus.writes[pllWrites[0]].bytes[0] == 0x05 && bus.writes[pllWrites[1]].bytes[0] == 0x06);
      assert(pllWrites[0] < refresh && refresh < pllWrites[1]);
    } else {
      assert(pllWrites.empty());
    }
  }
  free(driver._grayBase);
}

template <class Driver>
static void testDirectSleep() {
  Driver driver;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto bw = frame(11), lsb = frame(17), msb = frame(29);
  std::memcpy(display.getFrameBuffer(), bw.data(), bw.size());
  const auto activations = [&]() {
    return std::count_if(display._bus.writes.begin(), display._bus.writes.end(),
                         [](const auto& w) { return w.command == 0x12; });
  };
  assert(display.grayscaleCapabilities(GrayscaleMode::Direct).base == GrayscaleBase::Combined);
  for (auto fallback : {FreeInkDisplay::HALF_REFRESH, FreeInkDisplay::FAST_REFRESH}) {
    driver.setReaderRefresh(true);
    assert(display.displayGrayscaleBase(GrayscaleMode::Overlay));
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    display.displayGrayBuffer(false);
    display.cleanupGrayscaleBuffers(bw.data());
    display._bus.clear();
    assert(display.displayGrayscaleBase(GrayscaleMode::Direct, fallback));
    assert(activations() == 0);
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    assert(activations() == 0);
    if constexpr (std::is_same_v<Driver, Uc8279X4Driver>) {
      for (unsigned p = 0; p < 2; ++p) {
        const auto& source = p ? msb : lsb;
        const auto uploaded = lastPlane(display._bus, p ? 0x13 : 0x10);
        assert(uploaded.size() == 60000);
        for (unsigned i = 0; i < source.size(); ++i)
          assert(uploaded[12000 + i] == uint8_t(~source[i]));
      }
    }
    display.displayGrayBuffer(false);
    assert(activations() == 1);
    display.cleanupGrayscaleBuffers(bw.data());
    display.displayBuffer(FreeInkDisplay::FAST_REFRESH, false);
    assert(activations() > 1);
  }
  display._bus.clear();
  assert(display.displayGrayscaleBase(GrayscaleMode::Direct));
  display.copyGrayscaleLsbBuffers(lsb.data());
  display.displayGrayBuffer(false);
  assert(activations() == 0);
  display.deepSleep();
  free(driver._grayBase);
}

static void testUc8279X4WaveformSelection() {
  Uc8279X4Driver driver;
  EpdBus bus;
  driver.begin(bus);
  const auto bw = frame(11);
  Bytes lsb(48000, 0), msb(48000, 0);
  const auto bank = [&]() {
    std::vector<Bytes> rows(5);
    for (const auto& w : bus.writes)
      if (w.command >= 0x20 && w.command <= 0x24 && w.bytes.size() == 49) rows[w.command - 0x20] = w.bytes;
    for (const auto& row : rows) assert(row.size() == 49);
    return rows;
  };
  const auto render = [&](GrayscaleMode mode, uint8_t mask, bool factory) {
    std::fill(msb.begin(), msb.end(), mask);
    driver.beginGrayscale(bus, bw.data(), mode, RefreshMode::Half, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    bus.clear();
    driver.displayGray(bus, bw.data(), false, nullptr, factory);
    unsigned panelSettings = 0;
    for (const auto& w : bus.writes) {
      if (w.command == 0x00) {
        assert(w.bytes == Bytes({driver._cfg.psr0, driver._cfg.psr1}));
        ++panelSettings;
      }
    }
    assert(panelSettings == 2);
    return bank();
  };
  const auto quality = render(GrayscaleMode::Direct, 0, false);
  assert(quality[2] != quality[3]);
  assert(render(GrayscaleMode::Absolute, 0, false) == quality);
  for (uint8_t variant : {0x02, 0x03, 0x67, 0x68, 0x69}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    assert(driver.grayscaleCapabilities(GrayscaleMode::Direct).supported());
    const auto quality = render(GrayscaleMode::Direct, 0, false);
    const auto* packet = kX4ProImage;
    constexpr unsigned packetRow[5] = {0, 1, 3, 2, 4};
    for (unsigned reg = 0; reg < 5; ++reg) {
      const unsigned row = packetRow[reg];
      assert(quality[reg] == Bytes(packet + 9 + row * 49, packet + 9 + (row + 1) * 49));
    }
    // Dark gray selects 0x22 and light gray 0x23, so 0x22 must end darker: fewer frames
    // towards white (rail 2) after the last frame towards black (rail 1).
    const auto whiteTail = [](const Bytes& lut) {
      int frames = 0;
      for (unsigned group = 0; group < 7; ++group)
        for (unsigned phase = 1; phase <= 4; ++phase) {
          const uint8_t cell = lut[group * 7 + phase];
          if ((cell >> 6) == 1) frames = 0;
          if ((cell >> 6) == 2) frames += cell & 0x3F;
        }
      return frames;
    };
    assert(whiteTail(quality[2]) < whiteTail(quality[3]));
    assert(lastPlane(bus, 0x01) == Bytes({0x17, 0, 0x78, 0x78, 0x14}));
    assert(lastPlane(bus, 0x2A) == Bytes({0, 0, 0}));
    assert(lastRegister(bus, 0x82) == 0x24);
    assert(lastRegister(bus, 0x30) == driver._cfg.pll);
    assert(lastRegister(bus, 0x03) == driver._cfg.pfs);
    assert(lastRegister(bus, 0xe1) == driver._cfg.gateScan);
    unsigned paints = 0;
    for (const auto& w : bus.writes) paints += w.command == 0x12;
    assert(paints == 1);
    for (uint8_t mask : {0x00, 0x01, 0x03}) {
      const auto text = render(GrayscaleMode::Overlay, mask, false);
      assert(text != quality);
      assert(text[2] == text[3]);
      const uint8_t timing = variant < 0x67 ? 2 : 3;
      for (unsigned t = 0; t < 5; ++t) {
        Bytes expected = {1, 2, timing, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1};
        expected.resize(49, 0);
        if (t == 1) expected[3] |= 0x40;
        if (t == 2 || t == 3) expected[2] |= 0x80;
        if (t == 4) expected[3] |= 0x80;
        assert(text[t] == expected);
      }
    }
    assert(render(GrayscaleMode::Overlay, 0x07, false) == quality);
    assert(render(GrayscaleMode::Overlay, 0, true) == quality);
    // An image pass must not leave the next sparse page on the quality bank.
    assert(render(GrayscaleMode::Overlay, 0x01, false) != quality);
  }
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  const auto legacy = render(GrayscaleMode::Direct, 0, false);
  assert(legacy != quality);
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Classic;
  for (uint8_t variant : {0x02, 0x03, 0x68, 0x69}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    const auto classic = render(GrayscaleMode::Direct, 0, false);
    assert(classic == legacy);
    for (const auto& w : bus.writes)
      assert(w.command != 0x01 && w.command != 0x2A && w.command != 0x82);
    unsigned paints = 0;
    for (const auto& w : bus.writes) paints += w.command == 0x12;
    assert(paints == 1);
    assert(render(GrayscaleMode::Absolute, 0, false) == classic);
    assert(render(GrayscaleMode::Overlay, 0x07, false) == classic);
    assert(render(GrayscaleMode::Overlay, 0, true) == classic);
    assert(render(GrayscaleMode::Overlay, 0x01, false) != classic);
  }
  BoardConfig::ACTIVE.displayControllerVariant = 0x67;
  assert(!driver.grayscaleCapabilities(GrayscaleMode::Direct).supported());
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4;
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  assert(render(GrayscaleMode::Direct, 0, false) == legacy);
  BoardConfig::ACTIVE.displayControllerVariant = 0x67;
  assert(!driver.grayscaleCapabilities(GrayscaleMode::Direct).supported());
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  BoardConfig::ACTIVE.displayControllerVariant = 0xff;
  assert(render(GrayscaleMode::Direct, 0, false) == legacy);
  BoardConfig::ACTIVE.displayControllerVariant = 0x68;
  free(driver._grayBase);
}

static void testStickyAbsolute() {
  BoardConfig::ACTIVE.board = BoardConfig::Board::Sticky;
  auto& driver = static_cast<Ssd1677Driver&>(ssd1677Driver());
  assert(driver._cfg.grayPowerUpFirst);
  assert(driver._cfg.fullSeqOverride == 0xF7);
  assert(driver.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  const auto bw = frame(33), lsb = frame(14), msb = frame(29);
  std::memcpy(display.getFrameBuffer(), bw.data(), bw.size());
  display._bus.clear();
  assert(display.displayGrayscaleBase(GrayscaleMode::Absolute));
  assert(display._bus.writes.empty());
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer(false);
  assert(lastRegister(display._bus, 0x22) == 0xCC);
  assert(driver._isScreenOn);
  display.cleanupGrayscaleBuffers(bw.data());
  display._bus.clear();
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  assert(lastRegister(display._bus, 0x22) == 0xF7);
  display.releaseBuffers();
}

static void testMetalio() {
  BoardConfig::ACTIVE.board = BoardConfig::Board::MetalioEInk4;
  auto& driver = static_cast<Ssd1677Driver&>(ssd1677Driver());
  EpdBus bus;
  driver.begin(bus);
  assert(lastRegister(bus, 0x3C) == 0x01);
  assert(driver.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  assert(driver.grayscaleCapabilities().supported());
  const auto bw = frame(42);
  bus.clear();
  // Cold FAST uses the demo's two-partial black pulse, never OTP D7. Both
  // phases run the vendor B/W fast LUT (0xCC activation, no OTP 0xFC).
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xCC);
  unsigned activations = 0;
  std::vector<Bytes> oldPlanes;
  for (const auto& w : bus.writes) {
    if (w.command == 0x20) ++activations;
    if (w.command == 0x26) oldPlanes.push_back(w.bytes);
    if (w.command == 0x22) assert(w.bytes == Bytes({0xCC}));
    if (w.command == 0x32) assert(w.bytes == Bytes(lut_fast_metalio, lut_fast_metalio + 105));
    assert(w.command != 0x1A);
  }
  assert(activations == 2 && bus.waits == 2);
  assert(oldPlanes.size() == 3);
  assert(oldPlanes[0] == Bytes(bw.size(), 0xFF));
  assert(oldPlanes[1] == Bytes(bw.size(), 0x00));
  assert(oldPlanes[2] == bw);
  assert(!driver._customLutActive);
  bus.clear();
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, false);
  assert(lastRegister(bus, 0x22) == 0xCC);
  assert(lastRegister(bus, 0x18) == 0x80);
  assert(lastRegister(bus, 0x3C) == 0x80);
  assert(lastRegister(bus, 0x2C) == 0x10);
  for (const auto& w : bus.writes)
    if (w.command == 0x21) assert(w.bytes == Bytes({0, 0}));
  assert(driver._isScreenOn);
  bus.clear();
  driver.displayGray(bus, bw.data(), false, nullptr, false);
  // X4 external-LUT AA path: LUT + voltage tail written, border parked at 0xC0,
  // absolute 0xCC activation.
  assert(lastRegister(bus, 0x22) == 0xCC);
  assert(lastRegister(bus, 0x3C) == 0xC0);
  bool lutWritten = false;
  for (const auto& w : bus.writes)
    if (w.command == 0x32) lutWritten = true;
  assert(lutWritten);
  // Exit grayscale the way the facade does so the next FAST isn't promoted.
  driver.cleanupGrayscaleBuffers(bus, bw.data());
  bus.clear();
  driver.displayStart(bus, bw.data(), bw.data(), RefreshMode::Fast, true);
  assert(lastRegister(bus, 0x22) == 0xCF);  // LUT paint, then analog/clock off
  driver.displayFinish(bus, bw.data());
  assert(lastRegister(bus, 0x22) == 0xCF);
  assert(!driver._isScreenOn);
  // Deferred FAST must resync both planes from the frame retained by the facade.
  assert(lastPlane(bus, 0x24) == bw && lastPlane(bus, 0x26) == bw);
  bus.clear();
  driver.displayStart(bus, bw.data(), nullptr, RefreshMode::Half, true);
  assert(bus.waits == 1);  // black pulse done; target waveform still pending
  unsigned pulses = 0;
  for (const auto& w : bus.writes)
    if (w.command == 0x20) ++pulses;
  assert(pulses == 2);
  assert(lastPlane(bus, 0x26) == Bytes(bw.size(), 0));
  driver.displayFinish(bus, bw.data());
  assert(lastPlane(bus, 0x26) == bw && lastPlane(bus, 0x24) == bw);
  assert(lastRegister(bus, 0x22) == 0xCF);
  driver.deepSleep(bus);
  assert(lastRegister(bus, 0x10) == 0x03);
}

static void testDeferredGrayBase() {
  Uc8179Driver blocking, deferred;
  EpdBus first, second;
  const auto a = frame(3), b = frame(89), lsb = frame(14), msb = frame(29);
  for (auto pair : {std::pair<Uc8179Driver*, EpdBus*>{&blocking, &first}, {&deferred, &second}}) {
    auto& driver = *pair.first;
    auto& bus = *pair.second;
    driver.begin(bus);
    driver.beginGrayscale(bus, a.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    driver.displayGray(bus, a.data(), false, nullptr, false);
    driver.cleanupGrayscaleBuffers(bus, a.data());
    bus.clear();
  }
  blocking.beginGrayscale(first, b.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  assert(deferred.supportsDeferredGrayscaleBase());
  assert(deferred.displayGrayscaleBaseStart(second, b.data(), RefreshMode::Fast, false));
  assert(deferred._pendingGrayBase && deferred._pendingRefresh);
  // The post-waveform OLD-plane upload must not happen while the base is running.
  assert(second.writes.size() < first.writes.size());
  deferred.displayFinish(second, b.data());
  assert(!deferred._pendingGrayBase && !deferred._pendingRefresh);
  assert(first.writes.size() == second.writes.size());
  for (size_t i = 0; i < first.writes.size(); ++i) {
    assert(first.writes[i].command == second.writes[i].command);
    assert(first.writes[i].bytes == second.writes[i].bytes);
  }
  assert(deferred._bwPlanesSynced && deferred._oldPlaneValid);
  assert(!deferred._redriveAfterGray);
}

static void testDeferredGrayFacadeUsesCurrentDrawFrame() {
  Uc8179Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  const auto oldPage = frame(3), nextPage = frame(89);
  memcpy(display.getFrameBuffer(), oldPage.data(), oldPage.size());
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  memcpy(display.getFrameBuffer(), nextPage.data(), nextPage.size());
  display._bus.clear();
#ifdef EINK_DISPLAY_SINGLE_BUFFER_MODE
  assert(display.supportsDeferredGrayscaleBase());
  assert(display.displayGrayscaleBaseAsync(FreeInkDisplay::FAST_REFRESH));
#else
  assert(!display.supportsDeferredGrayscaleBase());
  assert(!display.displayGrayscaleBaseAsync(FreeInkDisplay::FAST_REFRESH));
#endif
  display.waitRefreshComplete();
  // Both the deferred single-buffer path and blocking dual-buffer fallback
  // must upload the newly drawn page, never the previous displayed buffer.
  for (auto command : {0x10, 0x13}) {
    const auto& bytes = lastPlane(display._bus, command);
    assert(bytes.size() == 60000);
    for (unsigned y = 0; y < 600; ++y)
      for (unsigned x = 0; x < 100; ++x) assert(bytes[y * 100 + x] == (y < 480 ? nextPage[(479 - y) * 100 + x] : 0xff));
  }
  display.releaseBuffers();
  free(driver._grayBase);
}



static void testTextWaveforms() {
  auto polarity = [](unsigned level) { return level == 1 ? 1 : level == 2 ? -1 : 0; };
  const int ssdDose[] = {17, -2, -2, -24};
  for (unsigned row = 0; row < 4; ++row) {
    int dose = 0;
    for (unsigned group = 0; group < 10; ++group)
      for (unsigned phase = 0; phase < 4; ++phase)
        dose += polarity((kX4ProTextSsd1677[row * 10 + group] >> (6 - phase * 2)) & 3) *
                kX4ProTextSsd1677[50 + group * 5 + phase];
    assert(dose == ssdDose[row]);
  }
  const int ucDose[] = {-22, -1, -1, 20};
  for (unsigned row = 1; row <= 4; ++row) {
    int dose = 0;
    for (unsigned group = 0; group < 7; ++group)
      for (unsigned phase = 0; phase < 4; ++phase)
        dose += polarity((kX4ProTextUc8179[row * 42 + group * 6] >> (6 - phase * 2)) & 3) *
                kX4ProTextUc8179[row * 42 + group * 6 + phase + 1] *
                kX4ProTextUc8179[row * 42 + group * 6 + 5];
    assert(dose == ucDose[row - 1]);
  }
  for (const auto* bank : {kX4ProTextUc8279, kX4ProTextUc8279Zhx}) {
    const int doseByRow[] = {-20, -2, -2, 15};
    for (unsigned row = 1; row <= 4; ++row) {
      int dose = 0;
      for (unsigned group = 0; group < 7; ++group)
        for (unsigned phase = 1; phase <= 2; ++phase) {
          const auto v = bank[row * 49 + group * 7 + phase];
          dose += polarity(v >> 6) * (v & 63) * bank[row * 49 + group * 7];
        }
      assert(dose == doseByRow[row - 1]);
    }
  }
}

template<class Driver>
static void testLegacyTextStrips() {
  Driver whole, strips;
  EpdBus a, b;
  whole.begin(a);
  strips.begin(b);
  const auto base = frame(2), lsb = frame(19), msb = frame(25);
  whole.display(a, base.data(), nullptr, RefreshMode::Full, false);
  strips.display(b, base.data(), nullptr, RefreshMode::Full, false);
  strips.setReaderRefresh(true); // image pages still paint their base separately
  a.clear(); b.clear();
  whole.copyGrayscaleLsb(a, lsb.data());
  whole.copyGrayscaleMsb(a, msb.data());
  for (auto plane : {GrayPlane::Lsb, GrayPlane::Msb})
    for (unsigned y = 0; y < 480; y += 80)
      strips.writeGrayscalePlaneStrip(b, plane, (plane == GrayPlane::Lsb ? lsb : msb).data() + y * 100, y, 80);
  assert(lastPlane(a, 0x10) == lastPlane(b, 0x10));
  assert(lastPlane(a, 0x13) == lastPlane(b, 0x13));
  free(whole._grayBase); free(strips._grayBase);
}

static void testTextAaCharge() {
  X4ProTextAa aa;
  aa.allocate(true, 100, 480);
  assert(aa.ready());
  Bytes base(48000, 0xff), zero(48000, 0);
  base[0] = 0x7f;
  auto compose = [&] {
    aa.begin(base.data());
    aa.stage(0, zero.data(), 0, 480);
    aa.stage(1, zero.data(), 0, 480);
    assert(aa.compose());
  };
  compose();
  assert(aa.high()[0] == 0x7f && aa.low()[0] == 0x7f);
  aa.finish(17, -2, -2, -24);
  assert(aa._median == -24);
  compose();
  assert(aa.high()[1] == 0xff && aa.low()[1] == 0); // unchanged white holds
  aa.finish(17, -2, -2, -24);
  base[0] = 0xff;
  compose();
  assert(aa.low()[0] == 0x80); // old black must receive the white drive
  aa.finish(17, -2, -2, -24);
  compose();
  assert(aa.low()[0] == 0x80); // accumulated positive charge needs another pulse
  aa.finish(17, -2, -2, -24);
  for (int i = 0; i < 200; ++i) { compose(); aa.finish(17, -2, -2, -24); }
  assert(aa.low()[0] == 0); // white eventually settles back to hold
  aa.begin(base.data());
  aa.stage(0, zero.data(), 80, 80);
  assert(!aa.compose());
  aa.invalidate();
  assert(!aa.onPanel() && !aa._chargeValid);
  fakeHeapCapsFail = true;
  X4ProTextAa failed;
  failed.allocate(true, 100, 480);
  assert(!failed.ready());
  fakeHeapCapsFail = false;
  // Sized to the panel: a 768x552 page stages in strips and composes whole.
  X4ProTextAa other;
  other.allocate(true, 96, 552);
  Bytes page(96 * 552, 0xff), mask(96 * 552, 0);
  page.back() = 0xfe;
  mask.back() = 0x02;
  other.begin(page.data());
  for (unsigned y = 0; y < 552; y += 184)
    for (unsigned plane = 0; plane < 2; ++plane) other.stage(plane, mask.data() + y * 96, y, 184);
  assert(other.planeComplete(0) && other.planeComplete(1) && other.compose());
  assert(other.high()[96 * 552 - 1] == 0xfc && other.low()[96 * 552 - 1] == 0xfe);
  other.stage(0, mask.data(), 552, 1);  // past the last row
  assert(!other.planeComplete(0));
}

template<class Driver>
static void testOnePassText() {
  Driver d;
  EpdBus bus;
  d.begin(bus);
  Bytes base(48000, 0xff), lsb(48000, 0), msb(48000, 0);
  base[0] = 0x7f;
  lsb[0] = 0x40;
  msb[0] = 0x20;
  d.display(bus, base.data(), nullptr, RefreshMode::Full, false);
  const auto imageEncoding = d.grayscaleCapabilities(GrayscaleMode::Absolute).encoding;
  d.setReaderRefresh(true);
  const auto caps = d.grayscaleCapabilities();
  assert(caps.base == GrayscaleBase::Combined && caps.stripUploads && !caps.asyncBase);
  assert(d.grayscaleCapabilities(GrayscaleMode::Absolute).encoding == imageEncoding);
  for (bool off : {false, true}) {
    base[1] = off ? 0x0f : 0xf0; // the next page must replace, not overlay, the previous text
    bus.clear();
    d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, off);
    for (unsigned y = 0; y < 480; y += 80) {
      d.writeGrayscalePlaneStrip(bus, GrayPlane::Lsb, lsb.data() + y * 100, y, 80);
      d.writeGrayscalePlaneStrip(bus, GrayPlane::Msb, msb.data() + y * 100, y, 80);
    }
    assert(bus.writes.empty()); // no intermediate B/W presentation
    d.displayGray(bus, base.data(), off, nullptr, false);
    assert(d._textAa.onPanel() && !d._textAa.active());
    assert(d._textAa.high()[0] == 0x1f);
    assert(d._textAa.high()[1] == base[1]);
    assert((d._textAa.low()[1] & static_cast<uint8_t>(~base[1])) == 0);
    assert((d._textAa.low()[0] & 0xe0) == 0x60); // black + both gray masks
    unsigned activations = 0;
    for (const auto& w : bus.writes) {
      if constexpr (std::is_same_v<Driver, Ssd1677Driver>) {
        if (w.command == 0x22 && w.bytes == Bytes{0xcc}) ++activations;
      } else if (w.command == 0x12) ++activations;
    }
    assert(activations == 1 && d._isScreenOn == !off);
    if constexpr (std::is_same_v<Driver, Ssd1677Driver>) {
      assert(lastPlane(bus, 0x24) == Bytes(d._textAa.high(), d._textAa.high() + 48000));
      assert(lastPlane(bus, 0x26) == Bytes(d._textAa.low(), d._textAa.low() + 48000));
    } else {
      const unsigned row = std::is_same_v<Driver, Uc8179Driver> ? 479 : 120;
      assert(lastPlane(bus, 0x10)[row * 100] == d._textAa.low()[0]);
      assert(lastPlane(bus, 0x13)[row * 100] == d._textAa.high()[0]);
      if constexpr (std::is_same_v<Driver, Uc8279X4Driver>) {
        assert(lastRegister(bus, 0x30) == d._cfg.pll);
        // AA uses the same RAM row order as B/W, including after power-on.
        unsigned panelSettings = 0;
        for (const auto& w : bus.writes) {
          if (w.command != 0x00) continue;
          assert(w.bytes == Bytes({d._cfg.psr0, d._cfg.psr1}));
          ++panelSettings;
        }
        assert(panelSettings == 2);
      }
    }
    bus.clear();
    d.cleanupGrayscaleBuffers(bus, base.data());
    for (const auto& w : bus.writes) assert(w.command != 0x12 && w.command != 0x20);
  }
  d.setReaderRefresh(false);
  bus.clear();
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, true);
  assert(!d._textAa.onPanel() && !bus.writes.empty());
  d.setReaderRefresh(true);
  d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  bus.clear();
  d.cleanupGrayscaleBuffers(bus, base.data());
  assert(!d._textAa.active() && !d._textAa.onPanel() && !bus.writes.empty());
  d.beginGrayscale(bus, base.data(), GrayscaleMode::Overlay, RefreshMode::Fast, false);
  d.copyGrayscaleLsb(bus, lsb.data());
  bus.clear();
  d.displayGray(bus, base.data(), false, nullptr, false);
  assert(bus.writes.empty() && !d._textAa.onPanel()); // refuse incomplete page
  d.setReaderRefresh(false);
  d.display(bus, base.data(), nullptr, RefreshMode::Fast, true);
  assert(!d._textAa.onPanel());
  if constexpr (!std::is_same_v<Driver, Ssd1677Driver>) free(d._grayBase);
}

template<class Driver>
static void testTextAaAllocationFailure() {
  Driver d;
  EpdBus bus;
  fakeHeapCapsFail = true;
  d.begin(bus);
  fakeHeapCapsFail = false;
  d.setReaderRefresh(true);
  assert(!d._textAa.ready());
  assert(d.grayscaleCapabilities().base == GrayscaleBase::Separate);
  if constexpr (!std::is_same_v<Driver, Ssd1677Driver>) free(d._grayBase);
}


// --- CROSSBOY item 6: turbo ------------------------------------------------
//
// PLAN.md item 6 task 2: "Defaults are untouched. With tuning at (0,0), DU
// scale 0, diff window off and SPI at the driver default, every refresh must
// behave exactly like stock." Acceptance: "With turbo off, the screen behaves
// exactly as in item 4. The auditor diffs the refresh calls made."
//
// That is literally testable, because the fake bus records every command byte
// and payload. So this diffs the refresh calls.

// The bus traffic of one genuine Fast refresh.
//
// The FIRST refresh after begin() is promoted to a full clear -- no PFS, the GC
// temperature, the full CDI -- so it is not the one to measure. This settles
// with one refresh, clears the bus, and returns the second.
static std::vector<std::pair<uint8_t, Bytes>> refreshTrace(void (*configure)(FreeInkDisplay&),
                                                           FreeInkDisplay::RefreshMode mode) {
  static const auto page = frame(91), page2 = frame(92);
  Uc8279X4Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  std::memcpy(display.getFrameBuffer(), page.data(), page.size());
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);  // promoted to a full clear
  if (configure != nullptr) configure(display);
  std::memcpy(display.getFrameBuffer(), page2.data(), page2.size());
  display._bus.clear();
  display.displayBuffer(mode);
  std::vector<std::pair<uint8_t, Bytes>> trace;
  for (const auto& w : display._bus.writes) trace.emplace_back(w.command, w.bytes);
  display.releaseBuffers();
  free(driver._grayBase);
  return trace;
}

static std::vector<std::pair<uint8_t, Bytes>> fastRefreshTrace(void (*configure)(FreeInkDisplay&)) {
  return refreshTrace(configure, FreeInkDisplay::FAST_REFRESH);
}

static bool traceHas(const std::vector<std::pair<uint8_t, Bytes>>& trace, uint8_t command) {
  for (const auto& w : trace) {
    if (w.first == command) return true;
  }
  return false;
}

static uint8_t firstByteOf(const std::vector<std::pair<uint8_t, Bytes>>& trace, uint8_t command) {
  for (const auto& w : trace) {
    if (w.first == command && !w.second.empty()) return w.second[0];
  }
  assert(false);
  return 0;
}

static size_t countOf(const std::vector<std::pair<uint8_t, Bytes>>& trace, uint8_t command) {
  size_t n = 0;
  for (const auto& w : trace) {
    if (w.first == command) ++n;
  }
  return n;
}

static void testTurboOffIsByteIdenticalToStock() {
  // Stock: nothing configured at all.
  const auto stock = fastRefreshTrace(nullptr);
  assert(!stock.empty());

  // Turbo explicitly OFF, every knob at the value meaning "the driver's own".
  // This must produce the SAME traffic, command for command and byte for byte,
  // not merely a working refresh.
  const auto off = fastRefreshTrace([](FreeInkDisplay& d) {
    d.setFastRefreshTuning(0, 0);
    d.setFastRefreshDuScale(0);
    d.setFastRefreshDiffWindow(false);
    d.setDisplaySpiHz(0);
  });
  assert(off.size() == stock.size());
  for (size_t i = 0; i < stock.size(); ++i) {
    assert(off[i].first == stock[i].first);
    assert(off[i].second == stock[i].second);
  }

  // Comparing the two traces above only proves the knobs are consistent with
  // each other -- both run this same patched code. So pin what a stock Fast
  // refresh ACTUALLY sends, which is the state item 4 shipped:
  //
  //  - the DU temperature, not a tuned one;
  //  - NO frame-rate write at all (stock leaves PLL where begin() put it);
  //  - NO waveform bank (0x20..0x24), because the panel runs its own;
  //  - PSR with the REG bit CLEAR, which is what selects that built-in one.
  assert(firstByteOf(stock, 0xE5) == 0x5A);
  assert(!traceHas(stock, 0x30));
  for (uint8_t lut = 0x20; lut <= 0x24; ++lut) assert(!traceHas(stock, lut));
  assert((firstByteOf(stock, 0x00) & 0x20) == 0);
  // And it is a partial/fast trigger, not a promoted full one.
  assert(firstByteOf(stock, 0x50) == 0xD7);
  assert(traceHas(stock, 0x03));

  // The SPI clock is back to the driver's own rather than left at 0.
  Uc8279X4Driver probe;
  assert(probe.spiHz() != 0);
}

static void testTurboOnChangesExactlyTheRegistersItShould() {
  const auto stock = fastRefreshTrace(nullptr);

  // Temperature alone.
  const auto hot = fastRefreshTrace([](FreeInkDisplay& d) { d.setFastRefreshTuning(0x32, 0); });
  assert(firstByteOf(hot, 0xE5) == 0x32);
  assert(!traceHas(hot, 0x30));

  // Frame rate alone.
  const auto fastPll = fastRefreshTrace([](FreeInkDisplay& d) { d.setFastRefreshTuning(0, 0x0F); });
  assert(firstByteOf(fastPll, 0xE5) == firstByteOf(stock, 0xE5));
  assert(firstByteOf(fastPll, 0x30) == 0x0F);
  assert(countOf(fastPll, 0x30) == 1);

  // Waveform alone: the five tables appear, and PSR now KEEPS its REG bit, or
  // the panel would ignore the bank we just sent and silently run the OTP
  // waveform -- a turbo that did nothing.
  const auto scaled = fastRefreshTrace([](FreeInkDisplay& d) { d.setFastRefreshDuScale(40); });
  for (uint8_t lut = 0x20; lut <= 0x24; ++lut) assert(countOf(scaled, lut) == 1);
  assert((firstByteOf(scaled, 0x00) & 0x20) != 0);
  assert(!traceHas(scaled, 0x30));
}

static void testTheScaledDuBankKeepsLevelsAndShortensPhases() {
  const auto turbo = fastRefreshTrace([](FreeInkDisplay& d) { d.setFastRefreshDuScale(40); });
  const Bytes* table = nullptr;
  for (const auto& w : turbo) {
    if (w.first == 0x20) {
      table = &w.second;
      break;
    }
  }
  assert(table != nullptr);
  assert(table->size() == 42);

  bool shortened = false;
  for (size_t i = 0; i < 42; ++i) {
    const size_t pos = i % 7;
    const uint8_t stockByte = kUc8279X3_BwDu[0][1 + i];
    const uint8_t sentByte = (*table)[i];
    if (pos < 1 || pos > 4) {
      // Levels and repeats are NOT touched: whichever table turns a pixel
      // black in a stock DU refresh must do so here too.
      assert(sentByte == stockByte);
      continue;
    }
    // The top two bits are the rail, and they are preserved.
    assert((sentByte & 0xC0) == (stockByte & 0xC0));
    const uint8_t stockFrames = stockByte & 0x3F;
    const uint8_t sentFrames = sentByte & 0x3F;
    if (stockFrames <= 1) {
      // 0 means the phase is unused, and a 1 cannot be rounded down without
      // dropping it, so both are left exactly alone.
      assert(sentFrames == stockFrames);
    } else {
      assert(sentFrames >= 1);
      assert(sentFrames <= stockFrames);
      if (sentFrames < stockFrames) shortened = true;
    }
  }
  // The whole point: something actually got shorter.
  assert(shortened);

  // MUTATION NOTE: `if (pos < 1 || pos > 4) continue;` cannot be killed by any
  // test, and that is a fact about the bank rather than a gap here. Scaling
  // only changes a byte whose low six bits exceed 1, and every level byte
  // (pos 0) and repeat byte (pos 5, 6) in kUc8279X3_BwDu is 0 or 1. So dropping
  // the guard is behaviourally equivalent ON THIS DATA. It stays because it is
  // what makes the function safe for a bank that is not this one -- do not
  // "simplify" it away on the strength of a green suite.
  for (size_t t = 0; t < 5; ++t) {
    for (size_t g = 0; g < 6; ++g) {
      for (size_t pos : {size_t{0}, size_t{5}, size_t{6}}) {
        assert((kUc8279X3_BwDu[t][1 + g * 7 + pos] & 0x3F) <= 1);
      }
    }
  }

  // 100 percent is a no-op scale, so the bank is loaded unchanged -- useful as
  // the A/B control when judging ghosting on the device.
  const auto unscaled = fastRefreshTrace([](FreeInkDisplay& d) { d.setFastRefreshDuScale(100); });
  for (const auto& w : unscaled) {
    if (w.first != 0x20) continue;
    for (size_t i = 0; i < 42; ++i) assert(w.second[i] == kUc8279X3_BwDu[0][1 + i]);
  }
}

static void testTheStockFrameRateComesBackAfterTurbo() {
  // A turbo Fast refresh, then a stock one on the same driver: PLL must be
  // re-sent with the config's value rather than left at the turbo rate, or the
  // reader's own page turns keep the game's frame rate after quitting.
  static const auto page = frame(93);
  Uc8279X4Driver driver;
  FreeInkDisplay display(12, 11, 13, 18, 14, 6);
  display._driver = &driver;
  display.begin();
  std::memcpy(display.getFrameBuffer(), page.data(), page.size());
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);  // settle the full clear

  display.setFastRefreshTuning(0, 0x0F);
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);

  display.setFastRefreshTuning(0, 0);  // leaving the game
  display._bus.clear();
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  uint8_t pll = 0x0F;
  size_t writes = 0;
  for (const auto& w : display._bus.writes) {
    if (w.command == 0x30 && !w.bytes.empty()) {
      ++writes;
      pll = w.bytes[0];
    }
  }
  assert(writes == 1);
  assert(pll != 0x0F);  // back to the config's rate

  // Exactly once, though: the refresh after that must be silent again, which is
  // what keeps the restore off the hot path.
  display._bus.clear();
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  for (const auto& w : display._bus.writes) assert(w.command != 0x30);

  display.releaseBuffers();
  free(driver._grayBase);
}


// Why scaling this bank needs no DC repair, unlike the grayscale one.
//
// makeQualityBank() in the driver goes to real trouble after time-scaling the
// XTH4 four-grey waveform: it walks the phases and nudges them until the VSH
// and VSL frame counts cancel again, because a naive cut breaks DC balance and
// a DC-imbalanced grey waveform burns the panel.
//
// loadScaledDuLut() does none of that, and this is the reason: every table in
// the DU bank drives at most ONE rail. There are no opposing phases within a
// table for scaling to unbalance, so proportional scaling can only reduce the
// magnitude of each table's charge while keeping its sign -- strictly less DC
// stress than stock, not more. (A DU waveform is not DC-balanced to begin
// with. That is why DU ghosts and why a periodic full refresh exists.)
//
// If the bank is ever replaced with one that drives both rails in a single
// table, this fires, and the answer then is to port makeQualityBank's repair.
static void testTheDuBankIsSingleRailSoScalingCannotUnbalanceIt() {
  for (size_t t = 0; t < 5; ++t) {
    bool drivesVsh = false, drivesVsl = false;
    int net = 0;
    for (size_t g = 0; g < 6; ++g) {
      for (size_t i = 1; i <= 4; ++i) {
        const uint8_t b = kUc8279X3_BwDu[t][1 + g * 7 + i];
        const uint8_t frames = b & 0x3F;
        if (frames == 0) continue;
        const uint8_t rail = static_cast<uint8_t>(b >> 6);
        if (rail == 1) {
          drivesVsh = true;
          net += frames;
        } else if (rail == 2) {
          drivesVsl = true;
          net -= frames;
        }
      }
    }
    assert(!(drivesVsh && drivesVsl));

    // And the charge the SCALED bank actually delivers -- recomputed under the
    // driver's own per-phase rule, not by scaling the total -- keeps the sign
    // and shrinks the magnitude. It cannot reach zero either, because a phase
    // the stock bank drives is never scaled out of existence.
    int scaledNet = 0;
    bool anyDriven = false;
    for (size_t g = 0; g < 6; ++g) {
      for (size_t i = 1; i <= 4; ++i) {
        const uint8_t b = kUc8279X3_BwDu[t][1 + g * 7 + i];
        const uint8_t frames = b & 0x3F;
        if (frames == 0) continue;
        unsigned kept = frames;
        if (frames > 1) {
          kept = (frames * 40u) / 100u;
          if (kept == 0) kept = 1;
        }
        const uint8_t rail = static_cast<uint8_t>(b >> 6);
        if (rail == 1 || rail == 2) anyDriven = true;
        if (rail == 1) {
          scaledNet += static_cast<int>(kept);
        } else if (rail == 2) {
          scaledNet -= static_cast<int>(kept);
        }
      }
    }
    assert((net > 0) == (scaledNet > 0));
    assert((net < 0) == (scaledNet < 0));
    assert(std::abs(scaledNet) <= std::abs(net));
    assert(anyDriven == (net != 0));
  }
}


// Turbo is a FAST-refresh setting, and a full refresh during a game -- the
// periodic de-ghost, or the cleaning pass turbo itself asks for -- must run the
// panel's own waveform at the panel's own rate. Otherwise the one refresh whose
// job is to undo DU's ghosting would be driven by the shortened DU bank.
static void testAFullRefreshIsStockEvenWithTurboConfigured() {
  const auto stockFull = refreshTrace(nullptr, FreeInkDisplay::FULL_REFRESH);
  const auto turboFull = refreshTrace(
      [](FreeInkDisplay& d) {
        d.setFastRefreshTuning(0x32, 0x0F);
        d.setFastRefreshDuScale(40);
      },
      FreeInkDisplay::FULL_REFRESH);

  // The GC temperature, not the tuned one.
  assert(firstByteOf(turboFull, 0xE5) == firstByteOf(stockFull, 0xE5));
  // No shortened bank, and PSR still selects the panel's built-in waveform.
  for (uint8_t lut = 0x20; lut <= 0x24; ++lut) assert(!traceHas(turboFull, lut));
  assert((firstByteOf(turboFull, 0x00) & 0x20) == 0);
  // The frame rate is the config's. Stock writes none at all here; the turbo
  // case may write one, but only to put _cfg.pll back.
  assert(!traceHas(stockFull, 0x30));
  if (traceHas(turboFull, 0x30)) assert(firstByteOf(turboFull, 0x30) != 0x0F);
}

int main(int argc, char** argv) {
  testTurboOffIsByteIdenticalToStock();
  testTurboOnChangesExactlyTheRegistersItShould();
  testAFullRefreshIsStockEvenWithTurboConfigured();
  testTheScaledDuBankKeepsLevelsAndShortensPhases();
  testTheDuBankIsSingleRailSoScalingCannotUnbalanceIt();
  testTheStockFrameRateComesBackAfterTurbo();

  if (argc > 1 && std::strcmp(argv[1], "metalio") == 0) {
    testMetalio();
    std::puts("Metalio refresh, temperature, grayscale fallback and async power-down passed");
    return 0;
  }
  if (argc > 1) {
    testStickyAbsolute();
    std::puts("Sticky absolute capability, activation, power-down and B/W recovery passed");
    return 0;
  }
  testTextWaveforms();
  testLegacyTextStrips<Uc8179Driver>();
  testLegacyTextStrips<Uc8279X4Driver>();
  testTextAaCharge();
  for (auto board : {BoardConfig::Board::XteinkX4Pro, BoardConfig::Board::XteinkX4Classic}) {
    BoardConfig::ACTIVE.board = board;
    testOnePassText<Ssd1677Driver>();
    testOnePassText<Uc8179Driver>();
    testTextAaAllocationFailure<Ssd1677Driver>();
    testTextAaAllocationFailure<Uc8179Driver>();
    testTextAaAllocationFailure<Uc8279X4Driver>();
    for (uint8_t variant : {0x02, 0x03, 0x67, 0x68, 0x69}) {
      BoardConfig::ACTIVE.displayControllerVariant = variant;
      testOnePassText<Uc8279X4Driver>();
    }
  }
  BoardConfig::ACTIVE.board = BoardConfig::Board::XteinkX4Pro;
  testDeferredGrayBase();
  testDeferredGrayFacadeUsesCurrentDrawFrame();
  testUc8179GrayShadeSplit();
  testUc8279X4WaveformSelection();
  testDirectSleep<Uc8179Driver>();
  testDirectSleep<Uc8279X4Driver>();
  testUltraChipAbsolute<Uc8179Driver>(true, 0, false);
  for (uint8_t variant : {0x02, 0x68, 0x69}) {
    BoardConfig::ACTIVE.displayControllerVariant = variant;
    testUltraChipAbsolute<Uc8279X4Driver>(false, 120, true);
  }
  testAbsolutePipeline();
  testCapabilities();
  testStream<Uc8179Driver>(true, 0);
  testStream<Uc8279X4Driver>(false, 120);
  testSsd();
  testAsyncFrame<Uc8179Driver>();
  testAsyncFrame<Uc8279X4Driver>();
#ifndef EINK_DISPLAY_SINGLE_BUFFER_MODE
  testGrayCleanupBaseline();
#endif
  std::puts("Pro plane bytes, transaction counts, clean refreshes, power state and async frame ownership passed");
}
