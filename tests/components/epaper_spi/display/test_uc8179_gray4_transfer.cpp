#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

#include "../common.h"
#include "esphome/components/epaper_spi/epaper_spi_uc8179_gray4.h"

namespace esphome::epaper_spi::testing {

class TestableUC8179Gray4 : public EPaperUC8179Gray4 {
 public:
  TestableUC8179Gray4(uint16_t width, uint16_t height) : EPaperUC8179Gray4("test", width, height, nullptr, 0) {}
  ~TestableUC8179Gray4() { this->high_frequency_loop_.stop(); }

  void install(spi::SPIDelegate *delegate, uint8_t full_update_every = 1) {
    this->delegate_ = delegate;
    this->set_dc_pin(&this->dc);
    ASSERT_TRUE(this->init_buffer_(this->buffer_length_));
    this->set_full_update_every(full_update_every);
    this->init_previous_frame_();
  }

  /// One push through the base class's state machine, which decides when the previous frame is whole.
  void run_push() {
    this->sent_count_ = 0;
    this->state_ = EPaperState::TRANSFER_DATA;
    while (this->state_ == EPaperState::TRANSFER_DATA)
      this->process_state_();
  }

  int run_transfer_counting_calls() {
    int calls = 1;
    while (!this->transfer_data())
      calls++;
    return calls;
  }

  void set_partial(bool partial) { this->partial_ = partial; }
  bool has_comparison_frame() const { return this->sent_.is_valid(); }
  uint16_t next_delay() const { return this->next_delay_; }

  using EPaperUC8179Gray4::deep_sleep;
  using EPaperUC8179Gray4::initialise;
  using EPaperUC8179Gray4::power_off;
  using EPaperUC8179Gray4::reset;
  using EPaperUC8179Gray4::transfer_data;

  RecordingPin dc;
};

using Bytes = std::vector<uint8_t>;

namespace {

Color color_for_level(uint8_t level) {
  static constexpr uint8_t GRAYS[4] = {0, 85, 170, 255};
  const uint8_t v = GRAYS[level];
  return Color(v, v, v);
}

void draw_row(TestableUC8179Gray4 &display, int y, const std::vector<uint8_t> &levels) {
  for (size_t x = 0; x != levels.size(); x++)
    display.draw_pixel_at((int) x, y, color_for_level(levels[x]));
}

size_t count(const Bytes &commands, uint8_t command) { return std::count(commands.begin(), commands.end(), command); }

}  // namespace

/// A full update selects the forced-temperature four-level OTP waveform (0xE0/0xE5), then sends
/// inverted low bits to DTM1 (0x10) and inverted high bits to DTM2 (0x13), matching Waveshare's
/// EPD_7IN5_V2_Display_4Gray.
TEST(EPaperUC8179Gray4, FullPushSendsWaveformAndInvertedPlanes) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 1);

  // Levels 0,1,2,3,0,1,2,3 -> low bits 01010101 (0x55), high bits 00110011 (0x33)
  // Inverted on the wire (white = 0): DTM1 = 0xAA, DTM2 = 0xCC
  draw_row(display, 0, {0, 1, 2, 3, 0, 1, 2, 3});
  display.set_partial(false);
  display.run_push();

  EXPECT_EQ(bus.data[0xE0], (Bytes{0x02}));
  EXPECT_EQ(bus.data[0xE5], (Bytes{0x5F}));
  EXPECT_EQ(count(bus.commands, 0x00), 0u) << "full update overrode PSR";
  EXPECT_EQ(count(bus.commands, 0x50), 0u) << "full update overrode CDI";
  EXPECT_EQ(count(bus.commands, 0x91), 0u) << "full update entered partial mode";
  EXPECT_EQ(bus.data[0x10], (Bytes{0xAA})) << "DTM1 did not receive inverted low bits";
  EXPECT_EQ(bus.data[0x13], (Bytes{0xCC})) << "DTM2 did not receive inverted high bits";
}

/// With partial updates enabled, a full update records the shown levels for the next partial update.
/// A partial update configures ±15 V / register LUT / 100 Hz PLL in initialise(), then loads the
/// 42-byte register LUTs (0x20-0x24) with 0x50 = 0xA9/0x07 and partial window, sending non-inverted
/// previous bits to DTM1 and new bits to DTM2 (1 = white), and updates the stored frame.
TEST(EPaperUC8179Gray4, PartialPushSendsPreviousAndNewHighBitsWithRegisterPartialLut) {
  TestableUC8179Gray4 display(8, 2);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 5);
  ASSERT_TRUE(display.has_comparison_frame());

  // Row 0: 0,1,2,3,0,1,2,3 -> high bits 0x33
  // Row 1: all dark (level 1) -> high bits 0x00
  draw_row(display, 0, {0, 1, 2, 3, 0, 1, 2, 3});
  draw_row(display, 1, {1, 1, 1, 1, 1, 1, 1, 1});
  display.set_partial(false);
  display.run_push();
  bus.clear();

  // Change left half of row 1 to light (level 2) -> high bits 0xF0
  draw_row(display, 1, {2, 2, 2, 2, 1, 1, 1, 1});
  display.set_partial(true);
  ASSERT_TRUE(display.initialise(true));
  EXPECT_EQ(bus.data[0x01], (Bytes{0x07, 0x07, 0x3F, 0x3F}));
  EXPECT_EQ(bus.data[0x00], (Bytes{0x3F}));
  EXPECT_EQ(bus.data[0x30], (Bytes{0x0B}));
  EXPECT_EQ(count(bus.commands, 0x04), 1u);
  EXPECT_EQ(display.next_delay(), 20u);
  bus.clear();

  display.run_push();

  EXPECT_EQ(count(bus.commands, 0x06), 0u) << "partial update sent 4-gray booster setting";
  EXPECT_EQ(count(bus.commands, 0xE5), 0u) << "partial update used OTP temperature register";
  EXPECT_EQ(bus.data[0x50], (Bytes{0xA9, 0x07}));
  for (uint8_t cmd = 0x20; cmd <= 0x24; cmd++)
    EXPECT_EQ(bus.data[cmd].size(), 42u);
  EXPECT_EQ(bus.data[0x22][0], 0x80u);
  EXPECT_EQ(bus.data[0x23][0], 0x40u);
  EXPECT_EQ(count(bus.commands, 0x91), 1u);
  EXPECT_EQ(bus.data[0x90], (Bytes{0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x01, 0x01}));
  EXPECT_EQ(bus.data[0x10], (Bytes{0x33, 0x00})) << "DTM1 did not receive previous high bits";
  EXPECT_EQ(bus.data[0x13], (Bytes{0x33, 0xF0})) << "DTM2 did not receive new high bits";

  // A second partial compares against the frame just sent
  bus.clear();
  display.run_push();
  EXPECT_EQ(bus.data[0x10], (Bytes{0x33, 0xF0})) << "sent_ was not updated by the previous partial";
  EXPECT_EQ(bus.data[0x13], (Bytes{0x33, 0xF0}));
}

/// Fast full-screen 8-bit grayscale blit matches per-pixel drawing.
TEST(EPaperUC8179Gray4, BlitGray8MatchesDrawPixelAt) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 1);

  const uint8_t pixels[8] = {0, 85, 170, 255, 42, 43, 128, 213};
  ASSERT_TRUE(display.blit_gray8(pixels, 8, 1));
  display.set_partial(false);
  display.run_push();

  // Levels 0,1,2,3,0,1,2,3 -> inverted DTM1 = 0xAA, DTM2 = 0xCC
  EXPECT_EQ(bus.data[0x10], (Bytes{0xAA}));
  EXPECT_EQ(bus.data[0x13], (Bytes{0xCC}));
}

/// Changing a gray pixel to black or white on the same side of 50% (light-gray -> white, or
/// dark-gray -> black) must actively drive the pixel so it does not leave a gray ghost behind,
/// while genuinely unchanged gray pixels stay undriven.
TEST(EPaperUC8179Gray4, PartialPushDrivesChangedGraysAndPreservesUnchangedGrays) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 5);

  // Full push with: [2(L), 1(D), 2(L), 1(D), 3(W), 0(B), 2(L), 1(D)]
  draw_row(display, 0, {2, 1, 2, 1, 3, 0, 2, 1});
  display.set_partial(false);
  display.run_push();
  bus.clear();

  // Partial update:
  // px 0: 2->3 (light gray erased to white) -> MUST drive 0->1
  // px 1: 1->0 (dark gray drawn to black)   -> MUST drive 1->0
  // px 2: 2->2 (unchanged light gray)       -> undriven 1->1
  // px 3: 1->1 (unchanged dark gray)        -> undriven 0->0
  // px 4: 3->2 (white to light gray)        -> already target 3, undriven 1->1
  // px 5: 0->1 (black to dark gray)         -> already target 0, undriven 0->0
  // px 6: 2->0 (light gray to black)        -> drive 1->0
  // px 7: 1->3 (dark gray to white)         -> drive 0->1
  // Expected DTM1 (old): 0 1 1 0 1 0 1 0 = 0x6A
  // Expected DTM2 (new): 1 0 1 0 1 0 0 1 = 0xA9
  draw_row(display, 0, {3, 0, 2, 1, 2, 1, 0, 3});
  display.set_partial(true);
  display.run_push();

  EXPECT_EQ(bus.data[0x10], (Bytes{0x6A})) << "DTM1 did not force transitions for changed gray pixels";
  EXPECT_EQ(bus.data[0x13], (Bytes{0xA9})) << "DTM2 did not match new B/W targets";

  // Next partial with the same buffer: every pixel now matches what is on the panel (or its B/W
  // target), so DTM1 and DTM2 must match (all undriven: 1 0 1 0 1 0 0 1 = 0xA9).
  bus.clear();
  display.run_push();
  EXPECT_EQ(bus.data[0x10], (Bytes{0xA9}));
  EXPECT_EQ(bus.data[0x13], (Bytes{0xA9}));
}

/// Partial updates turned on after setup allocate the comparison frame at the next reset and set
/// the post-reset settle delay. Until a whole frame has been sent into it, a partial update falls
/// back to a full four-level push.
TEST(EPaperUC8179Gray4, PartialUpdatesTurnedOnAfterSetupAllocateAtResetAndWaitForFullFrame) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 1);
  ASSERT_FALSE(display.has_comparison_frame());

  display.set_full_update_every(5);
  ASSERT_TRUE(display.reset());
  EXPECT_EQ(display.next_delay(), 20u);
  ASSERT_TRUE(display.has_comparison_frame());

  draw_row(display, 0, {0, 1, 2, 3, 0, 1, 2, 3});
  display.set_partial(true);
  display.run_push();

  EXPECT_EQ(count(bus.commands, 0x91), 0u) << "partial mode used before previous frame was populated";
  EXPECT_EQ(bus.data[0x10], (Bytes{0xAA})) << "did not fall back to four-level low-bit plane";
  EXPECT_EQ(bus.data[0x13], (Bytes{0xCC}));

  // Now that sent_ holds a complete frame, the next partial update uses it
  bus.clear();
  display.set_partial(true);
  display.run_push();
  EXPECT_EQ(count(bus.commands, 0x91), 1u);
  EXPECT_EQ(bus.data[0x10], (Bytes{0x33}));
  EXPECT_EQ(bus.data[0x13], (Bytes{0x33}));
}

/// Power-off floats VCOM/border (0x50 = 0xF7) before 0x02, and deep sleep always sleeps even with
/// partial updates enabled, matching Waveshare's EPD_7IN5_V2_Sleep.
TEST(EPaperUC8179Gray4, PowerOffAndDeepSleepMatchWaveshareSleep) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 5);

  display.power_off();
  display.deep_sleep();

  EXPECT_EQ(bus.commands, (Bytes{0x50, 0x02, 0x07}));
  EXPECT_EQ(bus.data[0x50], (Bytes{0xF7}));
  EXPECT_EQ(bus.data[0x07], (Bytes{0xA5}));
}

/// A chunked push that yields mid-transfer resumes cleanly across both planes, and a full update
/// requested mid-partial waits for the next update.
TEST(EPaperUC8179Gray4, YieldingPartialTransferResumesAndIgnoresMidTransferFullRequest) {
  // 1200 bytes per plane -> 2 chunks (1024 + 176) per plane, 4 writes total
  TestableUC8179Gray4 display(8, 1200);
  RecordingDelegate bus(&display.dc, 6);
  display.install(&bus, 5);

  // First full push to populate sent_
  display.fill(Color::WHITE);
  display.set_partial(false);
  display.run_push();
  bus.clear();

  // Partial push with black rows
  display.fill(Color::BLACK);
  display.set_partial(true);
  ASSERT_FALSE(display.transfer_data());
  display.request_full_update();
  const int calls = 1 + display.run_transfer_counting_calls();

  EXPECT_GT(calls, 1) << "transfer never yielded";
  EXPECT_EQ(count(bus.commands, 0x91), 1u);
  EXPECT_EQ(bus.data[0x10], Bytes(1200, 0xFF)) << "DTM1 did not carry previous white frame (1 = white)";
  EXPECT_EQ(bus.data[0x13], Bytes(1200, 0x00)) << "DTM2 did not carry new black frame (0 = black)";
}

}  // namespace esphome::epaper_spi::testing
