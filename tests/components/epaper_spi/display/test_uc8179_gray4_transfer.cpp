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

  using EPaperUC8179Gray4::deep_sleep;
  using EPaperUC8179Gray4::reset;
  using EPaperUC8179Gray4::transfer_data;

  RecordingPin dc;
};

using Bytes = std::vector<uint8_t>;

namespace {

Color color_for_level(uint8_t level) {
  static constexpr uint8_t GRAYS[4] = {0, 64, 128, 255};
  const uint8_t v = GRAYS[level];
  return Color(v, v, v);
}

void draw_row(TestableUC8179Gray4 &display, int y, const std::vector<uint8_t> &levels) {
  for (size_t x = 0; x != levels.size(); x++)
    display.draw_pixel_at((int) x, y, color_for_level(levels[x]));
}

size_t count(const Bytes &commands, uint8_t command) { return std::count(commands.begin(), commands.end(), command); }

}  // namespace

/// A full update sends the inverted low bits to DTM1 (0x10) and inverted high bits to DTM2 (0x13),
/// and selects the four-level OTP waveform without entering partial mode.
TEST(EPaperUC8179Gray4, FullPushSendsInvertedLowAndHighBitPlanes) {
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

/// With partial updates enabled, a full update records the high bits for the next partial update.
/// A partial update then enables the register LUTs and partial window, sending the previous high
/// bits to DTM1 and the new high bits to DTM2, both inverted, and updates the stored frame.
TEST(EPaperUC8179Gray4, PartialPushSendsPreviousAndNewHighBitsWithRegisterLuts) {
  TestableUC8179Gray4 display(8, 2);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 5);
  ASSERT_TRUE(display.has_comparison_frame());

  // Row 0: 0,1,2,3,0,1,2,3 -> high bits 0x33, inverted 0xCC
  // Row 1: all dark (level 1) -> high bits 0x00, inverted 0xFF
  draw_row(display, 0, {0, 1, 2, 3, 0, 1, 2, 3});
  draw_row(display, 1, {1, 1, 1, 1, 1, 1, 1, 1});
  display.set_partial(false);
  display.run_push();
  bus.clear();

  // Change left half of row 1 to light (level 2) -> high bits 0xF0, inverted 0x0F
  draw_row(display, 1, {2, 2, 2, 2, 1, 1, 1, 1});
  display.set_partial(true);
  display.run_push();

  EXPECT_EQ(bus.data[0xE0], (Bytes{0x02}));
  EXPECT_EQ(bus.data[0xE5], (Bytes{0x5F}));
  EXPECT_EQ(bus.data[0x00], (Bytes{0x3F}));
  EXPECT_EQ(bus.data[0x50], (Bytes{0xA9, 0x07}));
  EXPECT_EQ(count(bus.commands, 0x91), 1u);
  EXPECT_EQ(bus.data[0x90], (Bytes{0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x01, 0x01}));
  EXPECT_EQ(bus.data[0x10], (Bytes{0xCC, 0xFF})) << "DTM1 did not receive previous high bits";
  EXPECT_EQ(bus.data[0x13], (Bytes{0xCC, 0x0F})) << "DTM2 did not receive new high bits";

  // A second partial compares against the frame just sent
  bus.clear();
  display.run_push();
  EXPECT_EQ(bus.data[0x10], (Bytes{0xCC, 0x0F})) << "sent_ was not updated by the previous partial";
  EXPECT_EQ(bus.data[0x13], (Bytes{0xCC, 0x0F}));
}

/// Partial updates turned on after setup allocate the comparison frame at the next reset.
/// Until a whole frame has been sent into it, a partial update falls back to a full four-level push.
TEST(EPaperUC8179Gray4, PartialUpdatesTurnedOnAfterSetupAllocateAtResetAndWaitForFullFrame) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 1);
  ASSERT_FALSE(display.has_comparison_frame());

  display.set_full_update_every(5);
  ASSERT_TRUE(display.reset());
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
  EXPECT_EQ(bus.data[0x10], (Bytes{0xCC}));
  EXPECT_EQ(bus.data[0x13], (Bytes{0xCC}));
}

/// Every update sends both planes, so deep sleep is always used even with partial updates enabled.
TEST(EPaperUC8179Gray4, DeepSleepAlwaysSleepsWithPartialUpdatesEnabled) {
  TestableUC8179Gray4 display(8, 1);
  RecordingDelegate bus(&display.dc);
  display.install(&bus, 5);

  display.deep_sleep();

  EXPECT_EQ(bus.commands, (Bytes{0x07}));
  EXPECT_EQ(bus.data[0x07], (Bytes{0xA5}));
}

/// A chunked push that yields mid-transfer resumes cleanly across both planes, and a full update
/// requested mid-partial waits for the next update.
TEST(EPaperUC8179Gray4, YieldingPartialTransferResumesAndIgnoresMidTransferFullRequest) {
  // 160 bytes per plane -> 2 chunks (128 + 32) per plane, 4 writes total
  TestableUC8179Gray4 display(8, 160);
  RecordingDelegate bus(&display.dc, 6);
  display.install(&bus, 5);

  // First full push to populate sent_
  display.fill(Color::WHITE);
  display.set_partial(false);
  display.run_push();
  bus.clear();

  // Partial push with black rows at the start
  display.fill(Color::BLACK);
  display.set_partial(true);
  ASSERT_FALSE(display.transfer_data());
  display.request_full_update();
  const int calls = 1 + display.run_transfer_counting_calls();

  EXPECT_GT(calls, 1) << "transfer never yielded";
  EXPECT_EQ(count(bus.commands, 0x91), 1u);
  EXPECT_EQ(bus.data[0x10], Bytes(160, 0x00)) << "DTM1 did not carry previous white frame (inverted)";
  EXPECT_EQ(bus.data[0x13], Bytes(160, 0xFF)) << "DTM2 did not carry new black frame (inverted)";
}

}  // namespace esphome::epaper_spi::testing
