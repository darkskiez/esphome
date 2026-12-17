#include "epaper_spi_uc8179_gray4.h"

#include <algorithm>
#include <array>

#include "esphome/core/hal.h"

namespace esphome::epaper_spi {

bool EPaperUC8179Gray4::reset() {
  if (!EPaperUC8179::reset())
    return false;
  this->init_previous_frame_();
  // Waveshare EPD_Reset waits 20 ms after releasing reset before sending commands
  this->next_delay_ = 20;
  return true;
}

bool EPaperUC8179Gray4::initialise(bool partial) {
  if (!this->is_partial_refresh_())
    return EPaperUC8179::initialise(partial);
  // Partial B/W preview: configure ±15 V drive, register LUT, and 100 Hz PLL before power-on
  static constexpr uint8_t CMD_PSR = 0x00;
  static constexpr uint8_t CMD_PWR = 0x01;
  static constexpr uint8_t CMD_PLL = 0x30;
  EPaperBase::initialise(partial);
  this->cmd_data(CMD_PWR, {0x07, 0x07, 0x3F, 0x3F});  // ±20 V gate, ±15 V source for punchy B/W
  this->cmd_data(CMD_PSR, {0x3F});                    // LUT from register, B/W mode
  this->cmd_data(CMD_PLL, {0x0B});                    // 100 Hz frame rate (10 ms/frame)
  this->command(CMD_POWER_ON);
  this->next_delay_ = 20;
  return true;
}

// Sent after power-on, like EPaperUC8179's refresh mode, since the forced-temperature
// waveform registers follow power-on.
void EPaperUC8179Gray4::set_gray4_mode_(bool partial) {
  if (partial) {
    // Direct 1-phase B/W partial LUT (30 frames @ 100 Hz = ~300 ms waveform):
    // drives changed pixels straight to black/white without an opposing pre-pulse,
    // leaving unchanged pixels (WW/KK) undriven.
    static constexpr uint8_t CMD_LUT_VCOM = 0x20;
    static constexpr size_t LUT_SIZE = 42;
    static constexpr uint8_t DRIVE_FRAMES = 28;
    static constexpr uint8_t SETTLE_FRAMES = 2;
    static constexpr uint8_t LUT_LEVELS[5] = {
        0x00,  // 0x20 VCOM: VCOM_DC throughout
        0x00,  // 0x21 WW:   undriven
        0x80,  // 0x22 KW:   10 00 00 00 (VDL -15 V -> white)
        0x40,  // 0x23 WK:   01 00 00 00 (VDH +15 V -> black)
        0x00,  // 0x24 KK:   undriven
    };

    this->cmd_data(CMD_CDI, {0xA9, 0x07});
    uint8_t lut[LUT_SIZE]{};
    lut[1] = DRIVE_FRAMES;
    lut[2] = SETTLE_FRAMES;
    lut[5] = 1;
    for (uint8_t i = 0; i < 5; i++) {
      lut[0] = LUT_LEVELS[i];
      this->cmd_data(static_cast<uint8_t>(CMD_LUT_VCOM + i), lut, LUT_SIZE);
    }
    this->set_partial_window(0, this->width_ - 1, 0, this->height_ - 1);
    return;
  }
  // Four-level OTP waveform, matching Waveshare's EPD_7IN5_V2_Init_4Gray
  this->cmd_data(CMD_CCSET, {0x02});
  this->cmd_data(CMD_TSSET, {0x5F});
}

namespace {

// Larger SPI chunks cut per-transaction DMA/RTOS overhead across the two 48 KB planes
static constexpr size_t GRAY4_TRANSFER_CHUNK = 1024;

constexpr std::array<uint8_t, 256> make_plane_nibble_table(bool high_bit) {
  std::array<uint8_t, 256> table{};
  for (int b = 0; b < 256; b++) {
    uint8_t out = 0;
    for (int shift = 6; shift >= 0; shift -= 2) {
      const uint8_t level = (b >> shift) & 0x03;
      out = (uint8_t) ((out << 1) | (high_bit ? (level >> 1) : (level & 1)));
    }
    table[b] = out;
  }
  return table;
}

constexpr auto HIGH_BIT_NIBBLE = make_plane_nibble_table(true);
constexpr auto LOW_BIT_NIBBLE = make_plane_nibble_table(false);

struct MonoPlanes {
  uint8_t old_bits;
  uint8_t new_bits;
};

// Branchless bit-parallel computation of 4 pixels (one 2-bpp byte) for a B/W partial update.
// A pixel that is unchanged, or already shows the solid black/white its new level rounds to,
// gets identical bits in both planes so it is left undriven (preserving unchanged grays). Any
// other pixel — including light-gray -> white and dark-gray -> black — is driven from the
// opposite color to its new B/W target, and shown is updated to that target.
inline MonoPlanes mono_planes(uint8_t shown[2], const uint8_t wanted[2]) {
  auto half = [](uint8_t &h, uint8_t w) -> MonoPlanes {
    const uint8_t h_hi = h & 0xAA;
    const uint8_t w_hi = w & 0xAA;
    const uint8_t t = static_cast<uint8_t>(w_hi | (w_hi >> 1));
    const uint8_t diff_hw = static_cast<uint8_t>(h ^ w);
    const uint8_t neq_hw = static_cast<uint8_t>((diff_hw | (diff_hw >> 1)) & 0x55);
    const uint8_t diff_ht = static_cast<uint8_t>(h ^ t);
    const uint8_t neq_ht = static_cast<uint8_t>((diff_ht | (diff_ht >> 1)) & 0x55);
    const uint8_t drive = static_cast<uint8_t>(neq_hw & neq_ht);
    const uint8_t drive_hi = static_cast<uint8_t>(drive << 1);
    const uint8_t drive_mask = static_cast<uint8_t>(drive | drive_hi);
    h = static_cast<uint8_t>((h & ~drive_mask) | (t & drive_mask));
    const uint8_t old_hi = static_cast<uint8_t>((h_hi & ~drive_hi) | ((~w_hi & 0xAA) & drive_hi));
    const uint8_t new_hi = static_cast<uint8_t>((h_hi & ~drive_hi) | (w_hi & drive_hi));
    return {HIGH_BIT_NIBBLE[old_hi], HIGH_BIT_NIBBLE[new_hi]};
  };
  const MonoPlanes hi = half(shown[0], wanted[0]);
  const MonoPlanes lo = half(shown[1], wanted[1]);
  return {static_cast<uint8_t>((hi.old_bits << 4) | lo.old_bits),
          static_cast<uint8_t>((hi.new_bits << 4) | lo.new_bits)};
}

}  // namespace

// Full updates invert both planes (0 = white on the wire, as in Waveshare's EPD_7IN5_V2_Display_4Gray):
// DTM1 carries the low bits and DTM2 the high bits. Partial updates flip data polarity via CDI=0xA9
// (1 = white on the wire), comparing each pixel's 2-bit level in sent_ against buffer_ so unchanged
// grays stay untouched while changed grays (e.g. light-gray -> white) are driven cleanly.
bool HOT EPaperUC8179Gray4::transfer_data() {
  const uint32_t start_time = millis();
  const bool partial = this->is_partial_refresh_();
  const size_t plane_length = this->buffer_length_ / 2;
  if (this->current_data_index_ == 0)
    this->set_gray4_mode_(partial);

  uint8_t bytes_to_send[GRAY4_TRANSFER_CHUNK];
  while (this->current_data_index_ != 2 * plane_length) {
    const bool first_plane = this->current_data_index_ < plane_length;
    const size_t plane_start = first_plane ? 0 : plane_length;
    if (this->current_data_index_ == plane_start)
      this->command(first_plane ? CMD_DTM1 : CMD_DTM2);
    this->start_data_();
    while (this->current_data_index_ != plane_start + plane_length) {
      const size_t index = this->current_data_index_ - plane_start;
      const size_t remaining = plane_length - index;
      const size_t src_start = 2 * index;

      size_t buf_span_len = 0;
      const uint8_t *buf_ptr = this->buffer_.get_span(src_start, buf_span_len);
      size_t max_pairs = buf_span_len / 2;

      uint8_t *sent_ptr = nullptr;
      if (partial) {
        size_t sent_span_len = 0;
        sent_ptr = this->sent_.get_span(src_start, sent_span_len);
        max_pairs = std::min(max_pairs, sent_span_len / 2);
      }

      size_t length = std::min({GRAY4_TRANSFER_CHUNK, remaining, max_pairs});
      if (length == 0) {
        // Rare SplitBuffer sub-buffer boundary splitting a 2-byte pair
        length = 1;
        if (partial) {
          uint8_t shown[2] = {this->sent_[src_start], this->sent_[src_start + 1]};
          const uint8_t wanted[2] = {this->buffer_[src_start], this->buffer_[src_start + 1]};
          if (shown[0] == wanted[0] && shown[1] == wanted[1]) {
            bytes_to_send[0] = (uint8_t) ((HIGH_BIT_NIBBLE[shown[0]] << 4) | HIGH_BIT_NIBBLE[shown[1]]);
          } else {
            const MonoPlanes planes = mono_planes(shown, wanted);
            bytes_to_send[0] = first_plane ? planes.old_bits : planes.new_bits;
          }
          if (!first_plane)
            this->record_sent_(src_start, shown, 2);
        } else {
          const auto &table = first_plane ? LOW_BIT_NIBBLE : HIGH_BIT_NIBBLE;
          const uint8_t pair[2] = {this->buffer_[src_start], this->buffer_[src_start + 1]};
          bytes_to_send[0] = (uint8_t) ~((table[pair[0]] << 4) | table[pair[1]]);
          if (!first_plane)
            this->record_sent_(src_start, pair, 2);
        }
      } else if (partial) {
        for (size_t i = 0; i != length; i++) {
          const size_t off = 2 * i;
          uint8_t shown[2] = {sent_ptr[off], sent_ptr[off + 1]};
          const uint8_t wanted[2] = {buf_ptr[off], buf_ptr[off + 1]};
          if (shown[0] == wanted[0] && shown[1] == wanted[1]) {
            bytes_to_send[i] = (uint8_t) ((HIGH_BIT_NIBBLE[shown[0]] << 4) | HIGH_BIT_NIBBLE[shown[1]]);
          } else {
            const MonoPlanes planes = mono_planes(shown, wanted);
            bytes_to_send[i] = first_plane ? planes.old_bits : planes.new_bits;
            if (!first_plane) {
              sent_ptr[off] = shown[0];
              sent_ptr[off + 1] = shown[1];
            }
          }
        }
        if (!first_plane)
          this->sent_count_ += 2 * length;
      } else {
        const auto &table = first_plane ? LOW_BIT_NIBBLE : HIGH_BIT_NIBBLE;
        for (size_t i = 0; i != length; i++) {
          const size_t off = 2 * i;
          bytes_to_send[i] = (uint8_t) ~((table[buf_ptr[off]] << 4) | table[buf_ptr[off + 1]]);
        }
        if (!first_plane)
          this->record_sent_(src_start, buf_ptr, 2 * length);
      }
      this->write_array(bytes_to_send, length);
      this->current_data_index_ += length;
      if (this->current_data_index_ != 2 * plane_length && millis() - start_time > MAX_TRANSFER_TIME) {
        // Let the main loop run and come back next loop
        this->disable();
        return false;
      }
    }
    this->disable();
  }
  this->current_data_index_ = 0;
  // A draw between the two passes can leave DTM1, DTM2 and sent_ out of step
  if (this->drawn_since_hash_)
    this->request_full_update();
  return true;
}

void EPaperUC8179Gray4::power_off() {
  // Float VCOM/border before powering off, matching Waveshare's EPD_7IN5_V2_Sleep
  this->cmd_data(CMD_CDI, {0xF7});
  EPaperUC8179::power_off();
}

}  // namespace esphome::epaper_spi
