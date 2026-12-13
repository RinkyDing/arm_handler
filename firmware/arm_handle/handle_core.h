#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hc {

constexpr uint8_t kMaxButtons = 16;

class ButtonBank {
 public:
  void begin(uint8_t n, uint8_t stable_samples);

  void sample(uint32_t raw_pressed);

  uint32_t mask() const { return stable_; }
  uint16_t count(uint8_t i) const { return i < n_ ? counts_[i] : 0; }
  uint8_t size() const { return n_; }

 private:
  uint8_t n_ = 0;
  uint8_t stable_samples_ = 1;
  bool seeded_ = false;
  uint32_t valid_bits_ = 0;
  uint32_t stable_ = 0;
  uint8_t run_[kMaxButtons] = {};
  uint16_t counts_[kMaxButtons] = {};
};

int formatStatus(char* buf, size_t cap, uint16_t seq, uint32_t boot,
                 const ButtonBank& bank);
int formatInfo(char* buf, size_t cap, const char* fw_version, uint8_t n_buttons);

enum class CmdType : uint8_t { kNone, kLed, kLedAll, kInfo, kBootloader, kError };

struct Command {
  CmdType type = CmdType::kNone;
  uint8_t idx = 0;
  bool on = false;
  uint32_t mask = 0;
  const char* error = "";
};

class CommandParser {
 public:
  static constexpr size_t kMaxLine = 32;

  void begin(uint8_t n_buttons) { n_ = n_buttons; len_ = 0; overflow_ = false; }

  Command feed(char c);

  static Command parseLine(const char* s, size_t len, uint8_t n_buttons);

 private:
  uint8_t n_ = 0;
  char buf_[kMaxLine] = {};
  size_t len_ = 0;
  bool overflow_ = false;
};

enum class LinkState : uint8_t { kNeverConnected, kOnline, kLost };

class HostLink {
 public:
  void begin(uint8_t n_buttons, uint32_t timeout_ms, uint32_t blink_mask,
             uint32_t blink_period_ms);

  void touch(uint32_t now_ms);
  void setLed(uint8_t idx, bool on, uint32_t now_ms);
  void setAll(uint32_t mask, uint32_t now_ms);

  LinkState state(uint32_t now_ms) const;
  uint32_t ledOutput(uint32_t now_ms) const;
  uint32_t hostMask() const { return mask_; }

 private:
  uint32_t valid_bits_ = 0;
  uint32_t timeout_ms_ = 500;
  uint32_t blink_mask_ = 0;
  uint32_t blink_period_ms_ = 500;
  bool seen_ = false;
  uint32_t last_ms_ = 0;
  uint32_t mask_ = 0;
};

}
