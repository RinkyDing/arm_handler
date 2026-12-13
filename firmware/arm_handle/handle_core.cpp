#include "handle_core.h"

#include <stdio.h>

namespace hc {

namespace {

uint32_t bitsFor(uint8_t n) {
  return n >= 32 ? 0xFFFFFFFFu : ((1u << n) - 1u);
}

struct Writer {
  char* buf;
  size_t cap;
  size_t len = 0;
  bool ok = true;

  template <typename... Args>
  void put(const char* fmt, Args... args) {
    if (!ok) return;
    int r = snprintf(buf + len, cap - len, fmt, args...);
    if (r < 0 || static_cast<size_t>(r) >= cap - len) {
      ok = false;
      return;
    }
    len += static_cast<size_t>(r);
  }

  int result() const { return ok ? static_cast<int>(len) : -1; }
};

bool parseDec(const char* s, size_t len, uint32_t max_digits, uint32_t* out) {
  if (len == 0 || len > max_digits) return false;
  uint32_t v = 0;
  for (size_t i = 0; i < len; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10u + static_cast<uint32_t>(s[i] - '0');
  }
  *out = v;
  return true;
}

bool parseHex(const char* s, size_t len, uint32_t* out) {
  if (len == 0 || len > 8) return false;
  uint32_t v = 0;
  for (size_t i = 0; i < len; ++i) {
    char c = s[i];
    uint32_t d;
    if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
    else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(c - 'A' + 10);
    else return false;
    v = (v << 4) | d;
  }
  *out = v;
  return true;
}

Command makeError(const char* why) {
  Command c;
  c.type = CmdType::kError;
  c.error = why;
  return c;
}

}

void ButtonBank::begin(uint8_t n, uint8_t stable_samples) {
  n_ = n > kMaxButtons ? kMaxButtons : n;
  stable_samples_ = stable_samples == 0 ? 1 : stable_samples;
  valid_bits_ = bitsFor(n_);
  seeded_ = false;
  stable_ = 0;
  for (uint8_t i = 0; i < kMaxButtons; ++i) {
    run_[i] = 0;
    counts_[i] = 0;
  }
}

void ButtonBank::sample(uint32_t raw_pressed) {
  raw_pressed &= valid_bits_;
  if (!seeded_) {
    stable_ = raw_pressed;
    seeded_ = true;
    return;
  }
  uint32_t diff = raw_pressed ^ stable_;
  for (uint8_t i = 0; i < n_; ++i) {
    uint32_t bit = 1u << i;
    if (!(diff & bit)) {
      run_[i] = 0;
      continue;
    }
    if (++run_[i] < stable_samples_) continue;
    run_[i] = 0;
    stable_ ^= bit;
    if (stable_ & bit) ++counts_[i];
  }
}

int formatStatus(char* buf, size_t cap, uint16_t seq, uint32_t boot,
                 const ButtonBank& bank) {
  if (buf == nullptr || cap == 0) return -1;
  Writer w{buf, cap};
  w.put("S,%u,%08lx,%lx", static_cast<unsigned>(seq),
        static_cast<unsigned long>(boot),
        static_cast<unsigned long>(bank.mask()));
  for (uint8_t i = 0; i < bank.size(); ++i) {
    w.put(",%u", static_cast<unsigned>(bank.count(i)));
  }
  w.put("\n");
  return w.result();
}

int formatInfo(char* buf, size_t cap, const char* fw_version, uint8_t n_buttons) {
  if (buf == nullptr || cap == 0) return -1;
  Writer w{buf, cap};
  w.put("I,%s,%u\n", fw_version, static_cast<unsigned>(n_buttons));
  return w.result();
}

Command CommandParser::feed(char c) {
  if (c == '\n' || c == '\r') {
    Command cmd;
    if (overflow_) {
      cmd = makeError("line too long");
    } else {
      cmd = parseLine(buf_, len_, n_);
    }
    len_ = 0;
    overflow_ = false;
    return cmd;
  }
  if (len_ < kMaxLine) {
    buf_[len_++] = c;
  } else {
    overflow_ = true;
  }
  return Command{};
}

Command CommandParser::parseLine(const char* s, size_t len, uint8_t n_buttons) {
  while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t')) --len;
  if (len == 0) return Command{};

  Command cmd;
  if (len == 1 && s[0] == '?') {
    cmd.type = CmdType::kInfo;
    return cmd;
  }
  if (len == 1 && s[0] == 'B') {
    cmd.type = CmdType::kBootloader;
    return cmd;
  }
  if (len >= 2 && s[0] == 'L' && s[1] == ',') {
    const char* p = s + 2;
    size_t rest = len - 2;

    if (rest >= 2 && p[0] == '*' && p[1] == ',') {
      uint32_t mask;
      if (!parseHex(p + 2, rest - 2, &mask)) return makeError("bad mask");
      cmd.type = CmdType::kLedAll;
      cmd.mask = mask & bitsFor(n_buttons);
      return cmd;
    }

    size_t comma = 0;
    while (comma < rest && p[comma] != ',') ++comma;
    if (comma == rest) return makeError("bad L syntax");
    uint32_t idx;
    if (!parseDec(p, comma, 3, &idx)) return makeError("bad index");
    if (idx >= n_buttons) return makeError("index out of range");
    const char* v = p + comma + 1;
    size_t vlen = rest - comma - 1;
    if (vlen != 1 || (v[0] != '0' && v[0] != '1')) return makeError("bad value");
    cmd.type = CmdType::kLed;
    cmd.idx = static_cast<uint8_t>(idx);
    cmd.on = v[0] == '1';
    return cmd;
  }
  return makeError("unknown command");
}

void HostLink::begin(uint8_t n_buttons, uint32_t timeout_ms, uint32_t blink_mask,
                     uint32_t blink_period_ms) {
  valid_bits_ = bitsFor(n_buttons > kMaxButtons ? kMaxButtons : n_buttons);
  timeout_ms_ = timeout_ms;
  blink_mask_ = blink_mask & valid_bits_;
  blink_period_ms_ = blink_period_ms < 2 ? 2 : blink_period_ms;
  seen_ = false;
  last_ms_ = 0;
  mask_ = 0;
}

void HostLink::touch(uint32_t now_ms) {
  if (state(now_ms) != LinkState::kOnline) mask_ = 0;
  seen_ = true;
  last_ms_ = now_ms;
}

void HostLink::setLed(uint8_t idx, bool on, uint32_t now_ms) {
  touch(now_ms);
  uint32_t bit = (idx < 32) ? (1u << idx) : 0u;
  bit &= valid_bits_;
  if (on) mask_ |= bit;
  else mask_ &= ~bit;
}

void HostLink::setAll(uint32_t mask, uint32_t now_ms) {
  touch(now_ms);
  mask_ = mask & valid_bits_;
}

LinkState HostLink::state(uint32_t now_ms) const {
  if (!seen_) return LinkState::kNeverConnected;
  return (now_ms - last_ms_ <= timeout_ms_) ? LinkState::kOnline : LinkState::kLost;
}

uint32_t HostLink::ledOutput(uint32_t now_ms) const {
  if (state(now_ms) == LinkState::kOnline) return mask_;
  bool phase_on = ((now_ms / (blink_period_ms_ / 2)) & 1u) == 0;
  return phase_on ? blink_mask_ : 0u;
}

}
