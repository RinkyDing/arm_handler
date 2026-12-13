#include <USB.h>
#include <hardware/gpio.h>

#include "config.h"
#include "handle_core.h"

#if STATUS_LED_ENABLED
#include <Adafruit_NeoPixel.h>
#endif

static_assert(kNumButtons > 0 && kNumButtons <= hc::kMaxButtons,
              "kButtons 数量必须在 1..16 之间");

namespace {

hc::ButtonBank g_bank;
hc::CommandParser g_parser;
hc::HostLink g_link;

uint32_t g_boot_id = 0;
uint16_t g_seq = 0;
uint32_t g_next_sample_us = 0;
uint32_t g_next_report_ms = 0;
uint32_t g_led_applied = 0xFFFFFFFFu;
bool g_usb_connected = false;

constexpr size_t kLineBuf = 160;

#if STATUS_LED_ENABLED
Adafruit_NeoPixel g_pixel(1, kStatusLedPin, STATUS_LED_ORDER + NEO_KHZ800);
uint32_t g_pixel_applied = 0xFFFFFFFFu;
#endif

bool writeLine(const char* s, int len) {
  if (len <= 0) return false;
  if (Serial.availableForWrite() < len) {
    Serial.flush();
    if (Serial.availableForWrite() < len) return false;
  }
  Serial.write(reinterpret_cast<const uint8_t*>(s), static_cast<size_t>(len));
  return true;
}

void writeDebug(const char* msg) {
  char buf[kLineBuf];
  int n = snprintf(buf, sizeof(buf), "# %s\n", msg);
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) writeLine(buf, n);
}

void sendInfo() {
  char buf[kLineBuf];
  writeLine(buf, hc::formatInfo(buf, sizeof(buf), FW_VERSION, kNumButtons));
}

void sendStatus() {
  char buf[kLineBuf];
  writeLine(buf, hc::formatStatus(buf, sizeof(buf), g_seq, g_boot_id, g_bank));
  ++g_seq;
}

uint32_t readRawPressed() {
  uint32_t mask = 0;
  for (uint8_t i = 0; i < kNumButtons; ++i) {
    if (digitalRead(kButtons[i].button) == LOW) mask |= (1u << i);
  }
  return mask;
}

void applyButtonLeds(uint32_t out) {
  if (out == g_led_applied) return;
  for (uint8_t i = 0; i < kNumButtons; ++i) {
    if (kButtons[i].led < 0) continue;
    bool on = (out >> i) & 1u;
    digitalWrite(kButtons[i].led, (on == kLedActiveHigh) ? HIGH : LOW);
  }
  g_led_applied = out;
}

void updateStatusLed(uint32_t now_ms) {
#if STATUS_LED_ENABLED
  uint32_t color = 0;
  switch (g_link.state(now_ms)) {
    case hc::LinkState::kOnline:
      color = Adafruit_NeoPixel::Color(0, 255, 0);
      break;
    case hc::LinkState::kNeverConnected:
      color = ((now_ms / 500) & 1u) ? 0 : Adafruit_NeoPixel::Color(255, 0, 0);
      break;
    case hc::LinkState::kLost:
      color = ((now_ms / 125) & 1u) ? 0 : Adafruit_NeoPixel::Color(255, 160, 0);
      break;
  }
  if (color == g_pixel_applied) return;
  g_pixel.setPixelColor(0, color);
  g_pixel.show();
  g_pixel_applied = color;
#else
  (void)now_ms;
#endif
}

void enterBootloader() {
  writeDebug("reboot to UF2 bootloader");
  Serial.flush();
  applyButtonLeds(0);
#if STATUS_LED_ENABLED
  g_pixel.clear();
  g_pixel.show();
#endif
  delay(50);
  rp2040.rebootToBootloader();
}

void handleCommand(const hc::Command& cmd, uint32_t now_ms) {
  switch (cmd.type) {
    case hc::CmdType::kNone:
      break;
    case hc::CmdType::kLed:
      g_link.setLed(cmd.idx, cmd.on, now_ms);
      break;
    case hc::CmdType::kLedAll:
      g_link.setAll(cmd.mask, now_ms);
      break;
    case hc::CmdType::kInfo:
      g_link.touch(now_ms);
      sendInfo();
      break;
    case hc::CmdType::kBootloader:
      enterBootloader();
      break;
    case hc::CmdType::kError: {
      char buf[kLineBuf];
      snprintf(buf, sizeof(buf), "err %s", cmd.error);
      writeDebug(buf);
      break;
    }
  }
}

void pollSerialInput(uint32_t now_ms) {
  for (int budget = 64; budget > 0 && Serial.available() > 0; --budget) {
    int c = Serial.read();
    if (c < 0) break;
    handleCommand(g_parser.feed(static_cast<char>(c)), now_ms);
  }
}

void pollUsbConnection() {
  bool connected = static_cast<bool>(Serial);
  if (connected && !g_usb_connected) {
    char buf[64];
    snprintf(buf, sizeof(buf), "arm_handle fw %s boot %08lx", FW_VERSION,
             static_cast<unsigned long>(g_boot_id));
    writeDebug(buf);
    sendInfo();
  }
  g_usb_connected = connected;
}

}

void setup() {
  for (uint8_t i = 0; i < kNumButtons; ++i) {
    pinMode(kButtons[i].button, INPUT_PULLUP);
    if (kButtons[i].led >= 0) {
      pinMode(kButtons[i].led, OUTPUT);
      gpio_set_drive_strength(kButtons[i].led, GPIO_DRIVE_STRENGTH_8MA);
      digitalWrite(kButtons[i].led, kLedActiveHigh ? LOW : HIGH);
    }
  }

#if STATUS_LED_ENABLED
  g_pixel.begin();
  g_pixel.setBrightness(kStatusBrightness);
  g_pixel.clear();
  g_pixel.show();
#endif

  g_boot_id = rp2040.hwrand32();
  g_bank.begin(kNumButtons, kDebounceSamples);
  g_parser.begin(kNumButtons);
  g_link.begin(kNumButtons, kHostTimeoutMs, kOfflineBlinkMask, kOfflineBlinkPeriodMs);

  USB.disconnect();
  USB.setManufacturer(USB_MANUFACTURER_STR);
  USB.setProduct(USB_PRODUCT_STR);
  USB.connect();

  Serial.begin(115200);
  Serial.ignoreFlowControl(true);

  delay(2);
  g_bank.sample(readRawPressed());
  g_next_sample_us = micros() + kSamplePeriodUs;
  g_next_report_ms = millis() + kReportPeriodMs;
}

void loop() {
  uint32_t now_us = micros();
  if (static_cast<int32_t>(now_us - g_next_sample_us) >= 0) {
    g_bank.sample(readRawPressed());
    g_next_sample_us += kSamplePeriodUs;
    if (static_cast<int32_t>(now_us - g_next_sample_us) >
        static_cast<int32_t>(5 * kSamplePeriodUs)) {
      g_next_sample_us = now_us + kSamplePeriodUs;
    }
  }

  uint32_t now_ms = millis();
  pollUsbConnection();
  pollSerialInput(now_ms);

  if (static_cast<int32_t>(now_ms - g_next_report_ms) >= 0) {
    sendStatus();
    g_next_report_ms += kReportPeriodMs;
    if (static_cast<int32_t>(now_ms - g_next_report_ms) >
        static_cast<int32_t>(5 * kReportPeriodMs)) {
      g_next_report_ms = now_ms + kReportPeriodMs;
    }
  }

  applyButtonLeds(g_link.ledOutput(now_ms));
  updateStatusLed(now_ms);
}
