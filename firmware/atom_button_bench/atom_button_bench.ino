// Dedicated bench XIAO. No arm, gripper or instrument commands.
#include <Arduino.h>
#include <esp_system.h>

#if !defined(ARDUINO_XIAO_ESP32S3) || !ARDUINO_USB_CDC_ON_BOOT
#error "Select XIAO_ESP32S3 with USB CDC on boot"
#endif

constexpr uint8_t TOOL_NC = D3;
constexpr uint8_t TOOL_NO = D4;
constexpr uint8_t PANEL_NO = D5;
constexpr uint8_t READY_CONTACT = D8;
constexpr uint8_t RUN_CONTACT = D9;
constexpr uint8_t RUN_LED = D10;
constexpr uint32_t DEBOUNCE_MS = 5;
constexpr uint32_t HEARTBEAT_MS = 100;

struct Input {
  int stable = -1;
  int candidate = -1;
  uint32_t changed = 0;

  bool update(int value, uint32_t now) {
    if (candidate != value) {
      candidate = value;
      changed = now;
    }
    if (now - changed < DEBOUNCE_MS || stable == candidate) return false;
    stable = candidate;
    return true;
  }
};

Input tool, panel, machine;
uint32_t bootId, sequence = 0, lastSent = 0;

// 0 = first contact closed, 1 = second closed, 2 = invalid.
int readPair(uint8_t first, uint8_t second) {
  int a = digitalRead(first);
  int b = digitalRead(second);
  return a == b ? 2 : a;
}

void setup() {
  Serial.begin(115200);
  bootId = esp_random();
  pinMode(TOOL_NC, INPUT);
  pinMode(TOOL_NO, INPUT);
  pinMode(PANEL_NO, INPUT_PULLUP);
  pinMode(READY_CONTACT, INPUT_PULLUP);
  pinMode(RUN_CONTACT, INPUT_PULLUP);
  pinMode(RUN_LED, OUTPUT);
  digitalWrite(RUN_LED, LOW);
}

void loop() {
  uint32_t now = millis();
  bool changed = tool.update(readPair(TOOL_NC, TOOL_NO), now);
  changed |= panel.update(digitalRead(PANEL_NO) == LOW, now);
  changed |= machine.update(readPair(READY_CONTACT, RUN_CONTACT), now);
  digitalWrite(RUN_LED, machine.stable == 1);
  if ((changed || now - lastSent >= HEARTBEAT_MS) &&
      tool.stable >= 0 && panel.stable >= 0 && machine.stable >= 0) {
    Serial.printf("BP1,%08lx,%lu,%lu,%d,%d,%d\n",
                  (unsigned long)bootId, (unsigned long)sequence++,
                  (unsigned long)now, tool.stable, panel.stable, machine.stable);
    lastSent = now;
  }
  delay(1);
}
