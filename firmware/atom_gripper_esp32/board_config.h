#pragma once
// Seeed official pin map and Arduino ESP32 3.3.1 XIAO_ESP32S3 variant.
// Board replacement requested 2026-10-23; no new-board hardware test yet.
#if defined(ARDUINO_XIAO_ESP32S3)
#if !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT
#error "XIAO ESP32-S3 requires USB CDC On Boot enabled for the host Serial protocol"
#endif
#define ATOM_BOARD_NAME "XIAO_ESP32S3"
#define ATOM_SDA_PIN 5       // D4
#define ATOM_SCL_PIN 6       // D5
// Route UART2 away from default UART0 GPIO43/44 (ROM boot console).
#define ATOM_SERVO_RX_PIN 1  // D0 <- interface TX
#define ATOM_SERVO_TX_PIN 2  // D1 -> interface RX
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select XIAO_ESP32S3; the classic ESP32 wiring is not an S3 fallback"
#else
// User photographs, 2026-10-02: ESP32 DEVKIT V1, classic ESP32, CP2102.
#define ATOM_BOARD_NAME "ESP32_DEVKIT_V1"
#define ATOM_SDA_PIN 21
#define ATOM_SCL_PIN 22
#define ATOM_SERVO_RX_PIN 16
#define ATOM_SERVO_TX_PIN 17
#endif
// User serial screenshot, 2026-10-02: repeated I2C ACK at 0x14.
// Initialization and valid samples observed; chip identity remains provisional.
#define ATOM_SENSOR_ADDRESS 0x14

// Motor enable/baud/limits are managed separately in motor_config.h.
