/*
 * CheckBit Unified Data Contract - BLE advertisement payload (protocol v1)
 *
 * IMPORTANT: An identical copy of this file lives in BOTH sketch folders
 *   firmware/wristband_xiao_nrf52840/checkbit_protocol.h
 *   firmware/hub_esp32_c6/checkbit_protocol.h
 * (Arduino IDE cannot include headers from outside the sketch folder.)
 * Any change here MUST be copied to the other folder and PROTO_VERSION bumped.
 *
 * On-air layout (BLE Manufacturer Specific Data, AD type 0xFF):
 *   [company_id lo][company_id hi][ Payload (15 bytes, little-endian, packed) ]
 * Both nRF52840 (ARM) and ESP32-C6 (RISC-V) are little-endian, so the packed
 * struct can be memcpy'd directly on both sides.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace cb {

// 0xFFFF = Bluetooth SIG "reserved for internal testing". Replace with an
// assigned Company ID before any product release.
constexpr uint16_t COMPANY_ID    = 0xFFFF;
constexpr uint8_t  MAGIC         = 0xCB;   // "CheckBit" - filters other 0xFFFF users
constexpr uint8_t  PROTO_VERSION = 1;

// Payload.flags bit definitions
enum : uint8_t {
  FLAG_WORN            = 1u << 0,  // wear_status: MAX30102 IR DC above wear threshold
  FLAG_FALL            = 1u << 1,  // fall_detected: latched for several cycles after a fall
  FLAG_HR_VALID        = 1u << 2,  // heart_rate field is valid
  FLAG_SPO2_VALID      = 1u << 3,  // spo2 field is valid
  FLAG_TEMP_VALID      = 1u << 4,  // skin_temp_centi field is valid
  FLAG_MOTION_ARTIFACT = 1u << 5,  // vitals discarded due to motion during PPG window
  FLAG_LOW_BATTERY     = 1u << 6,  // battery_percent below LOW_BATTERY_PERCENT
  FLAG_SENSOR_FAULT    = 1u << 7,  // one or more sensors failed to initialise
};

enum ActivityLevel : uint8_t {
  ACT_REST     = 0,
  ACT_LIGHT    = 1,
  ACT_MODERATE = 2,
  ACT_VIGOROUS = 3,
};

constexpr int16_t TEMP_INVALID        = INT16_MIN;  // 0x8000
constexpr uint8_t LOW_BATTERY_PERCENT = 15;

struct __attribute__((packed)) Payload {
  uint8_t  magic;            // [0]     MAGIC
  uint8_t  version;          // [1]     PROTO_VERSION
  uint16_t seq;              // [2..3]  increments every new broadcast (hub dedupe)
  uint8_t  flags;            // [4]     FLAG_* bitfield
  uint8_t  heart_rate;       // [5]     BPM, 0 = invalid
  uint8_t  spo2;             // [6]     %, 0 = invalid
  int16_t  skin_temp_centi;  // [7..8]  0.01 degC units (3345 = 33.45 C), TEMP_INVALID = n/a
  uint8_t  activity_level;   // [9]     ActivityLevel
  uint8_t  battery_percent;  // [10]    0..100
  uint16_t inactivity_min;   // [11..12] minutes since last significant movement (saturates)
  uint8_t  fall_event_id;    // [13]    increments per confirmed fall (cloud dedupe)
  uint8_t  crc8;             // [14]    CRC-8/ATM (poly 0x07, init 0x00) over bytes [0..13]
};

static_assert(sizeof(Payload) == 15, "Payload must be exactly 15 bytes");

constexpr size_t MFG_DATA_LEN = 2 + sizeof(Payload);  // 17 bytes incl. company ID

inline uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

inline void seal(Payload& p) {
  p.crc8 = crc8(reinterpret_cast<const uint8_t*>(&p), sizeof(Payload) - 1);
}

inline bool isValid(const Payload& p) {
  return p.magic == MAGIC && p.version == PROTO_VERSION &&
         p.crc8 == crc8(reinterpret_cast<const uint8_t*>(&p), sizeof(Payload) - 1);
}

inline const char* activityName(uint8_t a) {
  switch (a) {
    case ACT_REST:     return "REST";
    case ACT_LIGHT:    return "LIGHT";
    case ACT_MODERATE: return "MODERATE";
    case ACT_VIGOROUS: return "VIGOROUS";
    default:           return "UNKNOWN";
  }
}

}  // namespace cb
