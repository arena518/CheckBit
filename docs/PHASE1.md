# CheckBit – Phase 1: Firmware & Unified Data Contract

```
firmware/
├── wristband_xiao_nrf52840/
│   ├── wristband_xiao_nrf52840.ino
│   └── checkbit_protocol.h        <- identical copy
└── hub_esp32_c6/
    ├── hub_esp32_c6.ino
    └── checkbit_protocol.h        <- identical copy
```

---

## 1. Unified Data Contract (protocol v1)

### 1.1 BLE advertisement (wristband → hub)

Non-connectable, scannable advertisement. The payload goes in **Manufacturer Specific Data** (AD type `0xFF`).

| AD structure | Bytes |
|---|---|
| Flags (`0x06`, LE General Discoverable, BR/EDR not supported) | 3 |
| Manufacturer Data header (len + type) | 2 |
| Company ID `0xFFFF` (little-endian `FF FF`) | 2 |
| CheckBit payload | 15 |
| **Total** (31 bytes max) | **22** |

Scan response: Complete Local Name `CheckBit-Band`, for debugging only. The hub scans passively and does not need it.

### 1.2 Payload layout (packed, little-endian)

| Offset | Field | Type | Unit / encoding |
|---|---|---|---|
| 0 | `magic` | u8 | `0xCB` |
| 1 | `version` | u8 | `1` |
| 2–3 | `seq` | u16 | Increments on every new broadcast. The hub uses it to remove duplicates. |
| 4 | `flags` | u8 | See below |
| 5 | `heart_rate` | u8 | BPM, `0` = invalid |
| 6 | `spo2` | u8 | %, `0` = invalid |
| 7–8 | `skin_temp_centi` | i16 | 0.01 °C (`3345` = 33.45 °C), `0x8000` = invalid |
| 9 | `activity_level` | u8 | 0 REST, 1 LIGHT, 2 MODERATE, 3 VIGOROUS |
| 10 | `battery_percent` | u8 | 0–100 |
| 11–12 | `inactivity_min` | u16 | Minutes since the last significant movement (saturates at 65535) |
| 13 | `fall_event_id` | u8 | Increments once per confirmed fall. The cloud uses it to remove duplicate falls. |
| 14 | `crc8` | u8 | CRC-8 (poly 0x07, init 0x00) over bytes 0–13 |

**`flags` bits**

| Bit | Name | Meaning |
|---|---|---|
| 0 | `WORN` | `wear_status`: MAX30102 IR DC level is above the wear threshold |
| 1 | `FALL` | `fall_detected`: set in the urgent broadcast and in the next 4 regular cycles |
| 2 | `HR_VALID` | Heart rate passed the motion, perfusion, range and algorithm checks |
| 3 | `SPO2_VALID` | SpO2 passed the same checks |
| 4 | `TEMP_VALID` | TMP117 reading is within 20–45 °C |
| 5 | `MOTION_ARTIFACT` | PPG window was discarded because of wrist motion |
| 6 | `LOW_BATTERY` | `battery_percent` < 15 |
| 7 | `SENSOR_FAULT` | At least one sensor failed to initialise |

### 1.3 JSON (hub → cloud, `HTTPS POST`, `Content-Type: application/json`)

```json
{
  "device_id": "d4:3e:1a:22:9b:01",
  "hub_id": "hub-A1B2C3D4E5F6",
  "proto_version": 1,
  "seq": 1234,
  "heart_rate": 72,
  "spo2": 97,
  "skin_temp": 33.45,
  "activity_level": 1,
  "inactivity_min": 12,
  "fall_detected": false,
  "fall_event_id": 3,
  "wear_status": true,
  "motion_artifact": false,
  "battery_percent": 84,
  "low_battery": false,
  "sensor_fault": false,
  "rssi": -67,
  "measured_at": "2026-11-28T10:22:31Z"
}
```

| Key | JSON type | Nullable | Notes |
|---|---|---|---|
| `device_id` | string | no | Wristband BLE address (static random, stable across reboots) |
| `hub_id` | string | no | `hub-` + ESP32 eFuse MAC |
| `proto_version`, `seq` | integer | no | |
| `heart_rate` | integer | **yes** | `null` when not valid |
| `spo2` | integer | **yes** | `null` when not valid |
| `skin_temp` | number (2 dp) | **yes** | `null` when not valid |
| `activity_level` | integer 0–3 | no | |
| `inactivity_min` | integer | no | Only meaningful when `wear_status = true` |
| `fall_detected`, `wear_status`, `motion_artifact`, `low_battery`, `sensor_fault` | boolean | no | |
| `fall_event_id` | integer 0–255 | no | Wraps around. Dedupe falls on (`device_id`, `fall_event_id`) |
| `battery_percent` | integer 0–100 | no | |
| `rssi` | integer dBm | no | Tells you whether the band is near the hub (whether the wearer is at home) |
| `measured_at` | ISO-8601 UTC | omitted | Time the hub received the packet. Omitted until NTP syncs. The server should then use `now()` as the default. |

---

## 2. Wiring

All three devices share **one I²C bus** on the XIAO's D4/D5 pins. The IMU is on the board's internal I²C bus and needs no wiring.

| XIAO nRF52840 Sense pin | GY-MAX30102 | Adafruit TMP117 | Note |
|---|---|---|---|
| **3V3** | VIN | VIN | 3.3 V rail from the XIAO regulator |
| **GND** | GND | GND | Common ground |
| **D4 / SDA** (P0.04) | SDA | SDA | I²C data, 400 kHz |
| **D5 / SCL** (P0.05) | SCL | SCL | I²C clock |
| — | INT | — | Leave unconnected (polled) |
| — | — | ADD0 | Leave open → address `0x48` |
| **BAT+ / BAT−** pads (underside) | — | — | 150 mAh LiPo. Check polarity first. The XIAO charges it over USB-C. |

I²C addresses: MAX30102 `0x57`, TMP117 `0x48`, LSM6DS3TR-C `0x6A` (internal bus). There are no conflicts.

**Hardware cautions**
- **GY-MAX30102 pull-ups:** many purple GY-MAX30102 clones pull SDA/SCL up to their own **1.8 V** rail. If the bus is flaky or `MAX30102 not found` is printed, change the module's pull-up jumper to 3.3 V or remove its pull-ups. The Adafruit TMP117 already has 10 kΩ pull-ups to 3.3 V.
- Mount the MAX30102 window **flat against the skin** on the back of the wrist and shield it from ambient light. Mount the TMP117 so its sensing face touches the skin, not the enclosure air.
- Battery: solder carefully. Reversed LiPo polarity destroys the charger IC.

---

## 3. Build, flash and verify

### Wristband
1. Boards Manager URL: `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`. Install **Seeed nRF52 Boards** (the non-mbed package).
2. Libraries: **SparkFun MAX3010x Pulse and Proximity Sensor Library**, **Adafruit TMP117** (accept its dependencies), **Seeed Arduino LSM6DS3**.
3. Board: **Seeed XIAO nRF52840 Sense**. Upload, then open the Serial Monitor at 115200 baud.
4. Expected serial output:
   ```
   [IMU] OK (52 Hz low-power, free-fall IRQ armed)
   [PPG] OK
   [TMP] OK
   [PPG] wear check IR_DC=84211 -> WORN
   [PPG] raw HR=74(1) SpO2=97(1) PI=4210 ppm
   [BLE] normal adv seq=1 flags=0x1D payload: FF FF CB 01 01 00 1D 4A 61 ...
   [CYCLE] worn=1 HR=74 SpO2=97 T=33.12C act=REST motion=8 mg batt=86% (4012 mV) inactive=0 min
   ```
5. The watchdog is on (120 s). If an upload fails, **double-tap RESET** to enter the UF2 bootloader.

### Hub
1. Install the **esp32** core by Espressif, version 3.0.0 or later. Board: **ESP32C6 Dev Module**, Flash 8 MB, Partition **8M with spiffs (3MB APP/1.5MB SPIFFS)**.
2. Edit the config block at the top of `hub_esp32_c6.ino`: `WIFI_SSID`, `WIFI_PASSWORD`, `API_URL`, `API_KEY`, `ROOT_CA_PEM`.
   - Until these are filled in, the hub runs in **serial-only mode**. It still scans and logs packets, so you can verify the BLE link first.
3. Expected output:
   ```
   [WiFi] connected, IP=192.168.1.40 RSSI=-52
   [RX] d4:3e:1a:22:9b:01 rssi=-61 seq=12 | worn=YES HR=74 bpm SpO2=97% Temp=33.12C act=REST inactive=3min batt=86%
   [HTTP] posted seq=12 from d4:3e:1a:22:9b:01
   ```

### Test procedures
| Test | How | Expected |
|---|---|---|
| Wear detection | Take the band off | `worn=NO`, `HR=--` within 30 s |
| Motion gating | Shake your wrist during a cycle | `[PPG] rejected: motion ...`, `[motion-artifact]` |
| Fall | Drop the band about 1 m onto a cushion, then leave it still | `[FALL] *** CONFIRMED ***` on the band, `FALL ALERT` on the hub within about 1 s |
| False-fall check | Swing your arm vigorously or clap | No confirmed fall |
| Wi-Fi resilience | Power-cycle the router | Packets are buffered in the outbox and sent after reconnect |

---

## 4. Calibration knobs (wristband)

| Constant | Default | Adjust when |
|---|---|---|
| `WEAR_IR_THRESHOLD` | 30000 | Log `IR_DC` with the band on and off, then set the threshold midway between the two values |
| `PPG_LED_BRIGHTNESS` | 0x3C | IR_DC < 50k when worn → increase. Saturating (~262k) → decrease |
| `MOTION_ARTIFACT_STD_G` | 0.08 g | Too many rejections at rest → increase |
| `IMPACT_THRESHOLD_G` / `POST_IMPACT_STILL_STD_G` | 2.5 g / 0.15 g | Tune against recorded fall and non-fall trials |
| `ACT_*_STD_G` | 0.02 / 0.08 / 0.25 g | Activity bands |

---

## 5. Power budget (estimate – verify with a Nordic PPK2 or similar)

| State | Current (approx.) | Duty |
|---|---|---|
| System-ON sleep (MCU + RTC + IMU 52 Hz LP + TMP117/MAX shutdown + VBAT divider) | ~30–60 µA | ~85 % |
| PPG window (LEDs pulsed, CPU mostly asleep between 20 ms polls) | ~1.5–3 mA | 4.5 s / 30 s |
| BLE advertising, 100 ms interval at +4 dBm | ~0.2 mA average | 3 s / 30 s |

Average current is about **0.3–0.6 mA**, so a 150 mAh cell lasts about **10–20 days** in theory. Expect **5–10 days** in practice. The GY-MAX30102 module's on-board regulators may add standby current. Measure it, and if it is too high, power the module from a GPIO or load switch.

---

## 6. Known limitations / risks to resolve before field use

1. **Privacy – the BLE payload is unencrypted.** Any nearby scanner can read the vital signs, and anyone can spoof a packet (including a fake fall). Next step: encrypt the payload with AES-CCM and add a 4-byte MIC, using a per-device key provisioned at pairing. It fits in the remaining 9 bytes. Until then, use the hub's `ALLOWED_DEVICES` list.
2. **The MAX30102 is designed for fingertips.** On the wrist, signal quality is weak and SpO2 is often invalid or inaccurate. Treat HR and SpO2 as trend indicators, not medical measurements. This prototype is **not a medical device**.
3. Skin temperature is not core body temperature. Alert on trends or deviations from each person's baseline, not on absolute thresholds.
4. The fall detector is heuristic (free-fall, then impact, then stillness). It can miss slow "slump" falls. It needs validation with recorded trials.
5. Company ID `0xFFFF` is reserved for testing. Get a Bluetooth SIG company ID before release.
6. The Supabase `anon` key on the hub must be limited to **insert-only** by RLS. A per-hub token sent to an Edge Function is better. This is set up in Phase 2.
