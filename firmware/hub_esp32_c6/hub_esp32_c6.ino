/*
 * =====================================================================================
 *  CheckBit Home Hub Firmware  (PHASE 1)          target: ESP32-C6-WROOM-1-N8 dev board
 * =====================================================================================
 *
 *  BOARD PACKAGE (Arduino IDE -> Boards Manager):
 *    Install : "esp32" by Espressif Systems, version >= 3.0.0 (C6 support starts at 3.x)
 *    Select  : Tools -> Board -> "ESP32C6 Dev Module"
 *              Tools -> Flash Size -> "8MB (64Mb)"
 *              Tools -> Partition Scheme -> "8M with spiffs (3MB APP/1.5MB SPIFFS)"
 *                 (BLE + Wi-Fi + TLS does not fit the default 1.2 MB app partition)
 *              Tools -> USB CDC On Boot -> "Enabled" (if using the native USB port)
 *
 *  ARDUINO LIBRARY MANAGER: nothing to install.
 *    WiFi, WiFiClientSecure, HTTPClient, BLE are all bundled with the esp32 core.
 *
 *  DATA FLOW:
 *    BLE passive scan (BT task) -> filter company ID + magic + CRC -> dedupe by (MAC, seq)
 *    -> FreeRTOS queue -> loop(): serial log + outbox ring buffer -> HTTPS POST (JSON)
 *
 *  NOTE: Wi-Fi modem-sleep must stay ENABLED on ESP32-C6 when BLE is active
 *        (single shared radio, coexistence). Never call WiFi.setSleep(false) here.
 * =====================================================================================
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <time.h>
#include "checkbit_protocol.h"

// ===================================================================== USER CONFIG
static const char* WIFI_SSID     = "YOUR_WIFI_SSID";
static const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// Supabase PostgREST endpoint (table created in PHASE 2) or an Edge Function URL.
static const char* API_URL = "https://YOUR_PROJECT_REF.supabase.co/rest/v1/telemetry";
// Use the *anon/publishable* key + an insert-only RLS policy. NEVER put the service_role key on a device.
static const char* API_KEY = "YOUR_SUPABASE_ANON_KEY";

// Root CA certificate (PEM) that anchors the TLS chain of API_URL's host. Obtain it with:
//   openssl s_client -connect YOUR_PROJECT_REF.supabase.co:443 -showcerts </dev/null
// then download the ROOT certificate named in the last "i:" (issuer) line from that CA's website.
static const char ROOT_CA_PEM[] = R"PEM(
)PEM";

// Bench-testing only: skip certificate verification when ROOT_CA_PEM is empty. Keep 0 in deployment.
#define TLS_ALLOW_INSECURE 0

// Optional allow-list of wristband BLE addresses ("aa:bb:cc:dd:ee:ff"), nullptr-terminated.
// Only the terminator present = accept all bands.
static const char* ALLOWED_DEVICES[] = {
  // "d4:3e:1a:22:9b:01",
  nullptr
};

// ===================================================================== tuning
static const uint32_t SCAN_SECONDS         = 5;      // rolling scan windows, restarted back-to-back
static const uint16_t SCAN_INTERVAL_MS     = 100;
static const uint16_t SCAN_WINDOW_MS       = 80;     // < interval leaves airtime for Wi-Fi
static const uint32_t WIFI_RETRY_MIN_MS    = 15000;
static const uint32_t WIFI_RETRY_MAX_MS    = 120000;
static const uint32_t HTTP_TIMEOUT_MS      = 8000;
static const uint32_t POST_RETRY_MIN_MS    = 2000;
static const uint32_t POST_RETRY_MAX_MS    = 60000;
static const size_t   OUTBOX_SIZE          = 32;     // ~16 min of buffered telemetry for one band
static const size_t   MAX_TRACKED_DEVICES  = 8;

// ===================================================================== types / globals
struct RxPacket {
  char        mac[18];
  int8_t      rssi;
  time_t      rxEpoch;    // 0 if NTP not yet synced -> server timestamps it
  cb::Payload p;
};

struct SeenDevice { char mac[18]; uint16_t lastSeq; bool used; };

static QueueHandle_t    g_rxQueue;
static BLEScan*         g_scan = nullptr;
static volatile bool    g_scanning = false;
static WiFiClientSecure g_tls;
static HTTPClient       g_http;
static bool             g_cloudEnabled = false;
static bool             g_ntpStarted = false;
static char             g_hubId[24];

static SeenDevice g_seen[MAX_TRACKED_DEVICES];  // touched only from the BLE callback task

static RxPacket g_outbox[OUTBOX_SIZE];
static size_t   g_outHead = 0, g_outCount = 0;
static uint32_t g_postBackoffMs = 0, g_lastPostFailMs = 0;

// ===================================================================== helpers
static bool isAllowed(const char* mac) {
  if (ALLOWED_DEVICES[0] == nullptr) return true;
  for (size_t i = 0; ALLOWED_DEVICES[i] != nullptr; ++i) if (strcasecmp(mac, ALLOWED_DEVICES[i]) == 0) return true;
  return false;
}

// Returns true if (mac, seq) is new. Each broadcast repeats ~30x over 3 s; only the first is forwarded.
static bool isNewSequence(const char* mac, uint16_t seq) {
  SeenDevice* freeSlot = nullptr;
  for (auto& d : g_seen) {
    if (d.used && strcmp(d.mac, mac) == 0) {
      if (d.lastSeq == seq) return false;
      d.lastSeq = seq;
      return true;
    }
    if (!d.used && !freeSlot) freeSlot = &d;
  }
  if (!freeSlot) freeSlot = &g_seen[0];  // table full: recycle (only matters with >8 bands)
  strlcpy(freeSlot->mac, mac, sizeof(freeSlot->mac));
  freeSlot->lastSeq = seq;
  freeSlot->used = true;
  return true;
}

static time_t nowEpochOrZero() {
  time_t t = time(nullptr);
  return t > 1700000000 ? t : 0;  // treat anything before Nov 2023 as "not synced"
}

// ===================================================================== BLE scanning
class AdvCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) {
    if (!dev.haveManufacturerData()) return;
    auto mfg = dev.getManufacturerData();
    if (mfg.length() != cb::MFG_DATA_LEN) return;

    const uint8_t* b = reinterpret_cast<const uint8_t*>(mfg.c_str());
    uint16_t companyId = (uint16_t)(b[0] | (b[1] << 8));
    if (companyId != cb::COMPANY_ID) return;

    RxPacket pkt;
    memcpy(&pkt.p, b + 2, sizeof(cb::Payload));
    if (!cb::isValid(pkt.p)) return;

    strlcpy(pkt.mac, dev.getAddress().toString().c_str(), sizeof(pkt.mac));
    if (!isAllowed(pkt.mac)) return;
    if (!isNewSequence(pkt.mac, pkt.p.seq)) return;

    pkt.rssi = (int8_t)dev.getRSSI();
    pkt.rxEpoch = nowEpochOrZero();
    if (xQueueSend(g_rxQueue, &pkt, 0) != pdTRUE) {
      Serial.println("[BLE] rx queue full - packet dropped");
    }
  }
};
static AdvCallbacks g_advCallbacks;

static void onScanComplete(BLEScanResults) { g_scanning = false; }

static void initBle() {
  BLEDevice::init("");
  g_scan = BLEDevice::getScan();
  g_scan->setAdvertisedDeviceCallbacks(&g_advCallbacks, /*wantDuplicates=*/true);
  g_scan->setActiveScan(false);  // passive: payload is in the ADV packet, no scan request needed
  g_scan->setInterval(SCAN_INTERVAL_MS);
  g_scan->setWindow(SCAN_WINDOW_MS);
}

static void maintainScan() {
  static uint32_t lastStartAttempt = 0;
  if (g_scanning || millis() - lastStartAttempt < 200) return;
  lastStartAttempt = millis();
  g_scan->clearResults();  // results list grows otherwise
  g_scanning = g_scan->start(SCAN_SECONDS, onScanComplete, false);
  if (!g_scanning) Serial.println("[BLE] scan start failed, retrying");
}

// ===================================================================== Wi-Fi
static void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      Serial.printf("[WiFi] connected, IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      Serial.printf("[WiFi] disconnected (reason %d)\n", info.wifi_sta_disconnected.reason);
      break;
    default:
      break;
  }
}

static void initWiFi() {
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[WiFi] connecting to \"%s\"...\n", WIFI_SSID);
}

// Auto-reconnect handles short drops; this watchdog forces a full re-association with backoff.
static void maintainWiFi() {
  static uint32_t lastAttemptMs = 0;
  static uint32_t retryMs = WIFI_RETRY_MIN_MS;

  if (WiFi.status() == WL_CONNECTED) {
    retryMs = WIFI_RETRY_MIN_MS;
    lastAttemptMs = millis();
    if (!g_ntpStarted) {
      configTime(0, 0, "pool.ntp.org", "time.google.com");  // UTC
      g_ntpStarted = true;
    }
    return;
  }
  if (millis() - lastAttemptMs < retryMs) return;
  lastAttemptMs = millis();
  Serial.printf("[WiFi] not connected - forcing reconnect (next retry in %lu s)\n", (unsigned long)(retryMs / 1000));
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  retryMs = min(retryMs * 2, WIFI_RETRY_MAX_MS);
}

// ===================================================================== JSON + HTTPS
static size_t buildJson(const RxPacket& r, char* out, size_t outLen) {
  const cb::Payload& p = r.p;
  char hr[8], spo2[8], temp[16], ts[48] = "";

  if (p.flags & cb::FLAG_HR_VALID)   snprintf(hr, sizeof(hr), "%u", p.heart_rate);  else strcpy(hr, "null");
  if (p.flags & cb::FLAG_SPO2_VALID) snprintf(spo2, sizeof(spo2), "%u", p.spo2);    else strcpy(spo2, "null");
  if ((p.flags & cb::FLAG_TEMP_VALID) && p.skin_temp_centi != cb::TEMP_INVALID) {
    int t = p.skin_temp_centi;
    snprintf(temp, sizeof(temp), "%s%d.%02d", t < 0 ? "-" : "", abs(t) / 100, abs(t) % 100);
  } else {
    strcpy(temp, "null");
  }
  if (r.rxEpoch) {
    struct tm tmUtc;
    gmtime_r(&r.rxEpoch, &tmUtc);
    strftime(ts, sizeof(ts), ",\"measured_at\":\"%Y-%m-%dT%H:%M:%SZ\"", &tmUtc);
  }

  int n = snprintf(out, outLen,
    "{\"device_id\":\"%s\",\"hub_id\":\"%s\",\"proto_version\":%u,\"seq\":%u,"
    "\"heart_rate\":%s,\"spo2\":%s,\"skin_temp\":%s,"
    "\"activity_level\":%u,\"inactivity_min\":%u,"
    "\"fall_detected\":%s,\"fall_event_id\":%u,"
    "\"wear_status\":%s,\"motion_artifact\":%s,"
    "\"battery_percent\":%u,\"low_battery\":%s,\"sensor_fault\":%s,"
    "\"rssi\":%d%s}",
    r.mac, g_hubId, p.version, p.seq,
    hr, spo2, temp,
    p.activity_level, p.inactivity_min,
    (p.flags & cb::FLAG_FALL) ? "true" : "false", p.fall_event_id,
    (p.flags & cb::FLAG_WORN) ? "true" : "false",
    (p.flags & cb::FLAG_MOTION_ARTIFACT) ? "true" : "false",
    p.battery_percent,
    (p.flags & cb::FLAG_LOW_BATTERY) ? "true" : "false",
    (p.flags & cb::FLAG_SENSOR_FAULT) ? "true" : "false",
    r.rssi, ts);
  return (n > 0 && (size_t)n < outLen) ? (size_t)n : 0;
}

enum class PostResult { OK, RETRY, DROP };

static PostResult postJson(const char* json, size_t len) {
  if (!g_http.begin(g_tls, API_URL)) return PostResult::RETRY;
  g_http.setTimeout(HTTP_TIMEOUT_MS);
  g_http.addHeader("Content-Type", "application/json");
  g_http.addHeader("apikey", API_KEY);
  g_http.addHeader("Authorization", String("Bearer ") + API_KEY);
  g_http.addHeader("Prefer", "return=minimal");

  int code = g_http.POST((uint8_t*)json, len);
  if (code < 200 || code >= 300) {
    Serial.printf("[HTTP] POST failed: %d %s\n", code,
                  code > 0 ? g_http.getString().c_str() : g_http.errorToString(code).c_str());
  }
  g_http.end();

  if (code >= 200 && code < 300) return PostResult::OK;
  if (code < 0 || code == 408 || code == 429 || code >= 500) return PostResult::RETRY;
  return PostResult::DROP;  // other 4xx: payload/auth problem - retrying will not help
}

static void initCloud() {
  uint64_t mac = ESP.getEfuseMac();
  snprintf(g_hubId, sizeof(g_hubId), "hub-%04X%08lX", (uint16_t)(mac >> 32), (unsigned long)(uint32_t)mac);

  if (strstr(API_URL, "YOUR_PROJECT_REF") || strstr(API_KEY, "YOUR_SUPABASE")) {
    Serial.println("[CLOUD] API_URL/API_KEY not configured -> serial-only mode");
    return;
  }
  bool haveCa = strstr(ROOT_CA_PEM, "BEGIN CERTIFICATE") != nullptr;
  if (haveCa) {
    g_tls.setCACert(ROOT_CA_PEM);
  } else {
#if TLS_ALLOW_INSECURE
    Serial.println("[CLOUD] WARNING: TLS certificate verification DISABLED (bench test only)");
    g_tls.setInsecure();
#else
    Serial.println("[CLOUD] ROOT_CA_PEM empty -> serial-only mode (see config section)");
    return;
#endif
  }
  g_http.setReuse(true);  // keep-alive: avoids a full TLS handshake per packet
  g_cloudEnabled = true;
  Serial.printf("[CLOUD] enabled, hub_id=%s\n", g_hubId);
}

// ===================================================================== outbox (offline buffer)
static void outboxPush(const RxPacket& r) {
  if (g_outCount == OUTBOX_SIZE) {
    Serial.println("[OUTBOX] full - dropping oldest entry");
    g_outHead = (g_outHead + 1) % OUTBOX_SIZE;
    g_outCount--;
  }
  g_outbox[(g_outHead + g_outCount) % OUTBOX_SIZE] = r;
  g_outCount++;
}

static void flushOutbox() {
  if (!g_cloudEnabled || g_outCount == 0 || WiFi.status() != WL_CONNECTED) return;
  if (g_postBackoffMs && millis() - g_lastPostFailMs < g_postBackoffMs) return;

  char json[512];
  const RxPacket& r = g_outbox[g_outHead];
  size_t len = buildJson(r, json, sizeof(json));
  PostResult res = len ? postJson(json, len) : PostResult::DROP;

  if (res == PostResult::RETRY) {
    g_lastPostFailMs = millis();
    g_postBackoffMs = g_postBackoffMs ? min(g_postBackoffMs * 2, POST_RETRY_MAX_MS) : POST_RETRY_MIN_MS;
    return;
  }
  if (res == PostResult::OK) Serial.printf("[HTTP] posted seq=%u from %s\n", r.p.seq, r.mac);
  g_postBackoffMs = 0;
  g_outHead = (g_outHead + 1) % OUTBOX_SIZE;
  g_outCount--;
}

// ===================================================================== serial telemetry
static void logPacket(const RxPacket& r) {
  const cb::Payload& p = r.p;
  Serial.printf("[RX] %s rssi=%d seq=%u | worn=%s", r.mac, r.rssi, p.seq, (p.flags & cb::FLAG_WORN) ? "YES" : "NO");
  if (p.flags & cb::FLAG_HR_VALID)   Serial.printf(" HR=%u bpm", p.heart_rate);   else Serial.print(" HR=--");
  if (p.flags & cb::FLAG_SPO2_VALID) Serial.printf(" SpO2=%u%%", p.spo2);         else Serial.print(" SpO2=--");
  if (p.flags & cb::FLAG_TEMP_VALID) Serial.printf(" Temp=%.2fC", p.skin_temp_centi / 100.0f); else Serial.print(" Temp=--");
  Serial.printf(" act=%s inactive=%umin batt=%u%%%s%s%s\n",
                cb::activityName(p.activity_level), p.inactivity_min, p.battery_percent,
                (p.flags & cb::FLAG_MOTION_ARTIFACT) ? " [motion-artifact]" : "",
                (p.flags & cb::FLAG_LOW_BATTERY) ? " [LOW-BATT]" : "",
                (p.flags & cb::FLAG_SENSOR_FAULT) ? " [SENSOR-FAULT]" : "");
  if (p.flags & cb::FLAG_FALL) {
    Serial.printf("[RX] !!!!! FALL ALERT !!!!! device=%s fall_event_id=%u\n", r.mac, p.fall_event_id);
  }
}

// ===================================================================== Arduino entry points
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== CheckBit Hub (proto v%u) ===\n", cb::PROTO_VERSION);

  g_rxQueue = xQueueCreate(16, sizeof(RxPacket));
  initCloud();
  initWiFi();
  initBle();
}

void loop() {
  maintainWiFi();
  maintainScan();

  RxPacket pkt;
  while (xQueueReceive(g_rxQueue, &pkt, 0) == pdTRUE) {
    logPacket(pkt);
    if (g_cloudEnabled) outboxPush(pkt);
  }
  flushOutbox();
  delay(20);
}
