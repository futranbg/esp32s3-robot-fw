#include "csi_sense.h"
#include <WiFi.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <math.h>
#include "ping/ping_sock.h"

#define CSI_MAX_SC 128
#define CSI_RADAR_BINS 32

static Preferences s_prefs;
static bool s_started = false;
static volatile bool s_enabled = true;
static volatile bool s_busy = false;
static volatile bool s_calibrating = false;
static volatile bool s_motion = false;
static volatile bool s_present = false;
static volatile float s_metric = 0.0f;
static volatile float s_baseline = 0.0f;
static volatile float s_thr = 0.12f;
static volatile uint32_t s_holdMs = 15000;
static volatile uint32_t s_samples = 0;
static volatile uint32_t s_lastSampleMs = 0;
static volatile uint32_t s_lastMotionMs = 0;
static uint8_t s_peerMac[6] = {0};
static float s_prevAmp[CSI_MAX_SC];
static int s_prevPairs = 0;
static bool s_prevValid = false;
static volatile float s_binBase[CSI_RADAR_BINS];
static volatile int8_t s_binDelta[CSI_RADAR_BINS];
static volatile uint32_t s_radarSeq = 0;
static volatile uint32_t s_glanceUntilMs = 0;
static float s_binSum[CSI_RADAR_BINS];
static uint16_t s_binCnt[CSI_RADAR_BINS];
static uint32_t s_highCount = 0;
static uint32_t s_lowCount = 0;
static uint32_t s_lastFsmSample = 0;
static uint32_t s_ignoreUntilMs = 0;
static uint32_t s_calibMs = 10000;
static uint32_t s_calibStartMs = 0;
static uint32_t s_calibN = 0;
static uint32_t s_calLastSample = 0;
static double s_calSum = 0.0;
static double s_calSq = 0.0;
static esp_ping_handle_t s_ping = nullptr;

static void csiCb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 8) { s_prevValid = false; return; }
  if (!s_enabled || s_busy) { s_prevValid = false; return; }
  if (s_ignoreUntilMs && (int32_t)(millis() - s_ignoreUntilMs) < 0) { s_prevValid = false; return; }
  if (ctx && memcmp(info->mac, ctx, 6) != 0) return;
  int skip = info->first_word_invalid ? 4 : 0;
  int avail = (int)info->len - skip;
  if (avail < 4) { s_prevValid = false; return; }
  int pairs = avail / 2;
  if (pairs > CSI_MAX_SC) pairs = CSI_MAX_SC;
  if (s_prevValid && pairs != s_prevPairs) s_prevValid = false;
  float sumA = 0.0f;
  float dSum = 0.0f;
  for (int g = 0; g < CSI_RADAR_BINS; g++) { s_binSum[g] = 0.0f; s_binCnt[g] = 0; }
  for (int k = 0; k < pairs; k++) {
    int8_t i8 = info->buf[skip + 2 * k];
    int8_t q8 = info->buf[skip + 2 * k + 1];
    float a = sqrtf((float)i8 * (float)i8 + (float)q8 * (float)q8);
    sumA += a;
    int g = (k * CSI_RADAR_BINS) / pairs;
    if (g >= CSI_RADAR_BINS) g = CSI_RADAR_BINS - 1;
    s_binSum[g] += a; s_binCnt[g]++;
    if (s_prevValid && k < s_prevPairs) dSum += fabsf(a - s_prevAmp[k]);
    s_prevAmp[k] = a;
  }
  float meanA = sumA / (float)pairs;
  s_prevPairs = pairs;
  if (meanA < 2.0f) { s_prevValid = false; return; }
  float raw = s_prevValid ? dSum / ((float)pairs * meanA) : 0.0f;
  s_prevValid = true;
  s_metric = 0.7f * s_metric + 0.3f * raw;
  s_samples = s_samples + 1;
  s_lastSampleMs = millis();
  s_radarSeq = s_radarSeq + 1;
  for (int g = 0; g < CSI_RADAR_BINS; g++) {
    if (s_binCnt[g] == 0) { s_binDelta[g] = 0; continue; }
    float amp = s_binSum[g] / (float)s_binCnt[g];
    float base = s_binBase[g];
    if (base <= 0.01f) {
      s_binBase[g] = amp;
      s_binDelta[g] = 0;
    } else {
      float d = 100.0f * (amp / base - 1.0f);
      if (d > 100.0f) d = 100.0f;
      if (d < -100.0f) d = -100.0f;
      s_binDelta[g] = (int8_t)lroundf(d);
      if (!s_present) {
        float rate = s_calibrating ? 0.10f : 0.02f;
        s_binBase[g] = base + rate * (amp - base);
      }
    }
  }
  s_radarSeq = s_radarSeq + 1;
}

static void startPing() {
  if (s_ping) return;
  IPAddress gw = WiFi.gatewayIP();
  if ((uint32_t)gw == 0) return;
  esp_ping_config_t cfg = {};
  cfg.count = 0;
  cfg.interval_ms = 50;
  cfg.timeout_ms = 1000;
  cfg.data_size = 1;
  cfg.tos = 0;
  cfg.task_stack_size = 3072;
  cfg.task_prio = 2;
  IP_ADDR4(&cfg.target_addr, gw[0], gw[1], gw[2], gw[3]);
  esp_ping_callbacks_t cbs = {};
  esp_err_t err = esp_ping_new_session(&cfg, &cbs, &s_ping);
  if (err == ESP_OK && s_ping) err = esp_ping_start(s_ping);
  if (err != ESP_OK) {
    Serial.printf("[csi] ping start err=%d\n", (int)err);
    s_ping = nullptr;
  }
}

void csiSenseBegin() {
  if (s_started) return;
  if (WiFi.status() != WL_CONNECTED) return;
  s_prefs.begin("csisense", false);
  s_enabled = s_prefs.getBool("en", true);
  s_thr = s_prefs.getFloat("thr", 0.12f);
  s_holdMs = s_prefs.getUInt("hold_ms", 15000);
  if (s_holdMs < 1000) s_holdMs = 1000;
  if (s_holdMs > 120000) s_holdMs = 120000;
  if (s_thr < 0.001f) s_thr = 0.001f;
  if (s_thr > 5.0f) s_thr = 5.0f;
  WiFi.setSleep(false);
  uint8_t *bssid = WiFi.BSSID();
  if (bssid) memcpy(s_peerMac, bssid, 6);
  memset(s_prevAmp, 0, sizeof(s_prevAmp));
  memset((void*)s_binBase, 0, sizeof(s_binBase));
  memset((void*)s_binDelta, 0, sizeof(s_binDelta));
  s_radarSeq = 0;
  s_prevPairs = 0;
  s_prevValid = false;
  s_samples = 0;
  s_lastSampleMs = 0;
  s_lastFsmSample = 0;
  s_metric = 0.0f;
  s_baseline = 0.0f;
  s_motion = false;
  s_present = false;
  s_calibrating = false;
  s_highCount = 0;
  s_lowCount = 0;
  s_ignoreUntilMs = 0;
  s_started = true;
  wifi_csi_config_t cfg = {};
  cfg.lltf_en = true;
  cfg.htltf_en = false;
  cfg.stbc_htltf2_en = false;
  cfg.ltf_merge_en = true;
  cfg.channel_filter_en = true;
  cfg.manu_scale = false;
  cfg.shift = 0;
  esp_err_t e1 = esp_wifi_set_csi_config(&cfg);
  esp_err_t e2 = esp_wifi_set_csi_rx_cb(csiCb, s_peerMac);
  esp_err_t e3 = esp_wifi_set_csi(true);
  Serial.printf("[csi] begin peer=%02x:%02x:%02x:%02x:%02x:%02x cfg=%d cb=%d en=%d\n",
                s_peerMac[0], s_peerMac[1], s_peerMac[2], s_peerMac[3], s_peerMac[4], s_peerMac[5],
                (int)e1, (int)e2, (int)e3);
  if (e1 == ESP_OK && e2 == ESP_OK && e3 == ESP_OK) startPing();
}

void csiSenseSetBusy(bool busy) {
  if (busy == s_busy) return;
  s_busy = busy;
  s_prevValid = false;
  s_highCount = 0;
  s_lowCount = 0;
  if (busy) {
    s_ignoreUntilMs = 0;
    s_motion = false;
    s_present = false;
    s_glanceUntilMs = 0;
    if (s_calibrating) s_calibrating = false;
  } else {
    s_ignoreUntilMs = millis() + 2000;
  }
}

void csiSenseLoop() {
  if (!s_started) return;
  uint32_t now = millis();
  if (!s_enabled) {
    s_motion = false;
    s_present = false;
    s_calibrating = false;
    return;
  }
  if (s_calibrating) {
    if (s_samples != s_calLastSample && (now - s_lastSampleMs) < 1000) {
      s_calLastSample = s_samples;
      double m = (double)s_metric;
      s_calSum += m;
      s_calSq += m * m;
      s_calibN++;
    }
    if (now - s_calibStartMs >= s_calibMs) {
      if (s_calibN >= 5) {
        double mean = s_calSum / (double)s_calibN;
        double var = s_calSq / (double)s_calibN - mean * mean;
        if (var < 0.0) var = 0.0;
        double sd = sqrt(var);
        double t = mean * 2.5;
        double t2 = mean + 4.0 * sd;
        if (t2 > t) t = t2;
        if (t < 0.005) t = 0.005;
        if (t > 5.0) t = 5.0;
        s_baseline = (float)mean;
        s_thr = (float)t;
        s_prefs.putFloat("thr", s_thr);
        s_prefs.putBool("cal", true);
        Serial.printf("[csi] calib n=%lu mean=%.4f thr=%.4f\n", (unsigned long)s_calibN, mean, t);
      }
      s_calibrating = false;
      s_motion = false;
      s_present = false;
      s_glanceUntilMs = 0;
      s_highCount = 0;
      s_lowCount = 0;
      s_prevValid = false;
    }
    return;
  }
  if (s_busy) return;
  if (s_ignoreUntilMs && (int32_t)(now - s_ignoreUntilMs) < 0) return;
  if (s_present && !s_motion && (uint32_t)(now - s_lastMotionMs) >= s_holdMs) s_present = false;
  uint32_t age = s_lastSampleMs ? (now - s_lastSampleMs) : 0;
  bool ready = s_samples >= 5 && s_lastSampleMs != 0 && age < 1000;
  if (!ready) return;
  if (s_samples == s_lastFsmSample) return;
  s_lastFsmSample = s_samples;
  float thrEff = s_thr;
  float bfloor = s_baseline * 3.0f;
  if (bfloor > thrEff) thrEff = bfloor;
  float m = s_metric;
  if (m > thrEff) {
    s_glanceUntilMs = now + 1200UL;
    s_lowCount = 0;
    if (s_highCount < 1000) s_highCount++;
    if (s_highCount >= 2) s_motion = true;
  } else if (m < 0.7f * thrEff) {
    s_highCount = 0;
    if (s_lowCount < 1000) s_lowCount++;
    if (s_lowCount >= 20) s_motion = false;
  } else {
    s_highCount = 0;
    s_lowCount = 0;
  }
  if (s_motion) {
    s_present = true;
    s_lastMotionMs = now;
  }
  if (!s_present) {
    if (s_baseline <= 0.0f) s_baseline = m;
    else s_baseline = 0.99f * s_baseline + 0.01f * m;
  }
}

bool csiSensePresent() { return s_present; }
bool csiSenseMotion() { return s_motion; }
bool csiSenseEnabled() { return s_enabled; }

void csiSenseSetEnabled(bool en) {
  s_enabled = en;
  if (!en) {
    s_motion = false;
    s_present = false;
    s_calibrating = false;
    s_glanceUntilMs = 0;
    for (int g = 0; g < CSI_RADAR_BINS; g++) s_binDelta[g] = 0;
  }
  s_prevValid = false;
  s_highCount = 0;
  s_lowCount = 0;
  if (s_started) s_prefs.putBool("en", en);
}

void csiSenseSetHoldMs(uint32_t ms) {
  if (ms < 1000) ms = 1000;
  if (ms > 120000) ms = 120000;
  s_holdMs = ms;
  if (s_started) s_prefs.putUInt("hold_ms", ms);
}

void csiSenseSetThr(float thr) {
  if (thr < 0.001f) thr = 0.001f;
  if (thr > 5.0f) thr = 5.0f;
  s_thr = thr;
  if (s_started) s_prefs.putFloat("thr", thr);
}

bool csiSenseStartCalib(uint32_t ms) {
  if (!s_started || !s_enabled || s_busy) return false;
  if (ms < 1000) ms = 1000;
  if (ms > 120000) ms = 120000;
  s_calibMs = ms;
  s_calibStartMs = millis();
  s_calibN = 0;
  s_calSum = 0.0;
  s_calSq = 0.0;
  s_calLastSample = s_samples;
  s_calibrating = true;
  s_motion = false;
  s_present = false;
  s_highCount = 0;
  s_lowCount = 0;
  s_prevValid = false;
  return true;
}

String csiSenseJson() {
  bool en = s_enabled;
  bool busy = s_busy;
  bool present = s_present;
  bool motion = s_motion;
  bool calib = s_calibrating;
  bool glance = csiSenseGlance();
  uint32_t now = millis();
  uint32_t age = s_lastSampleMs ? (now - s_lastSampleMs) : 0;
  bool ready = en && s_samples >= 5 && s_lastSampleMs != 0 && age < 1000;
  char peer[18];
  snprintf(peer, sizeof(peer), "%02x:%02x:%02x:%02x:%02x:%02x",
           s_peerMac[0], s_peerMac[1], s_peerMac[2], s_peerMac[3], s_peerMac[4], s_peerMac[5]);
  char buf[420];
  snprintf(buf, sizeof(buf),
           "{\"ok\":true,\"enabled\":%s,\"ready\":%s,\"present\":%s,\"motion\":%s,\"busy\":%s,\"metric\":%.4f,\"baseline\":%.4f,\"thr\":%.4f,\"hold_ms\":%lu,\"samples\":%lu,\"age_ms\":%lu,\"calib\":%s,\"peer\":\"%s\"}",
           en ? "true" : "false", ready ? "true" : "false", present ? "true" : "false", motion ? "true" : "false", busy ? "true" : "false",
           (double)s_metric, (double)s_baseline, (double)s_thr, (unsigned long)s_holdMs,
           (unsigned long)s_samples, (unsigned long)age, calib ? "true" : "false", peer);
  return String(buf);
}

bool csiSenseGlance() {
  if (!s_enabled || s_busy || s_calibrating) return false;
  return s_glanceUntilMs != 0 && (int32_t)(millis() - s_glanceUntilMs) < 0;
}
String csiRadarJson() {
  bool en = s_enabled;
  bool busy = s_busy;
  bool present = s_present;
  bool motion = s_motion;
  bool calib = s_calibrating;
  bool glance = csiSenseGlance();
  uint32_t now = millis();
  uint32_t age = s_lastSampleMs ? (now - s_lastSampleMs) : 0;
  bool ready = en && s_samples >= 5 && s_lastSampleMs != 0 && age < 1000;
  int8_t d[CSI_RADAR_BINS];
  for (int t = 0; t < 4; t++) {
    uint32_t s1 = s_radarSeq;
    if (s1 & 1U) { delay(1); continue; }
    for (int i = 0; i < CSI_RADAR_BINS; i++) d[i] = s_binDelta[i];
    uint32_t s2 = s_radarSeq;
    if (s1 == s2 && !(s2 & 1U)) break;
  }
  char h[320];
  snprintf(h, sizeof(h),
    "{\"ok\":true,\"ts\":%lu,\"enabled\":%s,\"ready\":%s,\"busy\":%s,\"metric\":%.4f,\"baseline\":%.4f,\"thr\":%.4f,\"present\":%s,\"motion\":%s,\"samples\":%lu,\"age_ms\":%lu,\"calib\":%s,\"glance\":%s,\"bins\":%d,\"delta\":[",
    (unsigned long)now, en ? "true" : "false", ready ? "true" : "false", busy ? "true" : "false",
    (double)s_metric, (double)s_baseline, (double)s_thr, present ? "true" : "false", motion ? "true" : "false",
    (unsigned long)s_samples, (unsigned long)age, calib ? "true" : "false", glance ? "true" : "false", CSI_RADAR_BINS);
  String out(h);
  out.reserve(500);
  for (int i = 0; i < CSI_RADAR_BINS; i++) {
    if (i) out += ',';
    out += String((int)d[i]);
  }
  out += "]}";
  return out;
}
