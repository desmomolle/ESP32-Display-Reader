#include <Arduino.h>
#include <WebServer.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <ArduinoJson.h>
#include <math.h>
#include <LittleFS.h>
#include <map>
#include <vector>
#include <algorithm>

#include "app_config.h"
#include "debug_log.h"
#include "storage_service.h"
#include "wifi_manager.h"
#include "camera_service.h"
#include "analyzer.h"
#include "diehl_reader.h"
#include "mqtt_service.h"
#include "web_server.h"
#include "readlog.h"
#include "ota_service.h"
#include "light_service.h"

#include "esp_ota_ops.h"
#include "esp_partition.h"

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
WebServer server(80);

AppConfig cfg;

String evaluateDiehlState(AppConfig &cfg);
static String evaluateMedian3State(AppConfig &cfg);
static String evaluateMultiplexState(AppConfig &cfg);

String lastPayload = "{}";
String lastGoodPayload = "{}";
std::map<String, double> lastGoodRoiValues;  // letzter gültiger Wert je Sevenseg-ROI

unsigned long lastEvalMs = 0;
unsigned long lastHealthMs = 0;
unsigned long preCaptureStartedMs = 0;

WifiModeState wifiState = WIFI_MODE_AP_SETUP;

static const int CAMERA_RESTART_AFTER_FAILS = 3;
static const unsigned long HEALTH_INTERVAL_MS = 60000UL;
static const uint16_t MQTT_BUFFER_SIZE_DEFAULT = 2048;
static const uint16_t MQTT_BUFFER_SIZE_WITH_IMAGE = 32768;

static bool preCaptureActive = false;

static bool majority3Bool(bool a, bool b, bool c) {
  return (a + b + c) >= 2;
}

static double median3Double(double a, double b, double c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

String runActiveEvaluation(AppConfig &cfg) {
  if (cfg.diehl.enabled) {
    LOGD("Running Diehl evaluation\n");
    return evaluateDiehlState(cfg);
  }

  if (cfg.capture_mode == "multiplex") {
    LOGD("Running multiplex evaluation\n");
    return evaluateMultiplexState(cfg);
  }

  LOGD("Running standard median-3 evaluation\n");
  return evaluateMedian3State(cfg);
}

static String buildHealthPayload() {
  JsonDocument doc;

  doc["uptime_s"] = millis() / 1000UL;

  doc["wifi_connected"] = (WiFi.status() == WL_CONNECTED);
  doc["wifi_rssi"] = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -127;
  doc["ip"] = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "";

  doc["mqtt_connected"] = mqtt.connected();

  doc["camera_ok"] = cameraIsHealthy();
  doc["camera_model"] = cfg.camera.model;
  doc["camera_sensor"] = cameraSensorName();
  doc["camera_frame"] = String(cfg.camera.width) + "x" + String(cfg.camera.height);

  doc["camera_capture_failures"] = cameraCaptureFailureCount();

  doc["light_enabled"] = cfg.light.enabled;
  doc["light_gpio"] = cfg.light.gpio;
  doc["light_brightness"] = cfg.light.brightness;
  doc["light_settle_ms"] = cfg.light.settle_ms;
  doc["light_capture_only"] = cfg.light.capture_only;

  doc["heap_free"] = ESP.getFreeHeap();

  String out;
  serializeJson(doc, out);
  return out;
}

static bool acquireStateFrame(JsonDocument &doc) {
  camera_fb_t *fb = cameraCapture();

  if (!fb) {
    LOGE("cameraCapture() failed during median acquisition\n");
    cameraMarkCaptureFailure();
    return false;
  }

  bool ok = evaluateStateToJson(fb, cfg, doc);

  cameraRelease(fb);
  cameraMarkCaptureSuccess();

  return ok;
}

static void prepareSeriesLight(AppConfig &cfg) {
  bool useSeriesLight = (cfg.light.enabled && cfg.light.capture_only) ||
                        (cfg.light2.enabled && cfg.light2.capture_only);

  if (!useSeriesLight) return;

  lightsOnForCapture(cfg);

  // Stale Frames aus den Buffern leeren: Mit GRAB_WHEN_EMPTY sind bei Inaktivität
  // alle fb_count Buffer mit alten Frames (vor lightOn) gefüllt.
  // Ohne diesen Flush würden die ersten Frames ohne Beleuchtung ausgewertet,
  // was den Majority-Vote für Symbol-ROIs kippen kann (last_state-Seiteneffekt).
  for (int i = 0; i < CAMERA_FB_COUNT; i++) {
    camera_fb_t *dummy = cameraCapture();
    if (dummy) cameraRelease(dummy);
  }
}

static String evaluateMedian3State(AppConfig &cfg) {
  JsonDocument d1, d2, d3;

  prepareSeriesLight(cfg);

  // Bestätigung (#5): Frames mit ~400 ms Abstand, damit Fehlgriffe einzelner
  // Frames (z. B. 5/9-Verwechslung) nicht publiziert werden.
  static const unsigned long CONFIRM_FRAME_GAP_MS = 400;

  bool ok1 = acquireStateFrame(d1);
  delay(CONFIRM_FRAME_GAP_MS);

  bool ok2 = acquireStateFrame(d2);
  delay(CONFIRM_FRAME_GAP_MS);

  bool ok3 = acquireStateFrame(d3);

  // lightOff wird NICHT hier aufgerufen – das Licht bleibt an, damit ein
  // nachfolgender Image-Capture (maybePublishMqttImage) ohne LED-Unterbrechung läuft.
  // Der Aufrufer ist verantwortlich, lightOff() nach dem Image-Capture aufzurufen.

  JsonDocument out;
  out["valid"] = true;

  // 2-von-3-Bestätigung: ein Frame gilt als Übereinstimmung, wenn in ALLEN
  // Sevenseg-ROIs (kanal UND wert) Wert und Rohzeichen identisch sind.
  // Störungs-Frames (Buchstabe im Rohzeichen) werden nie unterdrückt.
  JsonDocument *frames[3] = {&d1, &d2, &d3};
  const bool oks[3] = {ok1, ok2, ok3};
  bool hasSevenseg = false;
  for (const auto &roi : cfg.rois) if (roi.type == "sevenseg") hasSevenseg = true;

  auto frameSig = [&](int i) {
    String sig;
    for (const auto &roi : cfg.rois) {
      if (roi.type != "sevenseg") continue;
      sig += String((double)((*frames[i])[roi.id] | -1.0), 3);
      sig += '|';
      sig += String((*frames[i])[roi.id + "_raw"] | "");
      sig += ';';
    }
    return sig;
  };
  int alarmFrame = -1;
  for (int i = 0; i < 3 && alarmFrame < 0; i++) {
    if (!oks[i]) continue;
    for (const auto &roi : cfg.rois) {
      if (roi.type != "sevenseg") continue;
      const String raw = String((*frames[i])[roi.id + "_raw"] | "");
      for (size_t k = 0; k < raw.length(); k++)
        if (isalpha((unsigned char)raw[k])) alarmFrame = i;
    }
  }
  int pick = -1;  // Index des bestätigten Frames
  if (alarmFrame >= 0) {
    pick = alarmFrame;
  } else if (hasSevenseg) {
    String sg[3];
    for (int i = 0; i < 3; i++) if (oks[i]) sg[i] = frameSig(i);
    if (oks[0] && oks[1] && sg[0] == sg[1]) pick = 0;
    else if (oks[0] && oks[2] && sg[0] == sg[2]) pick = 0;
    else if (oks[1] && oks[2] && sg[1] == sg[2]) pick = 1;
    if (pick < 0) {
      LOGI("confirm: kein 2-von-3-Konsens (%s | %s | %s), halte letzten Wert\n",
           sg[0].c_str(), sg[1].c_str(), sg[2].c_str());
      out["no_consensus"] = true;
      out["valid"] = false;
    }
  }

  for (const auto &roi : cfg.rois) {
    if (roi.type == "sevenseg" && pick >= 0) {
      JsonDocument &d = *frames[pick];
      const double v = d[roi.id] | -1.0;
      out[roi.id + "_raw"] = String(d[roi.id + "_raw"] | "");
      if (v < 0) {
        out["valid"] = false;
        out[roi.id] = -1;
      } else if (roi.decimal_places > 0) {
        out[roi.id] = v;
      } else {
        out[roi.id] = (int)round(v);
      }
      continue;
    }
    if (roi.type == "sevenseg") continue;  // kein Konsens: no_consensus-Payload
    if (roi.type == "symbol") {
      bool v1 = ok1 ? (d1[roi.id] | false) : false;
      bool v2 = ok2 ? (d2[roi.id] | false) : false;
      bool v3 = ok3 ? (d3[roi.id] | false) : false;

      bool v = majority3Bool(v1, v2, v3);
      out[roi.id] = v;

      LOGD("median symbol roi=%s values=%d,%d,%d -> %d\n",
           roi.id.c_str(), v1, v2, v3, v);
    }
  }

  String payload;
  serializeJson(out, payload);
  return payload;
}

// Multiplex-Modus für Displays, die mehrere Werte im Wechsel anzeigen (z. B. Wilo
// Yonos PICO plus: W und m³/h alle ~5 s). Jede Anzeige wird über ihr Gate-Symbol
// erkannt. Es werden so lange Bilder ausgewertet, bis jede Sevenseg-ROI zweimal
// denselben Wert geliefert hat oder das Timeout abläuft.
// Timeout = (Anzahl Anzeigen + 1) × Anzeigedauer: deckt den Fall ab, dass der
// Zyklus kurz vor dem Ende einer Anzeige startet.
static String evaluateMultiplexState(AppConfig &cfg) {
  static const unsigned long FRAME_PERIOD_MS = 300;

  std::vector<String> gateSymbols;
  for (const auto &roi : cfg.rois) {
    if (roi.type != "sevenseg" || roi.gate_symbol.isEmpty()) continue;
    if (std::find(gateSymbols.begin(), gateSymbols.end(), roi.gate_symbol) == gateSymbols.end()) {
      gateSymbols.push_back(roi.gate_symbol);
    }
  }

  const unsigned long pageMs = (unsigned long)cfg.multiplex_interval_sec * 1000UL;
  const unsigned long timeoutMs = (gateSymbols.size() + 1) * pageMs;
  // Display aus: Wenn nach einer Anzeigedauer + Reserve weder ein Gate-Symbol
  // noch ein Wert gesehen wurde, nicht bis zum Timeout weitermachen.
  const unsigned long blankAbortMs = pageMs + 1000UL;

  std::map<String, std::vector<double>> seen;   // gelesene Werte je ROI
  std::map<String, double> agreed;              // bestätigte Werte je ROI
  std::map<String, bool> gateSeen;              // Anzeige im Zyklus gesehen
  std::map<String, bool> lastSymbolState;
  bool anythingSeen = false;
  int frames = 0;
  int ambiguousFrames = 0;

  size_t pending = 0;
  for (const auto &roi : cfg.rois) {
    if (roi.type == "sevenseg") pending++;
  }

  prepareSeriesLight(cfg);

  const unsigned long startMs = millis();

  while (pending > 0) {
    const unsigned long elapsed = millis() - startMs;
    if (elapsed >= timeoutMs) break;
    if (!anythingSeen && elapsed >= blankAbortMs) break;

    const unsigned long frameStart = millis();
    JsonDocument d;
    if (acquireStateFrame(d)) {
      frames++;

      for (const auto &roi : cfg.rois) {
        if (roi.type == "symbol") lastSymbolState[roi.id] = d[roi.id] | false;
      }

      // Welche Anzeige ist zu sehen? Genau ein Gate-Symbol muss AN sein,
      // sonst stammt das Bild aus dem Umschaltmoment und wird für Gate-ROIs verworfen.
      String activeGate;
      int gatesOn = 0;
      for (const auto &g : gateSymbols) {
        if (d[g] | false) {
          gatesOn++;
          activeGate = g;
        }
      }
      if (gatesOn > 1) {
        ambiguousFrames++;
        activeGate = "";
      }
      if (!activeGate.isEmpty()) {
        gateSeen[activeGate] = true;
        anythingSeen = true;
      }

      for (const auto &roi : cfg.rois) {
        if (roi.type != "sevenseg" || agreed.count(roi.id)) continue;
        if (!roi.gate_symbol.isEmpty() && roi.gate_symbol != activeGate) continue;

        const double v = d[roi.id] | -1.0;
        if (v < 0) continue;
        anythingSeen = true;

        auto &vals = seen[roi.id];
        for (double prev : vals) {
          if (fabs(prev - v) < 0.000001) {
            agreed[roi.id] = v;
            pending--;
            LOGD("multiplex roi=%s agreed=%f after %d frames\n", roi.id.c_str(), v, frames);
            break;
          }
        }
        if (!agreed.count(roi.id)) vals.push_back(v);
      }
    }

    // Burst kann > MQTT-Keepalive (15 s) dauern
    mqtt.loop();

    const unsigned long spent = millis() - frameStart;
    if (pending > 0 && spent < FRAME_PERIOD_MS) delay(FRAME_PERIOD_MS - spent);
  }

  LOGI("multiplex done: %lu ms, %d frames (%d ambiguous), %u ROI(s) missing\n",
       millis() - startMs, frames, ambiguousFrames, (unsigned)pending);

  JsonDocument out;
  out["valid"] = (pending == 0);

  for (const auto &roi : cfg.rois) {
    if (roi.type == "symbol") {
      // Gate-Symbole melden, ob ihre Anzeige im Zyklus gesehen wurde,
      // alle anderen Symbole ihren Zustand im letzten Bild.
      const bool isGate = std::find(gateSymbols.begin(), gateSymbols.end(), roi.id) != gateSymbols.end();
      out[roi.id] = isGate ? gateSeen[roi.id] : lastSymbolState[roi.id];
    } else if (roi.type == "sevenseg") {
      const auto it = agreed.find(roi.id);
      if (it == agreed.end()) out[roi.id] = -1;
      else if (roi.decimal_places > 0) out[roi.id] = it->second;
      else out[roi.id] = (int)round(it->second);
    }
  }

  String payload;
  serializeJson(out, payload);
  return payload;
}

static bool payloadIsValidState(const String &payload) {
  JsonDocument doc;

  if (deserializeJson(doc, payload)) return false;

  return doc["valid"] | false;
}

// Diehl-Modus: kompletter Payload wird gehalten, solange die Auswertung ungültig ist.
static void acceptDiehlPayload(const String &newPayload) {
  if (payloadIsValidState(newPayload)) {
    lastPayload = newPayload;
    lastGoodPayload = newPayload;
    LOGD("New valid payload accepted\n");
    return;
  }

  LOGE("New payload invalid, keeping last valid payload\n");
  lastPayload = (lastGoodPayload.length() > 2) ? lastGoodPayload : newPayload;
}

// Standard-Modus: Gültigkeit wird pro Sevenseg-ROI bewertet.
// - Gültige Werte werden immer übernommen.
// - Ungültige Werte (-1) werden je nach mqtt.hold_last_valid durch den letzten
//   gültigen Wert dieser ROI ersetzt oder als null gesendet (HA: unknown).
// - Sind alle Sevenseg-ROIs ungültig, gilt das Display als aus:
//   display_active=false und alle Zahlen null, unabhängig von hold_last_valid.
static void acceptEvaluationPayload(const String &newPayload) {
  if (cfg.diehl.enabled) {
    acceptDiehlPayload(newPayload);
    return;
  }

  JsonDocument doc;
  if (deserializeJson(doc, newPayload)) {
    LOGE("New payload unparsable, keeping previous payload\n");
    return;
  }

  if (doc["no_consensus"] | false) {
    // Kein bestätigter Wert: letzten Payload unverändert halten (kein Alarm-Echo).
    JsonDocument prev;
    if (!deserializeJson(prev, lastPayload) && prev.is<JsonObject>() && prev.size() > 0) {
      prev["alarm_frame"] = false;
      lastPayload = "";
      serializeJson(prev, lastPayload);
    }
    LOGI("Kein bestaetigter Wert, letzter Payload bleibt\n");
    return;
  }

  // Störungserkennung (best-effort, Format real unbestätigt): kanal-Feld dekodiert
  // als 'A' (A-01/A-03/A-05) => Störungs-Frame. Nur 'A'/'a' löst aus, andere Buchstaben
  // (Fehllesungen wie E/H aus '0E ??', 'H8 88') nicht.
  // alarm_raw = kanal-Rohzeichen + Minus-Balken ('-' oder ' ') + wert-Rohzeichen.
  // Der Minus-Balken gehört bei Störungen zum Code und wird NICHT als negativer Wert gelesen.
  const String kanalRaw = String(doc["kanal_raw"] | "");
  const String wertRaw = String(doc["wert_raw"] | "");
  const bool minusBar = doc["minus"] | false;
  bool alarm = false;
  for (size_t i = 0; i < kanalRaw.length(); i++) {
    const unsigned char c = (unsigned char)kanalRaw[i];
    if (c == 'A' || c == 'a') alarm = true;
  }
  // Die Störung erscheint nur im Wechsel mit Kanal/Wert. alarm_active/alarm_raw
  // bleiben deshalb ALARM_HOLD_MS nach dem letzten Störungs-Frame stehen (Latch);
  // alarm_frame ist true nur im Störungs-Frame selbst.
  static const unsigned long ALARM_HOLD_MS = 180000UL;
  static unsigned long lastAlarmMs = 0;
  static String lastAlarmRaw = "";
  if (alarm) {
    lastAlarmMs = millis();
    lastAlarmRaw = kanalRaw + (minusBar ? "-" : " ") + wertRaw;
  }
  const bool alarmLatched = (lastAlarmMs != 0) && (millis() - lastAlarmMs < ALARM_HOLD_MS);
  doc["alarm_frame"] = alarm;
  doc["alarm_active"] = alarmLatched;
  doc["alarm_raw"] = alarmLatched ? lastAlarmRaw : String("");
  if (alarm) {
    doc["valid"] = false;
    for (const auto &roi : cfg.rois) {
      if (roi.type == "sevenseg") doc[roi.id] = -1;
    }
  }

  bool hasNumericRoi = false;
  bool anyNumericValue = false;

  for (const auto &roi : cfg.rois) {
    if (roi.type != "sevenseg") continue;
    hasNumericRoi = true;
    if ((doc[roi.id] | -1.0) >= 0) anyNumericValue = true;
  }

  if (hasNumericRoi) doc["display_active"] = anyNumericValue;

  for (const auto &roi : cfg.rois) {
    if (roi.type != "sevenseg") continue;

    const double value = doc[roi.id] | -1.0;
    const auto held = lastGoodRoiValues.find(roi.id);

    if (value >= 0) {
      lastGoodRoiValues[roi.id] = value;
    } else if (anyNumericValue && cfg.mqtt.hold_last_valid && held != lastGoodRoiValues.end()) {
      if (roi.decimal_places > 0) doc[roi.id] = held->second;
      else doc[roi.id] = (int)round(held->second);
      LOGD("roi=%s invalid, holding last valid value\n", roi.id.c_str());
    } else {
      doc[roi.id] = nullptr;
    }
  }

  if (alarm) {
    // Keine Temperatur verbuchen, nichts halten; Display ist an (zeigt Störung).
    for (const auto &roi : cfg.rois) {
      if (roi.type == "sevenseg") doc[roi.id] = nullptr;
    }
    doc["display_active"] = true;
    LOGI("Stoerung erkannt: alarm_raw='%s'\n", ((String)(doc["alarm_raw"] | "")).c_str());
  } else {
    applyNegateSymbols(doc, cfg);
  }

  readlogAdd(kanalRaw, wertRaw, minusBar, !alarm && (doc["valid"] | false), alarm);

  if (hasNumericRoi && !anyNumericValue && !alarm) {
    LOGI("Display blank, publishing display_active=false\n");
  } else if (!(doc["valid"] | false)) {
    LOGE("New payload partially invalid (hold_last_valid=%d)\n", cfg.mqtt.hold_last_valid);
  } else {
    LOGD("New valid payload accepted\n");
  }

  lastPayload = "";
  serializeJson(doc, lastPayload);
}

static void maybeRestartCamera() {
  if (cameraCaptureFailureCount() >= CAMERA_RESTART_AFTER_FAILS) {
    LOGI("Camera watchdog triggered after %lu capture failures\n",
         cameraCaptureFailureCount());

    if (cameraRestart(cfg)) {
      LOGI("Camera restart successful\n");
    } else {
      LOGE("Camera restart failed\n");
    }
  }
}

static uint16_t mqttBufferSizeForConfig(const AppConfig &cfg) {
  return cfg.mqtt.image_enabled ? MQTT_BUFFER_SIZE_WITH_IMAGE : MQTT_BUFFER_SIZE_DEFAULT;
}

static void maybePublishMqttImage(PubSubClient &mqtt, const AppConfig &cfg) {
  if (!cfg.mqtt.enabled || !cfg.mqtt.image_enabled) return;

  LOGI("MQTT image snapshot: capturing...\n");
  camera_fb_t *fb = captureWithLight(cfg);
  if (!fb) {
    LOGE("Image capture failed for MQTT snapshot\n");
    return;
  }

  uint8_t *jpg_buf = nullptr;
  size_t jpg_len = 0;
  // Half resolution + lower quality to keep MQTT payload small
  bool ok = cameraToJpegScaled(fb, 40, &jpg_buf, &jpg_len);
  cameraRelease(fb);

  if (!ok || !jpg_buf || jpg_len == 0) {
    if (jpg_buf) free(jpg_buf);
    LOGE("Image JPEG conversion failed for MQTT snapshot\n");
    return;
  }

  mqttPublishImage(mqtt, cfg, jpg_buf, jpg_len);
  free(jpg_buf);
}

static bool isPreCaptureEnabled(const AppConfig &cfg) {
  return cfg.pre_capture.enabled;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  LOGI("Booting Display Reader\n");
  esp_ota_mark_app_valid_cancel_rollback();

  const esp_partition_t *running = esp_ota_get_running_partition();
  if (running) {
    LOGI("Running partition: label=%s subtype=%d address=0x%08x size=%u\n",
         running->label,
         running->subtype,
         (unsigned)running->address,
         (unsigned)running->size);
  }

  const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
  if (next) {
    LOGI("Next OTA partition: label=%s subtype=%d address=0x%08x size=%u\n",
         next->label,
         next->subtype,
         (unsigned)next->address,
         (unsigned)next->size);
  }

  // Mount LittleFS before loadDefaultConfig so devicePersistentUid() is available.
  if (!storageBegin()) {
    LOGE("LittleFS mount failed\n");
  } else {
    LOGI("LittleFS mounted\n");
  }

  loadDefaultConfig(cfg);

  if (LittleFS.exists("/config.json")) {
    if (loadConfigFromFile(cfg)) {
      LOGI("Config loaded from /config.json\n");
    } else {
      LOGI("Config file exists but failed to parse, using defaults\n");
    }
  } else {
    LOGI("No saved config found, using defaults\n");
  }

  LOGI("Debug level: %d\n", cfg.debug_level);

  // NeoPixel/RMT VOR WiFi initialisieren.
  // WiFi belegt ~80 KB internen DRAM; danach findet rmtInit keinen
  // ausreichend großen zusammenhängenden Block mehr → Crash.
  // Muss auch vor cameraStart stehen (DMA-Fragmentation).
  LOGI("Free DRAM before light2 init: %u\n",
       heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
  light2ApplyConfig(cfg);
  LOGI("Free DRAM after light2 init: %u\n",
       heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));

  wifiState = wifiBegin(cfg);

  mqttApplyConfig(mqtt, cfg);
  mqttSetGlobalClient(&mqtt);
  uint16_t mqttBufferSize = mqttBufferSizeForConfig(cfg);
  mqtt.setBufferSize(mqttBufferSize);

  LOGI("MQTT buffer size set to %u\n", mqttBufferSize);

  LOGI("MQTT config applied: host=%s port=%u enabled=%d\n",
       cfg.mqtt.host.c_str(),
       cfg.mqtt.port,
       cfg.mqtt.enabled);

  if (cfg.light.gpio >= 0) {
    pinMode(cfg.light.gpio, INPUT);
    delay(50);
  }

  if (cfg.diehl.enabled && cfg.diehl.trigger_gpio >= 0) {
    pinMode(cfg.diehl.trigger_gpio, OUTPUT);

    bool idle = cfg.diehl.trigger_invert ? HIGH : LOW;
    digitalWrite(cfg.diehl.trigger_gpio, idle);
  }

  if (!cameraStart(cfg)) {
    LOGE("Camera start failed\n");
  }

  lightApplyConfig(cfg);

  if (wifiState == WIFI_MODE_STA_OK) {
    otaBegin();
  } else {
    LOGI("OTA disabled in AP mode\n");
  }

  setupWebServer(server, mqtt, cfg, lastPayload);

  LOGI("HTTP server started\n");
}

void loop() {
  server.handleClient();
  mqtt.loop();

  if (wifiState == WIFI_MODE_STA_OK) {
    otaHandle();
  }

  unsigned long now = millis();
  unsigned long intervalMs = (unsigned long)cfg.capture_interval_sec * 1000UL;
  unsigned long preCaptureDelayMs =
      (cfg.pre_capture.delay_ms > 0) ? (unsigned long)cfg.pre_capture.delay_ms : 0UL;

  if (!preCaptureActive) {
    if (!g_liveStreamTriggerActive && now - lastEvalMs >= intervalMs) {
      if (!cfg.mqtt.enabled) {
        LOGI("Periodic capture skipped: MQTT disabled\n");
      } else if (isPreCaptureEnabled(cfg)) {
        lastEvalMs = now;
        preCaptureTrigger(cfg);
        preCaptureStartedMs = now;
        preCaptureActive = true;

        LOGD("PreCapture ON, waiting %lu ms before acquisition\n", preCaptureDelayMs);
      } else {
        lastEvalMs = now;
        LOGD("Periodic evaluation triggered\n");

        String newPayload = runActiveEvaluation(cfg);

        acceptEvaluationPayload(newPayload);

        mqttPublishState(mqtt, cfg, lastPayload);
        maybePublishMqttImage(mqtt, cfg);
        lightOff(cfg);  // capture_only-Kanäle aus; Dauerlicht bleibt an

        LOGD("MQTT state payload: %s\n", lastPayload.c_str());

        maybeRestartCamera();
      }
    }
  } else {
    if (!g_liveStreamTriggerActive && now - preCaptureStartedMs >= preCaptureDelayMs) {
      preCaptureActive = false;
      mqttPublishPreCapture(cfg, false);

      if (!cfg.mqtt.enabled) {
        LOGI("PreCapture evaluation skipped: MQTT disabled\n");
      } else {
        LOGD("PreCapture delay elapsed, starting evaluation\n");

        String newPayload = runActiveEvaluation(cfg);

        acceptEvaluationPayload(newPayload);

        mqttPublishState(mqtt, cfg, lastPayload);
        maybePublishMqttImage(mqtt, cfg);
        lightOff(cfg);  // capture_only-Kanäle aus; Dauerlicht bleibt an

        LOGD("MQTT state payload: %s\n", lastPayload.c_str());

        maybeRestartCamera();
      }
    }
  }

  if (now - lastHealthMs >= HEALTH_INTERVAL_MS) {
    lastHealthMs = now;

    String health = buildHealthPayload();

    mqttPublishHealth(mqtt, cfg, health);

    LOGD("MQTT health payload: %s\n", health.c_str());
  }
}