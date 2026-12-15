// platform/esp32/src/main.cpp
// Lop ket noi phan cung (NGOAI pham vi MISRA). Logic bao ve/dieu khien nam o lib/irr_core.
// Lop nay lam: doc cam bien, loc, tinh VPD, nguong thich nghi, hoc do loi bom,
// dieu khien PWM bom, MQTT, OTA, log. Phan "may trang thai + an toan" do loi C dam nhiem.

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <Wire.h>
#include <algorithm>
#include <time.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_INA219.h>
#include <Adafruit_SHT4x.h>
#include <BH1750.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include "irr_ctrl.h"
#include "secrets.h"

// secrets.h cu (chua co MQTT_USER/MQTT_PASS) van bien dich duoc, nhung broker khong co xac thuc
#ifndef MQTT_USER
  #warning "secrets.h chua co MQTT_USER/MQTT_PASS: MQTT se ket noi KHONG xac thuc"
  #define MQTT_USER ""
  #define MQTT_PASS ""
#endif

// ================= Phan cung =================
constexpr int  PIN_PUMP  = 26;           // -> cong MOSFET qua 220R
constexpr int  PIN_LEVEL = 27;           // phao muc nuoc (noi xuong GND)
constexpr bool USE_LEVEL = false;        // true khi da lap phao
constexpr bool LEVEL_LOW_IS_HIGH = true; // phao ho (HIGH) = het nuoc; dao neu phao nguoc
constexpr int  PIN_SDA = 21;
constexpr int  PIN_SCL = 22;

// ================= Tham so an toan =================
constexpr bool     ALLOW_NO_CURRENT_SENSOR = false; // false: thieu INA219 thi KHONG cho bom (FAULT current_sensor)
constexpr int32_t  CAL_MIN_SPAN      = 2000;        // dry - wet toi thieu (don vi ADC) de hieu chuan hop le
constexpr uint16_t CAL_PUMP_MIN_MA   = 50;          // dong do duoc thap hon muc nay -> bom dang chay kho
constexpr float    CAL_PUMP_MIN_RATIO = 0.6f;       // < 60% dong dinh muc cu -> nghi chay kho (tru khi force)
constexpr uint32_t WDT_TIMEOUT_S     = 8;           // watchdog loop()
constexpr uint32_t PUMP_GUARD_MARGIN_MS = 1500;     // timer cung cat bom neu loop() bi treo
constexpr const char* OTA_PASS_SAMPLE = "doi-mat-khau-ota";

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH()  ledcAttach(PIN_PUMP, 1000, 8)
  #define PWM_WRITE(d)  ledcWrite(PIN_PUMP, d)
#else
  #define PWM_ATTACH()  do { ledcSetup(0, 1000, 8); ledcAttachPin(PIN_PUMP, 0); } while (0)
  #define PWM_WRITE(d)  ledcWrite(0, d)
#endif

Adafruit_ADS1115 ads;
Adafruit_INA219  ina;
Adafruit_SHT4x   sht;
BH1750           luxSensor;
bool okADS = false, okINA = false, okSHT = false, okLUX = false, otaEnabled = false;

// ================= Cau hinh luu NVS =================
struct PCfg {
  uint32_t magic = 0xC0FFEE03;
  float    lowPct = 35.0f, highPct = 60.0f, kVpd = 3.0f;
  uint16_t iNomMa = 300;                 // dong bom dinh muc (cal_pump)
  uint8_t  startH = 5, endH = 9;         // khung gio tuoi uu tien
  uint8_t  maxPulses = 6;
  uint16_t soakS = 90, cooldownS = 600, maxDailySec = 240;
} pc;
struct Cal { int16_t dry = 22000, wet = 10000; } cal[2];
Preferences prefs;

// Trang thai can giu qua lan khoi dong lai (mat dien, watchdog, OTA)
struct PState {
  uint32_t magic    = 0x5EED0001;
  uint32_t pumpedMs = 0;     // tong thoi gian bom trong ngay
  int32_t  dayKey   = -1;    // ngay cua pumpedMs (-1: chua co gio NTP)
  uint8_t  fault    = IRR_FAULT_NONE;  // loi da khoa (dry_run/stall/current_sensor)
} ps;

float gain = 0.5f;           // %am tang tren moi giay bom (tu hoc, luu NVS)

// Hieu chuan hop le: dau do dien dung doc GIA TRI NHO HON khi uot
bool calValid(int c) {
  return ((int32_t)cal[c].dry - (int32_t)cal[c].wet) >= CAL_MIN_SPAN;
}

void loadCfg() {
  prefs.begin("irr", true);
  PCfg c;
  if (prefs.getBytes("cfg", &c, sizeof(c)) == sizeof(c) && c.magic == pc.magic) pc = c;
  Cal cc[2];
  if (prefs.getBytes("cal", cc, sizeof(cc)) == sizeof(cc)) { cal[0] = cc[0]; cal[1] = cc[1]; }
  PState s;
  if (prefs.getBytes("st", &s, sizeof(s)) == sizeof(s) && s.magic == ps.magic) ps = s;
  float g = prefs.getFloat("gain", gain);
  if (isfinite(g) && g >= 0.05f && g <= 20.f) gain = g;
  prefs.end();
}
void saveCfg() {
  prefs.begin("irr", false);
  prefs.putBytes("cfg", &pc, sizeof(pc));
  prefs.putBytes("cal", cal, sizeof(cal));
  prefs.end();
}
void saveState() {
  prefs.begin("irr", false);
  prefs.putBytes("st", &ps, sizeof(ps));
  prefs.end();
}
void saveGain() {
  prefs.begin("irr", false);
  prefs.putFloat("gain", gain);
  prefs.end();
}

// ================= Loi dieu khien (C, MISRA) =================
irr_ctx_t g_ctx;
irr_out_t g_out = {IRR_ST_IDLE, IRR_FAULT_NONE, false};
const char* ST_NAME[]    = {"IDLE", "PULSE", "SOAK", "COOLDOWN", "FAULT"};
const char* FAULT_NAME[] = {"none", "soil_sensor", "dry_run", "stall", "config", "internal", "current_sensor"};

float   effLowNow = 35.0f;
bool    manualReq = false;
float   pumpSecApprox = 0;    // chi de hien thi

// ================= Du lieu do =================
struct Soil { float pct[2] = {0, 0}; bool good[2] = {false, false};
              float avg = NAN; bool ok = false; bool disagree = false; } soil;
struct Env  { float t = NAN, rh = NAN, lux = NAN, vpd = 1.0f; bool ok = false; } env;
int16_t rawLast[2] = {0, 0};
bool    rawOk[2]   = {false, false};

int16_t readAdsMedian(uint8_t ch) {
  int16_t v[5];
  for (int i = 0; i < 5; i++) v[i] = ads.readADC_SingleEnded(ch);
  std::sort(v, v + 5);
  return v[2];
}

void readSoil() {
  static bool init[2] = {false, false};
  float sum = 0; int n = 0;
  for (int c = 0; c < 2; c++) {
    int16_t r = okADS ? readAdsMedian(c) : 0;
    rawLast[c] = r;
    rawOk[c] = okADS && r > 1000 && r < 30000;    // dut day hoac cham nguon
    bool good = rawOk[c] && calValid(c);          // hieu chuan sai -> coi nhu hong (tranh chia 0 / NaN)
    soil.good[c] = good;
    if (!good) continue;
    float p = (float)(r - cal[c].dry) / (float)(cal[c].wet - cal[c].dry) * 100.f;
    if (!isfinite(p)) { soil.good[c] = false; continue; }
    p = constrain(p, 0.f, 100.f);
    soil.pct[c] = init[c] ? 0.3f * p + 0.7f * soil.pct[c] : p;   // EMA
    init[c] = true;
    sum += soil.pct[c]; n++;
  }
  soil.disagree = (n == 2 && fabsf(soil.pct[0] - soil.pct[1]) > 25.f);
  // Hai dau do lech nhieu (thuong la mot dau bi rut khoi dat -> doc "kho"):
  // dung gia tri AM HON de khong tuoi thua; telemetry van bao "disagree".
  if (soil.disagree) soil.avg = max(soil.pct[0], soil.pct[1]);
  else               soil.avg = n ? sum / n : NAN;
  soil.ok = n > 0 && isfinite(soil.avg);
}

void readEnv() {
  env.ok = false;
  if (okSHT) {
    sensors_event_t h, t;
    sht.getEvent(&h, &t);
    env.t = t.temperature; env.rh = h.relative_humidity;
    float es = 0.6108f * expf(17.27f * env.t / (env.t + 237.3f));   // kPa
    env.vpd = es * (1.f - env.rh / 100.f);
    env.ok = true;
  }
  if (okLUX) env.lux = luxSensor.readLightLevel();
}

bool levelLow() {
  return USE_LEVEL && ((digitalRead(PIN_LEVEL) == HIGH) == LEVEL_LOW_IS_HIGH);
}

// ================= Bom (PWM khoi dong mem + timer cat cung) =================
irr_cfg_t g_cfg;
bool pumpCmd = false, pumpWasOn = false;
uint32_t tPumpOn = 0;
volatile bool pumpGuardTripped = false;   // timer da cat bom vi loop() bi treo
volatile uint32_t guardTrips = 0;
esp_timer_handle_t pumpGuard = nullptr;

// Chay trong task esp_timer, doc lap voi loop(): neu loop() bi chan (MQTT, I2C...) bom van tat dung han
void onPumpGuard(void*) {
  pumpGuardTripped = true;
  guardTrips = guardTrips + 1;
  PWM_WRITE(0);
}

void pumpService(uint32_t now) {      // goi moi vong loop() de khoi dong bom muot
  if (pumpCmd && !pumpGuardTripped) {
    if (!pumpWasOn) {
      tPumpOn = now; pumpWasOn = true;
      if (pumpGuard) {
        esp_timer_stop(pumpGuard);
        esp_timer_start_once(pumpGuard, (uint64_t)(g_cfg.pulse_ms + PUMP_GUARD_MARGIN_MS) * 1000ULL);
      }
    }
    uint32_t dt = now - tPumpOn;
    uint8_t duty = (dt < 1000U) ? (uint8_t)(100U + (155U * dt) / 1000U) : 255U;
    PWM_WRITE(duty);
  } else {
    PWM_WRITE(0);
    if (!pumpCmd) {
      if (pumpWasOn && pumpGuard) esp_timer_stop(pumpGuard);
      pumpWasOn = false;
      pumpGuardTripped = false;
    }
  }
}

// ================= Tham so thich nghi (tinh o lop nay, dua vao loi qua g_cfg) =================
float effLow() {
  const float v = env.ok ? env.vpd : 1.0f;
  return constrain(pc.lowPct + pc.kVpd * (v - 1.0f), pc.lowPct - 8.f, pc.lowPct + 8.f);
}

bool inWindowNow() {
  struct tm t;
  if (!getLocalTime(&t, 0)) return true;           // chua co NTP thi khong chan
  const int h = t.tm_hour;
  if (pc.startH == pc.endH) return true;           // khong gioi han khung gio
  if (pc.startH < pc.endH) return (h >= pc.startH && h < pc.endH);
  return (h >= pc.startH || h < pc.endH);          // khung gio qua dem, vd 20h -> 6h
}

void applyCoreCfg(float lowPct, float pulseSec) {
  long hi = constrain(lroundf(pc.highPct * 10.f), 100L, 1000L);
  long lo = constrain(lroundf(lowPct * 10.f), 0L, hi - 50L);
  g_cfg.low_x10         = (uint16_t)lo;
  g_cfg.high_x10        = (uint16_t)hi;
  g_cfg.pulse_ms        = (uint32_t)(pulseSec * 1000.f);
  g_cfg.soak_ms         = (uint32_t)pc.soakS * 1000U;
  g_cfg.cooldown_ms     = (uint32_t)pc.cooldownS * 1000U;
  g_cfg.daily_budget_ms = (uint32_t)pc.maxDailySec * 1000U;
  g_cfg.i_nom_ma        = pc.iNomMa;
  g_cfg.max_pulses      = pc.maxPulses;
  g_cfg.require_current = !ALLOW_NO_CURRENT_SENSOR;
}

void rolloverDay() {
  struct tm t;
  if (!getLocalTime(&t, 0)) return;
  const int32_t key = (int32_t)t.tm_year * 400 + t.tm_yday;
  if (key != ps.dayKey) {                          // chi reset khi THAT SU sang ngay moi
    ps.dayKey = key;
    irr_new_day(&g_ctx);
    ps.pumpedMs = 0;
    pumpSecApprox = 0;
    saveState();
  }
}

// Ghi lai ngan sach da dung va loi da khoa de khong mat khi khoi dong lai
void persistCoreState() {
  const uint8_t f = irr_fault_is_latched(g_ctx.fault) ? (uint8_t)g_ctx.fault : (uint8_t)IRR_FAULT_NONE;
  if (ps.pumpedMs != g_ctx.pumped_today_ms || ps.fault != f) {
    ps.pumpedMs = g_ctx.pumped_today_ms;
    ps.fault = f;
    saveState();
  }
}

void controlTick() {
  const uint32_t now = millis();
  rolloverDay();

  // 1) Cap nhat tham so thich nghi (khong doi tham so giua luc dang bom)
  if (g_ctx.state != IRR_ST_PULSE) {
    effLowNow = effLow();
    float low = inWindowNow() ? effLowNow : max(0.f, effLowNow - 10.f);  // ngoai khung gio: chi tuoi khi rat kho
    float need = soil.ok ? max(pc.highPct - soil.avg, 1.0f) : 1.0f;
    float pulseSec = constrain(need / gain, 2.0f, 8.0f);
    applyCoreCfg(low, pulseSec);
  }

  // 2) Dau vao cho loi
  irr_in_t in = {};
  in.now_ms    = now;
  in.soil_ok   = soil.ok;
  in.soil_x10  = soil.ok ? (uint16_t)constrain(lroundf(soil.avg * 10.f), 0L, 1000L) : 0U;
  in.level_low = levelLow();
  in.manual_req = manualReq;
  if (g_ctx.state == IRR_ST_PULSE && okINA) {
    const float ma = ina.getCurrent_mA();
    if (isfinite(ma)) {
      in.pump_ma = (uint16_t)constrain(lroundf(ma), 0L, 65000L);
      in.pump_ma_valid = true;
    }
  }

  // 3) Chay loi
  static irr_state_t prev = IRR_ST_IDLE;
  static float pctAtStart = 0, pulseSecDone = 0;
  irr_step(&g_ctx, &in, &g_out);
  manualReq = false;                               // lenh thu cong chi co hieu luc mot lan

  // 4) Hoc do loi bom sau moi xung (chi khi xung chay tron ven va khong loi)
  if (g_out.state != prev) {
    if (prev == IRR_ST_PULSE && g_out.state == IRR_ST_SOAK) {
      pulseSecDone = (float)g_cfg.pulse_ms / 1000.f;
      pumpSecApprox += pulseSecDone;
    }
    if (prev == IRR_ST_SOAK) {
      if (soil.ok && pulseSecDone >= 1.f && g_out.state != IRR_ST_FAULT) {
        float g = (soil.avg - pctAtStart) / pulseSecDone;
        if (g > 0.05f && isfinite(g)) {
          gain = constrain(0.7f * gain + 0.3f * g, 0.05f, 20.f);
          saveGain();
        }
      }
      pulseSecDone = 0;
    }
    if (g_out.state == IRR_ST_PULSE) pctAtStart = soil.ok ? soil.avg : 0.f;
    if (prev == IRR_ST_PULSE || g_out.state == IRR_ST_FAULT) persistCoreState();
    prev = g_out.state;
  }

  pumpCmd = g_out.pump_on;
}

// ================= Mang =================
WiFiClient wifi; PubSubClient mqtt(wifi);
String tTele = String("irr/") + DEVICE_ID + "/telemetry";
String tStat = String("irr/") + DEVICE_ID + "/status";
String tCmd  = String("irr/") + DEVICE_ID + "/cmd";
String tAck  = String("irr/") + DEVICE_ID + "/ack";
String tLog  = String("irr/") + DEVICE_ID + "/log";
uint32_t tMqtt = 0;

void ack(const String& msg) {
  Serial.println(String("# ") + msg);
  if (mqtt.connected()) mqtt.publish(tAck.c_str(), msg.c_str());
}

// Do dong dinh muc. BOM PHAI DANG NGAM TRONG NUOC.
// Tu choi ket qua neu dong qua thap (bom chay kho) de khong lam hong bao ve chay kho.
void calPump(bool force) {
  if (g_ctx.state != IRR_ST_IDLE) { ack("cal_pump: tu choi, he thong khong o IDLE"); return; }
  if (!okINA)                      { ack("cal_pump: tu choi, khong co INA219"); return; }
  if (levelLow())                  { ack("cal_pump: tu choi, phao bao het nuoc"); return; }
  PWM_WRITE(255);
  for (int i = 0; i < 15; i++) { delay(100); esp_task_wdt_reset(); }
  float s = 0; int n = 0;
  for (int i = 0; i < 10; i++) {
    const float ma = ina.getCurrent_mA();
    if (isfinite(ma)) { s += ma; n++; }
    delay(100); esp_task_wdt_reset();
  }
  PWM_WRITE(0);
  if (n == 0) { ack("cal_pump: tu choi, khong doc duoc dong"); return; }
  const long ma = lroundf(s / n);
  if (ma < (long)CAL_PUMP_MIN_MA) {
    ack(String("cal_pump: tu choi, dong ") + ma + " mA qua thap (bom chay kho?)");
    return;
  }
  if (!force && ma < lroundf(CAL_PUMP_MIN_RATIO * pc.iNomMa)) {
    ack(String("cal_pump: tu choi, dong ") + ma + " mA < 60% dinh muc cu " + pc.iNomMa +
        " mA. Kiem tra bom ngap nuoc roi gui {\"cmd\":\"cal_pump\",\"force\":true}");
    return;
  }
  pc.iNomMa = (uint16_t)constrain(ma, 10L, 5000L);
  saveCfg();
  ack(String("cal_pump: ok, i_nom=") + pc.iNomMa + " mA");
}

// Gui n dong cuoi cua log CSV len topic irr/<id>/log (moi dong mot ban tin)
void sendLogTail(int n) {
  n = constrain(n, 1, 50);
  File f = LittleFS.open("/log.csv", "r");
  if (!f) { ack("log: chua co du lieu"); return; }
  // Chi doc phan cuoi file (moi dong ~70 byte) de khong chan loop() lau
  const size_t sz = f.size(), want = (size_t)n * 120U;
  if (sz > want) { f.seek(sz - want); f.readStringUntil('\n'); }   // bo dong bi cat do
  String ring[50]; int count = 0;
  while (f.available()) {
    ring[count % n] = f.readStringUntil('\n');
    count++;
    esp_task_wdt_reset();
  }
  f.close();
  const int start = (count > n) ? count - n : 0;
  for (int i = start; i < count; i++) mqtt.publish(tLog.c_str(), ring[i % n].c_str());
}

void onMqtt(char*, byte* p, unsigned int n) {
  JsonDocument d;
  if (deserializeJson(d, p, n)) return;
  const char* c = d["cmd"] | "";
  if (!strcmp(c, "water")) {
    if (g_ctx.state == IRR_ST_IDLE) manualReq = true;
  } else if (!strcmp(c, "clear")) {
    irr_clear_fault(&g_ctx, millis());
    persistCoreState();
    ack(String("clear: state=") + ST_NAME[g_ctx.state]);
  } else if (!strcmp(c, "cal_pump")) {       // {"cmd":"cal_pump"} hoac {"cmd":"cal_pump","force":true}
    calPump(d["force"] | false);
  } else if (!strcmp(c, "cal")) {            // {"cmd":"cal","ch":0,"point":"dry"}
    int ch = d["ch"] | -1; const char* pt = d["point"] | "";
    if (ch < 0 || ch > 1)  { ack("cal: ch phai la 0 hoac 1"); return; }
    if (!rawOk[ch])        { ack(String("cal: tu choi, dau do ") + ch + " dang doc loi"); return; }
    if (!strcmp(pt, "dry"))      cal[ch].dry = rawLast[ch];
    else if (!strcmp(pt, "wet")) cal[ch].wet = rawLast[ch];
    else                   { ack("cal: point phai la dry hoac wet"); return; }
    saveCfg();
    ack(String("cal: ch") + ch + " dry=" + cal[ch].dry + " wet=" + cal[ch].wet +
        (calValid(ch) ? " hop le" : " CHUA hop le (can dry - wet >= 2000), dau do tam bo qua"));
  } else if (!strcmp(c, "set")) {            // {"cmd":"set","low":35,"high":60,"kvpd":3}
    if (d["low"].is<float>())  pc.lowPct  = d["low"];
    if (d["high"].is<float>()) pc.highPct = d["high"];
    if (d["kvpd"].is<float>()) pc.kVpd    = d["kvpd"];
    pc.lowPct  = constrain(pc.lowPct, 5.f, 90.f);
    pc.highPct = constrain(pc.highPct, pc.lowPct + 5.f, 100.f);
    pc.kVpd    = constrain(pc.kVpd, 0.f, 10.f);
    saveCfg();
    ack(String("set: low=") + pc.lowPct + " high=" + pc.highPct + " kvpd=" + pc.kVpd);
  } else if (!strcmp(c, "log")) {            // {"cmd":"log","n":20}
    sendLogTail(d["n"] | 20);
  }
}

void mqttLoop() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!mqtt.connected()) {
    if (millis() - tMqtt < 5000) return;
    tMqtt = millis();
    const bool auth = strlen(MQTT_USER) > 0;
    if (mqtt.connect(DEVICE_ID, auth ? MQTT_USER : nullptr, auth ? MQTT_PASS : nullptr,
                     tStat.c_str(), 1, true, "offline")) {
      mqtt.publish(tStat.c_str(), "online", true);
      mqtt.subscribe(tCmd.c_str());
    }
    return;
  }
  mqtt.loop();
}

void publishTelemetry() {
  if (!mqtt.connected()) return;
  JsonDocument d;
  d["state"] = ST_NAME[g_out.state];
  if (soil.ok) d["soil"] = soil.avg;
  if (soil.good[0]) d["soil1"] = soil.pct[0];
  if (soil.good[1]) d["soil2"] = soil.pct[1];
  d["disagree"] = soil.disagree;
  if (env.ok) { d["t"] = env.t; d["rh"] = env.rh; d["vpd"] = env.vpd; }
  if (okLUX && !isnan(env.lux)) d["lux"] = env.lux;
  d["lowEff"] = effLowNow; d["gain"] = gain;
  d["pumpSec"] = pumpSecApprox; d["pulses"] = g_ctx.pulses;
  if (okINA) d["i_mA"] = ina.getCurrent_mA();
  if (g_out.state == IRR_ST_FAULT) d["fault"] = FAULT_NAME[g_out.fault];
  d["ina"] = okINA;
  d["guardTrips"] = (uint32_t)guardTrips;
  JsonArray co = d["calOk"].to<JsonArray>(); co.add(calValid(0)); co.add(calValid(1));
  char buf[700]; serializeJson(d, buf, sizeof(buf));
  mqtt.publish(tTele.c_str(), buf);
}

// ================= Log vao LittleFS =================
void logRow() {
  File f = LittleFS.open("/log.csv", "a");
  if (!f) return;
  f.printf("%lu,%ld,%.1f,%.1f,%.1f,%.1f,%.2f,%s,%.0f\n",
           millis() / 1000, (long)time(nullptr), soil.avg, env.t, env.rh,
           env.lux, gain, ST_NAME[g_out.state], pumpSecApprox);
  size_t sz = f.size(); f.close();
  if (sz > 300000) {
    LittleFS.remove("/log.old.csv");
    LittleFS.rename("/log.csv", "/log.old.csv");
  }
}

// ================= setup / loop =================
void setup() {
  PWM_ATTACH(); PWM_WRITE(0);                   // tat bom ngay tu dau
  const esp_timer_create_args_t guardArgs = { .callback = &onPumpGuard, .arg = nullptr,
                                              .dispatch_method = ESP_TIMER_TASK, .name = "pump_guard",
                                              .skip_unhandled_events = false };
  esp_timer_create(&guardArgs, &pumpGuard);
  if (USE_LEVEL) pinMode(PIN_LEVEL, INPUT_PULLUP);
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  loadCfg();
  LittleFS.begin(true);

  okADS = ads.begin(0x48);
  if (okADS) { ads.setGain(GAIN_ONE); ads.setDataRate(RATE_ADS1115_128SPS); }
  okINA = ina.begin();
  if (!okINA) { delay(50); okINA = ina.begin(); }   // thu lai mot lan
  okSHT = sht.begin(); if (okSHT) sht.setPrecision(SHT4X_HIGH_PRECISION);
  okLUX = luxSensor.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);
  Serial.printf("# ADS=%d INA=%d SHT=%d BH1750=%d\n", okADS, okINA, okSHT, okLUX);
  if (!okINA && !ALLOW_NO_CURRENT_SENSOR)
    Serial.println("# CANH BAO: khong thay INA219 -> bom se bi khoa (FAULT current_sensor)");
  for (int c = 0; c < 2; c++)
    if (!calValid(c)) Serial.printf("# CANH BAO: hieu chuan dau do %d khong hop le (dry=%d wet=%d)\n",
                                    c, cal[c].dry, cal[c].wet);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  configTzTime("ICT-7", "pool.ntp.org", "time.google.com");

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(768);
  mqtt.setSocketTimeout(3);                     // khong chan loop() qua lau khi broker khong tra loi
  mqtt.setCallback(onMqtt);

  // OTA chi bat khi da doi mat khau mau
  otaEnabled = strlen(OTA_PASS) >= 8 && strcmp(OTA_PASS, OTA_PASS_SAMPLE) != 0;
  if (otaEnabled) {
    ArduinoOTA.setHostname(DEVICE_ID);
    ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.onStart([]() { PWM_WRITE(0); pumpCmd = false; esp_task_wdt_delete(NULL); });
    ArduinoOTA.onError([](ota_error_t) { esp_task_wdt_add(NULL); });
    ArduinoOTA.begin();
  } else {
    Serial.println("# CANH BAO: OTA TAT vi OTA_PASS con la mat khau mau hoac qua ngan (< 8 ky tu)");
  }

  readSoil(); readEnv();
  applyCoreCfg(pc.lowPct, 4.0f);
  irr_init(&g_ctx, &g_cfg, millis());
  // Khoi phuc ngan sach da dung va loi da khoa tu NVS
  const irr_fault_t savedFault = (ps.fault <= (uint8_t)IRR_FAULT_CURRENT_SENSOR)
                                 ? (irr_fault_t)ps.fault : IRR_FAULT_NONE;
  irr_restore(&g_ctx, savedFault, ps.pumpedMs, millis());
  pumpSecApprox = (float)ps.pumpedMs / 1000.f;

  // Watchdog cho loop(): neu treo qua WDT_TIMEOUT_S thi khoi dong lai (bom tat nho dien tro keo xuong)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtCfg = { .timeout_ms = WDT_TIMEOUT_S * 1000U, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&wdtCfg) != ESP_OK) esp_task_wdt_init(&wdtCfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
  Serial.printf("# core state=%s fault=%s\n", ST_NAME[g_ctx.state], FAULT_NAME[g_ctx.fault]);
}

void loop() {
  static uint32_t t1 = 0, t5 = 0, t10 = 0, t60 = 0;
  uint32_t now = millis();
  esp_task_wdt_reset();
  if (otaEnabled) ArduinoOTA.handle();
  mqttLoop();
  pumpService(now);
  if (now - t1  >= 1000)  { t1  = now; readSoil(); controlTick(); }
  if (now - t5  >= 5000)  { t5  = now; readEnv(); }
  if (now - t10 >= 10000) { t10 = now; publishTelemetry(); }
  if (now - t60 >= 60000) { t60 = now; logRow(); }
}
