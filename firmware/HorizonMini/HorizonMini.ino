/*
  Horizon Mini - firmware stage 1 (cable control)
  Board : Seeed XIAO ESP32S3  (Arduino core esp32 3.x, board "XIAO_ESP32S3")
  Needs : ArduinoJson 7 (Library Manager)

  Etched board v2 pin plan
    D9  (GPIO8)  shutter  -> 330R -> LTV-827S channel 2 -> jack TIP
    D8  (GPIO7)  focus    -> 330R -> LTV-827S channel 1 -> jack RING
    D10 (GPIO9)  button to GND (internal pull-up, wakes from deep sleep)
    D5  (GPIO6)  status LED (wired via R3 1k on the board)
    D4  (GPIO5)  charge-block: HIGH (or floating, 100k pull-up) = normal charging
    D3  (GPIO4)  battery sense, 220k/220k divider from battery +
    D2  (GPIO3)  MiniBoost EN (USB 5 V for the camera) - kept OFF in stage 1

  Bluetooth: Nordic UART service, name "Horizon Mini". Protocol v1 = see the app README.
*/
#include <Arduino.h>
#include <BLE.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <math.h>

// ---------------- pins ----------------
const int PIN_SHUTTER = D9;
const int PIN_FOCUS   = D8;
const int PIN_BUTTON  = D10;
const int PIN_LED     = D5;
const int PIN_CHG     = D4;
const int PIN_BATT    = D3;
const int PIN_BOOST   = D2;
const gpio_num_t WAKE_GPIO = GPIO_NUM_9;   // = D10

const char *FW_VERSION = "1.0-stage1";

// ---------------- settings ----------------
struct Settings {
  String mode = "interval";          // interval | ramp | hdr
  float interval = 10;               // s
  int   frames = 300;                // 0 = no limit
  float delay = 5;                   // s
  String shutter = "camera";         // camera | bulb
  float bulb = 1.0;                  // s
  int   pulse = 200;                 // ms
  float minGap = 2;                  // s after an exposure
  bool  focusPre = false; int focusMs = 300; bool wake = true;
  float rStart = 0.25, rEnd = 20; uint32_t rBegin = 0; float rLen = 60; String rCurve = "s"; bool rStretch = true;
  String hMethod = "aeb"; int aebShots = 3; int aebHold = 600; float hList[9]; int hCount = 0; float hGap = 1.5; bool hRepeat = false;
} S;

Preferences prefs;

// ---------------- clock ----------------
uint32_t epochAtSync = 0; uint32_t msAtSync = 0;
uint32_t nowEpoch() { return epochAtSync ? epochAtSync + (millis() - msAtSync) / 1000 : 0; }

// ---------------- BLE (Nordic UART service via core BLEStream) ----------------
BLEStream ble;
bool bleConnected = false;
String rxLine;

void bleSend(const String &line) {
  if (!bleConnected) return;
  String s = line + "\n";
  ble.write((const uint8_t *)s.c_str(), s.length());
}

// ---------------- battery ----------------
float battVolts() {
  uint32_t mv = 0; for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BATT);
  return (mv / 16.0f) * 2.0f / 1000.0f;   // 220k/220k divider
}
int battPercent(float v) {
  const float tv[] = {3.30, 3.50, 3.60, 3.70, 3.75, 3.80, 3.90, 4.00, 4.10, 4.20};
  const int   tp[] = {0,    5,    10,   25,   40,   50,   65,   80,   92,   100};
  if (v <= tv[0]) return 0; if (v >= tv[9]) return 100;
  for (int i = 1; i < 10; i++) if (v < tv[i]) return tp[i-1] + (tp[i]-tp[i-1]) * (v - tv[i-1]) / (tv[i] - tv[i-1]);
  return 100;
}

// ---------------- output steps (non-blocking) ----------------
// A shot is a short list of steps: set shutter/focus lines, then hold for a time.
struct Step { bool shutter; bool focus; uint32_t holdMs; };
Step steps[40]; int stepCount = 0, stepIdx = -1; uint32_t stepT0 = 0;
float lastExposure = NAN;

void lines(bool sh, bool fo) { digitalWrite(PIN_SHUTTER, sh); digitalWrite(PIN_FOCUS, fo); }
void addStep(bool sh, bool fo, uint32_t ms) { if (stepCount < 40) steps[stepCount++] = {sh, fo, ms}; }
bool busy() { return stepIdx >= 0; }
void runSteps() { if (stepCount) { stepIdx = 0; stepT0 = millis(); lines(steps[0].shutter, steps[0].focus); } }
void serviceSteps() {
  if (stepIdx < 0) return;
  if (millis() - stepT0 >= steps[stepIdx].holdMs) {
    stepIdx++;
    if (stepIdx >= stepCount) { lines(false, false); stepIdx = -1; stepCount = 0; return; }
    stepT0 = millis(); lines(steps[stepIdx].shutter, steps[stepIdx].focus);
  }
}
void abortSteps() { stepIdx = -1; stepCount = 0; lines(false, false); }

// wake / half-press before the exposure, then the exposure itself
void addPreamble() {
  if (S.focusPre) addStep(false, true, S.focusMs);
  else if (S.wake) { addStep(false, true, 150); addStep(false, false, 250); }
}
void addExposure(float seconds) {        // seconds <= 0 -> camera-set exposure (pulse)
  bool f = S.focusPre;                   // keep focus held during the shot if pre-focus is used
  if (seconds > 0) addStep(true, f, (uint32_t)(seconds * 1000.0f + 0.5f));
  else addStep(true, f, S.pulse);
}

// ---------------- program ----------------
enum State { IDLE, WAITING, RUNNING, DONE, LOWBATT };
State state = IDLE;
int frame = 0; uint32_t nextShotMs = 0; uint32_t startMs = 0;

float rampExposure() {
  float t = 0;
  uint32_t now = nowEpoch();
  if (S.rBegin && now) t = (now >= S.rBegin) ? (float)(now - S.rBegin) : 0;
  else t = (millis() - startMs) / 1000.0f;
  float u = constrain(t / (S.rLen * 60.0f), 0.0f, 1.0f);
  if (S.rCurve == "s") u = u * u * (3 - 2 * u);
  float a = log2f(S.rStart), b = log2f(S.rEnd);
  return powf(2.0f, a + (b - a) * u);
}

float buildShot() {                  // queues one frame, returns seconds it will take (exposure part)
  stepCount = 0; float total = 0;
  if (S.mode == "hdr") {
    addPreamble();
    if (S.hMethod == "aeb") { addExposure(S.aebShots * S.aebHold / 1000.0f); total = S.aebShots * S.aebHold / 1000.0f; lastExposure = NAN; }
    else for (int i = 0; i < S.hCount; i++) {
      addExposure(S.hList[i]); total += S.hList[i];
      if (i < S.hCount - 1) { addStep(false, false, (uint32_t)(S.hGap * 1000)); total += S.hGap; }
      lastExposure = S.hList[S.hCount / 2];
    }
  } else if (S.mode == "ramp") {
    float e = rampExposure(); lastExposure = e; addPreamble(); addExposure(e); total = e;
  } else {
    if (S.shutter == "bulb") { lastExposure = S.bulb; addPreamble(); addExposure(S.bulb); total = S.bulb; }
    else { lastExposure = NAN; addPreamble(); addExposure(0); total = S.pulse / 1000.0f; }
  }
  runSteps();
  return total;
}

void startProgram() {
  frame = 0; startMs = millis();
  state = WAITING; nextShotMs = millis() + (uint32_t)(S.delay * 1000);
}
void stopProgram() { abortSteps(); state = IDLE; }

void serviceProgram() {
  if (state != WAITING && state != RUNNING) return;
  if (busy()) return;
  if ((int32_t)(millis() - nextShotMs) < 0) return;
  if (S.frames && frame >= S.frames) { state = DONE; return; }
  if (S.mode == "hdr" && !S.hRepeat && frame >= 1) { state = DONE; return; }
  state = RUNNING;
  uint32_t shotStart = millis();
  float took = buildShot();
  frame++;
  float iv = S.interval;
  if (took + S.minGap > iv) iv = (S.mode != "ramp" || S.rStretch) ? took + S.minGap : iv;
  nextShotMs = shotStart + (uint32_t)(iv * 1000);
}

// ---------------- status ----------------
uint32_t lastStatus = 0;
void sendStatus() {
  JsonDocument d;
  d["t"] = "status";
  const char *names[] = {"idle", "wait", "run", "done", "low"};
  d["state"] = busy() && state == RUNNING ? "expose" : names[state];
  d["frame"] = frame; d["frames"] = S.frames;
  if (!isnan(lastExposure)) d["exp"] = lastExposure; else d["exp"] = nullptr;
  if (state == WAITING || state == RUNNING) {
    int32_t n = (int32_t)(nextShotMs - millis()); d["next"] = n > 0 ? n / 1000.0f : 0;
    if (S.frames) d["left"] = (S.frames - frame) * S.interval;
  }
  float v = battVolts(); d["pct"] = battPercent(v); d["v"] = v;
  String out; serializeJson(d, out); bleSend(out);
}
void sendInfo() {
  JsonDocument d; d["t"] = "info"; d["name"] = "Horizon Mini"; d["fw"] = FW_VERSION; d["batt"] = battVolts();
  d["pins"] = "D9 shutter, D8 focus, D10 button, D5 LED";
  String out; serializeJson(d, out); bleSend(out);
}

// ---------------- settings parse / save ----------------
void applyJson(JsonDocument &j) {
  S.mode = j["mode"] | S.mode; S.interval = j["interval"] | S.interval; S.frames = j["frames"] | S.frames;
  S.delay = j["delay"] | S.delay; S.shutter = j["shutter"] | S.shutter; S.bulb = j["bulb"] | S.bulb;
  S.pulse = j["pulse"] | S.pulse; S.minGap = j["minGap"] | S.minGap;
  S.focusPre = j["focus"]["pre"] | S.focusPre; S.focusMs = j["focus"]["ms"] | S.focusMs; S.wake = j["focus"]["wake"] | S.wake;
  S.rStart = j["ramp"]["start"] | S.rStart; S.rEnd = j["ramp"]["end"] | S.rEnd; S.rBegin = j["ramp"]["begin"] | S.rBegin;
  S.rLen = j["ramp"]["len"] | S.rLen; S.rCurve = j["ramp"]["curve"] | S.rCurve; S.rStretch = j["ramp"]["stretch"] | S.rStretch;
  S.hMethod = j["hdr"]["method"] | S.hMethod; S.aebShots = j["hdr"]["aebShots"] | S.aebShots; S.aebHold = j["hdr"]["aebHold"] | S.aebHold;
  S.hGap = j["hdr"]["gap"] | S.hGap; S.hRepeat = j["hdr"]["repeat"] | S.hRepeat;
  if (j["hdr"]["list"].is<JsonArray>()) { S.hCount = 0; for (float e : j["hdr"]["list"].as<JsonArray>()) if (S.hCount < 9) S.hList[S.hCount++] = e; }
  // sanity limits
  S.interval = max(S.interval, 0.5f); S.pulse = constrain(S.pulse, 30, 2000); S.minGap = max(S.minGap, 0.3f);
  S.rStart = max(S.rStart, 0.01f); S.rEnd = max(S.rEnd, 0.01f); S.rLen = max(S.rLen, 1.0f);
}
void saveSettings(const String &json) { prefs.putString("cfg", json); }
void loadSettings() {
  String js = prefs.getString("cfg", "");
  if (js.length()) { JsonDocument j; if (!deserializeJson(j, js)) applyJson(j); }
}

// ---------------- commands ----------------
void handleLine(String line) {
  line.trim(); if (!line.length()) return;
  int sp = line.indexOf(' '); String cmd = sp < 0 ? line : line.substring(0, sp); String arg = sp < 0 ? "" : line.substring(sp + 1);
  cmd.toUpperCase();
  if (cmd == "SET") { JsonDocument j; if (deserializeJson(j, arg)) { bleSend("{\"t\":\"err\",\"msg\":\"bad json\"}"); return; } applyJson(j); saveSettings(arg); sendStatus(); }
  else if (cmd == "START") { if (state != LOWBATT) startProgram(); sendStatus(); }
  else if (cmd == "STOP") { stopProgram(); sendStatus(); }
  else if (cmd == "SHOT") { if (!busy()) { buildShot(); } }
  else if (cmd == "FOCUS") { if (!busy()) { stepCount = 0; addStep(false, true, S.focusMs); runSteps(); } }
  else if (cmd == "TIME") { int s2 = arg.indexOf(' '); epochAtSync = (uint32_t)strtoul(arg.substring(0, s2 < 0 ? arg.length() : s2).c_str(), nullptr, 10); msAtSync = millis(); }
  else if (cmd == "GET") sendStatus();
  else if (cmd == "INFO") sendInfo();
}

// ---------------- button + LED ----------------
uint32_t btnDownAt = 0; bool btnWasDown = false; bool ignoreRelease = false; uint32_t lastRelease = 0; int pendingClicks = 0;
uint32_t ledUntil = 0; uint32_t lastBeat = 0; uint32_t lastActivity = 0;
void flash(uint32_t ms) { digitalWrite(PIN_LED, HIGH); ledUntil = millis() + ms; }

void goToSleep() {
  abortSteps(); digitalWrite(PIN_LED, LOW); digitalWrite(PIN_BOOST, LOW);
  pinMode(PIN_CHG, INPUT);            // 100k pull-up keeps charging enabled while asleep
  for (int i = 0; i < 3; i++) { digitalWrite(PIN_LED, HIGH); delay(80); digitalWrite(PIN_LED, LOW); delay(120); }
  while (digitalRead(PIN_BUTTON) == LOW) delay(10);   // wait for release
  // keep camera lines and the 5 V boost firmly OFF while asleep
  pinMode(PIN_SHUTTER, OUTPUT); pinMode(PIN_FOCUS, OUTPUT); pinMode(PIN_BOOST, OUTPUT);
  digitalWrite(PIN_SHUTTER, LOW); digitalWrite(PIN_FOCUS, LOW); digitalWrite(PIN_BOOST, LOW);
  gpio_hold_en((gpio_num_t)digitalPinToGPIONumber(PIN_SHUTTER));
  gpio_hold_en((gpio_num_t)digitalPinToGPIONumber(PIN_FOCUS));
  gpio_hold_en((gpio_num_t)digitalPinToGPIONumber(PIN_BOOST));
  gpio_deep_sleep_hold_en();
  rtc_gpio_pullup_en(WAKE_GPIO); rtc_gpio_pulldown_dis(WAKE_GPIO);
  esp_sleep_enable_ext0_wakeup(WAKE_GPIO, 0);
  esp_deep_sleep_start();
}

void serviceButton() {
  bool down = digitalRead(PIN_BUTTON) == LOW;
  uint32_t now = millis();
  if (down && !btnWasDown) { btnDownAt = now; lastActivity = now; }
  if (down && btnWasDown && !ignoreRelease && now - btnDownAt > 2000) goToSleep();        // long press = sleep
  if (!down && btnWasDown && ignoreRelease) { ignoreRelease = false; btnWasDown = false; return; }   // the press that woke us
  if (!down && btnWasDown && now - btnDownAt > 30) { pendingClicks++; lastRelease = now; }
  btnWasDown = down;
  if (pendingClicks && !down && now - lastRelease > 350) {
    if (pendingClicks == 1) { if (state == WAITING || state == RUNNING) stopProgram(); else startProgram(); flash(300); }
    else { if (!busy()) buildShot(); flash(80); }                          // double click = test shot
    pendingClicks = 0; if (bleConnected) sendStatus();
  }
}

void serviceLed() {
  uint32_t now = millis();
  if (ledUntil && (int32_t)(now - ledUntil) >= 0) { digitalWrite(PIN_LED, LOW); ledUntil = 0; }
  if (busy() && state == RUNNING) digitalWrite(PIN_LED, HIGH);                     // on while exposing
  else if (!ledUntil) digitalWrite(PIN_LED, LOW);
  uint32_t beat = state == LOWBATT ? 500 : (bleConnected ? 2000 : 4000);
  if (now - lastBeat > beat && !busy()) { lastBeat = now; flash(state == LOWBATT ? 250 : 30); }
}

// ---------------- setup / loop ----------------
void setup() {
  gpio_hold_dis((gpio_num_t)digitalPinToGPIONumber(PIN_SHUTTER));
  gpio_hold_dis((gpio_num_t)digitalPinToGPIONumber(PIN_FOCUS));
  gpio_hold_dis((gpio_num_t)digitalPinToGPIONumber(PIN_BOOST));
  gpio_deep_sleep_hold_dis();
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) rtc_gpio_deinit(WAKE_GPIO);
  pinMode(PIN_SHUTTER, OUTPUT); pinMode(PIN_FOCUS, OUTPUT); lines(false, false);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BOOST, OUTPUT); digitalWrite(PIN_BOOST, LOW);          // camera USB power off in stage 1
  pinMode(PIN_CHG, OUTPUT); digitalWrite(PIN_CHG, HIGH);             // normal charging
  pinMode(PIN_BUTTON, INPUT_PULLUP); delay(5);
  if (digitalRead(PIN_BUTTON) == LOW) { btnWasDown = true; btnDownAt = millis(); ignoreRelease = true; }
  analogReadResolution(12); analogSetPinAttenuation(PIN_BATT, ADC_11db);
  Serial.begin(115200); Serial.setTimeout(50);
  prefs.begin("horizon", false); loadSettings();

  ble.onConnect([](const BLEConnInfo &) { bleConnected = true; });
  ble.onDisconnect([](const BLEConnInfo &, uint8_t) { bleConnected = false; });
  ble.begin("Horizon Mini");          // advertises NUS, re-advertises after disconnect
  lastActivity = millis(); flash(400);
}

void loop() {
  // commands from the phone
  while (ble.available()) {
    int c = ble.read();
    if (c == '\n') { handleLine(rxLine); rxLine = ""; lastActivity = millis(); }
    else if (c >= 0 && rxLine.length() < 1024) rxLine += (char)c;
  }
  // USB serial also accepts the same commands (handy for testing)
  if (Serial.available()) { String l = Serial.readStringUntil('\n'); handleLine(l); lastActivity = millis(); }

  serviceSteps();
  serviceProgram();
  serviceButton();
  serviceLed();

  uint32_t now = millis();
  if (bleConnected && now - lastStatus > 1000) { lastStatus = now; sendStatus(); }
  if (state == WAITING || state == RUNNING || busy()) lastActivity = now;
  // battery protection
  static uint32_t lastBattCheck = 0;
  if (now - lastBattCheck > 10000) { lastBattCheck = now; float v = battVolts(); if (v > 2.5 && v < 3.30 && state != LOWBATT) { stopProgram(); state = LOWBATT; }
    else if (state == LOWBATT && v > 3.60) state = IDLE; }
  // auto sleep after 10 min idle and not connected
  if (!bleConnected && now - lastActivity > 600000UL) goToSleep();
  delay(2);
}
