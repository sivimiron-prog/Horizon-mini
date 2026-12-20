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
#include <esp_random.h>
#include "horizon_usb.h"
#include "hdr_logic.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
enum SyncT : uint8_t { SY_HEART = 1, SY_LINES, SY_MOVIE, SY_STAT, SY_TOGGLE };
struct __attribute__((packed)) SyncPkt {
  uint32_t magic; uint8_t group, type; uint16_t seq;
  uint8_t sh, fo, bulb, mov; uint32_t shots; int8_t pct; uint8_t usb;
};
const uint32_t SY_MAGIC = 0x484D5331;                 // "HMS1"
struct SyncIn { SyncPkt p; uint8_t mac[6]; };

// ---------------- pins ----------------
#ifndef ARDUINO_XIAO_ESP32S3
// JLC Horizon Mini board (ESP32-S3-MINI-1U): wired to the same GPIOs the XIAO's D-pins use
static const uint8_t D2 = 3, D3 = 4, D4 = 5, D5 = 6, D8 = 7, D9 = 8, D10 = 9;
#endif
const int PIN_SHUTTER = D9;
const int PIN_FOCUS   = D8;
const int PIN_BUTTON  = D10;
const int PIN_LED     = D5;
const int PIN_CHG     = D4;
const int PIN_BATT    = D3;
const int PIN_BOOST   = D2;
const gpio_num_t WAKE_GPIO = GPIO_NUM_9;   // = D10

const char *FW_VERSION = "4.4-autohdr";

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
  String trig = "cable";              // cable | usb (USB falls back to the cable if no camera is linked)
  bool focusHold = false;              // Canon-remote style: hold focus during the shutter press (cable)
  // auto ramp (holy grail, USB): keeps each photo's brightness on a target that follows the sun
  float aDay = 40, aNight = 20; bool aSun = true; float aLat = NAN, aLon = NAN;
  float aMaxTv = 20; int aMaxIso = 3200; bool aAvFixed = true; float aAvWide = 2.8; int aStep = 1;
  int hFrames = 5; float hEv = 2;      // USB HDR: number of frames and EV step
  int hMax = 7;                        // auto HDR: most photos in one set
  int fSize = 1, fPer = 1; float fSettle = 1.0;   // focus stack: lens step size 1..3, steps per frame, settle (s)
  int fN = 0;                          // focus stack: number of photos wanted (0 = use steps per frame)
  String link = "usb";                 // camera control over: usb | wifi (Canon "Remote control (EOS Utility)")
  String wSsid = "", wPass = "", wIp = "";   // camera Wi-Fi network; IP empty = find it automatically
  String role = "solo"; int group = 1;      // multi-camera sync: solo | leader | follower, group 1..9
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

// ---------------- USB camera link ----------------
bool usbOn = false;
bool usbActive() { return usbOn && S.trig == "usb" && cam::link() == cam::READY; }
bool usbHeld = false;
uint8_t camGuid[16];
void loadGuid() {                                    // our identity for camera pairing, made once and kept
  if (prefs.getBytes("guid", camGuid, 16) == 16) return;
  esp_fill_random(camGuid, 16); prefs.putBytes("guid", camGuid, 16);
}
void usbStart() {
  if (usbOn) return;
  if (S.link == "wifi") {                           // Wi-Fi: no 5 V to the camera, laptop USB and charging stay normal
    if (!S.wSsid.length()) return;
    usbOn = true;
    cam::beginWifi(S.wSsid.c_str(), S.wPass.c_str(), S.wIp.c_str(), camGuid);
    return;
  }
  Serial.flush(); Serial.end();                     // the USB port is about to become the camera host
  digitalWrite(PIN_BOOST, HIGH); delay(50);         // 5 V to the camera first
  digitalWrite(PIN_CHG, LOW);                       // then block charging (no loop through the charger)
  usbOn = true;
  cam::begin();
}
void usbStop() {                                     // clean way back to normal USB: restart
  digitalWrite(PIN_CHG, HIGH); digitalWrite(PIN_BOOST, LOW);
  delay(100); ESP.restart();
}

void syncLines(bool sh, bool fo);
bool expBulb = false;                                // the exposure being built is timed by Horizon (bulb)
void lines(bool sh, bool fo) {
  syncLines(sh, fo);
  if (usbActive() || usbHeld) {                      // shutter goes over USB, cable lines stay off
    digitalWrite(PIN_SHUTTER, LOW); digitalWrite(PIN_FOCUS, LOW);
    if (sh && !usbHeld) { cam::post(cam::OP_REL_ON); usbHeld = true; }
    else if (!sh && usbHeld) { cam::post(cam::OP_REL_OFF); usbHeld = false; }
    return;
  }
  digitalWrite(PIN_SHUTTER, sh); digitalWrite(PIN_FOCUS, fo);
}
void addStep(bool sh, bool fo, uint32_t ms) { if (stepCount < 40) steps[stepCount++] = {sh, fo, ms}; }
// ---------------- sequence engine (focus stack, USB HDR) ----------------
enum ActK : uint8_t { A_LV, A_LENS, A_SETTV, A_RELON, A_RELOFF, A_WAIT, A_FRAME };
struct Act { ActK k; int32_t v; };
const int SEQ_MAX = 1600;
Act seqA[SEQ_MAX]; int seqN = 0, seqI = 0; bool seqOn = false; bool seqWaitCam = false; uint32_t seqUntil = 0;
int seqFrame = 0, seqFrames = 0; bool seqIsStack = false;
int focusPos = 0, fStart = INT32_MIN, fEnd = INT32_MIN;
void seqClear() { seqN = seqI = 0; seqFrame = 0; }
void seqAdd(ActK k, int32_t v = 0) { if (seqN < SEQ_MAX) seqA[seqN++] = {k, v}; }
void seqStart() { seqI = 0; seqOn = seqN > 0; seqWaitCam = false; seqUntil = millis(); }
void seqAbort() {
  if (!seqOn) return;
  seqOn = false; cam::post(cam::OP_REL_OFF); if (seqIsStack) cam::post(cam::OP_LV, 0, 0);
}
void serviceSeq() {
  if (!seqOn) return;
  if (seqWaitCam && !cam::idle()) return;
  if ((int32_t)(millis() - seqUntil) < 0) return;
  seqWaitCam = false;
  if (seqI >= seqN) { seqOn = false; return; }
  Act a = seqA[seqI++];
  switch (a.k) {
    case A_LV:     cam::post(cam::OP_LV, 0, a.v); seqWaitCam = true; seqUntil = millis() + (a.v ? 200 : 500); break;
    case A_LENS:   if (a.v) { cam::post(cam::OP_LENS, S.fSize, a.v); focusPos += a.v; } seqWaitCam = true; break;
    case A_SETTV:  cam::post(cam::OP_SET, cam::TV, a.v); seqWaitCam = true; seqUntil = millis() + 150; break;
    case A_RELON:  cam::post(cam::OP_REL_ON); digitalWrite(PIN_LED, HIGH); seqUntil = millis() + 300; break;
    case A_RELOFF: cam::post(cam::OP_REL_OFF); digitalWrite(PIN_LED, LOW); seqWaitCam = true; break;
    case A_WAIT:   seqUntil = millis() + a.v; break;
    case A_FRAME:  seqFrame++; break;
  }
}
bool ahBusy();                                       // auto HDR set running (below)
bool busy() { return stepIdx >= 0 || seqOn || ahBusy(); }
uint32_t exposeStartMs = 0, exposeLenMs = 0;     // current shutter-closed step (for live timers)
void enterStep() { stepT0 = millis(); lines(steps[stepIdx].shutter, steps[stepIdx].focus);
  if (steps[stepIdx].shutter) { exposeStartMs = stepT0; exposeLenMs = steps[stepIdx].holdMs; } }
bool shutterOpen() { return stepIdx >= 0 && steps[stepIdx].shutter; }
void runSteps() { if (stepCount) { stepIdx = 0; enterStep(); } }
void serviceSteps() {
  if (stepIdx < 0) return;
  if (millis() - stepT0 >= steps[stepIdx].holdMs) {
    stepIdx++;
    if (stepIdx >= stepCount) { lines(false, false); stepIdx = -1; stepCount = 0; return; }
    enterStep();
  }
}
void abortSteps() { stepIdx = -1; stepCount = 0; lines(false, false); }

// wake / half-press before the exposure, then the exposure itself
void addPreamble() {
  if (usbActive()) return;               // no wake/half-press needed over USB
  if (S.focusPre) addStep(false, true, S.focusMs);
  else if (S.wake) { addStep(false, true, 150); addStep(false, false, 250); }
}
void addExposure(float seconds) {        // seconds <= 0 -> camera-set exposure (pulse)
  expBulb = seconds > 0;
  bool f = S.focusPre || S.focusHold;    // keep focus held during the shot (pre-focus or Canon-remote style)
  if (usbActive()) {
    if (seconds > 0 && cam::prop(cam::MODE) != 4 && cam::prop(cam::TV) != cam::BULB_CODE) cam::post(cam::OP_BULB, 0, 1);  // timed by Horizon: camera to Bulb (B mode)
    if (seconds > 0) addStep(true, false, (uint32_t)(seconds * 1000.0f + 0.5f));
    else addStep(true, false, max(S.pulse, 300));
    return;
  }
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

// ---------------- auto ramp (stage 3) ----------------
const double DEG = M_PI / 180.0;
float sunAltitude(uint32_t t, float lat, float lon) {        // degrees, good to ~0.5 deg
  double d = ((double)t - 946728000.0) / 86400.0;            // days since J2000
  double g = fmod(357.529 + 0.98560028 * d, 360.0) * DEG;
  double q = fmod(280.459 + 0.98564736 * d, 360.0);
  double L = (q + 1.915 * sin(g) + 0.020 * sin(2 * g)) * DEG;
  double e = (23.439 - 0.00000036 * d) * DEG;
  double ra = atan2(cos(e) * sin(L), cos(L)), dec = asin(sin(e) * sin(L));
  double gmst = fmod(18.697374558 + 24.06570982441908 * d, 24.0);
  double ha = (gmst * 15.0 + lon) * DEG - ra;
  return (float)(asin(sin(lat * DEG) * sin(dec) + cos(lat * DEG) * cos(dec) * cos(ha)) / DEG);
}
float sunAltNow() { return (!isnan(S.aLat) && !isnan(S.aLon) && nowEpoch()) ? sunAltitude(nowEpoch(), S.aLat, S.aLon) : NAN; }
float autoTarget() {                                          // day target above the horizon, night target below -12 deg
  float alt = S.aSun ? sunAltNow() : NAN;
  if (isnan(alt)) return S.aDay;
  float f = constrain((alt + 12.0f) / 12.0f, 0.0f, 1.0f);
  return S.aNight + (S.aDay - S.aNight) * f;
}
float linL(float pct) { pct = constrain(pct, 0.5f, 99.5f) / 100.0f; return powf(pct, 2.2f); }
uint32_t autoSeen = 0; float autoErr = NAN;
void serviceAuto() {                                         // after each measured photo, nudge the exposure
  if (S.mode != "auto" || !(state == WAITING || state == RUNNING) || !usbActive()) return;
  uint32_t n = cam::brightCount();
  if (n == autoSeen) return;
  autoSeen = n;
  float br = cam::brightness(); if (br < 0) return;
  autoErr = log2f(linL(autoTarget()) / linL(br));            // stops: + means the photo should be brighter
  int thirds = fabsf(autoErr) < 0.17f ? 0 : (int)lroundf(autoErr * 3.0f);
  thirds = constrain(thirds, -S.aStep, S.aStep);
  if (thirds) cam::post(cam::OP_ADJUST, 0, thirds);
}
float tvSeconds(int c) { return c < 0 ? NAN : powf(2.0f, (0x38 - c) / 8.0f); }

// ---------------- auto HDR ----------------
// Takes the middle photo, looks at its thumbnail, then adds darker and brighter photos only as needed.
// Only the shutter speed changes, and the starting speed is always put back (also after Stop).
enum AhPh : uint8_t { AH_OFF, AH_SET, AH_PRESS, AH_RELEASE, AH_PHOTO, AH_SETTLE, AH_RESTORE };
AhPh ahPh = AH_OFF; HdrPlan ahPlan; int ahBase = 0, ahCode = 0, ahTries = 0;
uint32_t ahAt = 0, ahPressed = 0, ahSeq = 0; int ahCount = 0; float ahBlown = -1, ahDark = -1;
bool ahBusy() { return ahPh != AH_OFF; }
int ahCodeFor(int k) { return cam::nearestTv(ahBase - (int)lroundf(k * S.hEv * 8)); }   // k steps brighter (+) / darker (-)
bool ahRoom(int k) {                                   // a real step left on this side (not at 30 s or 1/8000)?
  return abs((ahCodeFor(k) - ahBase) + (int)lroundf(k * S.hEv * 8)) <= 2;
}
void ahErr(const char *m) { bleSend(String("{\"t\":\"err\",\"msg\":\"") + m + "\"}"); }
const char *ahProblem() {                              // why auto HDR cannot start, or nullptr
  if (!usbActive()) return "Auto HDR needs the camera link: turn it on, link the camera and choose Shoot with Camera link";
  int md = cam::prop(cam::MODE), tv = cam::prop(cam::TV);
  if ((md >= 0 && md != 3) || tv < 0 || tv == cam::BULB_CODE) return "Auto HDR: set the camera to M with a normal shutter speed";
  if (cam::prop(cam::ISO) == 0) return "Auto HDR: set a fixed ISO on the camera (not Auto)";
  return nullptr;
}
void ahSet(int code, int ph) { ahCode = code; ahPh = (AhPh)ph; ahTries = 0; ahAt = millis(); }
bool ahBegin() {
  const char *e = ahProblem();
  if (e) { ahErr(e); return false; }
  ahBase = cam::prop(cam::TV); ahPlan.begin(S.hMax); ahCount = 0; ahBlown = ahDark = -1;
  lastExposure = cam::tvSeconds(ahBase);
  cam::toneScan(true);
  ahSet(ahBase, AH_SET);
  return true;
}
void ahStop() {                                        // Stop pressed: finish the open photo, then put the shutter speed back
  if (ahPh == AH_OFF || ahPh == AH_RESTORE) return;
  bool open = ahPh == AH_RELEASE || ahPh == AH_PHOTO;
  cam::post(cam::OP_REL_OFF); digitalWrite(PIN_LED, LOW);
  ahSet(ahBase, AH_RESTORE);
  if (open) ahAt = max(millis(), ahPressed + (uint32_t)(lastExposure * 1000)) + 300;
}
void ahEnd() {
  ahPh = AH_OFF; cam::toneScan(false);
  if (state == RUNNING && frame > 0) nextShotMs = S.hRepeat ? max(nextShotMs, millis() + (uint32_t)(S.minGap * 1000)) : millis();
}
void serviceAutoHdr() {
  if (ahPh == AH_OFF) return;
  if (cam::link() != cam::READY) { digitalWrite(PIN_LED, LOW); ahErr("Auto HDR stopped: camera link lost. Check the shutter speed on the camera"); ahEnd(); return; }
  if ((int32_t)(millis() - ahAt) < 0) return;
  switch (ahPh) {
    case AH_SET: case AH_RESTORE:                      // set the shutter speed and check the camera took it
      if (!cam::idle()) return;
      if (cam::prop(cam::TV) == ahCode) {
        if (ahPh == AH_RESTORE) { ahEnd(); return; }
        ahPh = AH_PRESS; return;
      }
      if (ahTries++ >= 20) {                           // about 10 s: the camera may still be writing the last photo
        ahErr("Auto HDR: the camera refused a shutter speed. Check it on the camera");
        if (ahPh == AH_RESTORE) ahEnd(); else ahSet(ahBase, AH_RESTORE);
        return;
      }
      cam::post(cam::OP_SET, cam::TV, ahCode); ahAt = millis() + 500; return;
    case AH_PRESS:
      ahSeq = cam::brightCount(); lastExposure = cam::tvSeconds(ahCode);
      cam::post(cam::OP_REL_ON); digitalWrite(PIN_LED, HIGH);
      ahPressed = millis(); ahAt = ahPressed + 300; ahPh = AH_RELEASE; return;
    case AH_RELEASE:
      cam::post(cam::OP_REL_OFF); ahPh = AH_PHOTO;
      ahAt = ahPressed + max(300UL, (unsigned long)(lastExposure * 1000)); return;
    case AH_PHOTO:
      digitalWrite(PIN_LED, LOW);
      if (cam::brightCount() != ahSeq) { ahPh = AH_SETTLE; ahAt = millis() + max(1200UL, (unsigned long)(S.hGap * 1000)); return; }
      // long-exposure noise reduction doubles the time, so wait twice the exposure plus 15 s
      if (millis() - ahPressed > (uint32_t)(lastExposure * 2000) + 15000) {
        ahErr("Auto HDR: no photo came back. Use manual focus and check the memory card");
        ahSet(ahBase, AH_RESTORE);
      }
      return;
    case AH_SETTLE: {                                  // RAW+JPEG reports twice: by now both files are measured
      if (!cam::idle()) return;
      ahCount++; ahBlown = cam::blownPct(); ahDark = cam::darkPct();
      int k = ahPlan.next(ahBlown, ahDark, ahRoom(-(ahPlan.down + 1)), ahRoom(ahPlan.up + 1));
      if (k) ahSet(ahCodeFor(k), AH_SET); else ahSet(ahBase, AH_RESTORE);
      return; }
    default: return;
  }
}

float buildShot() {                  // queues one frame, returns seconds it will take (exposure part)
  stepCount = 0; float total = 0;
  if (S.mode == "hdr" && S.hMethod == "auto") { ahBegin(); return 0; }   // the number of photos is not known yet
  if (S.mode == "hdr" && S.hMethod == "usb") {    // Horizon sets each bracket's shutter speed over USB
    int base = cam::prop(cam::TV);
    if (!usbActive() || base < 0 || base == cam::BULB_CODE) return 0;
    seqClear(); seqIsStack = false;
    int n = constrain(S.hFrames, 2, 9);
    for (int i = 0; i < n; i++) {
      float off = (i - (n - 1) / 2.0f) * S.hEv;                 // dark to bright
      int code = cam::nearestTv(base - (int)lroundf(off * 8));
      float t = cam::tvSeconds(code);
      seqAdd(A_SETTV, code); seqAdd(A_RELON); seqAdd(A_RELOFF);
      seqAdd(A_WAIT, (int32_t)(t * 1000 + S.hGap * 1000)); total += t + S.hGap + 0.6f;
    }
    seqAdd(A_SETTV, base);                                         // back to the middle exposure
    lastExposure = cam::tvSeconds(base);
    seqStart();
    return total;
  }
  if (S.mode == "hdr") {
    addPreamble();
    if (S.hMethod == "aeb") { addExposure(S.aebShots * S.aebHold / 1000.0f); total = S.aebShots * S.aebHold / 1000.0f; lastExposure = NAN; }
    else for (int i = 0; i < S.hCount; i++) {
      addExposure(S.hList[i]); total += S.hList[i];
      if (i < S.hCount - 1) { addStep(false, false, (uint32_t)(S.hGap * 1000)); total += S.hGap; }
      lastExposure = S.hList[S.hCount / 2];
    }
  } else if (S.mode == "auto") {                  // camera-timed shot over USB with the current auto settings
    float t = tvSeconds(cam::prop(cam::TV)); lastExposure = t;
    addExposure(0); total = isnan(t) ? 0.5f : max(t, 0.3f);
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
  if (S.mode == "hdr" && S.hMethod == "usb" && !usbActive()) {
    bleSend("{\"t\":\"err\",\"msg\":\"USB HDR needs USB: turn on USB control, link the camera and choose Shoot with USB\"}"); return; }
  if (S.mode == "hdr" && S.hMethod == "auto") { const char *e = ahProblem(); if (e) { ahErr(e); return; } }
  if (S.mode == "auto") {
    if (!usbActive()) { bleSend("{\"t\":\"err\",\"msg\":\"Auto ramp needs USB: turn on USB control, link the camera and choose Shoot with USB\"}"); return; }
    if (cam::prop(cam::MODE) == 4) cam::post(cam::OP_BULB, 0, 0);          // back to M
    if (cam::prop(cam::ISO) == 0) cam::post(cam::OP_SET, cam::ISO, 0x48);    // ISO Auto -> 100
    cam::Limits l;
    l.maxTv = min(S.aMaxTv, max(0.5f, S.interval - S.minGap - 0.5f));       // never longer than the interval allows
    l.maxIso = S.aMaxIso; l.avFixed = S.aAvFixed; l.avWide = S.aAvWide; l.avStart = cam::prop(cam::AV);
    cam::setLimits(l);
    autoSeen = cam::brightCount(); autoErr = NAN;
  }
  frame = 0; startMs = millis();
  state = WAITING; nextShotMs = millis() + (uint32_t)(S.delay * 1000);
}
// ---------------- remote (manual) jobs ----------------
// kind: 0 none, 1 shot, 2 timed bulb, 3 open (hold until CLOSE), 4 burst, 5 focus hold
const uint32_t MAX_OPEN_MS = 4UL * 3600UL * 1000UL;   // safety: an open shutter closes after 4 h
int mKind = 0; uint32_t mAt = 0; float mBulb = 0; int mLeft = 0; float mGap = 1; bool mStarted = false;
const char *mNames[] = {"", "shot", "bulb", "open", "burst", "focus"};
bool programActive() { return state == WAITING || state == RUNNING; }
void cancelManual() { if (mKind) abortSteps(); mKind = 0; mStarted = false; }
void startManual(int kind, float delaySec) {
  if (programActive() || ahBusy() || state == LOWBATT) { bleSend("{\"t\":\"err\",\"msg\":\"busy: stop the program first\"}"); return; }
  cancelManual(); mKind = kind; mAt = millis() + (uint32_t)(max(delaySec, 0.0f) * 1000); mStarted = false;
}
void serviceManual() {
  if (!mKind) return;
  if (mStarted && !busy()) {                       // previous step list finished
    if (mKind == 4 && mLeft > 0) { mStarted = false; mAt = millis() + (uint32_t)(mGap * 1000); }
    else { mKind = 0; mStarted = false; return; }
  }
  if (mStarted || (int32_t)(millis() - mAt) < 0) return;
  stepCount = 0;
  if (mKind == 5) addStep(false, true, 10000);     // half-press, auto-release after 10 s
  else {
    addPreamble();
    if (mKind == 1) { addExposure(0); lastExposure = NAN; }
    else if (mKind == 2) { addExposure(mBulb); lastExposure = mBulb; }
    else if (mKind == 3) { addStep(true, S.focusPre, MAX_OPEN_MS); lastExposure = NAN; }
    else if (mKind == 4) { addExposure(0); mLeft--; lastExposure = NAN; }
  }
  runSteps(); mStarted = true;
}
void stopProgram() { cancelManual(); abortSteps(); seqAbort(); ahStop(); seqIsStack = false; state = IDLE; }

// ---------------- focus stack ----------------
// The lens has a little slack, so it reaches the start point from the side the stack moves toward.
String stackGo() {
  if (!(usbOn && cam::link() == cam::READY)) return "Focus stack needs USB control with the camera linked";
  if (fStart == INT32_MIN || fEnd == INT32_MIN) return "Set the start and end points first";
  if (fStart == fEnd) return "Start and end are the same point";
  int tv = cam::prop(cam::TV);
  if (tv < 0 || tv == cam::BULB_CODE || cam::prop(cam::MODE) == 4) return "Set the camera to M with a normal shutter speed (not Bulb)";
  int dir = fEnd > fStart ? 1 : -1, total = abs(fEnd - fStart), per = max(1, S.fPer);
  bool byN = S.fN >= 2;                                         // spread a chosen number of photos evenly
  int frames = byN ? min(S.fN, total + 1) : (total + per - 1) / per + 1;
  if (frames * 8 + 8 > SEQ_MAX) return "Too many frames: use more steps per frame";
  float t = cam::tvSeconds(tv);
  seqClear(); seqIsStack = true;
  seqAdd(A_LV, 1);
  seqAdd(A_LENS, (fStart - dir * 3) - focusPos);                 // past the start...
  seqAdd(A_LENS, dir * 3);                                       // ...then onto it in the stack direction
  for (int i = 0; i < frames; i++) {
    seqAdd(A_LV, 0); seqAdd(A_WAIT, 300);
    seqAdd(A_FRAME); seqAdd(A_RELON); seqAdd(A_RELOFF);
    seqAdd(A_WAIT, (int32_t)(t * 1000 + S.fSettle * 1000 + 300));
    if (i < frames - 1) {
      int mv = byN ? (int)lround((double)(i + 1) * total / (frames - 1)) - (int)lround((double)i * total / (frames - 1))
                   : min(per, total - i * per);
      seqAdd(A_LV, 1); seqAdd(A_LENS, dir * mv);
    }
  }
  seqAdd(A_LV, 0);
  seqFrames = frames;
  seqStart();
  frame = 0; state = RUNNING;
  return "";
}

void serviceProgram() {
  if (state != WAITING && state != RUNNING) return;
  if (busy()) return;
  if ((int32_t)(millis() - nextShotMs) < 0) return;
  if (S.frames && frame >= S.frames) { state = DONE; return; }
  if (seqIsStack) return;                                       // a focus stack runs on its own
  if (S.mode == "hdr" && !S.hRepeat && frame >= 1) { state = DONE; return; }
  state = RUNNING;
  uint32_t shotStart = millis();
  float took = buildShot();
  frame++;
  float iv = S.interval;
  if (took + S.minGap > iv) iv = (S.mode != "ramp" || S.rStretch) ? took + S.minGap : iv;
  nextShotMs = shotStart + (uint32_t)(iv * 1000);
}


// ---------------- multi-camera sync (ESP-NOW, no router) ----------------
// The leader sends every shutter/focus change; followers copy it on their own camera
// (cable or USB) a few ms later. Each message goes out twice; a heartbeat every 0.5 s
// repairs a lost "release" and keeps video in step. Followers search all channels until
// they hear their leader (the leader may sit on its camera's Wi-Fi channel).
extern uint32_t lastActivity;

QueueHandle_t syncQ = nullptr;
bool syncUp = false; uint16_t sySeq = 0; uint16_t syLastSeq = 0xFFFF;
bool sySh = false, syFo = false, syMov = false;      // what the leader last sent
uint32_t syShots = 0, syHeardAt = 0, syLastHeart = 0, syHop = 0; int syCh = 1;
bool fwSh = false;                                   // follower: shutter currently held because of the leader
struct Peer { uint8_t mac[6]; int8_t pct; uint8_t usb; uint32_t shots; uint32_t seen; };
Peer peers[4]; int peerN = 0;
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

bool isLeader() { return syncUp && S.role == "leader"; }
bool isFollower() { return syncUp && S.role == "follower"; }

void syRecv(const esp_now_recv_info_t *info, const uint8_t *d, int n) {
  if (n != sizeof(SyncPkt) || !syncQ) return;
  SyncIn in; memcpy(&in.p, d, sizeof(SyncPkt)); memcpy(in.mac, info->src_addr, 6);
  if (in.p.magic != SY_MAGIC || in.p.group != S.group) return;
  xQueueSend(syncQ, &in, 0);
}
void sySend(uint8_t type, int copies = 1) {
  if (!syncUp) return;
  SyncPkt p{}; p.magic = SY_MAGIC; p.group = S.group; p.type = type; p.seq = ++sySeq;
  p.sh = sySh; p.fo = syFo; p.bulb = expBulb; p.mov = syMov; p.shots = syShots;
  p.pct = battPercent(battVolts()); p.usb = usbOn ? (uint8_t)cam::link() : 0;
  for (int i = 0; i < copies; i++) esp_now_send(BCAST, (const uint8_t *)&p, sizeof(p));
}
void syncBegin() {
  if (syncUp || S.role == "solo") return;
  WiFi.mode(WIFI_STA);
  if (S.link != "wifi" || S.role != "leader") { WiFi.disconnect(); esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); }
  if (esp_now_init() != ESP_OK) return;
  esp_now_register_recv_cb(syRecv);
  esp_now_peer_info_t pi = {}; memcpy(pi.peer_addr, BCAST, 6); pi.channel = 0; pi.encrypt = false;
  esp_now_add_peer(&pi);
  if (!syncQ) syncQ = xQueueCreate(16, sizeof(SyncIn));
  syncUp = true; syHeardAt = millis();
}
void syncLines(bool sh, bool fo) {
  if (!isLeader() || (sh == sySh && fo == syFo)) return;
  if (sh && !sySh) syShots++;
  sySh = sh; syFo = fo;
  sySend(SY_LINES, 2);
}
void syncMovie(bool on) {                             // MOVIE 1/0: this camera, and all followers when leading
  if (usbOn && cam::link() == cam::READY) cam::post(cam::OP_MOVIE, 0, on ? 1 : 0);
  if (isLeader()) { syMov = on; sySend(SY_MOVIE, 2); }
}
void followLines(const SyncPkt &p) {
  if (p.sh && !fwSh) {
    if (usbActive() && p.bulb && cam::prop(cam::MODE) != 4 && cam::prop(cam::TV) != cam::BULB_CODE) cam::post(cam::OP_BULB, 0, 1);
    syShots++; flash(60);
  }
  fwSh = p.sh;
  lines(p.sh, p.fo);
}
void serviceSync() {
  if (!syncUp) return;
  uint32_t now = millis();
  SyncIn in;
  while (xQueueReceive(syncQ, &in, 0) == pdTRUE) {
    const SyncPkt &p = in.p;
    if (isFollower() && (p.type == SY_LINES || p.type == SY_MOVIE || p.type == SY_HEART)) {
      syHeardAt = now; lastActivity = now;
      if (p.seq == syLastSeq) continue;              // second copy
      syLastSeq = p.seq;
      if (p.type == SY_LINES) followLines(p);
      else if (p.type == SY_HEART && !p.sh && (fwSh || syFo)) followLines(p);   // a lost release
      if (p.type == SY_MOVIE || p.type == SY_HEART) {
        if (p.mov != syMov && usbOn && cam::link() == cam::READY) { cam::post(cam::OP_MOVIE, 0, p.mov); }
        if (usbOn && cam::link() == cam::READY) syMov = p.mov;
      }
      syFo = p.fo;
    } else if (isLeader() && p.type == SY_STAT) {
      int k = -1;
      for (int i = 0; i < peerN; i++) if (!memcmp(peers[i].mac, in.mac, 6)) k = i;
      if (k < 0 && peerN < 4) { k = peerN++; memcpy(peers[k].mac, in.mac, 6); }
      if (k >= 0) { peers[k].pct = p.pct; peers[k].usb = p.usb; peers[k].shots = p.shots; peers[k].seen = now; }
    } else if (isLeader() && p.type == SY_TOGGLE) {
      if (p.seq == syLastSeq) continue;
      syLastSeq = p.seq;
      if (mKind) cancelManual(); else if (programActive()) stopProgram(); else startProgram();
      flash(300);
    }
  }
  if (isLeader() && now - syLastHeart > 500) { syLastHeart = now; sySend(SY_HEART); }
  if (isFollower()) {
    if (now - syLastHeart > 1000) { syLastHeart = now; sySend(SY_STAT); }
    if (now - syHeardAt > 3000 && now - syHop > 400) {   // leader not heard: try the next channel
      syHop = now; syCh = syCh % 13 + 1; esp_wifi_set_channel(syCh, WIFI_SECOND_CHAN_NONE);
      if (fwSh) { fwSh = false; lines(false, false); }  // never leave a shutter held
    }
  }
}

// ---------------- status ----------------
uint32_t lastStatus = 0;
void sendStatus() {
  JsonDocument d;
  d["t"] = "status";
  const char *names[] = {"idle", "wait", "run", "done", "low"};
  d["state"] = (busy() && state == RUNNING) || (mKind && shutterOpen()) ? "expose" : (mKind ? "remote" : names[state]);
  if (mKind) {
    d["mk"] = mNames[mKind];
    if (!mStarted) { int32_t cd = (int32_t)(mAt - millis()); d["cd"] = cd > 0 ? cd / 1000.0f : 0; }
    if (shutterOpen()) { d["el"] = (millis() - exposeStartMs) / 1000.0f; if (mKind != 3) d["len"] = exposeLenMs / 1000.0f; }
    if (mKind == 4) d["bn"] = mLeft;
  }
  d["frame"] = frame; d["frames"] = S.frames;
  if (!isnan(lastExposure)) d["exp"] = lastExposure; else d["exp"] = nullptr;
  if (state == WAITING || state == RUNNING) {
    int32_t n = (int32_t)(nextShotMs - millis()); d["next"] = n > 0 ? n / 1000.0f : 0;
    if (S.frames) d["left"] = (S.frames - frame) * S.interval;
  }
  float v = battVolts(); d["pct"] = battPercent(v); d["v"] = v;
  const char *ln[] = {"off", "wait", "ok", "err"};
  d["usb"] = usbOn ? ln[cam::link()] : "off";
  d["trig"] = S.trig;
  d["via"] = S.link;
  if (S.role != "solo") {
    d["role"] = S.role; d["grp"] = S.group; d["sync"] = syncUp;
    if (isFollower()) { d["lead"] = millis() - syHeardAt < 3000; d["shots"] = syShots; }
    if (isLeader()) {
      JsonArray a = d["peers"].to<JsonArray>();
      for (int i = 0; i < peerN; i++) {
        JsonObject o = a.add<JsonObject>();
        char id[6]; snprintf(id, sizeof(id), "%02X%02X", peers[i].mac[4], peers[i].mac[5]); o["id"] = id;
        o["pct"] = peers[i].pct; o["usb"] = peers[i].usb; o["n"] = peers[i].shots;
        o["ok"] = millis() - peers[i].seen < 3000;
      }
    }
  }
  if (syMov || cam::movie()) d["mov"] = true;
  if (usbOn) {
    d["cam"] = cam::model();
    if (cam::wifi()) { d["ip"] = cam::camIp(); d["rssi"] = cam::rssi(); }
    else {
    d["udev"] = cam::devices();
    char hx[12]; snprintf(hx, sizeof(hx), "%08lx", (unsigned long)cam::reg(0)); d["hprt"] = hx;
    snprintf(hx, sizeof(hx), "%08lx", (unsigned long)cam::reg(1)); d["phy"] = hx;
    snprintf(hx, sizeof(hx), "%08lx", (unsigned long)cam::reg(2)); d["wrap"] = hx;
    snprintf(hx, sizeof(hx), "%08lx", (unsigned long)cam::reg(3)); d["usj"] = hx;
    }
    if (cam::lastErr()[0]) d["uerr"] = cam::lastErr();
    int tv = cam::prop(cam::TV), av = cam::prop(cam::AV), iso = cam::prop(cam::ISO), md = cam::prop(cam::MODE);
    if (tv >= 0) d["tv"] = tv; if (av >= 0) d["av"] = av; if (iso >= 0) d["iso"] = iso; if (md >= 0) d["md"] = md;
    if (cam::oldRelease()) d["oldrel"] = true;
    float br = cam::brightness(); if (br >= 0) d["br"] = roundf(br * 10) / 10;
    if (S.mode == "hdr" && S.hMethod == "auto") {       // auto HDR: photos in this set, % blown, % dark
      d["hn"] = ahCount; if (ahBlown >= 0) { d["hb"] = roundf(ahBlown * 10) / 10; d["hd"] = roundf(ahDark * 10) / 10; }
    }
    if (S.mode == "auto") {
      d["tgt"] = roundf(autoTarget() * 10) / 10;
      if (!isnan(autoErr)) d["aerr"] = roundf(autoErr * 100) / 100;
      float alt = sunAltNow(); if (!isnan(alt)) d["alt"] = roundf(alt * 10) / 10;
      if (cam::limitHit()) d["alim"] = cam::limitHit();
    }
    d["fpos"] = focusPos;
    if (fStart != INT32_MIN) d["fstart"] = fStart;
    if (fEnd != INT32_MIN) d["fend"] = fEnd;
    if (cam::lensAnswer()) { char hx[8]; snprintf(hx, sizeof(hx), "%04x", cam::lensAnswer()); d["lens"] = hx; }
    if (cam::liveView()) d["lv"] = true;
    if (seqIsStack) { d["stk"] = true; d["frame"] = seqFrame; d["frames"] = seqFrames; }
  }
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
  S.trig = j["trig"] | S.trig; S.focusHold = j["focus"]["hold"] | S.focusHold;
  S.hFrames = j["hdr"]["frames"] | S.hFrames; S.hEv = j["hdr"]["ev"] | S.hEv;
  S.hMax = constrain((int)(j["hdr"]["max"] | S.hMax), 2, 9);
  S.fSize = constrain((int)(j["stack"]["size"] | S.fSize), 1, 3); S.fPer = max(1, (int)(j["stack"]["per"] | S.fPer));
  S.fN = max(0, (int)(j["stack"]["frames"] | S.fN));
  S.fSettle = j["stack"]["settle"] | S.fSettle;
  S.link = j["link"] | S.link;
  S.role = j["sync"]["role"] | S.role; S.group = constrain((int)(j["sync"]["group"] | S.group), 1, 9);
  S.wSsid = j["wifi"]["ssid"] | S.wSsid; S.wPass = j["wifi"]["pass"] | S.wPass; S.wIp = j["wifi"]["ip"] | S.wIp;
  JsonVariant a = j["auto"];
  if (!a.isNull()) {
    S.aDay = a["day"] | S.aDay; S.aNight = a["night"] | S.aNight; S.aSun = a["sun"] | S.aSun;
    if (a["lat"].is<float>()) S.aLat = a["lat"]; if (a["lon"].is<float>()) S.aLon = a["lon"];
    S.aMaxTv = a["maxTv"] | S.aMaxTv; S.aMaxIso = a["maxIso"] | S.aMaxIso; S.aAvFixed = a["avFixed"] | S.aAvFixed;
    S.aAvWide = a["avWide"] | S.aAvWide; S.aStep = constrain((int)(a["step"] | S.aStep), 1, 3);
  }
  if (j["hdr"]["list"].is<JsonArray>()) { S.hCount = 0; for (float e : j["hdr"]["list"].as<JsonArray>()) if (S.hCount < 9) S.hList[S.hCount++] = e; }
  // sanity limits
  S.interval = max(S.interval, 0.5f); S.pulse = constrain(S.pulse, 30, 2000); S.minGap = max(S.minGap, 0.3f);
  S.rStart = max(S.rStart, 0.01f); S.rEnd = max(S.rEnd, 0.01f); S.rLen = max(S.rLen, 1.0f);
}
// merge a partial SET into the saved settings, so a small SET (e.g. {"trig":"usb"}) keeps the rest
void mergeJson(JsonVariant dst, JsonVariantConst src) {
  if (src.is<JsonObjectConst>() && dst.is<JsonObject>()) {
    for (JsonPairConst kv : src.as<JsonObjectConst>()) {
      if (kv.value().is<JsonObjectConst>() && dst[kv.key()].is<JsonObject>()) mergeJson(dst[kv.key()], kv.value());
      else dst[kv.key()] = kv.value();
    }
  }
}
void saveSettings(const String &json) {
  JsonDocument old, add;
  if (deserializeJson(old, prefs.getString("cfg", "{}")) || !old.is<JsonObject>()) old.to<JsonObject>();
  if (deserializeJson(add, json)) return;
  mergeJson(old.as<JsonVariant>(), add.as<JsonVariantConst>());
  String out; serializeJson(old, out); prefs.putString("cfg", out);
}
void loadSettings() {
  String js = prefs.getString("cfg", "");
  if (js.length()) { JsonDocument j; if (!deserializeJson(j, js)) applyJson(j); }
}

// ---------------- commands ----------------
void handleLine(String line) {
  line.trim(); if (!line.length()) return;
  int sp = line.indexOf(' '); String cmd = sp < 0 ? line : line.substring(0, sp); String arg = sp < 0 ? "" : line.substring(sp + 1);
  cmd.toUpperCase();
  if (cmd == "SET") { JsonDocument j; if (deserializeJson(j, arg)) { bleSend("{\"t\":\"err\",\"msg\":\"bad json\"}"); return; }
    String oldRole = S.role; applyJson(j); saveSettings(arg);
    if (S.role != oldRole && (syncUp || S.role == "solo")) { sendStatus(); delay(200); ESP.restart(); }   // a role change starts clean
    syncBegin(); sendStatus(); }
  else if (cmd == "START") { if (state != LOWBATT) startProgram(); sendStatus(); }
  else if (cmd == "STOP") { stopProgram(); sendStatus(); }
  else if (cmd == "SHOT") {                       // SHOT [delay s]  (no arg while a program runs = old test shot)
    if (arg.length()) startManual(1, arg.toFloat());   // remote shot (camera pulse)
    else if (!busy()) buildShot(); }                    // test shot with the current program settings
  else if (cmd == "BULB") {                       // BULB <seconds> [delay s]
    int s2 = arg.indexOf(' '); float sec = arg.substring(0, s2 < 0 ? arg.length() : s2).toFloat();
    float dl = s2 < 0 ? 0 : arg.substring(s2 + 1).toFloat();
    if (sec >= 0.05f) { mBulb = sec; startManual(2, dl); } }
  else if (cmd == "OPEN") startManual(3, arg.toFloat());
  else if (cmd == "CLOSE") { if (mKind == 3 || mKind == 2) cancelManual(); }
  else if (cmd == "BURST") {                      // BURST <count> <gap s>
    int s2 = arg.indexOf(' '); int n = arg.substring(0, s2 < 0 ? arg.length() : s2).toInt();
    float g = s2 < 0 ? 1 : arg.substring(s2 + 1).toFloat();
    if (n > 0) { mLeft = min(n, 999); mGap = max(g, 0.3f); startManual(4, 0); } }
  else if (cmd == "FOCUS") {                      // FOCUS | FOCUS ON | FOCUS OFF
    String a = arg; a.toUpperCase();
    if (a == "ON") startManual(5, 0);
    else if (a == "OFF") { if (mKind == 5) cancelManual(); }
    else if (!busy()) { stepCount = 0; addStep(false, true, S.focusMs); runSteps(); } }
  else if (cmd == "TIME") { int s2 = arg.indexOf(' '); epochAtSync = (uint32_t)strtoul(arg.substring(0, s2 < 0 ? arg.length() : s2).c_str(), nullptr, 10); msAtSync = millis(); }
  else if (cmd == "GET") sendStatus();
  else if (cmd == "INFO") sendInfo();
  else if (cmd == "LOG") { JsonDocument d; d["t"] = "log"; d["text"] = cam::logText(); String o; serializeJson(d, o); bleSend(o); }
  else if (cmd == "LENS") {                         // LENS <n> : n steps, + far / - near (size from settings)
    if (usbOn && cam::link() == cam::READY && !seqOn) { int n = arg.toInt(); if (n) { cam::post(cam::OP_LENS, S.fSize, n); focusPos += n; } } }
  else if (cmd == "MOVIE") { syncMovie(arg.toInt() != 0); sendStatus(); }
  else if (cmd == "LV") { if (usbOn) cam::post(cam::OP_LV, 0, arg.toInt() ? 1 : 0); }
  else if (cmd == "STACK") {                        // STACK START | END | CLEAR | GO
    String a = arg; a.toUpperCase();
    if (a == "START") fStart = focusPos; else if (a == "END") fEnd = focusPos;
    else if (a == "CLEAR") { fStart = fEnd = INT32_MIN; focusPos = 0; }
    else if (a == "GO") { String e = stackGo(); if (e.length()) bleSend("{\"t\":\"err\",\"msg\":\"" + e + "\"}"); }
    sendStatus(); }
  else if (cmd == "USB") {                           // USB 1 = camera control on (over S.link), USB 0 = off (restarts)
    if (arg.toInt() == 1) usbStart(); else if (usbOn) { sendStatus(); usbStop(); }
    sendStatus(); }
  else if (cmd == "CAM") {                           // CAM TV|AV|ISO +n | -n | =code
    int s2 = arg.indexOf(' '); String what = arg.substring(0, s2 < 0 ? arg.length() : s2); what.toUpperCase();
    String v = s2 < 0 ? "" : arg.substring(s2 + 1); v.trim();
    uint32_t pc = what == "TV" ? cam::TV : what == "AV" ? cam::AV : what == "ISO" ? cam::ISO : 0;
    if (what == "BULB") cam::post(cam::OP_BULB, 0, 1);
    else if (what == "M") cam::post(cam::OP_BULB, 0, 0);
    else if (pc && v.length()) {
      if (v[0] == '=') cam::post(cam::OP_SET, pc, (int32_t)strtol(v.c_str() + 1, nullptr, 0));
      else cam::post(cam::OP_STEP, pc, v.toInt());
    } }
}

// ---------------- button + LED ----------------
uint32_t btnDownAt = 0; bool btnWasDown = false; bool ignoreRelease = false; uint32_t lastRelease = 0; int pendingClicks = 0;
uint32_t ledUntil = 0; uint32_t lastBeat = 0; uint32_t lastActivity = 0;
void flash(uint32_t ms) { digitalWrite(PIN_LED, HIGH); ledUntil = millis() + ms; }

void goToSleep() {
  abortSteps(); digitalWrite(PIN_LED, LOW); digitalWrite(PIN_BOOST, LOW); digitalWrite(PIN_CHG, HIGH);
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
    if (pendingClicks >= 3) { if (!usbOn) usbStart(); flash(600); }                                  // triple click = camera link on
    else if (pendingClicks == 1 && isFollower()) { sySend(SY_TOGGLE, 3); flash(300); }                // follower: start/stop the whole group
    else if (pendingClicks == 1) { if (mKind) cancelManual(); else if (programActive()) stopProgram(); else startProgram(); flash(300); }
    else { if (!busy() && !programActive()) startManual(1, 0); flash(80); }                          // double click = test shot
    pendingClicks = 0; if (bleConnected) sendStatus();
  }
}

void serviceLed() {
  uint32_t now = millis();
  if (ledUntil && (int32_t)(now - ledUntil) >= 0) { digitalWrite(PIN_LED, LOW); ledUntil = 0; }
  if (shutterOpen()) digitalWrite(PIN_LED, HIGH);                     // on while exposing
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
  pinMode(PIN_BOOST, OUTPUT); digitalWrite(PIN_BOOST, LOW);          // camera USB power off until "USB 1"
  pinMode(PIN_CHG, OUTPUT); digitalWrite(PIN_CHG, HIGH);             // normal charging
  pinMode(PIN_BUTTON, INPUT_PULLUP); delay(5);
  if (digitalRead(PIN_BUTTON) == LOW) { btnWasDown = true; btnDownAt = millis(); ignoreRelease = true; }
  analogReadResolution(12); analogSetPinAttenuation(PIN_BATT, ADC_11db);
  Serial.begin(115200); Serial.setTimeout(50);
  prefs.begin("horizon", false); loadSettings(); loadGuid();

  ble.onConnect([](const BLEConnInfo &) { bleConnected = true; });
  ble.onDisconnect([](const BLEConnInfo &, uint8_t) { bleConnected = false; });
  ble.begin("Horizon Mini");
  syncBegin();          // advertises NUS, re-advertises after disconnect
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
  if (!usbOn && Serial.available()) { String l = Serial.readStringUntil('\n'); handleLine(l); lastActivity = millis(); }

  serviceSteps();
  serviceManual();
  serviceProgram();
  serviceAuto();
  serviceSeq();
  serviceAutoHdr();
  serviceSync();
  if (seqIsStack && !seqOn && state == RUNNING) { state = DONE; seqIsStack = false; }
  serviceButton();
  serviceLed();

  uint32_t now = millis();
  if (bleConnected && now - lastStatus > (mKind ? 500UL : 1000UL)) { lastStatus = now; sendStatus(); }
  if (state == WAITING || state == RUNNING || busy() || mKind || usbOn) lastActivity = now;
  // battery protection
  static uint32_t lastBattCheck = 0;
  if (now - lastBattCheck > 10000) { lastBattCheck = now; float v = battVolts(); if (v > 2.5 && v < 3.30 && state != LOWBATT) { stopProgram(); state = LOWBATT; }
    else if (state == LOWBATT && v > 3.60) state = IDLE; }
  // auto sleep after 10 min idle and not connected
  if (!bleConnected && now - lastActivity > 600000UL) goToSleep();
  delay(2);
}
