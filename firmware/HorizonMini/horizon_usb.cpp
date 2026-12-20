// Horizon Mini - USB camera control (Canon EOS over PTP), stage 2
//
// Same Canon commands as Lumen Ramp's Ptp.kt (proven on the 80D):
//   OpenSession 0x1002, SetRemoteMode 0x9114(1), SetEventMode 0x9115(1),
//   GetEvent 0x9116, SetPropValueEx 0x9110 [12, prop, value],
//   RemoteReleaseOn 0x9128(3) / RemoteReleaseOff 0x9129(3), old bodies: RemoteRelease 0x910F.
//
// Three FreeRTOS tasks: USB library events, client events (runs transfer callbacks),
// and the camera worker that runs PTP transactions one at a time from a queue.

#include "horizon_usb.h"
#include "usb/usb_host.h"
#include "usb/usb_helpers.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <esp_heap_caps.h>
#include "esp_log.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/usb_wrap_reg.h"
#include "soc/usb_serial_jtag_reg.h"
#include "esp32s3/rom/tjpgd.h"
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>

namespace cam {

// ---------------- shared state ----------------
static volatile Link linkState = OFF;
static char modelStr[40] = "";
static char errStr[48] = "";
static volatile bool oldRel = false;

struct PropSlot { uint32_t code; volatile int value; int list[64]; volatile int count; };
static PropSlot slots[4] = { {AV, -1, {0}, 0}, {TV, -1, {0}, 0}, {ISO, -1, {0}, 0}, {MODE, -1, {0}, 0} };
static PropSlot *slot(uint32_t code) { for (auto &s : slots) if (s.code == code) return &s; return nullptr; }

struct Cmd { int op; uint32_t a; int32_t b; };
static QueueHandle_t q = nullptr;

// ---------------- USB plumbing ----------------
static usb_host_client_handle_t client = nullptr;
static usb_device_handle_t dev = nullptr;
static volatile uint8_t newAddr = 0;
static volatile bool gone = false;
static uint8_t epIn = 0, epOut = 0, intfNum = 0;
static uint16_t mpsOut = 64;
static usb_transfer_t *xin = nullptr, *xout = nullptr;
static SemaphoreHandle_t doneSem = nullptr;
static const int XIN_SIZE = 4096;

int devices();
static void setErr(const char *e) { strncpy(errStr, e, sizeof(errStr) - 1); }

static void clientCb(const usb_host_client_event_msg_t *m, void *) {
  if (m->event == USB_HOST_CLIENT_EVENT_NEW_DEV) newAddr = m->new_dev.address;
  else if (m->event == USB_HOST_CLIENT_EVENT_DEV_GONE) gone = true;
}
static void xferCb(usb_transfer_t *) { xSemaphoreGive(doneSem); }

static void libTask(void *) {
  for (;;) {
    uint32_t flags = 0;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
    if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) usb_host_device_free_all();
  }
}
static void clientTask(void *) { for (;;) usb_host_client_handle_events(client, portMAX_DELAY); }

static bool xfer(usb_transfer_t *t, uint32_t toMs) {
  xSemaphoreTake(doneSem, 0);
  if (usb_host_transfer_submit(t) != ESP_OK) return false;
  if (xSemaphoreTake(doneSem, pdMS_TO_TICKS(toMs)) != pdTRUE) {
    usb_host_endpoint_halt(dev, t->bEndpointAddress);
    usb_host_endpoint_flush(dev, t->bEndpointAddress);
    usb_host_endpoint_clear(dev, t->bEndpointAddress);
    xSemaphoreTake(doneSem, pdMS_TO_TICKS(500));
    setErr("USB timeout");
    return false;
  }
  if (t->status != USB_TRANSFER_STATUS_COMPLETED) { setErr("USB transfer error"); return false; }
  return true;
}

static bool bulkOut(const uint8_t *d, int n) {
  memcpy(xout->data_buffer, d, n);
  xout->num_bytes = n;
  xout->flags = (n % mpsOut == 0) ? USB_TRANSFER_FLAG_ZERO_PACK : 0;
  return xfer(xout, 3000);
}

// byte stream over bulk IN (a container may span several transfers)
static int rlen = 0, rpos = 0;
static bool readBytes(uint8_t *dst, int n, uint32_t toMs) {
  while (n > 0) {
    if (rpos >= rlen) {
      xin->num_bytes = XIN_SIZE;
      if (!xfer(xin, toMs)) { rlen = rpos = 0; return false; }
      rlen = xin->actual_num_bytes; rpos = 0;
      continue;                                   // zero-length packets are skipped
    }
    int k = min(n, rlen - rpos);
    if (dst) { memcpy(dst, xin->data_buffer + rpos, k); dst += k; }
    rpos += k; n -= k;
  }
  return true;
}

// ---------------- PTP ----------------
static inline void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static inline void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static inline uint16_t get16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static inline uint32_t get32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

static uint32_t tid = 0;
static uint8_t *dataBuf = nullptr;
static int dataMax = 0, dataLen = 0;
static int fails = 0;
static volatile uint32_t newObj = 0;              // handle of the latest photo written to the card

// ---------------- brightness of a photo (thumbnail average) ----------------
static volatile float brightPct = -1; static volatile uint32_t brightSeq = 0;
static volatile bool measureOn = true;
struct JpgIn { const uint8_t *p; int n, pos; uint64_t sum; uint32_t cnt; };
static UINT jIn(JDEC *jd, BYTE *buf, UINT n) {
  JpgIn *d = (JpgIn *)jd->device;
  int k = min((int)n, d->n - d->pos);
  if (buf) memcpy(buf, d->p + d->pos, k);
  d->pos += k; return k;
}
static UINT jOut(JDEC *jd, void *bmp, JRECT *r) {
  JpgIn *d = (JpgIn *)jd->device;
  const uint8_t *px = (const uint8_t *)bmp;
  int n = (r->right - r->left + 1) * (r->bottom - r->top + 1);
  for (int i = 0; i < n; i++, px += 3) { d->sum += (299u * px[0] + 587u * px[1] + 114u * px[2]); d->cnt++; }
  return 1;
}
static float jpegMean(const uint8_t *p, int n) {
  // find the JPEG start (thumbnails may have a small header)
  int s0 = 0; while (s0 + 1 < n && !(p[s0] == 0xFF && p[s0 + 1] == 0xD8)) s0++;
  if (s0 + 1 >= n) return -1;
  static uint8_t pool[3500];
  JDEC jd; JpgIn d{p + s0, n - s0, 0, 0, 0};
  if (jd_prepare(&jd, jIn, pool, sizeof(pool), &d) != JDR_OK) return -1;
  BYTE scale = 0; while (scale < 3 && ((jd.width >> (scale + 1)) >= 40)) scale++;     // ~40+ px wide is plenty for an average
  if (jd_decomp(&jd, jOut, scale) != JDR_OK || !d.cnt) return -1;
  return (float)d.sum / d.cnt / 1000.0f / 255.0f * 100.0f;                         // 0..100 %
}
// ---------------- auto HDR: blown / dark share of a photo ----------------
#include "hdr_logic.h"
static volatile bool toneOn = false;
static volatile float blown = -1, dark = -1;
struct ToneIn { JpgIn in; ToneCount t; };           // JpgIn must stay first (jIn uses it)
static UINT jTone(JDEC *jd, void *bmp, JRECT *r) {
  ToneIn *d = (ToneIn *)jd->device;
  const uint8_t *px = (const uint8_t *)bmp;
  for (int y = r->top; y <= r->bottom; y++)
    for (int x = r->left; x <= r->right; x++, px += 3) d->t.add(y, px[0], px[1], px[2]);
  return 1;
}
static bool jpegTones(const uint8_t *p, int n) {
  int s0 = 0; while (s0 + 1 < n && !(p[s0] == 0xFF && p[s0 + 1] == 0xD8)) s0++;
  if (s0 + 1 >= n) return false;
  static uint8_t pool[3500];
  JDEC jd; ToneIn d{{p + s0, n - s0, 0, 0, 0}, {}};
  if (jd_prepare(&jd, jIn, pool, sizeof(pool), &d) != JDR_OK) return false;
  d.t.begin(jd.width, jd.height);
  if (jd_decomp(&jd, jTone, 0) != JDR_OK || !d.t.n) return false;   // full size: small bright spots count
  blown = d.t.blownPct(); dark = d.t.darkPct();
  return true;
}
// ---------------- auto-ramp exposure steps ----------------
static Limits lim = {20.0f, 3200, true, 2.8f, -1};
static int nextVal(uint32_t prop, int cur, int dir);


// ---------------- Wi-Fi transport (Canon PTP/IP, the "EOS Utility" remote) ----------------
// Same PTP operations as over USB, wrapped in PTP/IP packets on TCP 15740:
//   6 Operation Request, 7 Operation Response, 9 Start Data, 10 Data, 12 End Data,
//   13 Probe Request -> answer 14 Probe Response.
static volatile bool viaWifi = false;
static WiFiClient cmdSock, evtSock;
static char wSsid[33] = "", wPass[65] = "", wIp[16] = "";
static uint8_t wGuid[16];
static char camIpStr[16] = "";
static const char *CLIENT_NAME = "Horizon Mini";

static void answerProbes() {                      // the camera checks we are alive on the event socket
  while (evtSock.connected() && evtSock.available() >= 8) {
    uint8_t h[8]; evtSock.read(h, 8);
    uint32_t L = get32(h), type = get32(h + 4);
    uint8_t junk[64]; int rest = (int)L - 8;
    while (rest > 0) { int k = evtSock.read(junk, min(rest, 64)); if (k <= 0) break; rest -= k; }
    if (type == 13) { uint8_t r[8]; put32(r, 8); put32(r + 4, 14); evtSock.write(r, 8); }
  }
}
static bool sockRead(WiFiClient &s, uint8_t *dst, int n, uint32_t toMs) {
  uint32_t t0 = millis(); uint8_t junk[128];
  while (n > 0) {
    int a = s.available();
    if (a <= 0) {
      if (!s.connected()) { setErr("Wi-Fi link closed"); return false; }
      if (millis() - t0 > toMs) { setErr("Wi-Fi timeout"); return false; }
      answerProbes(); vTaskDelay(1); continue;
    }
    int k = dst ? s.read(dst, min(n, a)) : s.read(junk, min(min(n, a), (int)sizeof(junk)));
    if (k <= 0) continue;
    if (dst) dst += k;
    n -= k; t0 = millis();
  }
  return true;
}
static bool sockWrite(const uint8_t *d, int n) { return cmdSock.write(d, n) == (size_t)n; }

static uint16_t txnIp(uint16_t op, const uint32_t *par, int np, const uint8_t *out, int outLen, uint32_t toMs) {
  uint8_t c[40]; uint32_t t = ++tid;
  int len = 18 + 4 * np;
  put32(c, len); put32(c + 4, 6); put32(c + 8, out ? 2 : 1); put16(c + 12, op); put32(c + 14, t);
  for (int i = 0; i < np; i++) put32(c + 18 + 4 * i, par[i]);
  if (!sockWrite(c, len)) { setErr("Wi-Fi send failed"); return 0; }
  if (out) {
    uint8_t sd[20]; put32(sd, 20); put32(sd + 4, 9); put32(sd + 8, t); put32(sd + 12, outLen); put32(sd + 16, 0);
    uint8_t ed[80]; put32(ed, 12 + outLen); put32(ed + 4, 12); put32(ed + 8, t); memcpy(ed + 12, out, outLen);
    if (!sockWrite(sd, 20) || !sockWrite(ed, 12 + outLen)) { setErr("Wi-Fi send failed"); return 0; }
  }
  dataLen = 0;
  for (int guard = 0; guard < 4000; guard++) {
    uint8_t h[8];
    if (!sockRead(cmdSock, h, 8, toMs)) return 0;
    uint32_t L = get32(h), type = get32(h + 4);
    if (L < 8 || L > 16 * 1024 * 1024) { setErr("bad PTP/IP packet"); return 0; }
    int body = L - 8;
    if (type == 7) {                              // response: code u16, transaction u32, params
      uint8_t r[6]; if (body < 6 || !sockRead(cmdSock, r, 6, toMs)) return 0;
      if (body > 6 && !sockRead(cmdSock, nullptr, body - 6, toMs)) return 0;
      return get16(r);
    } else if (type == 10 || type == 12) {        // data chunk: transaction u32, payload
      if (body < 4 || !sockRead(cmdSock, nullptr, 4, toMs)) return 0;
      int pay = body - 4, keep = max(0, min(pay, dataMax - dataLen));
      if (keep && !sockRead(cmdSock, dataBuf + dataLen, keep, toMs)) return 0;
      if (pay > keep && !sockRead(cmdSock, nullptr, pay - keep, toMs)) return 0;
      dataLen += keep;
    } else if (type == 13) {                      // probe on the command socket
      if (body && !sockRead(cmdSock, nullptr, body, toMs)) return 0;
      uint8_t r[8]; put32(r, 8); put32(r + 4, 14); sockWrite(r, 8);
    } else if (body > 0 && !sockRead(cmdSock, nullptr, body, toMs)) return 0;   // 9 start data and others
  }
  return 0;
}

// one transaction: command, optional data out, optional data in, response. Returns response code or 0.
static uint16_t txn(uint16_t op, const uint32_t *par, int np, const uint8_t *out = nullptr, int outLen = 0, uint32_t toMs = 4000) {
  if (viaWifi) return txnIp(op, par, np, out, outLen, toMs);
  uint8_t c[32];
  int len = 12 + 4 * np;
  put32(c, len); put16(c + 4, 1); put16(c + 6, op); put32(c + 8, ++tid);
  for (int i = 0; i < np; i++) put32(c + 12 + 4 * i, par[i]);
  rlen = rpos = 0;
  if (!bulkOut(c, len)) return 0;
  if (out) {
    uint8_t d[64];
    int l = 12 + outLen;
    put32(d, l); put16(d + 4, 2); put16(d + 6, op); put32(d + 8, tid);
    memcpy(d + 12, out, outLen);
    if (!bulkOut(d, l)) return 0;
  }
  dataLen = 0;
  for (int guard = 0; guard < 4; guard++) {
    uint8_t h[12];
    if (!readBytes(h, 12, toMs)) return 0;
    uint32_t L = get32(h); uint16_t type = get16(h + 4), code = get16(h + 6);
    if (L < 12) { setErr("bad PTP header"); return 0; }
    int body = L - 12;
    if (type == 2) {                              // data phase
      int keep = min(body, dataMax);
      if (!readBytes(dataBuf, keep, toMs)) return 0;
      if (body > keep && !readBytes(nullptr, body - keep, toMs)) return 0;
      dataLen = keep;
    } else if (type == 3) {                       // response
      if (body > 0 && !readBytes(nullptr, body, toMs)) return 0;
      return code;
    } else if (body > 0 && !readBytes(nullptr, body, toMs)) return 0;
  }
  return 0;
}
static uint16_t txn1(uint16_t op, uint32_t p) { return txn(op, &p, 1); }

static void parseEvents() {
  int pos = 0;
  while (pos + 8 <= dataLen) {
    uint32_t size = get32(dataBuf + pos), type = get32(dataBuf + pos + 4);
    if (size < 8 || type == 0 || pos + (int)size > dataLen) break;
    if (type == 0xC189 && size >= 16) {           // property value changed
      PropSlot *s = slot(get32(dataBuf + pos + 8));
      if (s) s->value = (int)get32(dataBuf + pos + 12);
    } else if (type == 0xC181 && size >= 12) {   // new photo on the card
      newObj = get32(dataBuf + pos + 8);
    } else if (type == 0xC18A && size >= 20) {    // allowed values list
      PropSlot *s = slot(get32(dataBuf + pos + 8));
      uint32_t cnt = get32(dataBuf + pos + 16);
      if (s && 20 + cnt * 4 <= size) {
        int n = min((int)cnt, 64);
        for (int i = 0; i < n; i++) s->list[i] = (int)get32(dataBuf + pos + 20 + 4 * i);
        s->count = n;
      }
    }
    pos += size;
  }
}

static bool poll() {
  uint16_t r = txn(0x9116, nullptr, 0);
  if (r != 0x2001) return false;
  parseEvents();
  return true;
}

static uint16_t setProp(uint32_t prop, uint32_t value) {
  uint8_t p[12]; put32(p, 12); put32(p + 4, prop); put32(p + 8, value);
  return txn(0x9110, nullptr, 0, p, 12);
}

// default 1/3-stop ladders when the camera has not sent its list yet
static int ladderNext(uint32_t prop, int cur, int dir) {
  static const int iso[] = {0x48, 0x4B, 0x4D, 0x50, 0x53, 0x55, 0x58, 0x5B, 0x5D, 0x60, 0x63,
                            0x65, 0x68, 0x6B, 0x6D, 0x70, 0x73, 0x75, 0x78, 0x7B, 0x7D, 0x80};
  if (prop == ISO) {
    int n = sizeof(iso) / sizeof(iso[0]), i = 0;
    while (i < n && iso[i] < cur) i++;
    i = constrain(i + dir, 0, n - 1);
    return iso[i];
  }
  int lo = prop == TV ? 0x10 : 0x08, hi = prop == TV ? 0x98 : 0x58;
  int lad[64], n = 0, c = lo, k = 0;
  while (c <= hi && n < 64) { lad[n++] = c; c += (k % 3 == 1) ? 2 : 3; k++; }
  int i = 0;
  while (i < n && lad[i] < cur) i++;
  i = constrain(i + dir, 0, n - 1);
  return lad[i];
}

static void measure(uint32_t handle) {
  uint16_t r = txn(0x100A, &handle, 1, nullptr, 0, 8000);   // GetThumb
  if (r != 0x2001 || dataLen < 100) { setErr("no thumbnail"); return; }
  float m = jpegMean(dataBuf, dataLen);
  if (m < 0) { setErr("thumbnail decode failed"); return; }
  if (toneOn && !jpegTones(dataBuf, dataLen)) { setErr("thumbnail decode failed"); return; }
  brightPct = m; brightSeq++;
}

static int nextVal(uint32_t prop, int cur, int dir) {   // dir in code space: +1 = higher code
  PropSlot *s = slot(prop);
  if (s && s->count > 1) {
    int best = -1;
    for (int i = 0; i < s->count; i++) {
      int v = s->list[i];
      if (prop == TV && v == BULB_CODE) continue;
      if (prop == ISO && v == 0) continue;
      if ((dir > 0 && v > cur) || (dir < 0 && v < cur))
        if (best < 0 || abs(v - cur) < abs(best - cur)) best = v;
    }
    return best < 0 ? cur : best;
  }
  return ladderNext(prop, cur, dir);
}
static float tvSec(int c) { return powf(2.0f, (0x38 - c) / 8.0f); }
static float avF(int c) { return powf(2.0f, (c - 8) / 16.0f); }
static int isoVal(int c) { return (int)lroundf(100.0f * powf(2.0f, (c - 0x48) / 8.0f)); }

// one 1/3-stop change: +1 brighter, -1 darker, following the priority order and the limits
static bool adjustOne(int sign) {
  PropSlot *tv = slot(TV), *av = slot(AV), *iso = slot(ISO);
  if (!tv || tv->value < 0 || !iso || iso->value < 0) return false;
  if (sign > 0) {
    if (!lim.avFixed && av && av->value > 0) {                         // 1. open the aperture (up to the widest allowed)
      int n = nextVal(AV, av->value, -1);
      if (n != av->value && avF(n) >= lim.avWide - 0.05f && setProp(AV, n) == 0x2001) { av->value = n; return true; }
    }
    int n = nextVal(TV, tv->value, -1);                                // 2. longer shutter
    if (n != tv->value && tvSec(n) <= lim.maxTv * 1.06f && setProp(TV, n) == 0x2001) { tv->value = n; return true; }
    n = nextVal(ISO, iso->value, +1);                                  // 3. higher ISO
    if (n != iso->value && isoVal(n) <= lim.maxIso * 1.06f && setProp(ISO, n) == 0x2001) { iso->value = n; return true; }
  } else {
    int n = nextVal(ISO, iso->value, -1);                              // 1. lower ISO (down to 100)
    if (n != iso->value && isoVal(n) >= 95 && setProp(ISO, n) == 0x2001) { iso->value = n; return true; }
    n = nextVal(TV, tv->value, +1);                                    // 2. shorter shutter
    if (n != tv->value && tvSec(n) >= 1.0f / 8000 && setProp(TV, n) == 0x2001) { tv->value = n; return true; }
    if (!lim.avFixed && av && av->value > 0 && lim.avStart > 0 && av->value < lim.avStart) {   // 3. close back to the start aperture
      n = nextVal(AV, av->value, +1);
      if (n != av->value && n <= lim.avStart && setProp(AV, n) == 0x2001) { av->value = n; return true; }
    }
  }
  return false;                                                        // at a limit
}
static volatile int atLimit = 0;
static volatile bool lvOn = false, working = false, movOn = false;
static volatile uint16_t lensCode = 0;
static volatile int lensMoved = 0;

// steps > 0 = brighter picture (longer shutter, wider aperture, higher ISO)
static void stepProp(uint32_t prop, int steps) {
  PropSlot *s = slot(prop);
  if (!s || s->value < 0) return;
  int dir = (prop == ISO) ? (steps > 0 ? 1 : -1) : (steps > 0 ? -1 : 1);   // codes go down = brighter for Tv/Av
  int cur = s->value, next = cur;
  for (int k = 0; k < abs(steps); k++) {
    if (s->count > 1) {
      int idx = -1;
      for (int i = 0; i < s->count; i++) if (s->list[i] == next) { idx = i; break; }
      if (idx < 0) { next = ladderNext(prop, next, dir); continue; }
      // lists are not always sorted, so pick the nearest code in the wanted direction
      int best = -1;
      for (int i = 0; i < s->count; i++) {
        int v = s->list[i];
        if (prop == TV && v == BULB_CODE) continue;             // Bulb only on purpose, not by stepping
        if (prop == ISO && v == 0) continue;                     // skip Auto ISO
        if ((dir > 0 && v > next) || (dir < 0 && v < next))
          if (best < 0 || abs(v - next) < abs(best - next)) best = v;
      }
      if (best >= 0) next = best;
    } else next = ladderNext(prop, next, dir);
  }
  if (next != cur && setProp(prop, next) == 0x2001) s->value = next;
}

static bool held = false;
static void doCmd(const Cmd &c) {
  if (c.op == OP_REL_ON) {
    if (oldRel) { txn(0x910F, nullptr, 0); return; }
    uint16_t r = txn1(0x9128, 3);
    if (r == 0x2001) { held = true; return; }
    if (r == 0x2019) { setErr("camera busy"); return; }
    if (txn(0x910F, nullptr, 0) == 0x2001) oldRel = true;      // older bodies such as the 40D
    else setErr("release refused");
  } else if (c.op == OP_REL_OFF) {
    if (held) { txn1(0x9129, 3); held = false; }
  } else if (c.op == OP_LV) {
    if (c.b) {
      if (setProp(0xD1B0, 3) != 0x2001) setProp(0xD1B0, 2);   // live view to camera screen + host (or host only)
      txn(0x9151, nullptr, 0);                                 // initiate viewfinder (ignored by some bodies)
      lvOn = true;
    } else {
      setProp(0xD1B0, 0); txn(0x9152, nullptr, 0); lvOn = false;
    }
  } else if (c.op == OP_LENS) {                               // a = step size 1..3, b = signed count (+ far, - near)
    if (!lvOn) { if (setProp(0xD1B0, 3) != 0x2001) setProp(0xD1B0, 2); txn(0x9151, nullptr, 0); lvOn = true; vTaskDelay(pdMS_TO_TICKS(400)); }
    uint32_t v = constrain((int)c.a, 1, 3) | (c.b > 0 ? 0x8000 : 0);
    for (int k = 0; k < abs(c.b); k++) {
      uint16_t r = 0;
      for (int tries = 0; tries < 30; tries++) { r = txn1(0x9155, v); if (r != 0x2019) break; vTaskDelay(pdMS_TO_TICKS(40)); }
      lensCode = r;
      if (r != 0x2001) { setErr("lens drive refused"); break; }
      lensMoved += (c.b > 0 ? 1 : -1);
      vTaskDelay(pdMS_TO_TICKS(60));
    }
  } else if (c.op == OP_MOVIE) {                              // video: Canon "EVF record status" 4 = record, 0 = stop
    uint16_t r = setProp(0xD1B8, c.b ? 4 : 0);
    if (r == 0x2001) movOn = c.b != 0;
    else setErr(c.b ? "video start refused (movie mode on the camera?)" : "video stop refused");
  } else if (c.op == OP_ADJUST) {
    int done = 0, n = abs(c.b), sgn = c.b > 0 ? 1 : -1;
    for (int k = 0; k < n; k++) { if (adjustOne(sgn)) done++; else break; }
    atLimit = (done < n) ? sgn : 0;
  } else if (c.op == OP_BULB) {
    // 80D-style bodies: Bulb is its own mode (B), not a shutter speed in M
    PropSlot *m = slot(MODE), *t = slot(TV);
    if (c.b) {                                    // to Bulb
      if (m && m->value != 4 && setProp(MODE, 4) == 0x2001) m->value = 4;
      else if (t && setProp(TV, BULB_CODE) == 0x2001) t->value = BULB_CODE;
    } else {                                      // back to Manual
      if (m && m->value == 4 && setProp(MODE, 3) == 0x2001) m->value = 3;
    }
  } else if (c.op == OP_SET) {
    PropSlot *s = slot(c.a);
    if (setProp(c.a, (uint32_t)c.b) == 0x2001 && s) s->value = c.b;
  } else if (c.op == OP_STEP) {
    stepProp(c.a, c.b);
  }
}

// ---------------- device open / close ----------------
static void closeCam() {
  if (dev) {
    usb_host_interface_release(client, dev, intfNum);
    usb_host_device_close(client, dev);
    dev = nullptr;
  }
  held = false; movOn = false;
  for (auto &s : slots) { s.value = -1; s.count = 0; }
  modelStr[0] = 0;
}

static bool openCam(uint8_t addr) {
  if (usb_host_device_open(client, addr, &dev) != ESP_OK) { setErr("open failed"); dev = nullptr; return false; }
  usb_device_info_t info;
  if (usb_host_device_info(dev, &info) == ESP_OK && info.str_desc_product) {
    int n = (info.str_desc_product->bLength - 2) / 2, k = 0;
    for (int i = 0; i < n && k < (int)sizeof(modelStr) - 1; i++) {
      uint16_t ch = info.str_desc_product->wData[i];
      modelStr[k++] = (ch < 128 && ch >= 32) ? (char)ch : '?';
    }
    modelStr[k] = 0;
  }
  const usb_config_desc_t *cfg;
  if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) { setErr("no config"); return false; }
  bool found = false;
  for (int inum = 0; inum < cfg->bNumInterfaces && !found; inum++) {
    int off = 0;
    const usb_intf_desc_t *intf = usb_parse_interface_descriptor(cfg, inum, 0, &off);
    if (!intf || intf->bInterfaceClass != USB_CLASS_STILL_IMAGE) continue;
    epIn = epOut = 0;
    for (int e = 0; e < intf->bNumEndpoints; e++) {
      int eoff = off;
      const usb_ep_desc_t *ep = usb_parse_endpoint_descriptor_by_index(intf, e, cfg->wTotalLength, &eoff);
      if (!ep || USB_EP_DESC_GET_XFERTYPE(ep) != USB_TRANSFER_TYPE_BULK) continue;
      if (USB_EP_DESC_GET_EP_DIR(ep)) epIn = ep->bEndpointAddress;
      else { epOut = ep->bEndpointAddress; mpsOut = USB_EP_DESC_GET_MPS(ep); }
    }
    if (epIn && epOut) { intfNum = intf->bInterfaceNumber; found = true; }
  }
  if (!found) { setErr("not a PTP camera"); return false; }
  if (usb_host_interface_claim(client, dev, intfNum, 0) != ESP_OK) { setErr("claim failed"); return false; }
  xin->device_handle = dev;  xin->bEndpointAddress = epIn;
  xout->device_handle = dev; xout->bEndpointAddress = epOut;

  tid = 0;
  uint16_t r = txn1(0x1002, 1);                   // OpenSession
  if (r != 0x2001 && r != 0x201E) { setErr("OpenSession failed"); return false; }
  txn1(0x9114, 1);                                // SetRemoteMode
  txn1(0x9115, 1);                                // SetEventMode
  for (int i = 0; i < 3; i++) poll();             // first events carry all current values
  return true;
}

// the camera is open: run queued commands, measure new photos, poll events, until the link drops
static void serve(bool (*alive)()) {
  linkState = READY; errStr[0] = 0; fails = 0;
  uint32_t lastPoll = millis();
  while (alive() && fails < 4) {
    Cmd c;
    if (viaWifi) answerProbes();
    if (newObj && measureOn && !held && uxQueueMessagesWaiting(q) == 0) { uint32_t h = newObj; newObj = 0; measure(h); }
    if (xQueueReceive(q, &c, pdMS_TO_TICKS(40)) == pdTRUE) { working = true; doCmd(c); working = false; }
    else if (millis() - lastPoll > 500) {
      lastPoll = millis();
      if (poll()) fails = 0; else fails++;
    }
  }
}

static void worker(void *) {
  for (;;) {
    linkState = WAIT;
    uint32_t t0 = millis();
    while (!newAddr) {
      vTaskDelay(pdMS_TO_TICKS(50));

      if (millis() - t0 > 1500) {                 // a camera plugged in before we started listening
        t0 = millis();
        uint8_t list[4]; int n = 0;
        if (usb_host_device_addr_list_fill(4, list, &n) == ESP_OK && n > 0) newAddr = list[0];
      }
    }
    uint8_t a = newAddr; newAddr = 0; gone = false;
    vTaskDelay(pdMS_TO_TICKS(300));               // let the camera settle after enumeration
    bool ok = false;
    for (int attempt = 0; attempt < 3 && !ok && !gone; attempt++) {
      ok = openCam(a);
      if (!ok) { closeCam(); vTaskDelay(pdMS_TO_TICKS(1500)); }
    }
    if (!ok) { linkState = ERR; while (!gone && !newAddr) vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    serve([]() { return !gone; });
    if (!gone) setErr("camera stopped answering");
    closeCam();
    xQueueReset(q);
  }
}


// ---------------- Wi-Fi: join the network, find the camera, PTP/IP init ----------------
static bool findCamera() {
  if (wIp[0]) { strncpy(camIpStr, wIp, sizeof(camIpStr) - 1); return true; }
  WiFiUDP u;
  if (u.beginMulticast(IPAddress(239, 255, 255, 250), 1900)) {
    static const char *ms = "M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\nMAN: \"ssdp:discover\"\r\nMX: 2\r\n"
                            "ST: urn:schemas-canon-com:service:ICPO-WFTEOSSystemService:1\r\n\r\n";
    char buf[700];
    for (int round = 0; round < 3; round++) {
      u.beginPacket(IPAddress(239, 255, 255, 250), 1900); u.write((const uint8_t *)ms, strlen(ms)); u.endPacket();
      uint32_t t0 = millis();
      while (millis() - t0 < 2500) {               // answers to our search, or the camera's own NOTIFY
        int n = u.parsePacket();
        if (n > 0) {
          n = u.read((uint8_t *)buf, sizeof(buf) - 1); buf[max(n, 0)] = 0;
          if (strstr(buf, "ICPO-WFTEOSSystemService")) {
            strncpy(camIpStr, u.remoteIP().toString().c_str(), sizeof(camIpStr) - 1);
            u.stop(); return true;
          }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }
    u.stop();
  }
  // camera access-point mode: the camera is the router
  IPAddress gw = WiFi.gatewayIP();
  if (gw != IPAddress(0, 0, 0, 0)) { strncpy(camIpStr, gw.toString().c_str(), sizeof(camIpStr) - 1); return true; }
  setErr("camera not found on Wi-Fi");
  return false;
}

static void closeIp() {
  cmdSock.stop(); evtSock.stop();
  held = false; lvOn = false; movOn = false;
  for (auto &s : slots) { s.value = -1; s.count = 0; }
  modelStr[0] = 0;
}

static bool openIp() {
  IPAddress ip; ip.fromString(camIpStr);
  if (!cmdSock.connect(ip, 15740, 4000)) { setErr("camera did not answer (port 15740)"); return false; }
  cmdSock.setNoDelay(true);
  // Init Command Request: our GUID + name; the camera remembers both when paired
  uint8_t p[8 + 16 + 64 + 4]; int n = 8;
  memcpy(p + n, wGuid, 16); n += 16;
  for (const char *c = CLIENT_NAME; *c; c++) { put16(p + n, (uint8_t)*c); n += 2; }
  put16(p + n, 0); n += 2;
  put32(p + n, 0x00010000); n += 4;
  put32(p, n); put32(p + 4, 1);
  if (!sockWrite(p, n)) { setErr("Wi-Fi send failed"); return false; }
  uint8_t h[8];
  if (!sockRead(cmdSock, h, 8, 30000)) { setErr("no answer - confirm pairing on the camera"); return false; }   // camera may wait for OK
  uint32_t L = get32(h), type = get32(h + 4);
  if (type == 5) { setErr("camera refused: pair Horizon Mini on the camera"); return false; }
  if (type != 2 || L < 12 || L > 200) { setErr("unexpected init answer"); return false; }
  uint8_t b[200]; if (!sockRead(cmdSock, b, L - 8, 4000)) return false;
  uint32_t conn = get32(b);
  int k = 0;                                       // camera name (UTF-16) after connection no. + GUID
  for (int i = 20; i + 1 < (int)L - 8 - 4 && k < (int)sizeof(modelStr) - 7; i += 2) {
    uint16_t ch = get16(b + i); if (!ch) break;
    if (k == 0) { strcpy(modelStr, "Canon "); k = 6; }
    modelStr[k++] = (ch >= 32 && ch < 128) ? (char)ch : '?';
  }
  modelStr[k] = 0;
  // Init Event Request on a second socket
  if (!evtSock.connect(ip, 15740, 4000)) { setErr("event channel failed"); return false; }
  uint8_t e[12]; put32(e, 12); put32(e + 4, 3); put32(e + 8, conn);
  evtSock.write(e, 12);
  uint8_t ea[8];
  if (!sockRead(evtSock, ea, 8, 5000) || get32(ea + 4) != 4) { setErr("event channel refused"); return false; }
  tid = 0xFFFFFFFF;                                // OpenSession goes out as transaction 0
  uint16_t r = txn1(0x1002, 1);
  if (r != 0x2001 && r != 0x201E) { setErr("OpenSession failed"); return false; }
  txn1(0x9114, 1);                                 // SetRemoteMode
  txn1(0x9115, 1);                                 // SetEventMode
  for (int i = 0; i < 3; i++) poll();
  return true;
}

static void wifiWorker(void *) {
  WiFi.mode(WIFI_STA);
  for (;;) {
    linkState = WAIT;
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect(); vTaskDelay(pdMS_TO_TICKS(200));
      WiFi.begin(wSsid, wPass);
      uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) vTaskDelay(pdMS_TO_TICKS(100));
      if (WiFi.status() != WL_CONNECTED) { setErr("cannot join camera Wi-Fi"); linkState = ERR; vTaskDelay(pdMS_TO_TICKS(3000)); continue; }
      vTaskDelay(pdMS_TO_TICKS(500));
    }
    bool ok = findCamera() && openIp();
    if (!ok) { closeIp(); linkState = ERR; vTaskDelay(pdMS_TO_TICKS(3000)); continue; }
    serve([]() { return WiFi.status() == WL_CONNECTED && cmdSock.connected(); });
    setErr("camera Wi-Fi link dropped");
    closeIp();
    xQueueReset(q);
    vTaskDelay(pdMS_TO_TICKS(1500));
  }
}

// ---------------- diagnostics ----------------
static char logRing[1536]; static volatile int logLen = 0;
static vprintf_like_t prevLog = nullptr;
static int logHook(const char *fmt, va_list ap) {
  char line[160];
  va_list ap2; va_copy(ap2, ap);
  int n = vsnprintf(line, sizeof(line), fmt, ap2); va_end(ap2);
  if (n > 0) {
    n = min(n, (int)sizeof(line) - 1);
    if (logLen + n >= (int)sizeof(logRing)) {          // keep the newest text
      int drop = logLen + n - sizeof(logRing) + 1;
      memmove(logRing, logRing + drop, logLen - drop); logLen -= drop;
    }
    memcpy(logRing + logLen, line, n); logLen += n; logRing[logLen] = 0;
  }
  return prevLog ? prevLog(fmt, ap) : n;
}
// HPRT transition trace (1 ms sampling) to see connect -> reset -> enable -> ... timing
struct TraceEv { uint32_t t; uint32_t v; };
static TraceEv trace[48]; static volatile int traceN = 0; static uint32_t traceT0 = 0;
static void tracer(void *) {
  uint32_t last = 0xFFFFFFFF;
  for (;;) {
    uint32_t v = REG_READ(0x60080000 + 0x440) & 0x0006FD0F;  // conn, en, ovc, line state, power, speed (no W1C noise)
    if (v != last && traceN < 48) { trace[traceN].t = millis() - traceT0; trace[traceN].v = v; traceN++; last = v; }
    vTaskDelay(1);
  }
}
static volatile uint16_t seenVid = 0, seenPid = 0; static volatile uint8_t seenMps = 0, seenCfgs = 0, seenCls = 0; static volatile int seenCount = 0;
static bool enumFilter(const usb_device_desc_t *d, uint8_t *cfg) {
  seenVid = d->idVendor; seenPid = d->idProduct; seenMps = d->bMaxPacketSize0;
  seenCfgs = d->bNumConfigurations; seenCls = d->bDeviceClass; seenCount++;
  *cfg = 1;
  return true;
}
static char logOut[2600];
const char *logText() {
  int k = snprintf(logOut, sizeof(logOut), "%s\nHPRT trace (ms:value):", logRing);
  for (int i = 0; i < traceN && k < (int)sizeof(logOut) - 24; i++)
    k += snprintf(logOut + k, sizeof(logOut) - k, " %lu:%05lx", (unsigned long)trace[i].t, (unsigned long)trace[i].v);
  int n; usb_host_lib_info_t li;
  if (usb_host_lib_info(&li) == ESP_OK) k += snprintf(logOut + k, sizeof(logOut) - k, "\nlib: devices %d clients %d", li.num_devices, li.num_clients);
  snprintf(logOut + k, sizeof(logOut) - k, "\ndevice desc reads: %d, last VID %04x PID %04x ep0 %u class %u configs %u",
           seenCount, seenVid, seenPid, seenMps, seenCls, seenCfgs);
  return logOut;
}
uint32_t reg(int which) {
  switch (which) {
    case 0: return REG_READ(0x60080000 + 0x440);       // OTG HPRT: bit0 connected, bit2 enabled, bit12 port power
    case 1: return REG_READ(RTC_CNTL_USB_CONF_REG);    // bit20 sw phy select, bit19 1=OTG
    case 2: return REG_READ(USB_WRAP_OTG_CONF_REG);    // pad enable, pulls
    case 3: return REG_READ(USB_SERIAL_JTAG_CONF0_REG); // laptop-USB unit: pull-up / pad enable
  }
  return 0;
}

// ---------------- public ----------------
void begin() {
  if (q) return;
  prevLog = esp_log_set_vprintf(logHook);
  // The laptop USB unit (USB-Serial-JTAG) keeps its D+ pull-up on by default, which makes the
  // host see a phantom device. Switch its pull-up and pads off before the host takes the port.
  REG_SET_BIT(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PAD_PULL_OVERRIDE);
  REG_CLR_BIT(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_DP_PULLUP | USB_SERIAL_JTAG_DM_PULLUP);
  REG_CLR_BIT(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
  delay(100);
  q = xQueueCreate(16, sizeof(Cmd));
  doneSem = xSemaphoreCreateBinary();
  dataMax = 96 * 1024;
  dataBuf = (uint8_t *)heap_caps_malloc(dataMax, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!dataBuf) { dataMax = 48 * 1024; dataBuf = (uint8_t *)malloc(dataMax); }

  usb_host_config_t hc = {};
  hc.skip_phy_setup = false;
  hc.intr_flags = ESP_INTR_FLAG_LEVEL1;
  hc.enum_filter_cb = enumFilter;
  traceT0 = millis();
  xTaskCreatePinnedToCore(tracer, "usbTrace", 2048, nullptr, 5, nullptr, 0);
  if (usb_host_install(&hc) != ESP_OK) { setErr("USB host install failed"); linkState = ERR; return; }
  xTaskCreatePinnedToCore(libTask, "usbLib", 4096, nullptr, 3, nullptr, 0);

  usb_host_client_config_t cc = {};
  cc.is_synchronous = false;
  cc.max_num_event_msg = 5;
  cc.async.client_event_callback = clientCb;
  if (usb_host_client_register(&cc, &client) != ESP_OK) { setErr("USB client failed"); linkState = ERR; return; }
  usb_host_transfer_alloc(XIN_SIZE, 0, &xin);
  usb_host_transfer_alloc(512, 0, &xout);
  xin->callback = xferCb; xout->callback = xferCb;
  xTaskCreatePinnedToCore(clientTask, "usbCli", 4096, nullptr, 3, nullptr, 0);
  xTaskCreatePinnedToCore(worker, "camPtp", 6144, nullptr, 2, nullptr, 1);
  linkState = WAIT;
}

void beginWifi(const char *ssid, const char *pass, const char *ip, const uint8_t guid[16]) {
  if (q) return;
  viaWifi = true;
  strncpy(wSsid, ssid, sizeof(wSsid) - 1); strncpy(wPass, pass, sizeof(wPass) - 1); strncpy(wIp, ip, sizeof(wIp) - 1);
  memcpy(wGuid, guid, 16);
  q = xQueueCreate(16, sizeof(Cmd));
  dataMax = 96 * 1024;
  dataBuf = (uint8_t *)heap_caps_malloc(dataMax, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!dataBuf) { dataMax = 48 * 1024; dataBuf = (uint8_t *)malloc(dataMax); }
  xTaskCreatePinnedToCore(wifiWorker, "camIp", 8192, nullptr, 2, nullptr, 1);
  linkState = WAIT;
}
bool wifi() { return viaWifi; }
const char *camIp() { return camIpStr; }
int rssi() { return viaWifi && WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0; }

Link link() { return linkState; }
int devices() { usb_host_lib_info_t i; return (q && !viaWifi && usb_host_lib_info(&i) == ESP_OK) ? i.num_devices : 0; }
const char *model() { return modelStr; }
const char *lastErr() { return errStr; }
bool oldRelease() { return oldRel; }
float brightness() { return brightPct; }
bool idle() { return q && uxQueueMessagesWaiting(q) == 0 && !working; }
int lensSteps() { return lensMoved; }
uint16_t lensAnswer() { return lensCode; }
bool liveView() { return lvOn; }
bool movie() { return movOn; }
float tvSeconds(int c) { return tvSec(c); }
int nearestTv(int code) {                                     // a shutter code the camera accepts, 30 s .. 1/8000
  code = constrain(code, 0x10, 0xA0);
  PropSlot *s = slot(TV);
  if (s && s->count > 1) {
    int best = -1;
    for (int i = 0; i < s->count; i++) { int v = s->list[i]; if (v == BULB_CODE) continue; if (best < 0 || abs(v - code) < abs(best - code)) best = v; }
    if (best >= 0) return best;
  }
  int lad[64], n = 0, c = 0x10, k = 0;
  while (c <= 0xA0 && n < 64) { lad[n++] = c; c += (k % 3 == 1) ? 2 : 3; k++; }
  int best = lad[0]; for (int i = 0; i < n; i++) if (abs(lad[i] - code) < abs(best - code)) best = lad[i];
  return best;
}
uint32_t brightCount() { return brightSeq; }
void toneScan(bool on) { toneOn = on; }
float blownPct() { return blown; }
float darkPct() { return dark; }
void setLimits(const Limits &l) { lim = l; }
int limitHit() { return atLimit; }
int prop(uint32_t code) { PropSlot *s = slot(code); return s ? s->value : -1; }
bool post(int op, uint32_t a, int32_t b) {
  if (!q || linkState != READY) return false;
  Cmd c{op, a, b};
  return xQueueSend(q, &c, 0) == pdTRUE;
}

}  // namespace cam
