// Horizon Mini - auto HDR decisions. Plain C++ (no Arduino), so it can be tested on a computer.
#pragma once
#include <stdint.h>

// ---- what one photo looks like, from its thumbnail ----
const int   HDR_WHITE = 250;         // brightest channel at or above this = blown out
const int   HDR_BLACK = 24;          // luma below this = lost in shadow
const float HDR_BLOWN_OK = 0.5f;     // % of the picture that may stay blown (sun, lamps)
const float HDR_DARK_OK  = 3.0f;     // % of the picture that may stay dark

struct ToneCount {
  int top = 0, bottom = 0x7FFFFFFF; uint32_t n = 0, w = 0, b = 0;
  void begin(int width, int height) {              // 160x120 thumbnails carry black bars above and below a 3:2 photo
    int real = (width * 2 + 2) / 3;
    if (width > height && height > real + 2) { top = (height - real) / 2 + 2; bottom = height - 1 - top; }
    else { top = 0; bottom = height - 1; }
  }
  void add(int y, uint8_t r, uint8_t g, uint8_t bl) {
    if (y < top || y > bottom) return;
    n++;
    uint8_t m = r > g ? r : g; if (bl > m) m = bl;
    if (m >= HDR_WHITE) w++;
    if ((299u * r + 587u * g + 114u * bl) / 1000u < (uint32_t)HDR_BLACK) b++;
  }
  float blownPct() const { return n ? 100.0f * w / n : 0; }
  float darkPct()  const { return n ? 100.0f * b / n : 0; }
};

// ---- which photo comes next ----
// First the middle photo, then darker ones until the highlights are back,
// then brighter ones until the shadows open up. Never more than maxN photos.
struct HdrPlan {
  int maxN = 7, taken = 0, down = 0, up = 0, downMax = 0;
  bool needUp = false, downDone = false; float lastBlown = 100;
  void begin(int maxPhotos) { *this = HdrPlan(); maxN = maxPhotos < 2 ? 2 : maxPhotos > 9 ? 9 : maxPhotos; }
  // Call after each measured photo. Returns the next offset in EV steps (- darker, + brighter), 0 = finished.
  // canDown / canUp: the camera still has a shutter speed on that side.
  int next(float blown, float dark, bool canDown, bool canUp) {
    taken++;
    if (taken == 1) {
      needUp = dark > HDR_DARK_OK;
      bool needDown = blown > HDR_BLOWN_OK;
      downMax = needDown ? (needUp ? maxN / 2 : maxN - 1) : 0;    // both sides needed: share the photos
    }
    if (!downDone) {
      bool sunOnly = down > 0 && blown < 3 && blown > 0.8f * lastBlown;   // only the sun or a lamp is left: darker won't help
      lastBlown = blown;
      if (blown > HDR_BLOWN_OK && !sunOnly && down < downMax && canDown && taken < maxN) return -(++down);
      downDone = true;
      if (!needUp) return 0;
    } else if (dark <= HDR_DARK_OK) return 0;
    if (taken < maxN && canUp) return ++up;
    return 0;
  }
};
