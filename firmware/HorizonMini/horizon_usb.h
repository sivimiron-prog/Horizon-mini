// Horizon Mini - USB camera control (Canon EOS over PTP), stage 2
#pragma once
#include <Arduino.h>

namespace cam {
  enum Link { OFF = 0, WAIT, READY, ERR };
  enum Op { OP_REL_ON = 1, OP_REL_OFF, OP_SET, OP_STEP, OP_BULB };

  const uint32_t AV = 0xD101, TV = 0xD102, ISO = 0xD103, MODE = 0xD105;
  const int BULB_CODE = 0x0C;

  void begin();                      // start the USB host (5 V boost must already be on)
  Link link();
  int devices();
  uint32_t reg(int which);           // raw USB registers (diagnostics)
  const char *logText();             // recent ESP-IDF log text                     // USB devices the host has enumerated (diagnostics)
  const char *model();
  const char *lastErr();
  int prop(uint32_t code);           // current value code, -1 if unknown
  bool post(int op, uint32_t a = 0, int32_t b = 0);
  bool oldRelease();                 // camera only accepts the single-shot release (no bulb over USB)
}
