# Horizon Mini – phone app

Installable, offline web app that controls the Horizon Mini dongle over Bluetooth.

## Put it online (GitHub Pages)
1. On GitHub, create a new repository, for example `horizon-mini`.
2. Upload all files from this folder (`index.html`, `manifest.json`, `sw.js`, `icon-192.png`, `icon-512.png`, `README.md`).
3. Repository **Settings → Pages → Source: Deploy from a branch → main / root → Save**.
4. After a minute the app is at `https://sivimiron-prog.github.io/horizon-mini/`.
5. Open it in **Chrome on Android**, menu **⋮ → Add to Home screen / Install app**. It then works offline.
   (iPhone: use the free **Bluefy** browser, which supports Web Bluetooth.)

## Try it without the dongle
Tap **Demo mode** on the Shoot tab. A simulated dongle runs at 20× speed so you can test timelapse, bulb ramp and HDR settings.

## What the app does (stage 1, cable)
- Timelapse: interval, frames, start delay, camera-set or bulb exposure.
- Bulb ramp: start/end exposure, start time, length, smooth S-curve or even; interval stretches automatically if the exposure gets too long.
- Sun planner: sunrise/sunset and twilight times from the phone GPS (offline), fills in the ramp for you.
- HDR by cable: camera AEB (any light) or bulb brackets (dusk/night), optional HDR timelapse.
- Settings: shutter pulse length, half-press focus, wake pulse, minimum gap, red night mode.
- USB tab: placeholder for stages 2–4 (shutter/ISO/aperture, auto holy-grail, USB HDR, focus stacking).

## Bluetooth protocol v1 (for the firmware)
Nordic UART service, device name starting with `Horizon`.
- Service `6e400001-b5a3-f393-e0a9-e50e24dcca9e`
- RX (phone → dongle, write) `6e400002-…`
- TX (dongle → phone, notify) `6e400003-…`

Text lines ending in `\n`.

Phone → dongle:
| Command | Meaning |
|---|---|
| `TIME <unix_seconds> <tz_offset_minutes>` | set the clock |
| `SET <json>` | store settings (see below) |
| `START` / `STOP` | run / stop the program |
| `SHOT` | one test shot with current settings |
| `FOCUS` | half-press pulse |
| `SHOT <delay>` | remote shot (camera pulse) after a self-timer delay in s (0 = now) |
| `BULB <sec> [delay]` | timed bulb exposure, optional self-timer |
| `OPEN [delay]` / `CLOSE` | open the shutter until CLOSE (safety close after 4 h) |
| `BURST <n> <gap>` | n shots, gap s between them |
| `FOCUS ON` / `FOCUS OFF` | hold half-press (auto release after 10 s) |
| `GET` | ask for a status line |
| `INFO` | ask for an info line |

`SET` JSON:
```json
{"v":1,"mode":"interval|ramp|hdr","interval":10,"frames":300,"delay":5,
 "shutter":"camera|bulb","bulb":1.0,"pulse":200,"minGap":2,
 "focus":{"pre":false,"ms":300,"wake":true},
 "ramp":{"start":0.25,"end":20,"begin":1764370800,"len":60,"curve":"s|lin","stretch":true},
 "hdr":{"method":"aeb|bulb","aebShots":3,"aebHold":600,"list":[0.5,1,2,4,8],"gap":1.5,"repeat":false}}
```
Ramp exposure at t seconds after `begin`: `u = clamp(t/(len*60))`, S-curve `u = u*u*(3-2u)`,
`exp = 2^(log2(start) + (log2(end)-log2(start))*u)`.

Dongle → phone (one JSON per line):
```json
{"t":"status","state":"idle|wait|run|expose|done|low|remote","frame":12,"frames":300,"exp":2.5,"next":4.1,"left":2880,"pct":78,"chg":false}
{"t":"info","name":"Horizon Mini","fw":"1.0","batt":3.92}
```

## Pin plan (etched board v2)
Shutter D9, focus D8, button D10, LED D5, charge-block D4, battery sense D3, boost EN D2.

## Firmware
Stage 1 firmware (cable control) is in [`firmware/`](firmware/). Flash `firmware/HorizonMini.ino.merged.bin` at 0x0 with https://espressif.github.io/esptool-js/ - see firmware/README.md.

Remote status extras: `mk` (shot|bulb|open|burst|focus), `cd` self-timer seconds left, `el` seconds the shutter has been open, `len` bulb length, `bn` burst shots left.

## Stage 2: USB camera control (firmware 2.0)
| Command | Meaning |
|---|---|
| `USB 1` / `USB 0` | camera USB control on (5 V boost on, charging blocked) / off (restarts) |
| `CAM TV|AV|ISO +n` / `-n` | step exposure, + = brighter, in the camera's own steps |
| `CAM TV|AV|ISO =code` | set a raw Canon code (e.g. `CAM TV =0x0C` = Bulb) |
| `SET {"trig":"usb"}` | shoot over USB instead of the cable (falls back to the cable if no camera) |
| `SET {"focus":{"hold":true}}` | cable: hold focus during the shutter press, like Canon's remote |

Status extras: `usb` (off|wait|ok|err), `cam` (model), `tv`, `av`, `iso`, `md` (Canon codes), `trig`, `uerr`, `oldrel`.

## Stage 3: auto ramp (firmware 3.0)
Mode `auto` (holy grail over USB). After each photo Horizon downloads its thumbnail (GetThumb 0x100A), decodes it on the
ESP32-S3 (ROM JPEG decoder) and measures the average brightness. It then moves the exposure 1/3 stop at a time toward a
target: brighter = aperture (if allowed) -> shutter -> ISO, darker = ISO -> shutter -> aperture back to its start.
The target slides from the day % (sun above the horizon) to the night % (sun 12 deg below), using the phone's location.

`SET {"mode":"auto","auto":{"day":40,"night":20,"sun":true,"lat":45.5,"lon":-73.6,"maxTv":20,"maxIso":3200,"avFixed":true,"avWide":2.8,"step":1}}`

Status extras: `br` last photo brightness %, `tgt` target %, `aerr` stops off target, `alt` sun altitude, `alim` +1/-1 at a limit.

## Stage 4: focus stack and USB HDR (firmware 4.0)
| Command | Meaning |
|---|---|
| `LENS n` | drive the lens n steps (+ far, - near); turns live view on. Canon DriveLens 0x9155 |
| `LV 1` / `LV 0` | live view on / off (EVFOutputDevice 0xD1B0, 0x9151 / 0x9152) |
| `STACK START` / `END` / `CLEAR` / `GO` | mark the current lens position as start / end, clear, run the stack |
| `SET {"stack":{"size":1,"per":1,"settle":1}}` | lens step size 1..3, lens steps per frame, settle seconds |
| `SET {"hdr":{"method":"usb","frames":5,"ev":2}}` | USB HDR: Horizon sets each bracket's shutter, then restores it |

The stack reaches the start point from the side it moves toward (lens backlash). Live view is switched off before each photo.
Status extras: `fpos`, `fstart`, `fend`, `lens` (last lens answer, 2001 = OK), `lv`, `stk` (stack running).

## Auto HDR (firmware 4.4)
`SET {"mode":"hdr","hdr":{"method":"auto","max":7,"ev":2}}` then `START`. Needs the camera link (USB or Wi-Fi), M mode, fixed ISO, manual focus.
Horizon takes the middle photo, reads its thumbnail, adds darker photos until at most 0.5 % of the picture is blown out, then brighter
photos until at most 3 % is near black, up to `max` photos. Only the shutter speed changes; it is put back afterwards, also after STOP.
The limits are in `firmware/HorizonMini/hdr_logic.h`. Status extras: `hn` photos in this set, `hb` / `hd` last photo % blown / % dark.

## Roadmap
- [x] Stage 1: cable control (intervalometer, bulb ramp, HDR AEB/bulb, remote)
- [x] Stage 2: USB camera control (Canon PTP: shutter, aperture, ISO, B/M, USB shooting)
- [x] Stage 3: auto holy-grail ramp (thumbnail brightness, sun-following target) - field test pending
- [x] Stage 4: focus stacking + automatic USB HDR - camera test pending
- [x] Auto HDR (firmware 4.4) - camera test pending
- [ ] Round case (3D printed) for the board + 1100 mAh battery
- [ ] Stage 5: Wi-Fi camera control (Canon PTP over Wi-Fi: same commands as USB, camera's own network, pairing once)
- [ ] Later: bulb > 30 s in the auto ramp, faster focus stacking, JLC board for selling
