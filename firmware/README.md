# Horizon Mini firmware (cable + USB camera control)

Board: Seeed XIAO ESP32S3. Version: 2.0-stage2 adds USB camera control (Canon EOS over PTP: shutter, aperture, ISO, shooting and bulb over USB). Earlier: 1.1-stage1 (adds the Remote tab commands: SHOT with self-timer, BULB, OPEN/CLOSE, BURST, FOCUS ON/OFF).

This stage covers the 2.5 mm cable: intervalometer, bulb ramping, cable HDR (AEB or bulb brackets), test shot and focus. It also includes Bluetooth to the Horizon Mini web app, the button, the LED, battery reading and sleep.
The USB camera control (stages 2–4) comes next. In this stage the 5 V boost always stays OFF.

## Pins (etched board v2, unchanged)
| Pin | GPIO | Job |
|---|---|---|
| D9 | 8 | Shutter (opto ch 2, jack tip) |
| D8 | 7 | Focus (opto ch 1, jack ring) |
| D10 | 9 | Button to GND. Also wakes the board from sleep. |
| D5 | 6 | LED |
| D4 | 5 | Charge-block. Firmware keeps it HIGH, so charging stays normal. |
| D3 | 4 | Battery sense (220k/220k) |
| D2 | 3 | MiniBoost EN. Held LOW (off). |

## Option A: flash without installing anything (easiest)
1. Use Chrome on your laptop and open https://espressif.github.io/esptool-js/
2. Plug in the XIAO by USB-C, then click **Connect** and pick the port.
   If no port shows up, hold **BOOT** on the XIAO, tap **RESET**, then let go of BOOT.
3. Set the flash address to `0x0` and choose `HorizonMini.ino.merged.bin`.
4. Click **Program**. When it finishes, tap RESET.

## Option B: Arduino IDE
1. Go to Boards Manager and install **esp32 by Espressif, version 4.0.0 or newer**. Version 3.x will not compile this sketch, because the Bluetooth library changed in 4.0.
2. Go to Library Manager and install **ArduinoJson** (version 7).
3. Set Board to **XIAO_ESP32S3**, and in Tools set **USB Mode: Hardware CDC and JTAG** (needed for USB camera control) and **PSRAM: OPI PSRAM**, open `HorizonMini/HorizonMini.ino`, and click Upload.

## Bench test (before the camera)
1. Open Serial Monitor at 115200 baud, set to "Newline". Type `INFO`; you should get a JSON line back.
2. Type `SHOT`. The shutter optocoupler closes for 200 ms. A multimeter on continuity across jack tip and sleeve will beep.
3. Type `FOCUS`. Ring and sleeve close for 300 ms.
4. In the app, tap Connect, find "Horizon Mini", then press Test. You should see the same beep.
5. Battery: `INFO` shows `batt` in volts. It should match your meter on the battery within about 0.05 V.

## Button and LED
- **Short press:** start or stop the current program, using the last settings sent from the app. During a remote bulb or burst, a short press cancels it.
- **Double press:** test shot.
- **Hold 2 s:** sleep. The LED blinks 3 times. Press once to wake.
- **LED:** short blink every 4 s when idle (every 2 s when the phone is connected), steady on during each exposure, slow blink when the battery is low.
- **Auto-sleep:** after 10 min idle with no phone connected.
- **Low battery:** the shoot stops below 3.30 V and resumes normal operation once the battery is above 3.60 V.

The sketch also accepts every Bluetooth command over USB serial (TIME, SET, START, STOP, SHOT, BULB, OPEN, CLOSE, BURST, FOCUS, GET, INFO).

## USB camera control (2.0)
- Needs a USB-C OTG to camera cable (Mini-USB for the 80D and 6D).
- App, USB tab: Turn on USB control, then plug the camera in and switch it on.
- While USB control is on, the XIAO's USB-C is a host: plug in only a camera, never a computer or charger.
- To flash again: turn USB control off first (it restarts), or hold B and tap R.
