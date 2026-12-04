# 🎧 ESP32 Neon Hi-Fi Bluetooth Player

A DIY Bluetooth music player built on the ESP32. It streams music from your phone
through a PCM5102A DAC using a high-quality 32-bit audio engine, and shows
everything on a colourful 320x240 ST7789 display.

> 🎵 ESP32 Bluetooth Hi-Fi music player with a 32-bit audio engine, PCM5102A DAC, bass/treble EQ with presets, a neon ST7789 display (spinning disc, live spectrum, song info), KY-040 rotary encoder and 4 control buttons.

---

## ✨ Features

- Bluetooth A2DP audio with a 32-bit HQ engine and soft limiter
- Bass and treble shelving EQ with presets (Flat, Pop, Classic, Rock, Jazz, Vocal, Bass Boost, Dance)
- Animated display: spinning vinyl disc, live spectrum, song title / artist / album,
  progress bar, and a colour theme that changes with every song
- KY-040 rotary encoder: volume (10 levels), bass, treble and EQ presets
- 4 push buttons: power off with animation, previous, next, play / pause
- Hold previous / next to lower / raise the volume
- Startup and shutdown animations

---

## 🧰 Hardware

| Part | Notes |
|---|---|
| ESP32 dev board | Classic ESP32 (Bluetooth Classic is required) |
| ST7789 display | 320x240, SPI |
| PCM5102A DAC module | I2S |
| KY-040 rotary encoder | Volume, bass, treble and presets |
| 4 mini push buttons | Power, previous, next, play / pause |

---

## 📌 Pinout

All numbers are ESP32 **GPIO numbers**, not board pin labels.

### ST7789 display (320x240, SPI)

| Display pin | ESP32 GPIO |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCL / SCLK | GPIO 19 |
| SDA / MOSI | GPIO 18 |
| RES / RST | GPIO 17 |
| DC | GPIO 16 |
| CS | GPIO 15 |
| BLK / BL (backlight, optional) | GPIO 4 |

If you don't wire the backlight pin, set `TFT_BL` to `-1` in the code and connect BLK to 3V3.

### PCM5102A DAC (I2S)

| DAC pin | ESP32 GPIO |
|---|---|
| VIN | 3V3 (or 5V, depending on your module) |
| GND | GND |
| BCK | GPIO 26 |
| LCK / LRCK | GPIO 27 |
| DIN | GPIO 25 |

Typical module settings: SCK to GND, FMT to GND, FLT to GND, DMP to GND, XMT to 3V3.
Some modules set these with solder jumpers, so check yours.

### KY-040 rotary encoder

| Encoder pin | ESP32 GPIO |
|---|---|
| CLK | GPIO 32 |
| DT | GPIO 33 |
| SW (push button) | GPIO 14 |
| + | 3V3 (not 5V) |
| GND | GND |

### Push buttons

Wire one side of each switch to the GPIO and the other side to GND.
No resistors are needed, because the code uses internal pull-ups.

| Button | ESP32 GPIO | Tap | Hold |
|---|---|---|---|
| 1 Power | GPIO 13 | Shutdown (press again to power on) | n/a |
| 2 Previous | GPIO 21 | Previous song | Volume down |
| 3 Next | GPIO 22 | Next song | Volume up |
| 4 Play / Pause | GPIO 23 | Play or pause | n/a |

### Quick GPIO map

| GPIO | Used for |
|---|---|
| 4 | Display backlight |
| 13 | Button: Power |
| 14 | Encoder SW |
| 15 | Display CS |
| 16 | Display DC |
| 17 | Display RST |
| 18 | Display MOSI |
| 19 | Display SCLK |
| 21 | Button: Previous |
| 22 | Button: Next |
| 23 | Button: Play / Pause |
| 25 | DAC DIN |
| 26 | DAC BCK |
| 27 | DAC LRCK |
| 32 | Encoder CLK |
| 33 | Encoder DT |

### Power notes

- Use 3V3 for the encoder and display logic.
- Connect all grounds together (ESP32, display, DAC, encoder, buttons).
- A 10 nF to 100 nF capacitor from encoder CLK to GND and from DT to GND helps stop jitter.

---

## 🎛️ Controls

### Rotary encoder

| Action | Result |
|---|---|
| Turn (nothing open) | Volume window opens and volume changes |
| Click | Cycles BASS, TREBLE, EQ preset, VOLUME |
| Turn with a tab selected | Changes that value |
| Long press | Resets the selected item to flat |
| No activity for 3 seconds | Window closes |

### Buttons

| Button | Tap | Hold |
|---|---|---|
| Power | Shutdown animation, then deep sleep | n/a |
| Previous | Previous song | Volume down (repeats) |
| Next | Next song | Volume up (repeats) |
| Play / Pause | Play or pause | n/a |

---

## ⚙️ Settings

Tune the feel of the controls in the settings block at the top of the sketch.

| Setting | What it does |
|---|---|
| `VOL_COUNTS_PER_STEP`, `EQ_COUNTS_PER_STEP` | How much turning makes one step (1 = most sensitive) |
| `VOL_STEP`, `EQ_STEP_DB` | How much the value changes per step |
| `ACCEL_GAIN`, `ACCEL_MAX` | Fast-spin boost (0 = off) |
| `ENC_APPLY_MS` | Smoothing time for encoder turns |
| `ENC_REVERSE` | Set to 1 to swap the rotation direction |
| `ENC_DEBUG` | Set to 1 to print raw encoder counts to Serial |
| `POWER_HOLD_MS` | 0 = one press shuts down; 600 = hold 0.6 s |
| `VOL_HOLD_MS`, `VOL_REPEAT_MS` | Hold timing for volume buttons |
| `EQ_RANGE_DB` | Maximum bass / treble boost or cut |
| `BASS_HZ`, `TREBLE_HZ` | Where the bass and treble filters start |
| `HEADROOM_DB` | Digital headroom to avoid DAC clipping |

---

## 🔧 Build

1. Install the ESP32 board package in the Arduino IDE.
2. Install these libraries:
   - Adafruit GFX
   - Adafruit ST7735 and ST7789 Library
   - ESP32-A2DP (BluetoothA2DPSink)
3. Select your ESP32 board and upload the sketch.
4. Pair your phone with **Shehan Bluetooth Player** and press play.

