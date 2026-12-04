// ===========================================================
//  SHEHAN BLUETOOTH MUSIC PLAYER  -  v13 "Neon Hi-Fi Pro + Big Encoder UI"
//  ESP32 + ST7789 (320x240) + PCM5102A + KY-040 rotary encoder
//
//  NEW IN v13
//  * Bass / treble POTS REMOVED. Everything is controlled by the KY-040.
//  * Very small, slow turns now work: VOL_COUNTS_PER_STEP / EQ_COUNTS_PER_STEP = 1
//    (raise them if it feels too sensitive).
//  * Volume has 10 levels (0..10); bass / treble move 1 dB per step.
//  * 4 push buttons: power off (with animation), previous, next, play/pause.
//
//  CONTROLS
//    Rotate (nothing open)        -> volume window opens, volume changes
//    Click                        -> BASS -> TREBLE -> EQ MODE -> VOLUME -> ...
//    Rotate with a tab selected   -> change that value
//    Long press                   -> reset the selected item (flat)
//    No activity for POPUP_MS     -> window closes
//
//  KY-040 WIRING:
//    CLK -> GPIO32   DT -> GPIO33   SW -> GPIO14
//    +   -> 3V3 (NOT 5V)            GND -> GND
//
//  4 PUSH BUTTONS (each switch between the GPIO and GND, internal pull-ups):
//    POWER GPIO13 | PREVIOUS GPIO21 | NEXT GPIO22 | PLAY/PAUSE GPIO23
//    POWER      : ONE press -> shutdown animation + deep sleep (press again = power on)
//    PREVIOUS   : tap = previous song,  hold = volume DOWN (repeats)
//    NEXT       : tap = next song,      hold = volume UP   (repeats)
//    PLAY/PAUSE : tap = play / pause
//
//  OPTIONAL: display BL pin -> GPIO4. Set TFT_BL to -1 if you do not wire it.
// ===========================================================
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// IMPORTANT: Keep this before the A2DP library.
#include "esp32-hal-alloc-bt-classic-mem.h"

#include <ESP_I2S.h>
#include <BluetoothA2DPSink.h>
#include "esp_bt.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"

// ==========================================
// SETTINGS
// ==========================================
#define DEVICE_NAME  "Shehan Bluetooth Player"

// AUDIO ENGINE
// 1 = HQ 32-bit engine (recommended). 0 = PURE 16-bit library path
//     (EQ ignored, spectrum is an animation).
#define AUDIO_HQ32   1

// Digital headroom in dB (prevents DAC filter clipping on loud music).
#define HEADROOM_DB  3

// ---- BASS / TREBLE (shelving filters) ----
#define BASS_HZ         120.0f
#define TREBLE_HZ       7000.0f
#define EQ_RANGE_DB     12.0f     // +/- dB at the ends

// ---- KY-040 rotary encoder ----
#define ENC_CLK      32
#define ENC_DT       33
#define ENC_SW       14
#define ENC_REVERSE  0            // 1 = swap rotation direction
#define ENC_STEPS    1            // 1 = count EVERY transition (smoothest). 2 or 4 = less sensitive
#define ENC_DEBUG    0            // 1 = print raw counts to Serial (turn ONE click and read the number)

// SENSITIVITY: how many encoder transitions (quarter / half clicks) make ONE step.
// 1 = most sensitive (a tiny, slow turn already changes the value).
// Higher number = more turning needed.
#define VOL_COUNTS_PER_STEP     1     // volume
#define EQ_COUNTS_PER_STEP      1     // bass / treble
#define PRESET_COUNTS_PER_STEP  2     // EQ presets (kept calmer so it does not skip)
#define VOL_STEP      1.0f            // volume LEVELS (0..10) per step (1 = value changes one by one)
#define EQ_STEP_DB    1.0f            // dB per step for bass / treble (1 = value changes one by one)
#define VOL_PER_COUNT (VOL_STEP   / VOL_COUNTS_PER_STEP)
#define EQ_PER_COUNT  (EQ_STEP_DB / EQ_COUNTS_PER_STEP)
#define EQ_QUANT      EQ_STEP_DB
#define ACCEL_GAIN    0.12f           // 0 = off. Higher = fast spinning jumps further (less turning)
#define ACCEL_MAX     6.0f
#define ENC_APPLY_MS  15              // smoothing: one portion of turning applied every 15 ms

#define POPUP_MS     3000         // pop-up closes after this much inactivity

// ---- 4 push buttons (wire each between the GPIO and GND) ----
#define BTN_POWER      13             // RTC pin: also wakes the player from power-off
#define BTN_PREV       21
#define BTN_NEXT       22
#define BTN_PLAY       23
#define POWER_HOLD_MS  0              // 0 = ONE press shuts down. (e.g. 600 = must hold 0.6 s)
#define VOL_HOLD_MS    450            // hold PREV / NEXT this long to start changing volume
#define VOL_REPEAT_MS  150            // volume step repeat while holding

// Display backlight control pin (-1 = not used, backlight stays on 3.3V)
#define TFT_BL       4

// Startup animation on/off (1 = full show, 0 = skip straight to player)
#define SHOW_INTRO   1

// Audio buffer between Bluetooth and the DAC (20 KB is about 115 ms)
#define RING_KB      20
#define PREFILL_KB   10

// 1 = raise Bluetooth radio power to +9 dBm
#define BT_TX_BOOST  1

// Phone volume slider range in dB
#define VOLUME_RANGE_DB 60

// Display refresh rate
#define UI_FPS       20
// 1 = spinning disc, 0 = static disc
#define VINYL_SPIN   1

#define USE_MCLK     0
#define I2S_MCLK     0

// 0 = stay open for ANY phone after a disconnect (recommended).
#define AUTO_RECONNECT 0

// Spectrum sensitivity (raise if bars are too low)
#define SPEC_SENS    1.0f

// ==========================================
// ST7789 DISPLAY PINS
// ==========================================
#define TFT_SCLK 19
#define TFT_MOSI 18
#define TFT_RST  17
#define TFT_DC   16
#define TFT_CS   15

// ==========================================
// PCM5102A AUDIO PINS
// ==========================================
#define I2S_BCLK 26
#define I2S_LRCK 27
#define I2S_DOUT 25

// ==========================================
// HARDWARE OBJECTS
// ==========================================
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);

I2SClass i2s;
BluetoothA2DPSink a2dp_sink(i2s);

// ==========================================
// LAYOUT (320 x 240 landscape)
// ==========================================
#define SCR_W 320
#define SCR_H 240

#define VIN_X 6
#define VIN_Y 34
#define VIN_S 112

#define TXT_X    128
#define TXT_W    184
#define TITLE_Y  36
#define ARTIST_Y 58
#define ALBUM_Y  80
#define CHIP_Y   98
#define CHIP_H   24
#define FMT_Y    134

// glass panel (spectrum)
#define PANEL_X  6
#define PANEL_Y  150
#define PANEL_W  308
#define PANEL_H  58

#define NB       20
#define SP_NU    20          // bar height in units
#define SP_UH    2           // pixels per unit  (20 * 2 = 40 px max)
#define SP_RU    5           // reflection units
#define SP_BW    11
#define SP_GAP   4
#define SP_X     12
#define SP_BASE  194

#define PG_X 44
#define PG_Y 216
#define PG_W 232
#define PG_H 4

#define VOL_X 44
#define VOL_Y 232
#define VOL_W 232
#define VOL_H 3

// big pop-up window (centre of the screen)
#define PW_X 24
#define PW_Y 46
#define PW_W 272
#define PW_H 150
#define PB_X (PW_X + 16)
#define PB_W (PW_W - 32)
#define PB_Y 138
#define PB_H 14

#define BG      0x0021          // deep navy-black
#define C_WHITE 0xFFFF
#define C_GREY  0x8C71

// ==========================================
// COLOUR HELPERS
// ==========================================
static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

uint16_t mix565(uint16_t a, uint16_t b, int t) {   // t = 0..255
  if (t < 0) t = 0;
  if (t > 255) t = 255;
  int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  int r = ar + (br - ar) * t / 255;
  int g = ag + (bg - ag) * t / 255;
  int bl = ab + (bb - ab) * t / 255;
  return (r << 11) | (g << 5) | bl;
}

uint16_t hsv565(float h, float s, float v) {
  while (h >= 360.0f) h -= 360.0f;
  while (h < 0.0f) h += 360.0f;
  float c = v * s;
  float x = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f));
  float m = v - c;
  float r, g, b;
  int i = (int)(h / 60.0f);
  switch (i) {
    case 0:  r = c; g = x; b = 0; break;
    case 1:  r = x; g = c; b = 0; break;
    case 2:  r = 0; g = c; b = x; break;
    case 3:  r = 0; g = x; b = c; break;
    case 4:  r = x; g = 0; b = c; break;
    default: r = c; g = 0; b = x; break;
  }
  return rgb((uint8_t)((r + m) * 255), (uint8_t)((g + m) * 255), (uint8_t)((b + m) * 255));
}

// Accent palette (changes with every song)
int      hue = 190;                         // start-up palette: cyan -> violet
uint16_t accA, accB, accDim, accDark, trackCol, cardCol, gridCol, restCol;
uint16_t colU[SP_NU], colR[SP_RU];

void applyAccent(int h) {
  accA     = hsv565(h, 0.75f, 1.00f);
  accB     = hsv565(h + 95, 0.85f, 1.00f);
  accDim   = hsv565(h, 0.75f, 0.40f);
  accDark  = hsv565(h, 0.90f, 0.50f);
  trackCol = mix565(BG, accDim, 110);
  cardCol  = mix565(BG, accA, 16);
  gridCol  = mix565(cardCol, accA, 30);
  restCol  = mix565(cardCol, accA, 80);
  for (int u = 0; u < SP_NU; u++) colU[u] = mix565(accA, accB, u * 255 / (SP_NU - 1));
  for (int r = 0; r < SP_RU; r++) colR[r] = mix565(cardCol, colU[r], 95 - r * 17);
}

// ==========================================
// AUDIO ENGINE STATE
// ==========================================
#if AUDIO_HQ32
volatile bool  flushRing = false;
A2DPNoVolumeControl noVol;
volatile float hqTarget = 1.0f;
float          hqGain   = 1.0f;
volatile bool  i2sBusy  = false;
#define I2S_BITS I2S_DATA_BIT_WIDTH_32BIT
#else
#define I2S_BITS I2S_DATA_BIT_WIDTH_16BIT
#endif

float headroom() { return powf(10.0f, -(float)HEADROOM_DB / 20.0f); }

// ---- volume is shown and stepped in 10 levels (0..10); raw 0..127 stays inside ----
#define VOL_LEVELS 10
static inline int rawToLevel(int raw) { return raw < 0 ? -1 : (raw * VOL_LEVELS + 63) / 127; }
static inline int levelToRaw(int lvl) { return (lvl * 127 + VOL_LEVELS / 2) / VOL_LEVELS; }

float volToGain(int v) {
  if (v <= 0) return 0.0f;
  float h = headroom();
  if (v >= 127) return h;
  return h * powf(10.0f, -(VOLUME_RANGE_DB / 20.0f) * (127 - v) / 126.0f);
}

// ==========================================
// BASS / TREBLE VALUES (applied values, read by audio task)
// ==========================================
volatile float bassDb = 0.0f, trebleDb = 0.0f;
bool     eqPopupOn    = false;        // true while the pop-up window is open
uint32_t eqPopupUntil = 0;
volatile bool eqUiDirty = false;

// ==========================================
// PLAYER STATE (shared with Bluetooth tasks)
// ==========================================
#define ST_WAITING   0
#define ST_CONNECTED 1
#define ST_PLAYING   2
#define ST_PAUSED    3

volatile bool     btConnected  = false;
volatile bool     audioPlaying = false;
volatile bool     wasPlayed    = false;
volatile int      volumeRaw    = -1;      // 0..127
volatile uint32_t lastPcmMs    = 0;       // last time audio data arrived from the phone
volatile uint32_t lastLocalVol = 0;       // last time the knob changed the volume
volatile uint16_t sampleRateHz = 44100;
volatile bool     fmtDirty     = true;
portMUX_TYPE      metaMux      = portMUX_INITIALIZER_UNLOCKED;

char pendTitle[64]  = "";
char pendArtist[64] = "";
char pendAlbum[64]  = "";
volatile bool     titleNew = false, artistNew = false, albumNew = false;
volatile bool     metaFlag = false, metaReset = false;
volatile uint32_t metaStamp = 0;
volatile uint32_t hashTitle = 0, hashArtist = 0;
volatile uint32_t pendDurMs = 0;
volatile bool     durFlag = false;
volatile uint32_t pendPosMs = 0;
volatile bool     posFlag = false;

char curTitle[64]  = DEVICE_NAME;
char curArtist[64] = "Pair your phone to start";
char curAlbum[64]  = "Open Bluetooth on your phone";
char peerName[40]  = "";

uint32_t elapsedMs = 0;
uint32_t durMs     = 0;

// Audio analysis (written by audio task, read by UI)
volatile float bandLevel[NB];
volatile float vuPkL = 0, vuPkR = 0;
volatile uint32_t bandStamp = 0;      // last time the audio task published spectrum data

// ==========================================
// BLUETOOTH CALLBACKS (no drawing here!)
// ==========================================
void onConnectionChanged(esp_a2d_connection_state_t state, void *) {
  if (state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
    btConnected = true;
  } else if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
    btConnected  = false;
    audioPlaying = false;
    wasPlayed    = false;
    volumeRaw    = -1;
    metaReset    = true;
#if AUDIO_HQ32
    flushRing    = true;
#endif
  }
}

void onAudioStateChanged(esp_a2d_audio_state_t state, void *) {
  if (state == ESP_A2D_AUDIO_STATE_STARTED) {
    audioPlaying = true;
    wasPlayed    = true;
  } else {
    audioPlaying = false;
  }
}

void onVolumeChanged(int v) {
  if (millis() - lastLocalVol < 400) return;   // ignore the phone's echo of our own change
  volumeRaw = v;
#if AUDIO_HQ32
  hqTarget = volToGain(v);
#endif
}

volatile uint16_t pendingRate = 0;

void onSampleRate(uint16_t rate) {
  sampleRateHz = rate;
  fmtDirty = true;
  pendingRate = rate;
}

void onPlayPos(uint32_t pos) {
  if (pos < 36000000UL) {          // ignore "unknown" (0xFFFFFFFF)
    pendPosMs = pos;
    posFlag = true;
  }
}

// ---- UTF-8 -> display font (CP437) so accents show correctly ----
static const uint8_t latin1Map[96] = {
  ' ', 0xAD, 0x9B, 0x9C, 0,    0x9D, '|',  0,    0,    0,    'a',  0xAE, 0xAA, '-',  0,    0,
  0xF8,0xF1, 0xFD, '3',  '\'', 0xE6, 0x14, 0xFA, 0,    '1',  'o',  0xAF, 0xAC, 0xAB, 0,    0xA8,
  'A', 'A',  'A',  'A',  0x8E, 0x8F, 0x92, 0x80, 'E',  0x90, 'E',  'E',  'I',  'I',  'I',  'I',
  'D', 0xA5, 'O',  'O',  'O',  'O',  0x99, 'x',  'O',  'U',  'U',  'U',  0x9A, 'Y',  'P',  0xE1,
  0x85,0xA0, 0x83, 'a',  0x84, 0x86, 0x91, 0x87, 0x8A, 0x82, 0x88, 0x89, 0x8D, 0xA1, 0x8C, 0x8B,
  'd', 0xA4, 0x95, 0xA2, 0x93, 'o',  0x94, 0xF6, 'o',  0x97, 0xA3, 0x96, 0x81, 'y',  'p',  0x98
};

uint8_t mapCodepoint(uint32_t cp) {
  if (cp >= 32 && cp < 127) return (uint8_t)cp;
  if (cp >= 0xA0 && cp <= 0xFF) return latin1Map[cp - 0xA0];
  switch (cp) {
    case 0x2018: case 0x2019: case 0x201B: return '\'';
    case 0x201C: case 0x201D: return '"';
    case 0x2013: case 0x2014: return '-';
    case 0x2022: return 0x07;
    default: return 0;
  }
}

void sanitizeCopy(char *dst, size_t n, const uint8_t *src) {
  size_t j = 0;
  size_t i = 0;
  while (src[i] && j < n - 1) {
    uint8_t c = src[i];
    uint32_t cp = 0;
    int len = 1;
    if (c < 0x80) {
      cp = c;
    } else if ((c & 0xE0) == 0xC0 && src[i + 1]) {
      cp = ((c & 0x1F) << 6) | (src[i + 1] & 0x3F);
      len = 2;
    } else if ((c & 0xF0) == 0xE0 && src[i + 1] && src[i + 2]) {
      cp = ((c & 0x0F) << 12) | ((src[i + 1] & 0x3F) << 6) | (src[i + 2] & 0x3F);
      len = 3;
    } else if ((c & 0xF8) == 0xF0 && src[i + 1] && src[i + 2] && src[i + 3]) {
      cp = 0x1F000;
      len = 4;
    } else {
      i++;
      continue;
    }
    i += len;
    uint8_t o = mapCodepoint(cp);
    if (o) dst[j++] = (char)o;
  }
  dst[j] = 0;
}

uint32_t hashBytes(const uint8_t *s) {
  uint32_t h = 5381;
  while (*s) h = h * 33 + *s++;
  return h;
}

void onMetadata(uint8_t id, const uint8_t *text) {
  char tmp[64];
  uint32_t now = millis();
  switch (id) {
    case ESP_AVRC_MD_ATTR_TITLE: {
      sanitizeCopy(tmp, sizeof(tmp), text);
      uint32_t h = hashBytes(text);
      portENTER_CRITICAL(&metaMux);
      strcpy(pendTitle, tmp); hashTitle = h; titleNew = true;
      metaStamp = now; metaFlag = true;
      portEXIT_CRITICAL(&metaMux);
      break;
    }
    case ESP_AVRC_MD_ATTR_ARTIST: {
      sanitizeCopy(tmp, sizeof(tmp), text);
      uint32_t h = hashBytes(text);
      portENTER_CRITICAL(&metaMux);
      strcpy(pendArtist, tmp); hashArtist = h; artistNew = true;
      metaStamp = now; metaFlag = true;
      portEXIT_CRITICAL(&metaMux);
      break;
    }
    case ESP_AVRC_MD_ATTR_ALBUM: {
      sanitizeCopy(tmp, sizeof(tmp), text);
      portENTER_CRITICAL(&metaMux);
      strcpy(pendAlbum, tmp); albumNew = true;
      metaStamp = now; metaFlag = true;
      portEXIT_CRITICAL(&metaMux);
      break;
    }
    case ESP_AVRC_MD_ATTR_PLAYING_TIME: {
      uint32_t d = strtoul((const char *)text, nullptr, 10);
      portENTER_CRITICAL(&metaMux);
      pendDurMs = d; durFlag = true;
      metaStamp = now; metaFlag = true;
      portEXIT_CRITICAL(&metaMux);
      break;
    }
    default:
      break;
  }
}

// ---- spectrum / VU analysis (very light) ----
static float    anLp[NB + 1];
static float    anAl[NB + 1];
static float    anAcc[NB];
static uint32_t anCnt = 0;
static int32_t  anPkL = 0, anPkR = 0;
static bool     anInit = false;

static void anBegin() {
  if (!anInit) {
    float a = 0.95f;
    for (int j = 0; j <= NB; j++) { anAl[j] = a; a *= 0.75f; anLp[j] = 0; }
    anInit = true;
  }
  for (int i = 0; i < NB; i++) anAcc[i] = 0;
  anCnt = 0;
  anPkL = anPkR = 0;
}

static void anFrame(uint32_t idx, int32_t l, int32_t r) {
  int32_t aL = l < 0 ? -l : l;
  int32_t aR = r < 0 ? -r : r;
  if (aL > anPkL) anPkL = aL;
  if (aR > anPkR) anPkR = aR;
  if ((idx & 1) == 0) {
    float x = (float)(l + r) / 65536.0f;
    for (int j = 0; j <= NB; j++) {
      anLp[j] += anAl[j] * (x - anLp[j]);
      if (j > 0) anAcc[NB - j] += fabsf(anLp[j - 1] - anLp[j]);
    }
    anCnt++;
  }
}

static void anEnd() {
  if (!anCnt) return;
  for (int i = 0; i < NB; i++) {
    float v = anAcc[i] / anCnt;
    v = sqrtf(v * (5.0f + i * 0.9f) * SPEC_SENS);
    if (v > 1.0f) v = 1.0f;
    bandLevel[i] = v;
  }
  bandStamp = millis();
  float fl = anPkL / 32768.0f, fr = anPkR / 32768.0f;
  if (fl > vuPkL) vuPkL = fl;
  if (fr > vuPkR) vuPkR = fr;
}

#if AUDIO_HQ32
// ---- HQ engine --------------------------------------------------------
#define HQ_BLK        256
#define RING_BYTES    (RING_KB * 1024)
#define PREFILL_BYTES (PREFILL_KB * 1024)
#define FADE_FRAMES   384
#define TAIL_FRAMES   192
static int32_t hqBuf[HQ_BLK * 2];
static RingbufHandle_t audioRing = nullptr;
volatile uint32_t ringDrops = 0, ringUnderruns = 0;

// ---- bass / treble: shelving biquads (RBJ Audio-EQ-Cookbook) ----
static float    eqC[2][5];
static float    eqZ[2][2][2];
static uint16_t eqRateDone = 0;
static float    eqBassDone = 99.0f, eqTrebleDone = 99.0f;

static void eqDesignShelf(int stage, bool high, float f0, float dB, float fs) {
  if (f0 > fs * 0.45f) f0 = fs * 0.45f;
  float A  = powf(10.0f, dB / 40.0f);
  float w0 = 2.0f * 3.14159265f * f0 / fs;
  float cw = cosf(w0), sw = sinf(w0);
  float alpha = sw / 2.0f * sqrtf(2.0f);
  float sA = sqrtf(A);
  float b0, b1, b2, a0, a1, a2;
  if (!high) {
    b0 = A * ((A + 1) - (A - 1) * cw + 2 * sA * alpha);
    b1 = 2 * A * ((A - 1) - (A + 1) * cw);
    b2 = A * ((A + 1) - (A - 1) * cw - 2 * sA * alpha);
    a0 = (A + 1) + (A - 1) * cw + 2 * sA * alpha;
    a1 = -2 * ((A - 1) + (A + 1) * cw);
    a2 = (A + 1) + (A - 1) * cw - 2 * sA * alpha;
  } else {
    b0 = A * ((A + 1) + (A - 1) * cw + 2 * sA * alpha);
    b1 = -2 * A * ((A - 1) + (A + 1) * cw);
    b2 = A * ((A + 1) + (A - 1) * cw - 2 * sA * alpha);
    a0 = (A + 1) - (A - 1) * cw + 2 * sA * alpha;
    a1 = 2 * ((A - 1) - (A + 1) * cw);
    a2 = (A + 1) - (A - 1) * cw - 2 * sA * alpha;
  }
  eqC[stage][0] = b0 / a0;
  eqC[stage][1] = b1 / a0;
  eqC[stage][2] = b2 / a0;
  eqC[stage][3] = a1 / a0;
  eqC[stage][4] = a2 / a0;
}

static void eqDesign(uint16_t fs, float bdb, float tdb) {
  eqDesignShelf(0, false, BASS_HZ,   bdb, (float)fs);
  eqDesignShelf(1, true,  TREBLE_HZ, tdb, (float)fs);
  if (fs != eqRateDone) {
    for (int a = 0; a < 2; a++)
      for (int b = 0; b < 2; b++) { eqZ[a][b][0] = 0; eqZ[a][b][1] = 0; }
  }
  eqRateDone = fs; eqBassDone = bdb; eqTrebleDone = tdb;
}

static inline float eqRun(int st, int ch, float x) {
  const float *c = eqC[st];
  float *z = eqZ[st][ch];
  float y = c[0] * x + z[0];
  z[0] = c[1] * x - c[3] * y + z[1];
  z[1] = c[2] * x - c[4] * y;
  return y;
}

static inline float softLimit(float v) {
  const float T = 0.92f;
  float a = fabsf(v);
  if (a <= T) return v;
  float o = (a - T) / (1.0f - T);
  float y = T + (1.0f - T) * o / (1.0f + o);
  return v < 0 ? -y : y;
}

void onAudioData(const uint8_t *data, uint32_t len) {
  lastPcmMs = millis();
  if (!audioRing) return;
  if (xRingbufferSend(audioRing, data, len, 0) != pdTRUE) ringDrops++;
}

void audioTask(void *) {
  bool primed = false;
  bool haveOut = false;
  bool eqClean = true;
  int  waitMs = 0;
  int  fadeIn = FADE_FRAMES;
  uint32_t winFrames = 0, frameNo = 0;
  float lastL = 0, lastR = 0;
  float eqAmt = 0.0f;
  anBegin();

  for (;;) {
    if (flushRing) {
      flushRing = false;
      size_t fsz = 0;
      void *q;
      while ((q = xRingbufferReceiveUpTo(audioRing, &fsz, 0, HQ_BLK * 4)) != nullptr)
        vRingbufferReturnItem(audioRing, q);
      primed = false; waitMs = 0; fadeIn = FADE_FRAMES; haveOut = false;
    }

    if (!primed) {
      size_t used = RING_BYTES - xRingbufferGetCurFreeSize(audioRing);
      if (used >= PREFILL_BYTES || (used > 0 && waitMs >= 100)) {
        primed = true;
        waitMs = 0;
      } else {
        vTaskDelay(pdMS_TO_TICKS(5));
        waitMs += 5;
        continue;
      }
    }

    size_t sz = 0;
    uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(audioRing, &sz, pdMS_TO_TICKS(30), HQ_BLK * 4);
    if (!p) {
      if (haveOut && !i2sBusy) {
        for (int k = 0; k < TAIL_FRAMES; k++) {
          float f = 1.0f - (float)(k + 1) / TAIL_FRAMES;
          hqBuf[2 * k]     = (int32_t)(lastL * f);
          hqBuf[2 * k + 1] = (int32_t)(lastR * f);
        }
        i2s.write((const uint8_t *)hqBuf, TAIL_FRAMES * 8);
      }
      haveOut = false;
      if (audioPlaying) ringUnderruns++;
      primed = false;
      waitMs = 0;
      fadeIn = FADE_FRAMES;
      continue;
    }

    uint16_t fs = sampleRateHz;
    const float bdb = bassDb, tdb = trebleDb;
    if (fs != eqRateDone || bdb != eqBassDone || tdb != eqTrebleDone) eqDesign(fs, bdb, tdb);
    const float eqStep = 1.0f / (0.05f * (float)fs);
    const float tgtEq  = (fabsf(bdb) >= 0.25f || fabsf(tdb) >= 0.25f) ? 1.0f : 0.0f;
    const float eqComp = powf(10.0f, -0.7f * fmaxf(0.0f, fmaxf(bdb, tdb)) / 20.0f);

    const int16_t *s = (const int16_t *)p;
    uint32_t n = sz / 4;
    float g = hqGain;
    const float t = hqTarget;

    for (uint32_t k = 0; k < n; k++) {
      int32_t l = s[2 * k];
      int32_t r = s[2 * k + 1];
      anFrame(frameNo++, l, r);

      float xl = (float)l * (1.0f / 32768.0f);
      float xr = (float)r * (1.0f / 32768.0f);

      if (eqAmt > 0.0f || tgtEq > 0.5f) {
        if (eqAmt < tgtEq) { eqAmt += eqStep; if (eqAmt > tgtEq) eqAmt = tgtEq; }
        else if (eqAmt > tgtEq) { eqAmt -= eqStep; if (eqAmt < tgtEq) eqAmt = tgtEq; }
        float el = eqRun(1, 0, eqRun(0, 0, xl));
        float er = eqRun(1, 1, eqRun(0, 1, xr));
        xl += eqAmt * (el - xl);
        xr += eqAmt * (er - xr);
        eqClean = false;
      } else if (!eqClean) {
        for (int a = 0; a < 2; a++)
          for (int b = 0; b < 2; b++) { eqZ[a][b][0] = 0; eqZ[a][b][1] = 0; }
        eqClean = true;
      }

      if (g != t) {
        g += (t - g) * 0.0015f;
        if (fabsf(t - g) < 0.00001f) g = t;
      }
      float ramp = 1.0f;
      if (fadeIn > 0) { ramp = 1.0f - (float)fadeIn / FADE_FRAMES; fadeIn--; }
      float comp = 1.0f + eqAmt * (eqComp - 1.0f);
      float m = g * ramp * comp;

      hqBuf[2 * k]     = (int32_t)(softLimit(xl * m) * 2147483520.0f);
      hqBuf[2 * k + 1] = (int32_t)(softLimit(xr * m) * 2147483520.0f);
    }
    hqGain = g;
    vRingbufferReturnItem(audioRing, p);

    if (n) {
      lastL = (float)hqBuf[2 * (n - 1)];
      lastR = (float)hqBuf[2 * (n - 1) + 1];
      haveOut = true;
      if (!i2sBusy) i2s.write((const uint8_t *)hqBuf, n * 8);
    }

    winFrames += n;
    if (winFrames >= 1024) {
      anEnd();
      anBegin();
      winFrames = 0;
    }
  }
}
#endif

// ==========================================
// CANVASES (flicker-free graphics)
// ==========================================
GFXcanvas16 titleCv(TXT_W, 18);
GFXcanvas16 artistCv(TXT_W, 18);
GFXcanvas16 *vinylCv = nullptr;

int titleOff = 0, artistOff = 0;
int titleHold = 40, artistHold = 40;

// ==========================================
// DRAWING HELPERS
// ==========================================
void drawBluetoothIcon(int cx, int y, uint16_t col) {
  tft.drawLine(cx, y, cx, y + 18, col);
  tft.drawLine(cx, y, cx + 5, y + 5, col);
  tft.drawLine(cx + 5, y + 5, cx - 5, y + 13, col);
  tft.drawLine(cx, y + 18, cx + 5, y + 13, col);
  tft.drawLine(cx + 5, y + 13, cx - 5, y + 5, col);
}

// big Bluetooth glyph (used by the start-up logo)
void drawBtGlyph(int cx, int cy, float m, uint16_t col) {
  const int t[6][2] = { {0, -10}, {5, -5}, {-5, 5}, {0, 10}, {5, 5}, {-5, -5} };
  int px[6], py[6];
  for (int i = 0; i < 6; i++) { px[i] = cx + (int)(t[i][0] * m); py[i] = cy + (int)(t[i][1] * m); }
  for (int d = -1; d <= 1; d++) {
    tft.drawLine(px[0] + d, py[0], px[3] + d, py[3], col);
    tft.drawLine(px[0] + d, py[0], px[1] + d, py[1], col);
    tft.drawLine(px[1] + d, py[1], px[2] + d, py[2], col);
    tft.drawLine(px[3] + d, py[3], px[4] + d, py[4], col);
    tft.drawLine(px[4] + d, py[4], px[5] + d, py[5], col);
  }
}

void drawIconOnly(uint16_t col) {
  tft.fillRect(294, 0, 26, 26, BG);
  drawBluetoothIcon(305, 4, col);
}

void drawTopRight(uint16_t iconCol) {
  tft.fillRect(198, 0, SCR_W - 198, 26, BG);
  const char *t = btConnected ? (peerName[0] ? peerName : "Connected") : "Waiting...";
  char b[22];
  strncpy(b, t, 14);
  b[14] = 0;
  int w = strlen(b) * 6;
  tft.setTextSize(1);
  tft.setTextColor(btConnected ? C_WHITE : C_GREY);
  tft.setCursor(286 - w, 9);
  tft.print(b);
  drawBluetoothIcon(305, 4, iconCol);
}

// glowing accent line under the header; lvl 0..7 = beat brightness
int lastBeatLvl = -1;
void drawBeatLine(int lvl) {
  for (int x = 0; x < SCR_W; x += 4) {
    uint16_t c = mix565(accA, accB, x * 255 / (SCR_W - 1));
    c = mix565(c, C_WHITE, lvl * 28);
    tft.fillRect(x, 26, 4, 2, c);
  }
  lastBeatLvl = lvl;
}

int meLast[4] = {-1, -1, -1, -1};

void drawTopBar() {
  tft.fillRect(0, 0, SCR_W, 26, BG);
  const char *nm = "SHEHAN";
  tft.setTextSize(2);
  for (int i = 0; i < 6; i++) {
    tft.setTextColor(mix565(accA, accB, i * 255 / 5));
    tft.setCursor(10 + i * 12, 5);
    tft.print(nm[i]);
  }
  tft.setTextSize(1);
  tft.setTextColor(C_GREY);
  tft.setCursor(90, 12);
  tft.print("HI-FI PLAYER");
  for (int k = 0; k < 4; k++) meLast[k] = -1;
  tft.fillRect(168, 4, 30, 20, BG);
  drawBeatLine(0);
}

int currentState() {
  if (!btConnected) return ST_WAITING;
  if (audioPlaying) return ST_PLAYING;
  if (wasPlayed)    return ST_PAUSED;
  return ST_CONNECTED;
}

void drawChip(int st) {
  uint16_t col;
  const char *txt;
  switch (st) {
    case ST_PLAYING:   col = rgb(0, 225, 235);  txt = "PLAYING";       break;
    case ST_PAUSED:    col = rgb(255, 200, 40); txt = "PAUSED";        break;
    case ST_CONNECTED: col = rgb(40, 220, 110); txt = "CONNECTED";     break;
    default:           col = rgb(255, 120, 60); txt = "READY TO PAIR"; break;
  }
  tft.fillRoundRect(TXT_X, CHIP_Y, TXT_W, CHIP_H, 11, col);
  tft.drawRoundRect(TXT_X, CHIP_Y, TXT_W, CHIP_H, 11, mix565(col, C_WHITE, 120));
  tft.setTextColor(BG);
  tft.setTextSize(2);
  int w = strlen(txt) * 12;
  tft.setCursor(TXT_X + (TXT_W - w) / 2, CHIP_Y + 5);
  tft.print(txt);
}

void drawFmt() {
  tft.fillRect(TXT_X, FMT_Y - 3, TXT_W, 13, BG);
  tft.setTextSize(1);
  tft.setTextColor(C_GREY);
  tft.setCursor(TXT_X, FMT_Y);
  char b[40];
  if (btConnected) {
    uint16_t r = sampleRateHz;
    snprintf(b, sizeof(b), "%u.%ukHz SBC %dBIT", r / 1000, (r % 1000) / 100, AUDIO_HQ32 ? 32 : 16);
  } else {
    snprintf(b, sizeof(b), "A2DP SINK  SBC");
  }
  tft.print(b);
#if AUDIO_HQ32
  const int px = TXT_X + TXT_W - 74, py = FMT_Y - 3;
  bool eqOn = (fabsf(bassDb) >= 0.25f || fabsf(trebleDb) >= 0.25f);
  if (eqOn) {
    char e[16];
    snprintf(e, sizeof(e), "B%+d T%+d", (int)roundf(bassDb), (int)roundf(trebleDb));
    tft.fillRoundRect(px, py, 74, 12, 5, accB);
    tft.setTextColor(BG);
    tft.setCursor(px + (74 - (int)strlen(e) * 6) / 2, py + 2);
    tft.print(e);
  } else {
    tft.drawRoundRect(px, py, 74, 12, 5, trackCol);
    tft.setTextColor(trackCol);
    tft.setCursor(px + 19, py + 2);
    tft.print("EQ FLAT");
  }
#endif
}

void drawMarquee(GFXcanvas16 &cv, const char *text, uint16_t col, int off, int x, int y) {
  cv.fillScreen(BG);
  cv.setTextSize(2);
  cv.setTextColor(col);
  cv.setTextWrap(false);
  int w = strlen(text) * 12;
  if (w <= TXT_W) {
    cv.setCursor(0, 1);
    cv.print(text);
  } else {
    cv.setCursor(-off, 1);
    cv.print(text);
    cv.setCursor(-off + w + 40, 1);
    cv.print(text);
  }
  tft.drawRGBBitmap(x, y, cv.getBuffer(), TXT_W, 18);
}

void drawAlbumLine() {
  tft.fillRect(TXT_X, ALBUM_Y, TXT_W, 12, BG);
  tft.setTextColor(C_GREY);
  tft.setTextSize(1);
  tft.setCursor(TXT_X, ALBUM_Y + 2);
  char buf[32];
  strncpy(buf, curAlbum, 30);
  buf[30] = 0;
  tft.print(buf);
}

void drawTextBlock() {
  drawMarquee(titleCv, curTitle, C_WHITE, titleOff, TXT_X, TITLE_Y);
  drawMarquee(artistCv, curArtist, mix565(accA, C_WHITE, 110), artistOff, TXT_X, ARTIST_Y);
  drawAlbumLine();
}

// ---- smooth mirrored spectrum -----------------
float barVal[NB];
int   barN[NB], peakN[NB], peakHold[NB], capS[NB];
int   idleMsgShown = 0;            // 0 = none, otherwise player state + 1

static inline int spX(int i) { return SP_X + i * (SP_BW + SP_GAP); }
static inline uint16_t tipAt(int s) { return mix565(colU[s], C_WHITE, 140); }

void spUnit(int i, int s, uint16_t col) {          // bar unit s (0 = bottom)
  tft.fillRect(spX(i), SP_BASE - (s + 1) * SP_UH + 1, SP_BW, SP_UH, col);
}
void spErase(int i, int s) {                       // restores panel colour (+ grid line)
  int y = SP_BASE - (s + 1) * SP_UH + 1;
  tft.fillRect(spX(i), y, SP_BW, SP_UH, cardCol);
  if (((s + 1) % 5) == 0) tft.fillRect(spX(i), y, SP_BW, 1, gridCol);
}
void spRefl(int i, int r, uint16_t col) {          // reflection unit r (0 = next to baseline)
  tft.fillRect(spX(i), SP_BASE + 2 + r * SP_UH, SP_BW, SP_UH, col);
}

void drawSpectrumGrid() {
  tft.fillRoundRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, 8, cardCol);
  tft.drawRoundRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, 8, accDim);
  for (int s = 4; s < SP_NU; s += 5)               // faint level grid
    tft.drawFastHLine(PANEL_X + 6, SP_BASE - (s + 1) * SP_UH + 1, PANEL_W - 12, gridCol);
  tft.drawFastHLine(SP_X - 2, SP_BASE + 1, NB * (SP_BW + SP_GAP) - SP_GAP + 4, accDim);

  const int L = 9;                                 // corner brackets
  const int x0 = PANEL_X + 2, x1 = PANEL_X + PANEL_W - 3;
  const int y0 = PANEL_Y + 2, y1 = PANEL_Y + PANEL_H - 3;
  tft.drawFastHLine(x0, y0, L, accA);          tft.drawFastVLine(x0, y0, L, accA);
  tft.drawFastHLine(x1 - L + 1, y0, L, accA);  tft.drawFastVLine(x1, y0, L, accA);
  tft.drawFastHLine(x0, y1, L, accA);          tft.drawFastVLine(x0, y1 - L + 1, L, accA);
  tft.drawFastHLine(x1 - L + 1, y1, L, accA);  tft.drawFastVLine(x1, y1 - L + 1, L, accA);

  for (int i = 0; i < NB; i++) {
    barN[i] = 0; peakN[i] = 0; peakHold[i] = 0; capS[i] = -1;
    spUnit(i, 0, restCol);                         // resting dot line
  }
  idleMsgShown = 0;
}

// status text in the panel while nothing is playing
void drawIdleMsg(int st) {
  const char *m;
  int sz;
  switch (st) {
    case ST_PAUSED:    m = "PAUSED";                    sz = 2; break;
    case ST_CONNECTED: m = "PRESS PLAY ON YOUR PHONE";  sz = 1; break;
    default:           m = "WAITING FOR BLUETOOTH";     sz = 1; break;
  }
  int w = strlen(m) * 6 * sz;
  tft.setTextSize(sz);
  tft.setTextColor(mix565(accA, C_WHITE, 90));
  tft.setCursor(PANEL_X + (PANEL_W - w) / 2, PANEL_Y + (sz == 2 ? 22 : 25));
  tft.print(m);
}

// live == false  ->  bars fall to rest and stay still (no idle animation)
void updateSpectrum(bool live, uint32_t tick, bool draw) {
  static float prevBand[NB];       // one frame behind = in sync with the DAC buffer
  for (int i = 0; i < NB; i++) {
    float t = live ? prevBand[i] : 0.0f;
    prevBand[i] = bandLevel[i];

    if (t > barVal[i]) barVal[i] = barVal[i] * 0.25f + t * 0.75f;
    else if (live)     barVal[i] = barVal[i] * 0.88f + t * 0.12f;
    else               barVal[i] = barVal[i] * 0.78f;             // quick, smooth drop
    if (!live && barVal[i] < 0.02f) barVal[i] = 0.0f;

    if (!draw) continue;

    int n = (int)(barVal[i] * SP_NU + 0.5f);
    if (n > SP_NU) n = SP_NU;
    if (n < 0) n = 0;

    int old = barN[i];
    if (n > old) {
      if (old > 0) spUnit(i, old - 1, colU[old - 1]);              // old tip -> normal colour
      for (int s = old; s < n; s++) {
        spUnit(i, s, colU[s]);
        if (s < SP_RU) spRefl(i, s, colR[s]);
      }
      spUnit(i, n - 1, tipAt(n - 1));                              // glowing tip
    } else if (n < old) {
      for (int s = n; s < old; s++) {
        spErase(i, s);
        if (s < SP_RU) spRefl(i, s, cardCol);
      }
      if (n > 0) spUnit(i, n - 1, tipAt(n - 1));
      else       spUnit(i, 0, restCol);
    }
    barN[i] = n;

    // falling peak cap (drops fast when nothing is playing)
    if (n >= peakN[i]) { peakN[i] = n; peakHold[i] = live ? 12 : 0; }
    else if (peakHold[i] > 0) peakHold[i]--;
    else if (!live || (tick & 1) == 0) peakN[i]--;

    int newCap = (peakN[i] > n) ? peakN[i] - 1 : -1;
    if (capS[i] != newCap) {
      if (capS[i] >= n) {
        spErase(i, capS[i]);
        if (capS[i] == 0 && n == 0) spUnit(i, 0, restCol);
      }
      if (newCap >= 0) spUnit(i, newCap, C_WHITE);
      capS[i] = newCap;
    }
  }
}

// ---- gradient bars (progress / volume) --------
void paintBar(int x, int y, int w, int h, int px) {
  if (px > w) px = w;
  for (int p = 0; p < px; p += 4) {
    int cw = px - p;
    if (cw > 4) cw = 4;
    tft.fillRect(x + p, y, cw, h, mix565(accA, accB, p * 255 / w));
  }
  if (px < w) tft.fillRect(x + px, y, w - px, h, trackCol);
}

int pgPx = 0, lastElSec = -1;
uint32_t lastDurShown = 0xFFFFFFFF;

void fmtTime(char *b, uint32_t ms) {
  uint32_t s = ms / 1000;
  snprintf(b, 10, "%lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

void drawTimeLeft(uint32_t ms) {
  char b[10];
  fmtTime(b, ms);
  tft.fillRect(8, PG_Y - 2, 34, 8, BG);
  tft.setTextSize(1);
  tft.setTextColor(C_WHITE);
  tft.setCursor(8, PG_Y - 2);
  tft.print(b);
}

void drawTimeRight(uint32_t ms) {
  char b[10];
  if (ms) fmtTime(b, ms);
  else    strcpy(b, "--:--");
  tft.fillRect(282, PG_Y - 2, 36, 8, BG);
  tft.setTextSize(1);
  tft.setTextColor(C_GREY);
  tft.setCursor(282, PG_Y - 2);
  tft.print(b);
}

void paintProgress(int px) {
  tft.fillRect(PG_X - 6, PG_Y - 6, PG_W + 12, PG_H + 12, BG);
  paintBar(PG_X, PG_Y, PG_W, PG_H, px);
  if (px > 0) {                                    // glowing knob
    int cy = PG_Y + PG_H / 2;
    tft.fillCircle(PG_X + px, cy, 5, accDim);
    tft.fillCircle(PG_X + px, cy, 3, C_WHITE);
  }
}

void drawProgressStatic() {
  pgPx = 0;
  lastElSec = -1;
  lastDurShown = 0xFFFFFFFF;
  paintProgress(0);
}

void updateProgress() {
  int sec = elapsedMs / 1000;
  if (sec != lastElSec) { lastElSec = sec; drawTimeLeft(elapsedMs); }
  if (durMs != lastDurShown) { lastDurShown = durMs; drawTimeRight(durMs); }
  int target = 0;
  if (durMs) {
    uint32_t e = elapsedMs > durMs ? durMs : elapsedMs;
    target = (int)((uint64_t)e * PG_W / durMs);
  }
  if (target != pgPx) {
    pgPx = target;
    paintProgress(pgPx);
  }
}

int volPx = 0, lastVolPct = -2;

void drawSpeakerIcon(uint16_t col) {
  tft.fillRect(10, 228, 4, 6, col);
  tft.fillTriangle(14, 228, 21, 224, 21, 238, col);
  tft.fillTriangle(14, 228, 21, 238, 14, 234, col);
  tft.drawFastVLine(25, 227, 8, col);
  tft.drawFastVLine(28, 225, 12, col);
}

void drawVolPct(int pct) {
  tft.fillRect(282, VOL_Y - 3, 36, 8, BG);
  tft.setTextSize(1);
  tft.setTextColor(C_WHITE);
  tft.setCursor(282, VOL_Y - 3);
  if (pct >= 0) { tft.print(pct); tft.print("/10"); }
  else          tft.print("--");
}

void paintVolume(int px) {
  tft.fillRect(VOL_X - 4, VOL_Y - 3, VOL_W + 8, VOL_H + 6, BG);
  paintBar(VOL_X, VOL_Y, VOL_W, VOL_H, px);
  if (px > 0) tft.fillCircle(VOL_X + px, VOL_Y + 1, 3, C_WHITE);
}

void drawVolumeStatic() {
  drawSpeakerIcon(accA);
  volPx = 0;
  lastVolPct = -2;
  paintVolume(0);
}

void updateVolume() {
  int v = volumeRaw;
  int target = v < 0 ? 0 : (v * VOL_W / 127);
  if (volPx != target) {                      // eased: no big redraw bursts
    int diff = target - volPx;
    int step = diff / 4;
    if (step == 0) step = diff > 0 ? 1 : -1;
    volPx += step;
    paintVolume(volPx);
  }
  int pct = rawToLevel(v);
  if (pct != lastVolPct) { lastVolPct = pct; drawVolPct(pct); }
}

// ---- spinning disc with radial spectrum -------
float vinAng = 0, vinVel = 0;
bool  vinylDirty = true;
bool  vinLive = false;      // true while audio is really flowing
int   vinMode = 0;          // 0 = "S", 1 = pause icon, 3 = play icon

static void drawArc(GFXcanvas16 &c, int cx, int cy, int r, float a0, float a1, uint16_t col) {
  int steps = (int)((a1 - a0) * r / 2.0f) + 2;
  for (int k = 0; k <= steps; k++) {
    float a = a0 + (a1 - a0) * k / steps;
    c.drawPixel(cx + (int)(r * cosf(a)), cy + (int)(r * sinf(a)), col);
  }
}

void drawVinyl(float ang, float bass) {
  if (!vinylCv || !vinylCv->getBuffer()) return;
  GFXcanvas16 &c = *vinylCv;
  const int C = VIN_S / 2;
  c.fillScreen(BG);

  if (bass < 0) bass = 0;
  if (bass > 1) bass = 1;
  uint16_t glow = vinLive ? mix565(accDim, accA, (int)(bass * 255)) : accDim;

  // radial spectrum bars around the disc (still + dim when nothing plays)
  for (int i = 0; i < NB; i++) {
    float a = ang * 0.15f + i * (6.2831853f / NB);
    float ca = cosf(a), sa = sinf(a);
    float v = barVal[i];
    if (v > 1.0f) v = 1.0f;
    int len = 2 + (int)(v * 15);
    int x0 = C + (int)(39 * ca), y0 = C + (int)(39 * sa);
    int x1 = C + (int)((39 + len) * ca), y1 = C + (int)((39 + len) * sa);
    int k = i < NB / 2 ? i : NB - 1 - i;
    uint16_t col = mix565(accA, accB, k * 255 / (NB / 2 - 1));
    if (!vinLive && len <= 3) col = mix565(BG, col, 110);
    c.drawLine(x0, y0, x1, y1, col);
    c.drawLine(x0 + 1, y0, x1 + 1, y1, col);
    c.drawLine(x0, y0 + 1, x1, y1 + 1, col);
    if (len > 6) c.drawPixel(x1, y1, C_WHITE);
  }

  // glow rings + disc
  c.drawCircle(C, C, 37, glow);
  c.drawCircle(C, C, 36, mix565(BG, glow, 150));
  if (bass > 0.55f) c.drawCircle(C, C, 38, mix565(BG, glow, 120));
  c.fillCircle(C, C, 34, rgb(18, 18, 28));

  // sheen + grooves
  for (int k = 0; k < 2; k++) {
    float a = (k ? 3.14159265f : 0.0f) + 0.8f;
    float w = 0.30f;
    c.fillTriangle(C, C,
                   C + (int)(33 * cosf(a - w)), C + (int)(33 * sinf(a - w)),
                   C + (int)(33 * cosf(a + w)), C + (int)(33 * sinf(a + w)),
                   rgb(40, 40, 58));
  }
  for (int r = 20; r <= 32; r += 3) c.drawCircle(C, C, r, rgb(8, 8, 12));

  // rotating tech arcs
  drawArc(c, C, C, 29, ang * 1.6f, ang * 1.6f + 1.0f, accB);
  drawArc(c, C, C, 30, ang * 1.6f, ang * 1.6f + 1.0f, accB);
  drawArc(c, C, C, 29, 3.14159265f - ang * 1.3f, 3.14159265f - ang * 1.3f + 1.0f, accA);
  drawArc(c, C, C, 30, 3.14159265f - ang * 1.3f, 3.14159265f - ang * 1.3f + 1.0f, accA);

  // label with state icon
  c.fillCircle(C, C, 16, accDark);
  c.fillCircle(C, C, 14, accA);
  if (vinMode == 1) {                                   // pause
    c.fillRect(C - 5, C - 6, 4, 12, BG);
    c.fillRect(C + 1, C - 6, 4, 12, BG);
  } else if (vinMode == 3) {                            // play
    c.fillTriangle(C - 4, C - 7, C - 4, C + 7, C + 7, C, BG);
  } else {
    c.setTextSize(2);
    c.setTextColor(BG);
    c.setCursor(C - 6, C - 7);
    c.print("S");
  }

  // rotating markers
  for (int k = 0; k < 2; k++) {
    float a = ang + k * 3.14159265f;
    c.fillCircle(C + (int)(26 * cosf(a)), C + (int)(26 * sinf(a)), 2, C_WHITE);
  }

  tft.drawRGBBitmap(VIN_X, VIN_Y, c.getBuffer(), VIN_S, VIN_S);
}

// vertical gradient rail between disc and text
void drawRail() {
  for (int y = 36; y < 122; y += 2)
    tft.fillRect(122, y, 2, 2, mix565(accA, accB, (y - 36) * 255 / 86));
}

// mini equalizer in the header (real data, rests flat when nothing plays)
void drawMiniEq(bool live) {
  static float h[4];
  const int idx[4] = {1, 5, 10, 15};
  for (int k = 0; k < 4; k++) {
    float t = live ? barVal[idx[k]] : 0.0f;
    h[k] += (t - h[k]) * 0.5f;
    int hh = 2 + (int)(h[k] * 12);
    if (hh == meLast[k]) continue;
    int x = 170 + k * 6;
    tft.fillRect(x, 6, 4, 16, BG);
    tft.fillRect(x, 22 - hh, 4, hh, mix565(accA, accB, k * 85));
    meLast[k] = hh;
  }
}

// quick colour sweep when a new song changes the theme
void themeSwipe() {
  for (int x = -12; x < SCR_W; x += 12) {
    if (x >= 0) tft.fillRect(x, 28, 12, SCR_H - 28, mix565(accA, accB, x * 255 / SCR_W));
    if (x - 12 >= 0) tft.fillRect(x - 12, 28, 12, SCR_H - 28, BG);
    delay(3);
  }
  tft.fillRect(SCR_W - 12, 28, 12, SCR_H - 28, BG);
}

// ---- full UI --------------------------------
void drawFullUI() {
  tft.fillScreen(BG);
  drawTopBar();
  drawTopRight(0x7BEF);
  drawRail();
  drawTextBlock();
  drawChip(currentState());
  drawFmt();
  drawSpectrumGrid();
  drawProgressStatic();
  drawVolumeStatic();
  vinylDirty = true;
  eqPopupOn = false;
}

// ==========================================
// ROTARY ENCODER + BIG POP-UP WINDOW
// ==========================================
enum { M_VOL = 0, M_BASS = 1, M_TREBLE = 2, M_PRESET = 3 };

struct EqPreset { const char *name; float bass, treble; };
static const EqPreset PRESETS[] = {
  {"FLAT", 0, 0}, {"POP", 3, 3}, {"CLASSIC", 1, 3}, {"ROCK", 5, 4},
  {"JAZZ", 3, 2}, {"VOCAL", -2, 3}, {"BASS BOOST", 8, 0}, {"DANCE", 6, 3}
};                                        // names: max 10 characters
#define N_PRESETS ((int)(sizeof(PRESETS) / sizeof(PRESETS[0])))

float   bassTgt = 0, trebleTgt = 0;      // targets (bassDb / trebleDb glide toward these)
int     presetIdx = 0;                   // -1 = CUSTOM
int     popMode = M_VOL;
uint8_t popDirty = 0;                    // 0x01 number+bar, 0x02 bar only, 0x40 mode change, 0x80 full frame
float   barDisp = 0;                     // eased bar position (volume 0..1, bass/treble -1..1)
int     popVolShown = -999;

static float encSpd = 0;                 // turning speed estimate (counts, decays over ~120 ms)
static float volAcc = 0, eqAcc = 0;      // sub-step accumulators = smooth fractional steps
static int   presetAcc = 0;

// ---- encoder: interrupt + quadrature table (invalid / bounce steps are ignored) ----
DRAM_ATTR static const int8_t encTab[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
static volatile uint8_t encPrev = 0;
static volatile int32_t encRaw  = 0;
static portMUX_TYPE     encMux  = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR encISR() {
  uint8_t cur = (gpio_get_level((gpio_num_t)ENC_CLK) << 1) | gpio_get_level((gpio_num_t)ENC_DT);
  int8_t d = encTab[(encPrev << 2) | cur];
  encPrev = cur;
  portENTER_CRITICAL_ISR(&encMux);
  encRaw += ENC_REVERSE ? -d : d;
  portEXIT_CRITICAL_ISR(&encMux);
}

static void encInit() {
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT,  INPUT_PULLUP);
  pinMode(ENC_SW,  INPUT_PULLUP);
  encPrev = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT),  encISR, CHANGE);
}

static int encTake() {                    // counts since last call
  portENTER_CRITICAL(&encMux);
  int d = encRaw / ENC_STEPS;
  encRaw -= d * ENC_STEPS;
  portEXIT_CRITICAL(&encMux);
  return d;
}

// 0 = nothing, 1 = short click, 2 = long press
static int btnPoll(uint32_t now) {
  static bool raw = false, stable = false, longDone = false;
  static uint32_t chg = 0, downAt = 0;
  bool r = (digitalRead(ENC_SW) == LOW);
  if (r != raw) { raw = r; chg = now; }
  if (now - chg < 25) return 0;
  if (raw != stable) {
    stable = raw;
    if (stable) { downAt = now; longDone = false; }
    else if (!longDone) return 1;
  }
  if (stable && !longDone && now - downAt > 700) { longDone = true; return 2; }
  return 0;
}

// ---- volume (also moves the phone's slider, rate-limited) ----
static bool     volPhonePending = false;
static uint32_t volPhoneLast = 0;

static void setVolumeLocal(int v) {
  v = constrain(v, 0, 127);
  volumeRaw = v;
  lastLocalVol = millis();
#if AUDIO_HQ32
  hqTarget = volToGain(v);
#endif
  volPhonePending = true;
}

// ---- pop-up window ----
static inline uint16_t popBg() { return mix565(BG, accA, 26); }

static float popTarget(int mode) {
  if (mode == M_VOL)    return (volumeRaw >= 0 ? volumeRaw : 127) / 127.0f;
  if (mode == M_BASS)   return bassTgt / EQ_RANGE_DB;
  if (mode == M_TREBLE) return trebleTgt / EQ_RANGE_DB;
  return 0.0f;
}

static void popupFrame() {
  idleMsgShown = 0;
  tft.fillRoundRect(PW_X, PW_Y, PW_W, PW_H, 10, popBg());
  tft.drawRoundRect(PW_X, PW_Y, PW_W, PW_H, 10, accA);
  tft.drawRoundRect(PW_X + 1, PW_Y + 1, PW_W - 2, PW_H - 2, 9, accA);
  tft.drawRoundRect(PW_X - 2, PW_Y - 2, PW_W + 4, PW_H + 4, 12, accDim);
}

static void popupAnimate() {              // quick "grow from the centre" opening
  for (int s = 1; s <= 6; s++) {
    int w = PW_W * s / 6, h = PW_H * s / 6;
    int x = PW_X + (PW_W - w) / 2, y = PW_Y + (PW_H - h) / 2;
    tft.fillRoundRect(x, y, w, h, 10, popBg());
    tft.drawRoundRect(x, y, w, h, 10, accA);
    delay(5);
  }
}

static void popupTabs() {
  static const char *lab[4] = {"VOL", "BASS", "TREBLE", "EQ"};
  uint16_t bg = popBg();
  const int tw = 58, gap = 4, x0 = PW_X + (PW_W - (4 * tw + 3 * gap)) / 2, y = PW_Y + 9;
  tft.setTextSize(1);
  for (int i = 0; i < 4; i++) {
    int x = x0 + i * (tw + gap);
    if (i == popMode) {
      tft.fillRoundRect(x, y, tw, 16, 6, accA);
      tft.setTextColor(BG, accA);
    } else {
      tft.fillRoundRect(x, y, tw, 16, 6, bg);
      tft.drawRoundRect(x, y, tw, 16, 6, accDim);
      tft.setTextColor(C_GREY, bg);
    }
    tft.setCursor(x + (tw - (int)strlen(lab[i]) * 6) / 2, y + 4);
    tft.print(lab[i]);
  }
}

// everything that does not change while turning: scale labels + hint
static void popupModeStatic() {
  uint16_t bg = popBg();
  tft.fillRect(PW_X + 4, PW_Y + 30, PW_W - 8, PW_H - 34, bg);
  tft.setTextSize(1);
  tft.setTextColor(C_GREY, bg);
  const char *hint;
  if (popMode == M_VOL) {
    tft.setCursor(PB_X, PB_Y + 20);               tft.print("0");
    tft.setCursor(PB_X + PB_W - 12, PB_Y + 20);   tft.print("10");
    hint = "TURN VOLUME   CLICK EQ MENU";
  } else if (popMode == M_PRESET) {
    hint = "TURN CHOOSE  CLICK NEXT  HOLD FLAT";
  } else {
    tft.setCursor(PB_X, PB_Y + 20);               tft.print("-12");
    tft.setCursor(PB_X + PB_W / 2 - 3, PB_Y + 20); tft.print("0");
    tft.setCursor(PB_X + PB_W - 18, PB_Y + 20);   tft.print("+12");
    hint = "TURN ADJUST  CLICK NEXT  HOLD RESET";
  }
  tft.setCursor(PW_X + (PW_W - (int)strlen(hint) * 6) / 2, PW_Y + PW_H - 16);
  tft.print(hint);
}

// BIG digits. Fixed-width strings + opaque text = no flicker, no clearing needed.
static void drawPopNumber() {
  uint16_t bg = popBg();
  char b[16];
  if (popMode == M_VOL) {
    int v = volumeRaw >= 0 ? volumeRaw : 127;
    popVolShown = volumeRaw;
    snprintf(b, sizeof(b), "%2d", rawToLevel(v));
    const int x = PW_X + (PW_W - 132) / 2, y = PW_Y + 32;
    tft.setTextSize(6);
    tft.setTextColor(C_WHITE, bg);
    tft.setCursor(x, y);
    tft.print(b);
    tft.setTextSize(3);
    tft.setTextColor(accA, bg);
    tft.setCursor(x + 78, y + 24);
    tft.print("/10");
  } else if (popMode == M_PRESET) {
    const char *nm = presetIdx >= 0 ? PRESETS[presetIdx].name : "CUSTOM";
    int L = strlen(nm), pad = (10 - L) / 2;
    memset(b, ' ', 10);
    memcpy(b + pad, nm, L);
    b[10] = 0;
    tft.setTextSize(4);
    tft.setTextColor(accA, bg);
    tft.setCursor(PW_X + (PW_W - 240) / 2, PW_Y + 38);
    tft.print(b);
    char n[12], c[12];
    if (presetIdx >= 0) snprintf(n, sizeof(n), "%d/%d", presetIdx + 1, N_PRESETS);
    else                snprintf(n, sizeof(n), "-/%d", N_PRESETS);
    int nl = strlen(n), np = (9 - nl) / 2;
    memset(c, ' ', 9);
    memcpy(c + np, n, nl);
    c[9] = 0;
    tft.setTextSize(2);
    tft.setTextColor(C_WHITE, bg);
    tft.setCursor(PW_X + (PW_W - 108) / 2, PW_Y + 78);
    tft.print(c);
  } else {
    float db = (popMode == M_BASS) ? bassTgt : trebleTgt;
    if (fabsf(db) < 0.05f) db = 0.0f;
    snprintf(b, sizeof(b), "%+5.1f", db);
    uint16_t col = db > 0.04f ? accA : (db < -0.04f ? accB : (uint16_t)C_WHITE);
    const int x = PW_X + (PW_W - 208) / 2, y = PW_Y + 32;
    tft.setTextSize(6);
    tft.setTextColor(col, bg);
    tft.setCursor(x, y);
    tft.print(b);
    tft.setTextSize(2);
    tft.setTextColor(C_GREY, bg);
    tft.setCursor(x + 184, y + 32);
    tft.print("dB");
  }
}

// animated bar (no clearing needed: every pixel is repainted)
static void drawPopBar() {
  uint16_t bg = popBg();
  if (popMode == M_VOL) {
    float f = barDisp < 0 ? 0 : (barDisp > 1 ? 1 : barDisp);
    int px = (int)(f * PB_W + 0.5f);
    paintBar(PB_X, PB_Y, PB_W, PB_H, px);
    if (px > 0) tft.fillRect(PB_X + (px > 3 ? px - 3 : 0), PB_Y, 3, PB_H, C_WHITE);
  } else if (popMode == M_PRESET) {
    tft.fillRect(PB_X, PB_Y - 2, PB_W, PB_H + 6, bg);
    const int sp = 22, x0 = PW_X + (PW_W - (N_PRESETS - 1) * sp) / 2, cy = PB_Y + 6;
    for (int i = 0; i < N_PRESETS; i++) {
      if (i == presetIdx) {
        tft.fillCircle(x0 + i * sp, cy, 6, accA);
        tft.fillCircle(x0 + i * sp, cy, 3, C_WHITE);
      } else {
        tft.fillCircle(x0 + i * sp, cy, 3, trackCol);
      }
    }
  } else {
    float f = barDisp < -1 ? -1 : (barDisp > 1 ? 1 : barDisp);
    const int half = PB_W / 2, cx = PB_X + half;
    int px = (int)(fabsf(f) * half + 0.5f);
    tft.fillRect(PB_X, PB_Y, PB_W, PB_H, trackCol);
    if (f > 0)      tft.fillRect(cx, PB_Y, px, PB_H, accA);
    else if (f < 0) tft.fillRect(cx - px, PB_Y, px, PB_H, accB);
    if (px > 0) tft.fillRect(f >= 0 ? cx + px - 3 : cx - px, PB_Y, 3, PB_H, C_WHITE);
    tft.drawFastVLine(cx, PB_Y - 4, PB_H + 8, C_WHITE);
  }
}

static void popupRender() {
  if (!popDirty) return;
  uint8_t d = popDirty;
  popDirty = 0;
  if (d & 0x80) { popupFrame(); d |= 0x40; }
  if (d & 0x40) { popupTabs(); popupModeStatic(); d |= 0x01; }
  if (d & 0x01) { drawPopNumber(); drawPopBar(); }
  else if (d & 0x02) drawPopBar();
}

// closing: wipe the window area and repaint everything it covered
static void popupClose() {
  eqPopupOn = false;
  popMode = M_VOL;
  tft.fillRect(PW_X - 3, PW_Y - 3, PW_W + 6, PW_H + 6, BG);
  drawRail();
  drawTextBlock();
  drawChip(currentState());
  drawFmt();
  drawSpectrumGrid();
  vinylDirty = true;
}

static void popupOpen(int mode, uint32_t now) {
  eqPopupUntil = now + POPUP_MS;
  if (!eqPopupOn) {
    eqPopupOn = true;
    popMode = mode;
    barDisp = popTarget(mode);
    volAcc = 0; eqAcc = 0; presetAcc = 0;
    popupAnimate();
    popDirty = 0x80;
    return;
  }
  if (mode == popMode) return;
  popMode = mode;
  barDisp = popTarget(mode);
  volAcc = 0; eqAcc = 0; presetAcc = 0;
  popDirty |= 0x40;
}

// ~40 times per second: closes the window, eases the bar, draws
static void popupTick(uint32_t now) {
  static uint32_t last = 0;
  if (!eqPopupOn) return;
  if ((int32_t)(now - eqPopupUntil) > 0) { popupClose(); return; }
  if (now - last < 25) return;
  last = now;

  if (popMode == M_VOL && volumeRaw != popVolShown) popDirty |= 0x01;   // phone changed it
  if (popMode != M_PRESET) {
    float tgt = popTarget(popMode);
    float diff = tgt - barDisp;
    if (fabsf(diff) > 0.0004f) {
      barDisp += diff * 0.35f;
      if (fabsf(tgt - barDisp) < 0.002f) barDisp = tgt;
      popDirty |= 0x02;
    }
  }
  popupRender();
}

// does the current bass/treble match a preset? otherwise CUSTOM
static void syncPreset() {
  int f = -1;
  for (int i = 0; i < N_PRESETS; i++)
    if (PRESETS[i].bass == bassTgt && PRESETS[i].treble == trebleTgt) { f = i; break; }
  presetIdx = f;
  popDirty |= 0x01;
}

static float stepToward(float cur, float tgt, float st) {
  float d = tgt - cur;
  if (fabsf(d) <= st) return tgt;
  return cur + (d > 0 ? st : -st);
}

// call every loop pass (fast): encoder, button, EQ glide, phone volume sync
static void inputPoll(uint32_t now) {
  static uint32_t lastSlew = 0, lastT = 0;

  // turning-speed estimate: decays with a ~120 ms time constant
  if (lastT && encSpd > 0.01f) encSpd *= expf(-(float)(now - lastT) / 120.0f);
  else if (encSpd <= 0.01f) encSpd = 0;
  lastT = now;

  int b = btnPoll(now);
  if (b == 1) {
    popupOpen(eqPopupOn ? (popMode + 1) % 4 : M_BASS, now);
    eqPopupUntil = now + POPUP_MS;
  } else if (b == 2 && eqPopupOn) {
    eqPopupUntil = now + POPUP_MS;
    if (popMode == M_BASS)        { bassTgt = 0;   syncPreset(); }
    else if (popMode == M_TREBLE) { trebleTgt = 0; syncPreset(); }
    else if (popMode == M_PRESET) {
      presetIdx = 0; bassTgt = PRESETS[0].bass; trebleTgt = PRESETS[0].treble; popDirty |= 0x01;
    }
  }

  // counts go into a queue and are applied in small, evenly timed portions = smooth feel
  static int      encQ = 0;
  static uint32_t lastApply = 0;
  int raw = encTake();
#if ENC_DEBUG
  if (raw) Serial.printf("enc counts: %d\n", raw);
#endif
  if (raw) { encSpd += fabsf((float)raw); encQ += raw; }
  int d = 0;
  if (encQ && now - lastApply >= ENC_APPLY_MS) {
    int n = abs(encQ) / 3;                       // catch up faster when many counts are waiting
    if (n < 1) n = 1;
    d = encQ > 0 ? n : -n;
    encQ -= d;
    lastApply = now;
  }
  if (d) {
    float mult = 1.0f + fmaxf(0.0f, encSpd - 4.0f) * ACCEL_GAIN;    // continuous acceleration (off when ACCEL_GAIN = 0)
    if (mult > ACCEL_MAX) mult = ACCEL_MAX;

    int mode = eqPopupOn ? popMode : M_VOL;
    if (!eqPopupOn) popupOpen(M_VOL, now);
    eqPopupUntil = now + POPUP_MS;

    if (mode == M_VOL) {
      volAcc += d * VOL_PER_COUNT * mult;                           // fast spin = bigger jumps
      int w = (int)volAcc;                                          // whole levels only, rest is kept
      if (w) {
        volAcc -= w;
        int base = volumeRaw >= 0 ? rawToLevel(volumeRaw) : VOL_LEVELS;
        setVolumeLocal(levelToRaw(constrain(base + w, 0, VOL_LEVELS)));
        popDirty |= 0x01;
      }
    } else if (mode == M_PRESET) {
      presetAcc += d;                                               // one preset per physical click
      int steps = presetAcc / PRESET_COUNTS_PER_STEP;
      if (steps) {
        presetAcc -= steps * PRESET_COUNTS_PER_STEP;
        int i = presetIdx;
        if (i < 0) i = steps > 0 ? -1 : 0;
        i = ((i + steps) % N_PRESETS + N_PRESETS) % N_PRESETS;
        presetIdx = i;
        bassTgt = PRESETS[i].bass;
        trebleTgt = PRESETS[i].treble;
        popDirty |= 0x01;
      }
    } else {
      eqAcc += d * EQ_PER_COUNT * mult;
      float steps = truncf(eqAcc / EQ_QUANT);
      if (steps != 0.0f) {
        eqAcc -= steps * EQ_QUANT;
        float &t = (mode == M_BASS) ? bassTgt : trebleTgt;
        t = constrain(t + steps * EQ_QUANT, -EQ_RANGE_DB, EQ_RANGE_DB);
        syncPreset();
      }
    }
  }

  // bass / treble glide to their targets (no sudden jumps, even for presets)
  if (now - lastSlew >= 15) {
    lastSlew = now;
    float cb = bassDb, ct = trebleDb;
    if (cb != bassTgt || ct != trebleTgt) {
      bassDb   = stepToward(cb, bassTgt,   0.5f);
      trebleDb = stepToward(ct, trebleTgt, 0.5f);
      eqUiDirty = true;
    }
  }

  // tell the phone our volume (max ~12 times / second)
  if (volPhonePending && btConnected && now - volPhoneLast >= 80) {
    volPhonePending = false;
    volPhoneLast = now;
    lastLocalVol = now;
    a2dp_sink.set_volume(volumeRaw);
  }
}

// ==========================================
// START-UP SHOW + WELCOME
// ==========================================
static void blInit() {
#if TFT_BL >= 0
  ledcAttach(TFT_BL, 5000, 8);
  ledcWrite(TFT_BL, 0);
#endif
}

static void blFade(int ms) {
#if TFT_BL >= 0
  for (int i = 0; i <= 255; i += 5) { ledcWrite(TFT_BL, i); delay(ms / 51); }
  ledcWrite(TFT_BL, 255);
#else
  (void)ms;
#endif
}

static int loadCur = 0;
static void drawLoadLabel(const char *label) {
  tft.fillRect(0, 198, SCR_W, 14, BG);
  tft.setTextSize(1);
  tft.setTextColor(C_GREY);
  tft.setCursor((SCR_W - (int)strlen(label) * 6) / 2, 202);
  tft.print(label);
}

static void loadTo(int pct, const char *label) {
  const int bx = 60, by = 216, bw = 200, bh = 6;
  if (loadCur == 0) tft.drawRoundRect(bx - 3, by - 3, bw + 6, bh + 6, 5, accDim);
  drawLoadLabel(label);
  int from = bw * loadCur / 100, to = bw * pct / 100;
  for (int x = from; x < to; x += 2) {
    tft.fillRect(bx + x, by, 2, bh, mix565(accA, accB, x * 255 / bw));
    if ((x & 7) == 0) delay(1);
  }
  loadCur = pct;
}

static void revealText(const char *s, int size, int x0, int y, int gap, int flashMs, int settleMs) {
  int n = strlen(s);
  int lw = 6 * size + gap;
  tft.setTextSize(size);
  for (int i = 0; i < n; i++) {
    int x = x0 + i * lw;
    uint16_t col = mix565(accA, accB, n > 1 ? i * 255 / (n - 1) : 0);
    tft.setTextColor(C_WHITE, BG);
    tft.setCursor(x, y);
    tft.print(s[i]);
    delay(flashMs);
    tft.setTextColor(col, BG);
    tft.setCursor(x, y);
    tft.print(s[i]);
    delay(settleMs);
  }
}

static void introPlay() {
  const int cx = 160, cy = 96;
  blFade(280);

  // 1) ring burst
  for (int r = 4; r <= 88; r += 2) {
    uint16_t c = mix565(accA, accB, r * 255 / 88);
    tft.drawCircle(cx, cy, r, c);
    tft.drawCircle(cx, cy, r + 1, c);
    if (r >= 16) {
      tft.drawCircle(cx, cy, r - 14, BG);
      tft.drawCircle(cx, cy, r - 13, BG);
    }
    delay(4);
  }
  for (int r = 70; r <= 90; r++) tft.drawCircle(cx, cy, r, BG);

  // 2) glowing logo disc
  for (int r = 2; r <= 34; r++) {
    tft.fillCircle(cx, cy, r, mix565(accA, accB, r * 255 / 34));
    delay(7);
  }
  tft.drawCircle(cx, cy, 38, accA);
  tft.drawCircle(cx, cy, 39, accB);
  tft.drawCircle(cx, cy, 43, accDim);
  drawBtGlyph(cx, cy, 1.7f, C_WHITE);
  delay(120);

  // 3) SHEHAN letter by letter
  revealText("SHEHAN", 4, (SCR_W - (6 * 28 - 4)) / 2, 146, 4, 60, 35);

  // 4) tagline fade-in
  char sp[64];
  const char *tg = "BLUETOOTH  HI-FI  PLAYER";
  int j = 0;
  for (int i = 0; tg[i] && j < 60; i++) { sp[j++] = tg[i]; sp[j++] = ' '; }
  sp[j - 1] = 0;
  int tw = strlen(sp) * 6;
  tft.setTextSize(1);
  for (int t = 1; t <= 8; t++) {
    tft.setTextColor(mix565(BG, 0xBDF7, t * 32 - 1), BG);
    tft.setCursor((SCR_W - tw) / 2, 184);
    tft.print(sp);
    delay(35);
  }
}

static void welcomeShow() {
  // colour sweep wipes the loading screen away
  for (int x = -30; x < SCR_W; x += 10) {
    if (x >= 0) tft.fillRect(x, 0, 10, SCR_H, mix565(accA, accB, x * 255 / SCR_W));
    int ex = x - 30;
    if (ex >= 0) tft.fillRect(ex, 0, 10, SCR_H, BG);
    delay(3);
  }
  tft.fillScreen(BG);

  // WELCOME
  revealText("WELCOME", 4, (SCR_W - (7 * 28 - 4)) / 2, 52, 4, 55, 30);

  // subtitle
  revealText("TO SHEHAN PLAYER", 2, (SCR_W - 16 * 12) / 2, 98, 0, 18, 12);

  // accent line
  for (int x = 0; x < 140; x += 2) {
    tft.fillRect(90 + x, 128, 2, 2, mix565(accA, accB, x * 255 / 140));
    delay(2);
  }
  const char *hint = "Pair your phone and enjoy the music";
  tft.setTextSize(1);
  tft.setTextColor(C_GREY, BG);
  tft.setCursor((SCR_W - (int)strlen(hint) * 6) / 2, 138);
  tft.print(hint);

  // dancing bars
  const int nb = 24, bw = 8, gp = 5, base = 218, hmax = 56;
  const int x0 = (SCR_W - (nb * (bw + gp) - gp)) / 2;
  uint32_t t0 = millis();
  while (millis() - t0 < 1800) {
    float t = (float)(millis() - t0);
    for (int i = 0; i < nb; i++) {
      float e = (t < 300) ? t / 300.0f : (t > 1500 ? (1800 - t) / 300.0f : 1.0f);   // swell in / out
      float v = 0.5f + 0.5f * sinf(t * 0.010f + i * 0.55f);
      v *= 0.65f + 0.35f * sinf(t * 0.014f + i * 1.3f);
      int h = 4 + (int)(v * e * (hmax - 4));
      int x = x0 + i * (bw + gp);
      tft.fillRect(x, base - hmax - 2, bw, hmax + 4, BG);
      uint16_t col = mix565(accA, accB, i * 255 / (nb - 1));
      tft.fillRect(x, base - h, bw, h, col);
      tft.fillRect(x, base - h - 2, bw, 2, C_WHITE);
    }
    delay(12);
  }
  delay(150);
}

// ==========================================
// 4 PUSH BUTTONS: POWER / PREVIOUS / NEXT / PLAY-PAUSE
// ==========================================
struct HwBtn { uint8_t pin; bool raw, stable, held, rep; uint32_t chg, downAt, lastRep; };
static HwBtn hb[4] = {
  {BTN_POWER, false, false, false, false, 0, 0, 0},
  {BTN_PREV,  false, false, false, false, 0, 0, 0},
  {BTN_NEXT,  false, false, false, false, 0, 0, 0},
  {BTN_PLAY,  false, false, false, false, 0, 0, 0}
};

static uint32_t uiPauseAt = 0;           // when the screen was switched to PAUSED by our own button

static void btnsInit() {
  for (int i = 0; i < 4; i++) {
    pinMode(hb[i].pin, INPUT_PULLUP);
    // still held down from the wake-up press: ignore it until it is released
    if (digitalRead(hb[i].pin) == LOW) { hb[i].raw = hb[i].stable = hb[i].held = true; }
  }
}

static void volStep(int dir, uint32_t now) {
  int base = volumeRaw >= 0 ? rawToLevel(volumeRaw) : VOL_LEVELS;
  int nl = constrain(base + dir, 0, VOL_LEVELS);
  popupOpen(M_VOL, now);
  eqPopupUntil = now + POPUP_MS;
  setVolumeLocal(levelToRaw(nl));
  popDirty |= 0x01;
}

// shutdown animation, then deep sleep. Press POWER again to wake (the player restarts).
static void powerOff() {
  Serial.println("Power off...");
#if AUDIO_HQ32
  hqTarget = 0.0f;                              // fade the sound out
#endif
  detachInterrupt(digitalPinToInterrupt(ENC_CLK));
  detachInterrupt(digitalPinToInterrupt(ENC_DT));
  if (btConnected) a2dp_sink.disconnect();

  eqPopupOn = false;
  const int cx = SCR_W / 2, cy = 96;

  // 1) colourful rings implode over the screen
  for (int r = 160; r >= 6; r -= 5) {
    uint16_t c = mix565(accA, accB, (160 - r) * 255 / 154);
    tft.drawCircle(cx, SCR_H / 2, r, c);
    tft.drawCircle(cx, SCR_H / 2, r - 1, c);
    delay(5);
  }

  // 2) white flash that fades to black
  for (int t = 0; t <= 8; t++) tft.fillScreen(mix565(C_WHITE, BG, t * 32));
  tft.fillScreen(BG);

  // 3) glowing logo disc grows in, GOODBYE appears letter by letter
  for (int r = 2; r <= 34; r += 2) {
    tft.fillCircle(cx, cy, r, mix565(accA, accB, r * 255 / 34));
    delay(6);
  }
  tft.drawCircle(cx, cy, 38, accA);
  tft.drawCircle(cx, cy, 39, accB);
  tft.drawCircle(cx, cy, 43, accDim);
  drawBtGlyph(cx, cy, 1.7f, C_WHITE);
  revealText("GOODBYE", 4, (SCR_W - (7 * 28 - 4)) / 2, 146, 4, 45, 25);
  delay(450);

  // 4) text dissolves left to right
  for (int x = 0; x < SCR_W; x += 8) {
    tft.fillRect(x, 140, 8, 40, BG);
    delay(3);
  }

  // 5) disc implodes into a dot
  for (int r = 46; r >= 1; r -= 2) {
    tft.fillRect(cx - 48, cy - 48, 97, 97, BG);
    tft.fillCircle(cx, cy, r, mix565(accA, accB, r * 255 / 46));
    delay(10);
  }
  tft.fillRect(cx - 48, cy - 48, 97, 97, BG);
  tft.fillCircle(cx, cy, 3, C_WHITE);
  delay(150);

  // 6) last pulse rings fade away
  for (int r = 4; r <= 70; r += 4) {
    uint16_t c = mix565(accA, BG, r * 255 / 70);
    tft.drawCircle(cx, cy, r, c);
    tft.drawCircle(cx, cy, r - 1, c);
    delay(8);
  }
  delay(150);
  tft.fillScreen(BG);

#if TFT_BL >= 0
  for (int i = 255; i >= 0; i -= 5) { ledcWrite(TFT_BL, i); delay(3); }
  ledcWrite(TFT_BL, 0);
#endif
  tft.sendCommand(ST77XX_DISPOFF);
  tft.sendCommand(ST77XX_SLPIN);

  while (digitalRead(BTN_POWER) == LOW) delay(10);   // wait until the button is released
  delay(100);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BTN_POWER, 0);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  rtc_gpio_pullup_en((gpio_num_t)BTN_POWER);
  rtc_gpio_pulldown_dis((gpio_num_t)BTN_POWER);
  Serial.flush();
  esp_deep_sleep_start();
}

static void buttonsPoll(uint32_t now) {
  // safety: if the phone did NOT really pause (audio still arriving), go back to PLAYING
  if (uiPauseAt && now - uiPauseAt > 1500) {
    uiPauseAt = 0;
    if (!audioPlaying && (now - lastPcmMs) < 300) audioPlaying = true;
  }
  for (int i = 0; i < 4; i++) {
    HwBtn &b = hb[i];
    bool r = (digitalRead(b.pin) == LOW);
    if (r != b.raw) { b.raw = r; b.chg = now; }
    if (now - b.chg < 25) continue;                         // debounce

    if (b.raw != b.stable) {
      b.stable = b.raw;
      if (b.stable) {                                       // ---- pressed
        b.downAt = now; b.held = false; b.rep = false;
        if (i == 3) {                                       // PLAY / PAUSE acts immediately
          if (audioPlaying) {
            a2dp_sink.pause();
            audioPlaying = false;                           // show the PAUSED screen at once (no waiting for the phone)
            uiPauseAt = now;
          } else {
            a2dp_sink.play();
          }
          b.held = true;
        }
      } else if (!b.held) {                                 // ---- released after a short tap
        if (i == 1) a2dp_sink.previous();
        if (i == 2) a2dp_sink.next();
      }
    }

    if (b.stable && !b.held && i == 0 && now - b.downAt >= POWER_HOLD_MS) {
      b.held = true;
      powerOff();                                           // does not return
    }
    if (b.stable && !b.held && (i == 1 || i == 2) && now - b.downAt >= VOL_HOLD_MS) {
      b.held = true; b.rep = true; b.lastRep = now;         // long hold: volume (PREV = down, NEXT = up)
      volStep(i == 1 ? -1 : +1, now);
    } else if (b.stable && b.rep && now - b.lastRep >= VOL_REPEAT_MS) {
      b.lastRep = now;
      volStep(i == 1 ? -1 : +1, now);
    }
  }
}

// ==========================================
// SETUP
// ==========================================
void setup() {

  // ---- DISPLAY FIRST: black screen as early as possible (no grey) ----
  blInit();                                     // backlight off until the first frame is ready
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(240, 320);
  tft.setRotation(1);
  tft.invertDisplay(false);
  tft.cp437(true);
  titleCv.cp437(true);
  artistCv.cp437(true);
  tft.fillScreen(BG);

  Serial.begin(115200);
  Serial.println();
  Serial.println("================================");
  Serial.println(" SHEHAN BLUETOOTH MUSIC PLAYER v13");
  Serial.println("================================");

  applyAccent(hue);

#if SHOW_INTRO
  introPlay();
  loadTo(12, "DISPLAY READY");
#else
  blFade(200);
#endif

  encInit();
  btnsInit();

  // big canvas allocated BEFORE Bluetooth takes its memory
  vinylCv = new GFXcanvas16(VIN_S, VIN_S);
  if (vinylCv && vinylCv->getBuffer()) vinylCv->cp437(true);
  else Serial.println("WARNING: not enough RAM for vinyl canvas");

  // ----------------------------------------
  // PCM5102A I2S
  // ----------------------------------------
#if SHOW_INTRO
  loadTo(35, "AUDIO ENGINE");
#endif
  Serial.println(AUDIO_HQ32 ? "Initialising PCM5102A (HQ 32-bit engine)..." : "Initialising PCM5102A (pure 16-bit)...");

  i2s.setPins(I2S_BCLK, I2S_LRCK, I2S_DOUT, -1, USE_MCLK ? I2S_MCLK : -1);

  bool i2sStarted = i2s.begin(
    I2S_MODE_STD,
    44100,
    I2S_BITS,
    I2S_SLOT_MODE_STEREO,
    I2S_STD_SLOT_BOTH
  );

  if (i2sStarted) Serial.println("PCM5102A I2S initialised.");
  else            Serial.println("ERROR: I2S initialisation failed!");

  // ----------------------------------------
  // Bluetooth A2DP
  // ----------------------------------------
#if SHOW_INTRO
  loadTo(60, "BLUETOOTH");
#endif
  Serial.println("Starting Bluetooth A2DP...");

#if AUDIO_HQ32
  hqTarget = headroom();
  hqGain   = headroom();
  a2dp_sink.set_volume_control(&noVol);
  a2dp_sink.set_stream_reader(onAudioData, false);
  audioRing = xRingbufferCreate(RING_BYTES, RINGBUF_TYPE_BYTEBUF);
  if (audioRing == nullptr) Serial.println("ERROR: audio ring buffer allocation failed!");
  xTaskCreatePinnedToCore(audioTask, "audioI2S", 6144, nullptr, 12, nullptr, 1);
#endif
  a2dp_sink.set_on_connection_state_changed(onConnectionChanged);
  a2dp_sink.set_on_audio_state_changed(onAudioStateChanged);
  a2dp_sink.set_on_volumechange(onVolumeChanged);
  a2dp_sink.set_sample_rate_callback(onSampleRate);
  a2dp_sink.set_avrc_metadata_attribute_mask(
      ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST |
      ESP_AVRC_MD_ATTR_ALBUM | ESP_AVRC_MD_ATTR_PLAYING_TIME);
  a2dp_sink.set_avrc_metadata_callback(onMetadata);
  a2dp_sink.set_avrc_rn_play_pos_callback(onPlayPos, 1);

  a2dp_sink.start(DEVICE_NAME, AUTO_RECONNECT);

#if SHOW_INTRO
  loadTo(90, "FINALISING");
#endif

#if BT_TX_BOOST
  {
    esp_err_t e = esp_bredr_tx_power_set(ESP_PWR_LVL_P3, ESP_PWR_LVL_P9);
    Serial.printf("Bluetooth TX power boost: %s\n", e == ESP_OK ? "ok (+9 dBm)" : "not supported");
  }
#endif

  Serial.println("A2DP start command returned.");

#if SHOW_INTRO
  loadTo(100, "READY");
  delay(250);
  welcomeShow();
#endif
  drawFullUI();

  Serial.println();
  Serial.println("================================");
  Serial.println("SYSTEM STARTED");
  Serial.println("Bluetooth: " DEVICE_NAME);
  Serial.println("Serial keys: p = play/pause, n = next, b = previous");
  Serial.println("Encoder: CLK=GPIO32 DT=GPIO33 SW=GPIO14");
  Serial.println("Buttons: POWER=GPIO13 PREV=GPIO21 NEXT=GPIO22 PLAY/PAUSE=GPIO23");
  Serial.println("================================");
}

// ==========================================
// MAIN LOOP
// ==========================================
void loop() {
  static uint32_t lastFrame = 0, frame = 0, connMs = 0;
  static int      lastState = -1;
  static uint16_t lastIconCol = 0;
  static bool     wasConn = false, nameFetched = false, topDirty = false;

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') { if (audioPlaying) a2dp_sink.pause(); else a2dp_sink.play(); }
    if (c == 'n') a2dp_sink.next();
    if (c == 'b') a2dp_sink.previous();
  }

  // Match the I2S clock to the phone's stream (44.1 / 48 kHz ...).
  if (pendingRate) {
    uint16_t r = pendingRate;
    pendingRate = 0;
#if AUDIO_HQ32
    flushRing = true;
    i2sBusy = true;
#endif
    bool ok = i2s.configureTX(r, I2S_BITS, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH);
#if AUDIO_HQ32
    i2sBusy = false;
#endif
    Serial.printf("I2S sample rate -> %u Hz (%s)\n", (unsigned)r, ok ? "ok" : "FAILED");
  }

#if AUDIO_HQ32
  {
    static uint32_t lastStat = 0, lastD = 0, lastU = 0;
    if (millis() - lastStat > 3000) {
      lastStat = millis();
      uint32_t d = ringDrops, u = ringUnderruns;
      if (d != lastD || u != lastU) {
        Serial.printf("audio buffer: dropped %u, underruns %u\n", (unsigned)d, (unsigned)u);
        lastD = d; lastU = u;
      }
    }
  }
#endif

  // encoder + button + EQ glide + pop-up animation: every pass (not limited to UI_FPS)
  inputPoll(millis());
  buttonsPoll(millis());
  popupTick(millis());

  uint32_t now = millis();
  if (now - lastFrame < (1000 / UI_FPS)) { delay(1); return; }
  uint32_t dt = now - lastFrame;
  if (dt > 300) dt = 1000 / UI_FPS;
  lastFrame = now;
  frame++;

  // ---- track time ----
  if (posFlag) { posFlag = false; elapsedMs = pendPosMs; }
  if (audioPlaying) elapsedMs += dt;

  // ---- connection bookkeeping ----
  if (btConnected && !wasConn) {
    wasConn = true; connMs = now; nameFetched = false;
    Serial.printf("Phone connected.    free heap %u, largest block %u\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  } else if (!btConnected && wasConn) {
    wasConn = false; peerName[0] = 0; topDirty = true;
    Serial.printf("Phone disconnected. free heap %u, largest block %u\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  }
  if (btConnected && !nameFetched && now - connMs > 1500) {
    nameFetched = true;
    const char *n = a2dp_sink.get_peer_name();
    if (n && n[0]) { strncpy(peerName, n, sizeof(peerName) - 1); peerName[sizeof(peerName) - 1] = 0; }
    topDirty = true;
  }

  // ---- disconnected: back to the welcome screen ----
  if (metaReset) {
    metaReset = false;
    portENTER_CRITICAL(&metaMux);
    titleNew = artistNew = albumNew = metaFlag = durFlag = false;
    portEXIT_CRITICAL(&metaMux);
    strcpy(curTitle, DEVICE_NAME);
    strcpy(curArtist, "Pair your phone to start");
    strcpy(curAlbum, "Open Bluetooth on your phone");
    elapsedMs = 0; durMs = 0;
    titleOff = artistOff = 0; titleHold = artistHold = 40;
    hue = 190;
    applyAccent(hue);
    lastState = -1;
    drawFullUI();
  }

  // ---- new track information (debounced so all fields arrive first) ----
  if (metaFlag && (now - metaStamp) > 120) {
    char nT[64], nA[64], nB[64];
    bool hasT, hasA, hasB, hasD;
    uint32_t hT, hA, dur;
    portENTER_CRITICAL(&metaMux);
    metaFlag = false;
    hasT = titleNew;  titleNew = false;  strcpy(nT, pendTitle);
    hasA = artistNew; artistNew = false; strcpy(nA, pendArtist);
    hasB = albumNew;  albumNew = false;  strcpy(nB, pendAlbum);
    hasD = durFlag;   durFlag = false;   dur = pendDurMs;
    hT = hashTitle;   hA = hashArtist;
    portEXIT_CRITICAL(&metaMux);

    bool changed = false;
    if (hasT) {
      const char *t = nT[0] ? nT : "Now Playing";
      if (strcmp(t, curTitle) != 0) { strncpy(curTitle, t, sizeof(curTitle) - 1); changed = true; }
    }
    if (hasA) {
      const char *t = nA[0] ? nA : "Unknown Artist";
      if (strcmp(t, curArtist) != 0) { strncpy(curArtist, t, sizeof(curArtist) - 1); changed = true; }
    }
    if (hasB) {
      if (strcmp(nB, curAlbum) != 0) { strncpy(curAlbum, nB, sizeof(curAlbum) - 1); changed = true; }
    }
    if (changed) {
      elapsedMs = 0;
      durMs = 0;
      titleOff = artistOff = 0;
      titleHold = artistHold = 40;
      int nh = (int)((hT ^ (hA * 31)) % 360);
      if (nh != hue) {
        hue = nh;
        applyAccent(hue);
        themeSwipe();
        drawFullUI();                    // (also closes the pop-up window)
      } else if (!eqPopupOn) {
        drawTextBlock();
        drawProgressStatic();
      }
    }
    if (hasD) durMs = dur;
  }

  // ---- status chip / format line (not while the big window covers them) ----
  int st = currentState();
  if (st != lastState) {
    lastState = st;
    if (!eqPopupOn) { drawChip(st); drawFmt(); }
    vinylDirty = true;
  }
  if (!eqPopupOn) {
    if (fmtDirty)  { fmtDirty = false;  drawFmt(); }
    if (eqUiDirty) { eqUiDirty = false; drawFmt(); }
  }

  if (topDirty) { topDirty = false; drawTopRight(lastIconCol ? lastIconCol : 0x7BEF); }

  // ---- Bluetooth icon (blinks while waiting) ----
  uint16_t ic = (st == ST_WAITING) ? (((now / 500) % 2) ? C_WHITE : rgb(90, 90, 140))
                                    : accA;
  if (ic != lastIconCol) { lastIconCol = ic; drawIconOnly(ic); }

  // ---- scrolling text (paused while the big window is open) ----
  if (!eqPopupOn) {
    int tw = strlen(curTitle) * 12;
    if (tw > TXT_W) {
      if (titleHold > 0) titleHold--;
      else { titleOff += 2; if (titleOff >= tw + 40) { titleOff = 0; titleHold = 40; } }
      drawMarquee(titleCv, curTitle, C_WHITE, titleOff, TXT_X, TITLE_Y);
    }
    int aw = strlen(curArtist) * 12;
    if (aw > TXT_W) {
      if (artistHold > 0) artistHold--;
      else { artistOff += 2; if (artistOff >= aw + 40) { artistOff = 0; artistHold = 40; } }
      drawMarquee(artistCv, curArtist, mix565(accA, C_WHITE, 110), artistOff, TXT_X, ARTIST_Y);
    }
  }

  bool playing = (st == ST_PLAYING);
  // "live" = audio is really flowing right now (not paused, not stalled)
  bool live = playing && ((now - bandStamp) < 250);
#if !AUDIO_HQ32
  if (playing) {                                  // pure mode: animation only
    for (int i = 0; i < NB; i++)
      bandLevel[i] = 0.35f + 0.30f * sinf(now * (0.003f + i * 0.0004f) + i * 0.9f);
    bandStamp = now;
    live = true;
  }
#endif
  if (!live) { for (int i = 0; i < NB; i++) bandLevel[i] = 0; }

  // ---- spectrum values (+ drawing unless the pop-up window is open) ----
  updateSpectrum(live, frame, !eqPopupOn);

  // ---- status message in the panel + header mini equalizer ----
  if (!eqPopupOn) {
    bool rest = true;
    for (int i = 0; i < NB; i++) if (barN[i] != 0 || capS[i] != -1) { rest = false; break; }
    int want = (!live && rest && st != ST_PLAYING) ? (st + 1) : 0;
    if (want != idleMsgShown) {
      if (idleMsgShown) drawSpectrumGrid();
      if (want) { drawIdleMsg(st); idleMsgShown = want; }
    }
  }
  drawMiniEq(live);

  // ---- beat pulse on the accent line ----
  {
    static float beatSm = 0;
    float bassNow = (bandLevel[0] + bandLevel[1] + bandLevel[2]) / 3.0f;
    beatSm += (bassNow - beatSm) * 0.35f;
    float k = beatSm * 1.4f;
    if (k > 1.0f) k = 1.0f;
    int lvl = (int)(k * 7.0f + 0.5f);
    if (lvl != lastBeatLvl) drawBeatLine(lvl);
  }

  // ---- disc: spins up / spins down smoothly, radial spectrum ----
  const float spinRate = VINYL_SPIN ? (4.2f / UI_FPS) : 0.0f;
  vinVel += ((playing ? spinRate : 0.0f) - vinVel) * 0.08f;
  vinAng += vinVel;
  if (vinAng > 6.2831853f) vinAng -= 6.2831853f;
  bool barsActive = false;
  for (int i = 0; i < NB; i++) if (barVal[i] > 0.0f) { barsActive = true; break; }
  {
    static int lastMode = -1;
    int mode = (st == ST_PAUSED) ? 1 : (st == ST_CONNECTED ? 3 : 0);
    if (mode != lastMode || vinLive != live) { lastMode = mode; vinylDirty = true; }
    vinMode = mode;
    vinLive = live;
  }
  if (!eqPopupOn && (vinylDirty || vinVel > 0.002f || barsActive)) {
    vinylDirty = false;
    float bass = (barVal[0] + barVal[1] + barVal[2]) / 3.0f;
    drawVinyl(vinAng, bass * 1.5f);
  }

  updateProgress();
  updateVolume();
}