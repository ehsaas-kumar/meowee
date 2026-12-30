/*
  ===========================================================================
   MEOWEE  -  ESP32 smart companion  (firmware v0.13: eyes face, calls, WhatsApp, 20 themes, 30+ features)
  ===========================================================================
  Board    : ESP32 Dev Module (WROOM)
  Settings : Tools -> Partition Scheme -> "Huge APP (3MB No OTA/1MB SPIFFS)"
  Libraries: LovyanGFX (lovyan03), TinyGPSPlus (Mikal Hart)
             (Wire, Preferences, BLE come with the ESP32 core)

  Controls: phone-style touch gestures, no buttons
    TAP           select / open / play-pause   (tap an app icon in the Menu, tap a row in lists)
    SWIPE         left/right/up/down = next / previous / scroll / change a value
    BACK          swipe right from the left edge, OR tap the "<" at the top-left, OR press and hold 0.7 s
    HOME -> MENU  tap, or swipe up
    SOS           press and HOLD the top status bar for 2 s, from any page.
    Touch calibration: first boot, or Menu -> Settings -> Touch (4 corners + centre check), then a touch test page.

  Pins
    TFT D0-D7 : 13 14 25 26 27 16 17 18   WR 19  RS 23  RST 22  CS 4  RD -> 3V3
    Touch     : shares D0 (XP 13), D1 (YM 14), RS (XM 23), CS (YP 4)
    MPU6050   : SDA 33  SCL 21  (AD0 -> GND)
    Pulse     : not used (ENABLE_PULSE 0)
    GPS       : NEO-6M TX -> GPIO39

  Phone link (BLE, Nordic UART service, name "Meowee")
    Phone -> Meowee  (text lines ending in \n), testable with nRF Connect:
      T,<unix epoch UTC>,<tz minutes>        e.g. T,1762600000,330
      W,<tempC>,<clear|cloud|rain|storm|snow>,<city>
      M,<title>|<artist>|<playing 0/1>|<pos sec>|<dur sec>
      N,<app>|<text>
    Meowee -> Phone (notify):
      CMD,PREV / CMD,NEXT / CMD,PLAYPAUSE
      SOS,<lat>,<lon>,<age sec>   LOC,<lat>,<lon>   EVT,TIMER / EVT,POMO / EVT,ALARM
      DISCONNECT info is stored on the device as "last known location".
  Backlight: this shield's backlight is not on a GPIO, so brightness cannot be set in software.
  ===========================================================================
*/

#include <Wire.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <driver/gpio.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>

// ============================== CONFIG ====================================
#define FW_NAME  "Meowee"
#define FW_VER   "0.13"

// Display controller. If the screen is white / garbage try ST7789 or ILI9342.
#define PANEL_CLASS      lgfx::Panel_ILI9341
#define PANEL_W          240
#define PANEL_H          320
#define SCREEN_ROTATION  1        // 1 = landscape, 3 = landscape flipped
#define PANEL_INVERT     false    // true if colours look inverted
#define PANEL_RGB_ORDER  false    // true if red and blue are swapped

#define TOUCH_PRESS_MAX  3000     // touch sensitivity: higher = reacts to lighter touches (max 4000). If it "ghost touches", lower it (try 2000, then 1200)
#define ENABLE_SENSORS   0        // 0 = bag-charm mode: NO MPU6050 and NO GPS wired. 1 = old build with both sensors
#define ENABLE_TOUCH     1        // 0 = turn the touch screen OFF (use to test if the screen itself is fine)
#define ENABLE_BLE       1        // 0 = Bluetooth completely off (use to test flicker / dim screen)
#define ENABLE_IOS_MEDIA 1        // iPhone "Now Playing" (Apple Media Service). 0 = off if it gives compile errors
#define ENABLE_IOS_NOTIF 1        // iPhone notifications (Apple Notification Center Service). 0 = off
#define ENABLE_PULSE     0        // 1 only if a pulse sensor is wired to GPIO32 (it is NOT used now)
#define ENABLE_BATTERY   0        // set 1 after the battery divider is on GPIO36
#define ENABLE_HID       0        // 1 = charm also appears as a Bluetooth "remote" so it can press the iPhone camera shutter (experimental)
#if ENABLE_HID
#include <BLEHIDDevice.h>
#endif

// Pins
const int PIN_TFT_WR = 19, PIN_TFT_RS = 23, PIN_TFT_RST = 22, PIN_TFT_CS = 4;
const int PIN_TFT_D[8] = {13, 14, 25, 26, 27, 16, 17, 18};
const int PIN_SDA = 33, PIN_SCL = 21;
const int PIN_PULSE = 32;
const int PIN_GPS_RX = 39;
// touch plate wires (shared with the display bus)
const int T_XP = 13, T_YM = 14, T_XM = 23, T_YP = 4;
const int PIN_BATT = 36;

// BLE UUIDs (Nordic UART)
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// ============================== DISPLAY ===================================
class LGFX : public lgfx::LGFX_Device {
  PANEL_CLASS _panel;
  lgfx::Bus_Parallel8 _bus;
public:
  lgfx::Bus_Parallel8& bus() { return _bus; }
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.i2s_port = I2S_NUM_0;
      cfg.freq_write = 20000000;
      cfg.pin_wr = PIN_TFT_WR;
      cfg.pin_rd = -1;
      cfg.pin_rs = PIN_TFT_RS;
      cfg.pin_d0 = PIN_TFT_D[0]; cfg.pin_d1 = PIN_TFT_D[1];
      cfg.pin_d2 = PIN_TFT_D[2]; cfg.pin_d3 = PIN_TFT_D[3];
      cfg.pin_d4 = PIN_TFT_D[4]; cfg.pin_d5 = PIN_TFT_D[5];
      cfg.pin_d6 = PIN_TFT_D[6]; cfg.pin_d7 = PIN_TFT_D[7];
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs = PIN_TFT_CS;
      cfg.pin_rst = PIN_TFT_RST;
      cfg.pin_busy = -1;
      cfg.panel_width = PANEL_W;
      cfg.panel_height = PANEL_H;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.readable = false;
      cfg.invert = PANEL_INVERT;
      cfg.rgb_order = PANEL_RGB_ORDER;
      cfg.dlen_16bit = false;
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};

LGFX tft;
LGFX_Sprite spr(&tft);       // pet canvas
bool sprOk = false;
int W = 320, H = 240;

typedef const lgfx::IFont* FontP;
FontP F0, F2, F4, F6;

// ============================== THEMES ====================================
#define RGB(r,g,b) ((uint16_t)((((r)&0xF8)<<8)|(((g)&0xFC)<<3)|((b)>>3)))

struct Theme {
  const char* name;
  uint16_t bg, card, line, fg, dim, acc, acc2, good, warn, fur, pink;
};

#define NTHEMES 20
const Theme THEMES[NTHEMES] = {
  {"Graphite", RGB(14,16,20), RGB(26,30,37), RGB(44,50,60), RGB(236,239,244), RGB(130,138,150),
        RGB(80,200,180), RGB(110,150,255), RGB(90,210,130), RGB(255,180,70), RGB(235,235,240), RGB(255,120,150)},
  {"Paper", RGB(244,245,247), RGB(255,255,255), RGB(222,225,230), RGB(24,28,36), RGB(120,128,140),
        RGB(40,110,240), RGB(0,150,136), RGB(30,160,90), RGB(230,140,20), RGB(245,245,248), RGB(230,80,120)},
  {"Sakura", RGB(255,238,244), RGB(255,255,255), RGB(240,200,218), RGB(94,62,84), RGB(176,142,164),
        RGB(240,128,170), RGB(176,150,230), RGB(110,196,140), RGB(255,160,60), RGB(255,240,225), RGB(255,170,190)},
  {"Lavender Night", RGB(26,22,44), RGB(44,38,72), RGB(70,62,108), RGB(240,232,255), RGB(150,140,190),
        RGB(255,138,196), RGB(160,140,255), RGB(120,226,164), RGB(255,196,92), RGB(255,236,214), RGB(255,150,180)},
  {"Matcha Mint", RGB(230,245,236), RGB(250,255,252), RGB(190,222,204), RGB(46,78,64), RGB(120,158,140),
        RGB(76,175,140), RGB(255,170,150), RGB(76,175,80), RGB(255,152,0), RGB(255,244,226), RGB(255,170,170)},
  {"Peach Dusk", RGB(44,28,40), RGB(68,42,56), RGB(104,66,80), RGB(255,238,226), RGB(196,152,152),
        RGB(255,152,118), RGB(255,210,120), RGB(130,220,150), RGB(255,200,90), RGB(255,232,210), RGB(255,160,170)},
  {"Ocean Breeze", RGB(225,244,252), RGB(255,255,255), RGB(180,215,232), RGB(24,62,92), RGB(110,150,172),
        RGB(0,150,214), RGB(255,138,101), RGB(56,190,140), RGB(255,160,40), RGB(255,244,230), RGB(255,170,170)},
  {"Deep Sea", RGB(8,24,44), RGB(16,44,72), RGB(32,72,108), RGB(220,240,255), RGB(110,150,185),
        RGB(0,200,230), RGB(255,190,90), RGB(90,230,170), RGB(255,176,60), RGB(255,236,214), RGB(255,150,170)},
  {"Sunset Orange", RGB(255,240,222), RGB(255,252,246), RGB(244,210,170), RGB(92,48,28), RGB(176,130,100),
        RGB(255,112,60), RGB(170,80,200), RGB(96,184,96), RGB(240,160,0), RGB(255,238,214), RGB(255,160,150)},
  {"Midnight Neon", RGB(10,8,24), RGB(24,18,52), RGB(52,40,104), RGB(236,230,255), RGB(128,118,180),
        RGB(0,240,200), RGB(255,64,160), RGB(110,255,150), RGB(255,220,60), RGB(255,236,214), RGB(255,120,200)},
  {"Cherry Cola", RGB(40,10,18), RGB(66,18,30), RGB(108,36,54), RGB(255,232,232), RGB(200,140,148),
        RGB(255,72,92), RGB(255,190,110), RGB(130,220,150), RGB(255,200,80), RGB(255,228,214), RGB(255,140,160)},
  {"Lemon Pop", RGB(255,250,215), RGB(255,255,240), RGB(238,226,150), RGB(84,70,20), RGB(170,152,80),
        RGB(255,196,0), RGB(255,100,130), RGB(110,200,90), RGB(255,140,0), RGB(255,244,216), RGB(255,170,170)},
  {"Cotton Candy", RGB(232,240,255), RGB(255,255,255), RGB(206,214,244), RGB(70,60,110), RGB(150,146,196),
        RGB(255,130,200), RGB(110,200,255), RGB(110,220,170), RGB(255,176,90), RGB(255,242,236), RGB(255,160,210)},
  {"Forest Night", RGB(12,28,22), RGB(22,50,38), RGB(40,84,64), RGB(226,248,232), RGB(120,170,140),
        RGB(120,230,110), RGB(255,200,90), RGB(130,240,160), RGB(255,190,60), RGB(255,238,218), RGB(255,160,170)},
  {"Mocha Latte", RGB(246,236,226), RGB(255,250,244), RGB(222,200,180), RGB(74,50,38), RGB(160,128,108),
        RGB(176,110,72), RGB(230,150,160), RGB(110,170,100), RGB(232,150,40), RGB(255,238,220), RGB(244,170,160)},
  {"Grape Soda", RGB(30,12,50), RGB(54,22,86), RGB(88,44,134), RGB(248,232,255), RGB(170,130,210),
        RGB(190,110,255), RGB(255,170,60), RGB(120,230,170), RGB(255,200,70), RGB(255,234,216), RGB(255,130,190)},
  {"Mint Choco", RGB(28,22,22), RGB(48,38,38), RGB(82,66,64), RGB(236,250,244), RGB(150,170,160),
        RGB(96,230,190), RGB(255,150,120), RGB(110,230,160), RGB(255,196,90), RGB(255,236,216), RGB(255,160,170)},
  {"Aurora", RGB(6,20,32), RGB(14,40,58), RGB(28,76,100), RGB(230,250,250), RGB(116,170,184),
        RGB(80,255,190), RGB(200,120,255), RGB(110,255,170), RGB(255,210,80), RGB(255,238,222), RGB(255,140,200)},
  {"Bubblegum Pop", RGB(255,226,240), RGB(255,244,250), RGB(250,184,214), RGB(110,30,80), RGB(196,120,160),
        RGB(255,64,160), RGB(0,190,220), RGB(60,200,130), RGB(255,160,0), RGB(255,240,232), RGB(255,120,170)},
  {"Cyber Yellow", RGB(14,14,18), RGB(30,30,38), RGB(60,60,72), RGB(250,250,236), RGB(150,150,150),
        RGB(255,226,0), RGB(0,200,255), RGB(120,255,120), RGB(255,150,40), RGB(255,238,216), RGB(255,110,150)}
};
const Theme* Th = &THEMES[0];   // default = day mode (Sakura)
const uint16_t WHITE = 0xFFFF;
const uint16_t RED_SOS = RGB(214, 52, 84);

// ============================== TYPES / STATE =============================
enum Page {
  PG_BOOT, PG_HOME, PG_MENU, PG_MUSIC, PG_GAMES, PG_BALL, PG_SHAKE, PG_REACT,
  PG_PET, PG_GPS, PG_HEALTH, PG_ALERTS, PG_TOOLS, PG_STOPW, PG_TIMER, PG_POMO,
  PG_ALARM, PG_COUNT, PG_SETTINGS, PG_SOS, PG_TTEST, PG_THEMES, PG_MOUSE, PG_TAPS, PG_GLOW,
  PG_EYES, PG_CLOCK, PG_DICE, PG_HABIT, PG_WATER, PG_QUOTE, PG_CAM, PG_SNAKE, PG_MEMORY, PG_NOTIF, PG_CALL, PG_CALLS
};
enum GS { GS_READY, GS_CD, GS_PLAY, GS_OVER };
enum RS { RS_READY, RS_WAIT, RS_GO, RS_RES, RS_EARLY };

struct DT { int y, mo, d, h, mi, s, wd; };

struct Btn {
  uint8_t pin; bool activeHigh; bool rep; uint16_t longMs;
  bool raw, stable, armed, longFired;
  uint32_t lastEdge, pressMs, lastRep;
  bool pressedEv, releasedEv, longEv, repeatEv;
};

struct Notif { String app, text; uint32_t t; };

Preferences prefs;
TinyGPSPlus gps;

Page page = PG_BOOT;
bool fullDraw = true;
uint32_t pageStartMs = 0;

// settings
int themeIdx = 0, diff = 1, tiltMode = 0, tzMin = 330;
bool gpsOn = true;

// clock
uint32_t baseEpoch = 0, baseMs = 0;
bool timeSet = false;
uint32_t lastEpochSave = 0;

// input
Btn bBack, bSos;
bool kUp, kDown, kOk, kBack, kAny, kInc, kDec;
uint32_t lastInputMs = 0;

// motion
bool mpuOk = false;
// touch-only games + glow lamp state
int mzS = 0, mzScore = 0, mzX = 160, mzY = 120, mzOldX = -1, mzOldY = -1, mzHitMs = 1100;
uint32_t mzStart = 0, mzMoveAt = 0;
int tpS = 0, tpN = 0; uint32_t tpStart = 0;
float glowHue = 330.0f; bool glowDirty = true;

void changePage(Page p);                       // defined further down
#define NMENU 16
int menuPg = 0;                                // 0 = first 9 apps, 1 = the other 7

// notifications / calls
int notifSel = 0, notifScroll = 0; Page notifBack = PG_ALERTS; uint32_t notifAutoMs = 0;
bool callOn = false; uint8_t callFlags = 0; String callName = ""; uint32_t callUid = 0, callMs = 0; Page callPrev = PG_EYES;
struct CallRec { String name; uint8_t type; uint32_t t; };     // type 0 incoming, 1 missed
CallRec callLog[8]; int callN = 0;
volatile int pendAct = -1; volatile uint32_t pendActUid = 0;     // ANCS action: 0 accept, 1 decline

// eyes
float eX = 0, eY = 0, eTX = 0, eTY = 0;
uint32_t eNextGaze = 0, eNextBlink = 3000, eBlinkAt = 0, eReactUntil = 0, eMsgUntil = 0;
int eExpr = 0; String eMsg = "", eKey = "";

// extra apps
int faceIdx = 0, quoteIdx = 0, hatIdx = 0, hsSnake = 0, hsMem = 0;
int diceMode = 0, diceVal = 1; uint32_t diceEnd = 0, diceStep = 0;
int habBits = 0, waterN = 0, waterIv = 1; uint32_t lastWaterMs = 0;
const int WAT_IV[5] = {0, 30, 60, 90, 120};
#define SN_C 15
#define SN_R 9
int snX[SN_C * SN_R], snY[SN_C * SN_R], snLen = 3, snDir = 1, snNext = 1, snFx = 0, snFy = 0, snScore = 0, snState = 0;
uint32_t snTick = 0;
int mmCard[12], mmUp[12], mmMatch[12], mmA = -1, mmB = -1, mmMoves = 0, mmLeft = 6; uint32_t mmLock = 0;
void snakeReset(); void memReset();
float axg = 0, ayg = 0, azg = 1;
float tiltX = 0, tiltY = 0;
uint32_t lastMpuMs = 0, lastProbeMs = 0, lastShakeMs = 0, lastMoveMs = 0;
bool shakeEv = false;
uint32_t shakeCount = 0, moveCount = 0;

// pulse
const int WAVE_N = 160;
uint16_t wave[WAVE_N];
volatile int waveIdx = 0;
float pBase = 2048;
volatile float pAmp = 0;
bool pAbove = false;
volatile uint32_t lastBeatMs = 0, beatFlashMs = 0;
uint32_t lastPulseMs = 0, lastHistMs = 0;
uint32_t ibiBuf[6]; int ibiN = 0, ibiPos = 0;
volatile int bpm = 0;
int bpmHist[40]; int bpmHistN = 0;
int unusualCount = 0; bool unusualSent = false;

// gps
int gpsSats = 0; bool gpsFix = false;
double lastLat = 0, lastLon = 0; uint32_t lastLocEpoch = 0; bool hasLoc = false;
uint32_t lastLocSaveMs = 0, lastLocPersistMs = 0, lastGpsSyncMs = 0;

// ble
BLECharacteristic* txChar = nullptr;
volatile bool bleConnected = false;
volatile bool authOk = false;                    // iPhone pairing/encryption finished
volatile int bleEvent = 0;
char rxBuf[512];
volatile uint16_t rxHead = 0, rxTail = 0;
String rxLine;
bool wasConnected = false;

// weather / music / notifications
bool hasW = false; float wTemp = 0; String wCond = "", wCity = ""; uint32_t wMs = 0;
String mTitle = "", mArtist = ""; bool mPlay = false; int mPos = 0, mDur = 0; uint32_t mMs = 0; bool hasMusic = false;
Notif notifs[12]; int notifN = 0; int unread = 0; int alertScroll = 0;

// pet
float happy = 70, energy = 80;
uint32_t excitedUntil = 0, lastPetTick = 0, lastPetSave = 0, treatCool = 0;
float petX = 0;

// menus
int menuSel = 0, menuPrev = -1;
int gamesSel = 0, toolsSel = 0, setSel = 0; bool setEdit = false;

// games
GS ballS = GS_READY, shS = GS_READY;
RS reS = RS_READY;
int hsBall = 0, hsShake = 0, bestReact = 0;
float bx, by, bvx, bvy, pbx, pby;
float fishX, fishY, hzx[3], hzy[3];
int nHaz = 0, bScore = 0; uint32_t bEnd = 0, bLast = 0, bFlashUntil = 0;
int arX, arY, arW, arH;
uint32_t shStart = 0, shCdStart = 0; int shScore = 0;
uint32_t reTarget = 0, reGoMs = 0; int reMs = 0;

// tools
bool swRun = false; uint32_t swStartMs = 0, swAccum = 0, swLap = 0;
bool tmRun = false; uint32_t tmEnd = 0, tmRemain = 300000UL, tmSetMs = 300000UL;
bool poRun = false, poWork = true; uint32_t poEnd = 0, poRemain = 1500000UL; int poCycles = 0;
int alH = 7, alM = 0; bool alOn = false; int alField = 0; int lastAlarmDay = -1;

// banner / sos
String bnTitle, bnBody; uint32_t bnUntil = 0; bool bnDrawn = false, bnAlarm = false;
bool sosSent = false; String sosText = "";
bool sosBarShown = false;

// header
String hdrKey = "";
int battPct = -1;

// text cache
String cache[24];

// ============================== SMALL HELPERS =============================
void invalidate() { for (int i = 0; i < 24; i++) cache[i] = "\x01"; }

void txt(lgfx::LGFXBase& g, const char* s, int x, int y, FontP f, uint16_t fg, uint16_t bg) {
  g.setFont(f); g.setTextSize(1); g.setTextColor(fg, bg); g.setCursor(x, y); g.print(s);
}
void txtC(lgfx::LGFXBase& g, const char* s, int cx, int y, FontP f, uint16_t fg, uint16_t bg) {
  g.setFont(f); g.setTextSize(1); int w = g.textWidth(s);
  g.setTextColor(fg, bg); g.setCursor(cx - w / 2, y); g.print(s);
}
void txtR(lgfx::LGFXBase& g, const char* s, int xr, int y, FontP f, uint16_t fg, uint16_t bg) {
  g.setFont(f); g.setTextSize(1); int w = g.textWidth(s);
  g.setTextColor(fg, bg); g.setCursor(xr - w, y); g.print(s);
}
void txtBig(lgfx::LGFXBase& g, const char* s, int cx, int y, FontP f, int sz, uint16_t fg, uint16_t bg) {
  g.setFont(f); g.setTextSize(sz); int w = g.textWidth(s);
  g.setTextColor(fg, bg); g.setCursor(cx - w / 2, y); g.print(s); g.setTextSize(1);
}

// redraw a text field only when its content/colour changes. al: 0 left 1 centre 2 right
void field(int id, int x, int y, int w, int h, const String& s, FontP f, uint16_t fg, uint16_t bg, int al) {
  String key = s + "|" + String((int)fg) + "|" + String((int)bg);
  if (cache[id] == key) return;
  cache[id] = key;
  tft.fillRect(x, y, w, h, bg);
  if (al == 0) txt(tft, s.c_str(), x, y, f, fg, bg);
  else if (al == 1) txtC(tft, s.c_str(), x + w / 2, y, f, fg, bg);
  else txtR(tft, s.c_str(), x + w, y, f, fg, bg);
}

String fit(String s, FontP f, int maxW) {
  tft.setFont(f); tft.setTextSize(1);
  if (tft.textWidth(s.c_str()) <= maxW) return s;
  while (s.length() > 1 && tft.textWidth((s + "..").c_str()) > maxW) s.remove(s.length() - 1);
  return s + "..";
}

String part(const String& s, char sep, int idx) {
  int start = 0;
  for (int i = 0; i < idx; i++) { int p = s.indexOf(sep, start); if (p < 0) return ""; start = p + 1; }
  int e = s.indexOf(sep, start);
  return (e < 0) ? s.substring(start) : s.substring(start, e);
}

String two(int v) { return (v < 10 ? "0" : "") + String(v); }

String mmss(uint32_t ms) {
  uint32_t s = ms / 1000;
  return two(s / 60) + ":" + two(s % 60);
}

// ============================== TIME ======================================
uint32_t nowUtc() { return baseEpoch + (millis() - baseMs) / 1000; }

long daysFromCivil(long y, unsigned m, unsigned d) {
  y -= (m <= 2);
  long era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097L + (long)doe - 719468L;
}

void civilFromDays(long z, int& y, int& m, int& d) {
  z += 719468;
  long era = (z >= 0 ? z : z - 146096) / 146097;
  unsigned doe = (unsigned)(z - era * 146097);
  unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  long yy = (long)yoe + era * 400;
  unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  unsigned mp = (5 * doy + 2) / 153;
  d = (int)(doy - (153 * mp + 2) / 5 + 1);
  m = (int)(mp < 10 ? mp + 3 : mp - 9);
  y = (int)(yy + (m <= 2));
}

DT localTime() {
  long t = (long)nowUtc() + (long)tzMin * 60L;
  long days = t / 86400L; long secs = t % 86400L;
  if (secs < 0) { secs += 86400L; days--; }
  DT r;
  civilFromDays(days, r.y, r.mo, r.d);
  r.h = secs / 3600; r.mi = (secs % 3600) / 60; r.s = secs % 60;
  r.wd = (int)((days + 4) % 7);
  return r;
}

uint32_t utcFromLocal(int y, int mo, int d, int h, int mi, int s) {
  return (uint32_t)(daysFromCivil(y, mo, d) * 86400L + h * 3600L + mi * 60L + s - (long)tzMin * 60L);
}

void setClockUtc(uint32_t e) {
  baseEpoch = e; baseMs = millis(); timeSet = true;
  prefs.putUInt("ep", e); lastEpochSave = millis();
}

uint32_t compileEpochLocal() {
  const char* mons = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char m3[4] = {__DATE__[0], __DATE__[1], __DATE__[2], 0};
  const char* p = strstr(mons, m3);
  int mo = p ? (int)((p - mons) / 3) + 1 : 1;
  int d = atoi(__DATE__ + 4);
  int y = atoi(__DATE__ + 7);
  int hh = atoi(__TIME__), mi = atoi(__TIME__ + 3), ss = atoi(__TIME__ + 6);
  return (uint32_t)(daysFromCivil(y, mo, d) * 86400L + hh * 3600L + mi * 60L + ss);
}

const char* DAYS[7] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
const char* MONS[12] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};

// ============================== PREFS =====================================
void loadPrefs() {
  themeIdx = prefs.getInt("theme3", 0); if (themeIdx < 0 || themeIdx >= NTHEMES) themeIdx = 0;   // new key: old saved night theme is ignored
  diff = prefs.getInt("diff", 1); tiltMode = prefs.getInt("tilt", 0);
  gpsOn = prefs.getBool("gps", true); tzMin = prefs.getInt("tz", 330);
  alH = prefs.getInt("alh", 7); alM = prefs.getInt("alm", 0); alOn = prefs.getBool("alon", false);
  happy = prefs.getFloat("happy", 70); energy = prefs.getFloat("energy", 80);
  hsBall = prefs.getInt("hsb", 0); hsShake = prefs.getInt("hss", 0); bestReact = prefs.getInt("hsr", 0);
  hsSnake = prefs.getInt("hssn", 0); hsMem = prefs.getInt("hsmem", 0); hatIdx = prefs.getInt("hat", 0); waterIv = prefs.getInt("wativ", 1);
  lastLat = prefs.getDouble("lat", 0); lastLon = prefs.getDouble("lon", 0);
  lastLocEpoch = prefs.getUInt("lte", 0); hasLoc = prefs.getBool("hasloc", false);
  Th = &THEMES[themeIdx];
}

void saveSettings() {
  prefs.putInt("theme3", themeIdx); prefs.putInt("diff", diff); prefs.putInt("tilt", tiltMode);
  prefs.putBool("gps", gpsOn); prefs.putInt("tz", tzMin);
  prefs.putInt("alh", alH); prefs.putInt("alm", alM); prefs.putBool("alon", alOn);
}

void savePet() {
  prefs.putFloat("happy", happy); prefs.putFloat("energy", energy);
  lastPetSave = millis();
}

void saveLoc() {
  prefs.putDouble("lat", lastLat); prefs.putDouble("lon", lastLon);
  prefs.putUInt("lte", lastLocEpoch); prefs.putBool("hasloc", hasLoc);
  lastLocPersistMs = millis();
}

// ============================== BLE =======================================
void rxPush(char c) {
  uint16_t n = (rxHead + 1) % sizeof(rxBuf);
  if (n != rxTail) { rxBuf[rxHead] = c; rxHead = n; }
}

uint8_t peerBda[6] = {0, 0, 0, 0, 0, 0};
uint8_t peerType = 0;
volatile uint32_t connMs = 0;

class SecCb : public BLESecurityCallbacks {
  void onAuthenticationComplete(esp_ble_auth_cmpl_t d) {
    authOk = d.success;
    Serial.printf("pairing %s (reason %d)\n", d.success ? "OK" : "FAILED", (int)d.fail_reason);
  }
};

class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer* s) { bleConnected = true; bleEvent = 1; authOk = false; }
  void onConnect(BLEServer* s, esp_ble_gatts_cb_param_t* param) {
    memcpy(peerBda, param->connect.remote_bda, 6);
    peerType = (uint8_t)param->connect.ble_addr_type;
    connMs = millis();
#if ENABLE_IOS_MEDIA || ENABLE_IOS_NOTIF
    esp_ble_set_encryption(peerBda, ESP_BLE_SEC_ENCRYPT);   // asks the iPhone to pair (AMS / ANCS need a bonded link)
#endif
  }
  void onDisconnect(BLEServer* s) { bleConnected = false; bleEvent = 2; authOk = false; }
};

class RxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) {
    auto v = c->getValue();
    for (size_t i = 0; i < v.length(); i++) rxPush((char)v[i]);
    if (v.length() > 0 && (char)v[v.length() - 1] != '\n') rxPush('\n');   // each BLE write = one command line (so nRF Connect typing works)
  }
};

void bleSend(const String& s) {
  if (!bleConnected || !txChar) return;
  int n = s.length();
  for (int i = 0; i < n; i += 20) {
    String chunk = s.substring(i, min(n, i + 20));
    txChar->setValue((uint8_t*)chunk.c_str(), chunk.length());
    txChar->notify();
    delay(12);
  }
}

#if ENABLE_HID
BLECharacteristic* hidIn = nullptr;
static const uint8_t HID_MAP[] = {0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01,
                                  0x09, 0xE9, 0x81, 0x02, 0x95, 0x07, 0x81, 0x03, 0xC0};   // consumer control: Volume Up (= camera shutter)
#endif
void bleInit() {
  BLEDevice::init(FW_NAME);
  BLEDevice::setMTU(185);
#if ENABLE_IOS_MEDIA || ENABLE_IOS_NOTIF
  BLESecurity::setAuthenticationMode(ESP_LE_AUTH_REQ_SC_BOND);   // bonding, "just works" (no PIN)
  BLESecurity::setCapability(ESP_IO_CAP_NONE);
  BLESecurity::setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  BLESecurity::setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
#endif
  BLEDevice::setSecurityCallbacks(new SecCb());
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService* svc = srv->createService(SERVICE_UUID);
  BLECharacteristic* rx = svc->createCharacteristic(RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  txChar = svc->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  svc->start();
#if ENABLE_HID
  {
    BLEHIDDevice* hid = new BLEHIDDevice(srv);
    hidIn = hid->inputReport(1);
    hid->manufacturer()->setValue("Meowee");
    hid->pnp(0x02, 0x05ac, 0x820a, 0x0210);
    hid->hidInfo(0x00, 0x01);
    hid->reportMap((uint8_t*)HID_MAP, sizeof(HID_MAP));
    hid->startServices();
    BLEDevice::getAdvertising()->addServiceUUID(hid->hidService()->getUUID());
    BLEDevice::getAdvertising()->setAppearance(0x03C1);
  }
#endif
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
#if ENABLE_IOS_MEDIA || ENABLE_IOS_NOTIF
  {   // tell iOS "I want to use your notification service": lets a bonded iPhone reconnect by itself
    static char solicit[18] = {0x11, 0x15, (char)0xD0, 0x00, 0x2D, 0x12, 0x1E, 0x4B, 0x0F, (char)0xA4,
                               (char)0x99, 0x4E, (char)0xCE, (char)0xB5, 0x31, (char)0xF4, 0x05, 0x79};
    BLEAdvertisementData sr;
    sr.setName(FW_NAME);
    sr.addData(solicit, 18);
    adv->setScanResponseData(sr);
  }
#endif
  BLEDevice::startAdvertising();
}

void banner(const String& t, const String& b, uint32_t ms, bool alarm) {
  bnTitle = t; bnBody = b; bnUntil = millis() + ms; if (bnUntil == 0) bnUntil = 1;
  bnDrawn = false; bnAlarm = alarm;
}

void handleLine(String l) {
  l.trim();
  if (l.length() < 3) return;
  char c = l[0];
  String a = l.substring(2);
  if (c == 'T') {
    uint32_t e = (uint32_t)strtoul(part(a, ',', 0).c_str(), NULL, 10);
    String tz = part(a, ',', 1);
    if (tz.length()) { tzMin = tz.toInt(); prefs.putInt("tz", tzMin); }
    if (e > 1700000000UL) setClockUtc(e);
  } else if (c == 'W') {
    wTemp = part(a, ',', 0).toFloat(); wCond = part(a, ',', 1); wCond.toLowerCase();
    wCity = part(a, ',', 2); hasW = true; wMs = millis();
  } else if (c == 'M') {
    String t = part(a, '|', 0);
    if (t != mTitle) fullDraw = (page == PG_MUSIC) ? true : fullDraw;
    mTitle = t; mArtist = part(a, '|', 1); mPlay = part(a, '|', 2).toInt() != 0;
    mPos = part(a, '|', 3).toInt(); mDur = part(a, '|', 4).toInt(); mMs = millis(); hasMusic = true;
  } else if (c == 'N') {
    for (int i = 11; i > 0; i--) notifs[i] = notifs[i - 1];
    notifs[0].app = part(a, '|', 0); notifs[0].text = part(a, '|', 1); notifs[0].t = millis();
    if (notifN < 12) notifN++;
    unread++;
    String bt = notifs[0].text; bt.replace("\x02", ": ");
    if (page == PG_EYES || page == PG_HOME || page == PG_CLOCK) {          // show the full message right away
      notifSel = 0; notifBack = page; notifAutoMs = millis() + 12000UL; changePage(PG_NOTIF);
    } else banner(notifs[0].app, bt, 4500, false);
    if (page == PG_ALERTS) fullDraw = true;
  }
}

void bleTask() {
  while (rxTail != rxHead) {
    char c = rxBuf[rxTail]; rxTail = (rxTail + 1) % sizeof(rxBuf);
    if (c == '\n') { handleLine(rxLine); rxLine = ""; }
    else if (c != '\r' && rxLine.length() < 200) rxLine += c;
  }
  if (bleEvent == 1) {
    bleEvent = 0; wasConnected = true;
    banner("Phone connected", "Bluetooth link is up", 2500, false);
  } else if (bleEvent == 2) {
    bleEvent = 0;
    BLEDevice::startAdvertising();
    if (hasLoc || gpsFix) {
      if (gpsFix) { lastLat = gps.location.lat(); lastLon = gps.location.lng(); lastLocEpoch = nowUtc(); hasLoc = true; }
      saveLoc();
    }
    if (wasConnected) banner("Phone disconnected", "Last location saved", 5000, false);
  }
}

// ============================== iPhone link: AMS (music) + ANCS (notifications) =======================
// The ESP32 is the BLE "server" for the phone (Nordic UART) AND a client of the iPhone's own services.
// iPhone side: after the first connect, accept the "Bluetooth Pairing Request"; then in iPhone Settings ->
// Bluetooth -> Meowee (i) turn ON "Share System Notifications".
const char* volatile iosDetail = "";     // short on-screen reason (string literals only)
volatile int iosStatus = 0;     // 0 idle, 1 linking, 2 music ok, 3 notifications ok, 4 both ok, -1 failed (retrying)
volatile int pendingCmd = -1;   // AMS remote command waiting to be sent

String iosHint() {
  if (iosDetail[0]) return String(iosDetail);
  switch (iosStatus) {
    case 1: return "linking to iPhone...";
    case 2: case 3: case 4: return "iPhone linked";
    case -1: return "pair Meowee on the iPhone";
    default: return "";
  }
}

void mediaCmd(int c) {            // 2 = play/pause, 3 = next, 4 = previous
#if ENABLE_IOS_MEDIA
  pendingCmd = c;
#endif
}

#if ENABLE_IOS_MEDIA || ENABLE_IOS_NOTIF
static const char* AMS_SVC  = "89D3502B-0F36-433A-8EF4-C502AD55F8DC";
static const char* AMS_CMD  = "9B3C81D8-57B1-4A8A-B8DF-0E56F7CA51C2";
static const char* AMS_UPD  = "2F7CABCE-808D-411F-9A0C-BB92BA96C102";
static const char* ANCS_SVC = "7905F431-B5CE-4E99-A40F-4B1E122D00D0";
static const char* ANCS_NS  = "9FBF120D-6301-42D9-8C58-25E699A21DBD";
static const char* ANCS_CP  = "69D1D8F3-45E1-49A8-9821-9BBDFDAAD9D9";
static const char* ANCS_DS  = "22EAC6E9-24D6-4BB5-BE44-B36ACE7C7BFB";

struct IosEv { uint8_t kind, a, b, n; uint32_t uid; char v[300]; };   // kind 1 = AMS, 2 = notification (a = category), 3 = notification removed
struct UidEv { uint32_t uid; uint8_t cat, flags; };
uint32_t pendUid[8] = {0}; uint8_t pendCat[8] = {0}, pendFlg[8] = {0}; int pendI = 0;
BLERemoteCharacteristic* amsUpdChar = nullptr;
volatile bool iosPartial = false;   // kind 1 = AMS value, kind 2 = notification
QueueHandle_t iosQ = nullptr;
QueueHandle_t uidQ = nullptr;
volatile bool iosReady = false;
BLERemoteCharacteristic* amsCmdChar = nullptr;
BLERemoteCharacteristic* ancsCpChar = nullptr;

// ---- callbacks (run in the Bluetooth task: only copy data into queues) ----
void amsNotify(BLERemoteCharacteristic* c, uint8_t* d, size_t len, bool isNotify) {
  if (len < 3 || !iosQ) return;
  IosEv e; e.kind = 1; e.a = d[0]; e.b = d[1]; e.uid = 0;
  size_t n = len - 3; if (n > sizeof(e.v) - 1) n = sizeof(e.v) - 1;
  memcpy(e.v, d + 3, n); e.v[n] = 0; e.n = (uint8_t)n;
  xQueueSend(iosQ, &e, 0);
}

void ancsNotify(BLERemoteCharacteristic* c, uint8_t* d, size_t len, bool isNotify) {
  if (len < 8 || !uidQ || !iosQ) return;
  uint32_t uid; memcpy(&uid, d + 4, 4);
  if (d[0] == 2) {                                   // notification removed (call ended / dismissed)
    IosEv e; e.kind = 3; e.a = 2; e.b = d[2]; e.n = 0; e.uid = uid; e.v[0] = 0;
    xQueueSend(iosQ, &e, 0);
    return;
  }
  if (d[0] != 0) return;                             // only "notification added"
  if (d[1] & 0x05) return;                           // skip silent and old (pre-existing) ones
  UidEv u; u.uid = uid; u.cat = d[2]; u.flags = d[1];
  xQueueSend(uidQ, &u, 0);
}

uint8_t dsBuf[700]; size_t dsLen = 0;
void ancsData(BLERemoteCharacteristic* c, uint8_t* d, size_t len, bool isNotify) {
  if (len > sizeof(dsBuf)) { dsLen = 0; return; }
  if (dsLen + len > sizeof(dsBuf)) dsLen = 0;
  memcpy(dsBuf + dsLen, d, len); dsLen += len;
  if (dsLen < 5 || dsBuf[0] != 0) { dsLen = 0; return; }
  uint32_t uid; memcpy(&uid, dsBuf + 1, 4);
  uint8_t cat = 0, flg = 0;
  for (int i = 0; i < 8; i++) if (pendUid[i] == uid) { cat = pendCat[i]; flg = pendFlg[i]; }
  size_t p = 5; int got = 0;
  char app[48] = "", title[64] = "", msg[260] = "";
  while (p + 3 <= dsLen) {
    uint8_t id = dsBuf[p];
    uint16_t l = dsBuf[p + 1] | (dsBuf[p + 2] << 8);
    if (p + 3 + l > dsLen) return;                       // wait for the next piece
    char* dst = (id == 0) ? app : ((id == 1) ? title : msg);
    size_t cap = (id == 0) ? sizeof(app) : ((id == 1) ? sizeof(title) : sizeof(msg));
    size_t cp = (l < cap - 1) ? l : cap - 1;
    memcpy(dst, dsBuf + p + 3, cp); dst[cp] = 0;
    got++; p += 3 + l;
  }
  if (got >= 3 && iosQ) {
    IosEv e; e.kind = 2; e.a = cat; e.b = flg; e.uid = uid;
    snprintf(e.v, sizeof(e.v), "%s\x01%s\x01%s", app, title, msg);
    e.n = 0;
    xQueueSend(iosQ, &e, 0);
    dsLen = 0;
  }
}

// ---- runs in loop(): turns queued data into screen state ----
String asciiOnly(const String& in) {          // the small font has no emoji / Hindi: keep plain text only
  String o; bool lastQ = false;
  for (size_t i = 0; i < in.length(); i++) {
    uint8_t c = (uint8_t)in[i];
    if (c < 0x80) { if (c >= 32 || c == '\n') o += (char)c; lastQ = false; }
    else if (c == 0xE2 && i + 2 < in.length() && (uint8_t)in[i + 1] == 0x80) {
      uint8_t k = (uint8_t)in[i + 2]; i += 2;
      o += (k == 0x99 || k == 0x98) ? '\'' : ((k == 0x9C || k == 0x9D) ? '"' : '?'); lastQ = false;
    }
    else if ((c & 0xC0) != 0x80) { if (!lastQ) { o += '?'; lastQ = true; } }
  }
  return o;
}

void logCall(const String& name, int type) {
  for (int i = 7; i > 0; i--) callLog[i] = callLog[i - 1];
  callLog[0].name = name; callLog[0].type = (uint8_t)type; callLog[0].t = millis();
  if (callN < 8) callN++;
}

void startCall(const String& name, uint32_t uid, uint8_t flags) {
  callOn = true; callFlags = flags; callName = name; callUid = uid; callMs = millis();
  logCall(name, 0);
  if (page != PG_CALL && page != PG_SOS) { callPrev = page; changePage(PG_CALL); }
}

String shortApp(String id) {
  String l = id; l.toLowerCase();
  if (l.indexOf("whatsapp") >= 0) return "WhatsApp";
  if (l.indexOf("mobilesms") >= 0) return "Messages";
  if (l.indexOf("mobilephone") >= 0) return "Phone";
  if (l.indexOf("instagram") >= 0) return "Instagram";
  if (l.indexOf("telegram") >= 0) return "Telegram";
  if (l.indexOf("gmail") >= 0) return "Gmail";
  if (l.indexOf("youtube") >= 0) return "YouTube";
  if (l.indexOf("snapchat") >= 0) return "Snapchat";
  int dot = id.lastIndexOf('.');
  return dot >= 0 ? id.substring(dot + 1) : id;
}

void iosDrain() {
  if (!iosQ) return;
  IosEv e;
  while (xQueueReceive(iosQ, &e, 0) == pdTRUE) {
    String v = String(e.v);
    if (e.kind == 1) {
      iosDetail = "";
      if (e.a == 2) {                                   // track
        if (e.b == 0) mArtist = v;
        else if (e.b == 2) { if (v != mTitle) { mTitle = v; if (page == PG_MUSIC) fullDraw = true; } hasMusic = v.length() > 0; }
        else if (e.b == 3) mDur = (int)v.toFloat();
      } else if (e.a == 0 && e.b == 1) {                // player: "state,rate,elapsed"
        int st = part(v, ',', 0).toInt();
        mPlay = (st == 1);
        mPos = (int)part(v, ',', 2).toFloat();
        mMs = millis();
        cache[3] = "\x01";
        if (mTitle.length()) hasMusic = true;
      }
    } else if (e.kind == 2) {
      int i1 = v.indexOf('\x01'), i2 = v.indexOf('\x01', i1 + 1);
      if (i1 < 0 || i2 < 0) continue;
      String app = shortApp(v.substring(0, i1));
      String title = asciiOnly(v.substring(i1 + 1, i2)), body = asciiOnly(v.substring(i2 + 1));
      title.replace('|', '/'); body.replace('|', '/'); title.replace('\n', ' '); body.replace('\n', ' ');
      if (e.a == 1) { startCall(title.length() ? title : body, e.uid, e.b); continue; }      // incoming call
      if (e.a == 2) logCall(title.length() ? title : (body.length() ? body : String("Missed call")), 1);
      String text = title.length() ? (title + "\x02" + body) : body;
      handleLine("N," + app + "|" + text);
    } else if (e.kind == 3) {
      if (callOn && e.uid == callUid) { callOn = false; if (page == PG_CALL) changePage(callPrev); }
    }
  }
}

// ---- the link itself (own task: connecting can take seconds) ----
bool iosSetup(BLEClient*& cli) {
  if (cli) { delete cli; cli = nullptr; }
  amsUpdChar = nullptr; amsCmdChar = nullptr; ancsCpChar = nullptr;
  cli = BLEDevice::createClient();
  if (!cli) { iosDetail = "out of memory"; return false; }
  iosStatus = 1;
  BLEAddress a(peerBda, peerType);
  Serial.println("iOS link: connecting to iPhone GATT...");
  if (!cli->connect(a, peerType, 10000)) { Serial.println("iOS link: connect failed"); iosDetail = "link failed, retrying..."; return false; }
  int ok = 0;
#if ENABLE_IOS_MEDIA
  BLERemoteService* ams = cli->getService(AMS_SVC);
  if (ams) {
    BLERemoteCharacteristic* upd = ams->getCharacteristic(AMS_UPD);
    amsCmdChar = ams->getCharacteristic(AMS_CMD);
    if (upd) {
      upd->registerForNotify(amsNotify);
      uint8_t player[] = {0, 1};          // entity Player: PlaybackInfo
      uint8_t track[] = {2, 0, 2, 3};     // entity Track: Artist, Title, Duration
      upd->writeValue(player, sizeof(player), true);
      upd->writeValue(track, sizeof(track), true);
      amsUpdChar = upd;
      ok |= 1;
      Serial.println("iOS link: music (AMS) subscribed");
    } else Serial.println("iOS link: AMS found but no Entity Update characteristic");
  } else Serial.println("iOS link: Apple Media Service not visible (not paired yet?)");
#endif
#if ENABLE_IOS_NOTIF
  BLERemoteService* an = cli->getService(ANCS_SVC);
  if (an) {
    BLERemoteCharacteristic* ns = an->getCharacteristic(ANCS_NS);
    BLERemoteCharacteristic* ds = an->getCharacteristic(ANCS_DS);
    ancsCpChar = an->getCharacteristic(ANCS_CP);
    if (ns && ds && ancsCpChar) {
      ds->registerForNotify(ancsData);
      ns->registerForNotify(ancsNotify);
      ok |= 2;
      Serial.println("iOS link: notifications (ANCS) subscribed");
    }
  } else Serial.println("iOS link: Apple Notification service not visible (turn on Share System Notifications)");
#endif
  {                                                // iPhone clock via Current Time Service (needs pairing)
    BLERemoteService* cts = cli->getService("00001805-0000-1000-8000-00805f9b34fb");
    if (cts) {
      BLERemoteCharacteristic* ct = cts->getCharacteristic("00002a2b-0000-1000-8000-00805f9b34fb");
      if (ct && ct->canRead()) {
        auto v = ct->readValue();
        if (v.length() >= 7) {
          int y = (uint8_t)v[0] | ((uint8_t)v[1] << 8);
          if (y >= 2024) {
            setClockUtc(utcFromLocal(y, (uint8_t)v[2], (uint8_t)v[3], (uint8_t)v[4], (uint8_t)v[5], (uint8_t)v[6]));
            Serial.println("clock set from iPhone");
          }
        }
      }
    }
  }
  int want = (ENABLE_IOS_MEDIA ? 1 : 0) | (ENABLE_IOS_NOTIF ? 2 : 0);
  iosPartial = (ok != want);
  iosStatus = (ok == 0) ? -1 : (ok == 1 ? 2 : (ok == 2 ? 3 : 4));
  if (ok == 0) iosDetail = "no music: Forget Meowee, re-pair";
  else if (!(ok & 1) && ENABLE_IOS_MEDIA) iosDetail = "alerts ok, music: re-pair";
  else if (!(ok & 2) && ENABLE_IOS_NOTIF) iosDetail = "music ok, alerts: share notifs";
  else iosDetail = "linked - play a song";
  return ok != 0;
}

void iosTask(void* arg) {
  BLEClient* cli = nullptr;
  uint32_t lastTry = 0, lastSub = 0; int tries = 0;
  for (;;) {
    vTaskDelay(150 / portTICK_PERIOD_MS);
    if (!bleConnected) { iosReady = false; iosStatus = 0; tries = 0; amsCmdChar = nullptr; ancsCpChar = nullptr; amsUpdChar = nullptr; iosDetail = ""; continue; }
    uint32_t now = millis();
    if (!iosReady) {
      bool paired = authOk && (now - connMs >= 1500);
      if (!authOk && now - connMs < 12000) iosDetail = "tap PAIR on the iPhone popup";
      if ((!paired && now - connMs < 12000) || now - lastTry < 8000) continue;   // give the pairing popup time
      lastTry = now; tries++;
      iosReady = iosSetup(cli);
      if (!iosReady) iosStatus = -1;
      lastSub = now;
      Serial.printf("iOS link attempt %d: %s (paired=%d)\n", tries, iosReady ? "OK" : "failed", (int)authOk);
      continue;
    }
    if (cli && !cli->isConnected()) { iosReady = false; iosDetail = "link dropped, retrying..."; continue; }
    if (iosPartial && now - lastTry > 20000) { iosReady = false; continue; }   // one service was missing: try again
    if (amsUpdChar && now - lastSub > 25000) {                                   // keep the music subscription fresh
      lastSub = now;
      uint8_t player[] = {0, 1}; uint8_t track[] = {2, 0, 2, 3};
      amsUpdChar->writeValue(player, sizeof(player), true);
      amsUpdChar->writeValue(track, sizeof(track), true);
    }
    if (pendingCmd >= 0 && amsCmdChar) {
      uint8_t c = (uint8_t)pendingCmd; pendingCmd = -1;
      amsCmdChar->writeValue(&c, 1, true);
    }
    if (pendAct >= 0 && ancsCpChar) {                  // answer / decline a call
      uint32_t au = pendActUid; uint8_t r[6] = {2, (uint8_t)au, (uint8_t)(au >> 8), (uint8_t)(au >> 16), (uint8_t)(au >> 24), (uint8_t)pendAct};
      Serial.printf("ANCS action %d on uid %u\n", (int)pendAct, (unsigned)au);
      pendAct = -1;
      ancsCpChar->writeValue(r, sizeof(r), true);
    }
    UidEv ue;
    while (ancsCpChar && uidQ && xQueueReceive(uidQ, &ue, 0) == pdTRUE) {
      uint32_t uid = ue.uid;
      pendUid[pendI] = uid; pendCat[pendI] = ue.cat; pendFlg[pendI] = ue.flags; pendI = (pendI + 1) & 7;
      uint8_t req[] = {0, (uint8_t)uid, (uint8_t)(uid >> 8), (uint8_t)(uid >> 16), (uint8_t)(uid >> 24),
                       0, 1, 60, 0, 3, 200, 0};   // get: app id, title (60), message (200)
      ancsCpChar->writeValue(req, sizeof(req), true);
    }
  }
}

void iosStart() {
  iosQ = xQueueCreate(6, sizeof(IosEv));
  uidQ = xQueueCreate(6, sizeof(UidEv));
  xTaskCreatePinnedToCore(iosTask, "ios", 8192, nullptr, 1, nullptr, 1);
}
#else
void iosDrain() {}
void iosStart() {}
#endif

// ============================== INPUT =====================================
void btnInit(Btn& b, int pin, bool activeHigh, bool rep, uint16_t longMs) {
  b.pin = pin; b.activeHigh = activeHigh; b.rep = rep; b.longMs = longMs;
  b.raw = b.stable = false; b.armed = false; b.longFired = false;
  b.lastEdge = b.pressMs = b.lastRep = millis();
  b.pressedEv = b.releasedEv = b.longEv = b.repeatEv = false;
}

void btnRead(Btn& b, uint32_t now) {
  b.pressedEv = b.releasedEv = b.longEv = b.repeatEv = false;
  bool r = digitalRead(b.pin); if (!b.activeHigh) r = !r;
  if (r != b.raw) { b.raw = r; b.lastEdge = now; }
  if (now - b.lastEdge >= 25 && r != b.stable) {
    b.stable = r;
    if (r) {
      if (b.armed) { b.pressedEv = true; b.pressMs = now; b.longFired = false; b.lastRep = now; }
      else b.stable = false;  // ignore a press that was already held at power-up
    } else b.releasedEv = b.armed;
  }
  if (!r && now - b.lastEdge > 200) b.armed = true;
  if (b.stable) {
    uint32_t held = now - b.pressMs;
    if (!b.longFired && b.longMs && held >= b.longMs) { b.longFired = true; b.longEv = true; }
    if (b.rep && held > 450 && now - b.lastRep >= 140) { b.lastRep = now; b.repeatEv = true; }
  }
}

// ---------- resistive touch (shares pins with the display bus) ----------
struct TouchCal { uint32_t magic; int16_t swapXY, aTL, aTR, bTL, bBL; };
const uint32_t CAL_MAGIC = 0x4D455733;   // new format: old calibrations are discarded
TouchCal cal; bool calOk = false;

bool gTap = false, gL = false, gR = false, gU = false, gD = false;   // gesture events (one loop pass)
int gX0 = 0, gY0 = 0;                                                  // where the gesture started
int tX0 = 0, tY0 = 0;
const char* gLastName = "-";
bool tSosArm = false;     // current/last press started in the top status bar (SOS strip)
bool tDown = false, tPressEv = false, tReleaseEv = false, tLongEv = false, tRepEv = false, tLongFired = false;
int tHit = 0, tMiss = 0, tZone = 1, tSx = 0, tSy = 0;
uint32_t tPressMs = 0, tLastRep = 0, tLastPoll = 0;

int readAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < 4; i++) { sum += analogRead(pin); delayMicroseconds(20); }
  return (int)(sum / 4);
}

static void sort5(int* v) {
  for (int i = 1; i < 5; i++) { int k = v[i], j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; } v[j + 1] = k; }
}

// Takes the shared pins from the display, reads the plate 5 times, hands the pins back.
// Returns the MEDIAN of the 5 readings; a noisy / bouncing touch is rejected.
bool touchRaw(int& rawX, int& rawY) {
  tft.waitDisplay();
  tft.bus().release();
  gpio_reset_pin((gpio_num_t)T_XP);
  gpio_reset_pin((gpio_num_t)T_YM);
  gpio_reset_pin((gpio_num_t)T_XM);
  gpio_reset_pin((gpio_num_t)T_YP);
  gpio_reset_pin((gpio_num_t)PIN_TFT_WR);
  pinMode(PIN_TFT_WR, OUTPUT); digitalWrite(PIN_TFT_WR, HIGH);   // nothing can be written to the display

  bool down = false;
  int xs[5], ys[5];
  int n = 0;
  for (int k = 0; k < 5; k++) {
    pinMode(T_XP, INPUT);
    pinMode(T_YP, INPUT);
    pinMode(T_XM, OUTPUT); digitalWrite(T_XM, LOW);
    pinMode(T_YM, INPUT_PULLUP);
    delayMicroseconds(150);
    if (analogRead(T_YM) > TOUCH_PRESS_MAX) { down = false; n = 0; break; }   // analog check: also sees light touches
    down = true;

    pinMode(T_YP, INPUT);
    pinMode(T_XP, OUTPUT); digitalWrite(T_XP, HIGH);
    pinMode(T_XM, OUTPUT); digitalWrite(T_XM, LOW);
    pinMode(T_YM, INPUT);
    delayMicroseconds(200);
    xs[n] = readAvg(T_YM);

    pinMode(T_XM, INPUT);
    pinMode(T_YP, OUTPUT); digitalWrite(T_YP, HIGH);
    pinMode(T_YM, OUTPUT); digitalWrite(T_YM, LOW);
    pinMode(T_XP, INPUT);
    delayMicroseconds(200);
    ys[n] = readAvg(T_XP);
    n++;
  }
  if (down && n == 5) {
    sort5(xs); sort5(ys);
    rawX = xs[2]; rawY = ys[2];
    if (xs[3] - xs[1] > 450 || ys[3] - ys[1] > 450) down = false;          // too noisy = not a clean touch
    if (rawX < 60 || rawX > 4030 || rawY < 60 || rawY > 4030) down = false; // garbage reading
  } else down = false;

  pinMode(T_YP, OUTPUT); digitalWrite(T_YP, HIGH);   // CS idle high
  pinMode(T_XM, OUTPUT); digitalWrite(T_XM, HIGH);   // RS idle high
  tft.bus().init();
  return down;
}

void touchToScreen(int rawX, int rawY, int& sx, int& sy) {
  const int M = 24;
  if (cal.aTR == cal.aTL || cal.bBL == cal.bTL) { sx = W / 2; sy = H / 2; return; }   // not calibrated yet
  int a = cal.swapXY ? rawY : rawX;
  int b = cal.swapXY ? rawX : rawY;
  sx = M + (long)(a - cal.aTL) * (W - 2 * M) / (cal.aTR - cal.aTL);
  sy = M + (long)(b - cal.bTL) * (H - 2 * M) / (cal.bBL - cal.bTL);
  sx = constrain(sx, 0, W - 1); sy = constrain(sy, 0, H - 1);
}

int tRbX[3], tRbY[3], tRbN = 0;

void touchPoll(uint32_t now) {
  tPressEv = tReleaseEv = tLongEv = tRepEv = false;
  gTap = gL = gR = gU = gD = false;
#if !ENABLE_TOUCH
  return;
#endif
  // idle: look for a touch only every 60 ms (each look borrows the display pins); while touched: every 25 ms
  if (now - tLastPoll >= ((tDown || tHit > 0) ? 15u : 30u)) {
    tLastPoll = now;
    int rx = 0, ry = 0;
    if (touchRaw(rx, ry)) {
      tHit++; tMiss = 0;
      tRbX[tRbN % 3] = rx; tRbY[tRbN % 3] = ry; tRbN++;
      if (!tDown && tHit >= 2) {
        // a press is confirmed after 3 clean readings; its position is their average
        long ax = 0, ay = 0;
        for (int i = 0; i < 2; i++) { ax += tRbX[i]; ay += tRbY[i]; }
        touchToScreen(ax / 2, ay / 2, tSx, tSy);
        tDown = true; tPressMs = now; tLastRep = now; tLongFired = false;
        tZone = (tSx < W / 3) ? 0 : ((tSx > 2 * W / 3) ? 2 : 1);
        tSosArm = (tSy < 36);
        tX0 = tSx; tY0 = tSy;
        tPressEv = true;
      } else if (tDown) {
        int sx, sy; touchToScreen(rx, ry, sx, sy);
        static int rej = 0;
        if (abs(sx - tSx) < 70 && abs(sy - tSy) < 70) { tSx = (tSx + sx) / 2; tSy = (tSy + sy) / 2; rej = 0; }   // smooth, and ignore one-off jumps
        else if (++rej >= 2) { tSx = sx; tSy = sy; rej = 0; }
      }
    } else {
      tMiss++; tHit = 0; tRbN = 0;
      if (tDown && tMiss >= 3) {                                          // 3 misses in a row = finger lifted
        tDown = false; tReleaseEv = true;
        if (!tLongFired) {                                                // decide: tap or swipe
          int dx = tSx - tX0, dy = tSy - tY0;
          gX0 = tX0; gY0 = tY0;
          if (abs(dx) < 32 && abs(dy) < 32) { gTap = true; gLastName = "tap"; }
          else if (abs(dx) >= abs(dy)) { if (dx > 0) { gR = true; gLastName = "swipe right"; } else { gL = true; gLastName = "swipe left"; } }
          else { if (dy > 0) { gD = true; gLastName = "swipe down"; } else { gU = true; gLastName = "swipe up"; } }
        }
      }
    }
  }
  if (tDown) {
    uint32_t held = now - tPressMs;
    if (!tLongFired && held >= 600) {
      tLongFired = true;
      if (abs(tSx - tX0) < 30 && abs(tSy - tY0) < 30) { tLongEv = true; gLastName = "long press"; }   // a slow drag is not a long press
    }
  }
}

void drawCross(int x, int y, uint16_t c) {
  tft.drawLine(x - 12, y, x + 12, y, c);
  tft.drawLine(x, y - 12, x, y + 12, c);
  tft.drawCircle(x, y, 7, c);
}

// Waits for a firm touch, returns the averaged raw reading, then waits for release.
bool calWaitTouch(int& ax, int& ay) {
  int rx, ry, hits = 0;
  uint32_t t0 = millis();
  while (hits < 6) {
    if (millis() - t0 > 30000) return false;
    if (touchRaw(rx, ry)) hits++; else hits = 0;
    delay(20);
  }
  long sx = 0, sy = 0; int n = 0;
  for (int i = 0; i < 12; i++) {
    if (touchRaw(rx, ry)) { sx += rx; sy += ry; n++; }
    delay(20);
  }
  if (n < 4) return false;
  ax = sx / n; ay = sy / n;
  int misses = 0;
  while (misses < 5) { if (!touchRaw(rx, ry)) misses++; else misses = 0; delay(20); }
  return true;
}

// 4 corners (averaged per edge) + a centre check. If the centre lands more than 45 px away, it asks again.
bool calibrateTouch() {
  const int M = 24;
  const int tx[5] = {M, W - M, M, W - M, W / 2};
  const int ty[5] = {M, M, H - M, H - M, H / 2};
  for (int attempt = 0; attempt < 4; attempt++) {
    int rx[5], ry[5]; bool ok = true;
    for (int i = 0; i < 4 && ok; i++) {
      tft.fillScreen(TFT_BLACK);
      txtC(tft, ("Touch the cross  " + String(i + 1) + "/5").c_str(), W / 2, H / 2 - 20, F2, TFT_WHITE, TFT_BLACK);
      txtC(tft, "Press firmly with a fingertip", W / 2, H / 2 + 4, F2, TFT_WHITE, TFT_BLACK);
      drawCross(tx[i], ty[i], TFT_YELLOW);
      ok = calWaitTouch(rx[i], ry[i]);
    }
    if (!ok) continue;
    int dxX = (rx[1] + rx[3]) - (rx[0] + rx[2]);
    int dxY = (ry[1] + ry[3]) - (ry[0] + ry[2]);
    cal.swapXY = (abs(dxY) > abs(dxX)) ? 1 : 0;
    int* A = cal.swapXY ? ry : rx;
    int* B = cal.swapXY ? rx : ry;
    cal.aTL = (A[0] + A[2]) / 2; cal.aTR = (A[1] + A[3]) / 2;   // left edge / right edge
    cal.bTL = (B[0] + B[1]) / 2; cal.bBL = (B[2] + B[3]) / 2;   // top edge / bottom edge
    int spanA = abs(cal.aTR - cal.aTL), spanB = abs(cal.bBL - cal.bTL);
    int skew = max(max(abs(A[0] - A[2]), abs(A[1] - A[3])), max(abs(B[0] - B[1]), abs(B[2] - B[3])));
    Serial.printf("cal try %d: swap=%d a %d..%d b %d..%d skew=%d\n", attempt, cal.swapXY, cal.aTL, cal.aTR, cal.bTL, cal.bBL, skew);
    if (spanA < 300 || spanB < 300 || skew > min(spanA, spanB) / 3) {
      tft.fillScreen(TFT_BLACK);
      txtC(tft, "Corners not clean - try again", W / 2, H / 2, F2, TFT_RED, TFT_BLACK);
      delay(1200);
      continue;
    }
    // centre check
    tft.fillScreen(TFT_BLACK);
    txtC(tft, "Touch the cross  5/5", W / 2, H / 2 - 50, F2, TFT_WHITE, TFT_BLACK);
    drawCross(tx[4], ty[4], TFT_YELLOW);
    int cx = 0, cy = 0;
    if (!calWaitTouch(cx, cy)) continue;
    int sx, sy; touchToScreen(cx, cy, sx, sy);
    int err = (int)hypotf((float)(sx - tx[4]), (float)(sy - ty[4]));
    Serial.printf("cal centre error %d px\n", err);
    if (err > 45) {
      tft.fillScreen(TFT_BLACK);
      txtC(tft, ("Not accurate (" + String(err) + " px) - again").c_str(), W / 2, H / 2, F2, TFT_RED, TFT_BLACK);
      delay(1400);
      continue;
    }
    cal.magic = CAL_MAGIC;
    prefs.putBytes("cal", &cal, sizeof(cal));
    calOk = true;
    tft.fillScreen(TFT_BLACK);
    txtC(tft, ("Touch calibrated  (error " + String(err) + " px)").c_str(), W / 2, H / 2, F2, TFT_GREEN, TFT_BLACK);
    delay(1000);
    tDown = false; tHit = 0; tMiss = 0; tRbN = 0;
    return true;
  }
  tDown = false; tHit = 0; tMiss = 0; tRbN = 0;
  return false;
}

void loadCal() {
  TouchCal c;
  if (prefs.getBytes("cal", &c, sizeof(c)) == sizeof(c) && c.magic == CAL_MAGIC &&
      abs(c.aTR - c.aTL) >= 300 && abs(c.bBL - c.bTL) >= 300) { cal = c; calOk = true; }
}

void inputTask(uint32_t now) {
  touchPoll(now);
  // SOS = hold the top status bar for 2 s (virtual button built from the touch screen)
  bSos.pressedEv = bSos.longEv = false;
  if (tDown && tSosArm) {
    if (!bSos.stable) { bSos.stable = true; bSos.pressMs = now; bSos.longFired = false; }
    if (!bSos.longFired && now - bSos.pressMs >= 2000) { bSos.longFired = true; bSos.longEv = true; }
  } else bSos.stable = false;
  bool nav = !tSosArm;                 // gestures that start in the top status bar never navigate
  kUp = kDown = kOk = kBack = kInc = kDec = false;
  if (gTap) {
    if (tSosArm) { if (gX0 < 56 && page != PG_HOME) kBack = true; }   // tap the "<" at the top-left
    else kOk = true;
  }
  if (nav) {
    if (gR && gX0 < 40) kBack = true;                                   // swipe right from the left edge
    else {
      if (gR || gD) kUp = true;                                         // lists / previous
      if (gL || gU) kDown = true;                                       // lists / next
      if (gR || gU) kInc = true;                                        // values: more
      if (gL || gD) kDec = true;                                        // values: less
    }
    if (tLongEv) kBack = true;
  }
  kAny = kUp || kDown || kOk || kBack || kInc || kDec || tPressEv;
  if (kAny) lastInputMs = now;
}

// ============================== MOTION ====================================
uint8_t MPU_ADDR = 0x68;     // becomes 0x69 automatically if AD0 is floating / high
int sdaPin = PIN_SDA, sclPin = PIN_SCL;

void i2cBegin(int sda, int scl) {
  Wire.end();
  Wire.begin(sda, scl);
  Wire.setClock(100000);
}

// prints every I2C address that answers (look at the Serial Monitor)
int i2cScan() {
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("I2C device at 0x%02X\n", a); found++; }
  }
  return found;
}

bool mpuProbe() {
  const uint8_t addrs[2] = {0x68, 0x69};
  for (int i = 0; i < 2; i++) {
    MPU_ADDR = addrs[i];
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x75);
    if (Wire.endTransmission(false) != 0) continue;
    if (Wire.requestFrom((int)MPU_ADDR, 1) != 1) continue;
    Wire.read();
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();   // wake
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission();   // +-8g
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();   // DLPF
    return true;
  }
  return false;
}

// tries SDA33/SCL21, then the two wires swapped (a very common wiring mistake)
bool mpuFind() {
  if (mpuProbe()) return true;
  i2cBegin(sclPin, sdaPin);
  if (mpuProbe()) {
    int t = sdaPin; sdaPin = sclPin; sclPin = t;
    Serial.println("MPU6050 answers only with SDA/SCL SWAPPED - using swapped pins. Fix the wires when you can.");
    return true;
  }
  i2cBegin(sdaPin, sclPin);
  return false;
}

bool mpuRead() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  axg = x / 4096.0f; ayg = y / 4096.0f; azg = z / 4096.0f;
  return true;
}

void motionTask(uint32_t now) {
#if !ENABLE_SENSORS
  (void)now; return;
#endif
  if (!mpuOk) {
    if (now - lastProbeMs > 3000) { lastProbeMs = now; mpuOk = mpuFind(); }
    tiltX *= 0.8f; tiltY *= 0.8f;
    return;
  }
  if (now - lastMpuMs < 20) return;
  lastMpuMs = now;
  if (!mpuRead()) { mpuOk = false; return; }
  float x = axg, y = ayg;
  if (tiltMode & 1) { float t = x; x = y; y = t; }
  if (tiltMode & 2) x = -x;
  if (tiltMode & 4) y = -y;
  x = constrain(x, -1.0f, 1.0f); y = constrain(y, -1.0f, 1.0f);
  tiltX += (x - tiltX) * 0.35f; tiltY += (y - tiltY) * 0.35f;
  float mag = sqrtf(axg * axg + ayg * ayg + azg * azg);
  float dev = fabsf(mag - 1.0f);
  if (dev > 1.0f && now - lastShakeMs > 220) { lastShakeMs = now; shakeCount++; moveCount++; shakeEv = true; lastInputMs = now; }
  else if (dev > 0.25f && now - lastMoveMs > 400) { lastMoveMs = now; moveCount++; }
}

// ============================== PULSE =====================================
// Sampling runs in its own FreeRTOS task at a fixed 500 Hz, so screen drawing can never
// disturb the beat timing. Beats are validated against the median of recent intervals.
static uint32_t medianOf(uint32_t* v, int n) {
  uint32_t t[8];
  for (int i = 0; i < n; i++) t[i] = v[i];
  for (int i = 1; i < n; i++) { uint32_t k = t[i]; int j = i - 1; while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; } t[j + 1] = k; }
  return (n & 1) ? t[n / 2] : (t[n / 2 - 1] + t[n / 2]) / 2;
}

void pulseSampler(void* arg) {
  uint32_t ibis[8]; int nI = 0, posI = 0;
  float lp = 0, base = 0, amp = 0;
  bool armed = true, init = false;
  uint32_t lastBeat = 0;
  int decim = 0;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    int raw = 0;
    for (int k = 0; k < 4; k++) raw += analogRead(PIN_PULSE);   // 4x oversampling (ESP32 ADC is noisy)
    raw /= 4;
    if (!init) { lp = base = (float)raw; init = true; }
    lp += (raw - lp) * 0.15f;           // low-pass  (~12 Hz)
    base += (lp - base) * 0.005f;       // slow baseline (~0.4 Hz high-pass)
    float hp = lp - base;
    float a = fabsf(hp);
    amp = (a > amp) ? a : amp * 0.9995f;
    pAmp = amp;
    uint32_t t = millis();
    if (++decim >= 5) { decim = 0; wave[waveIdx] = (uint16_t)lp; waveIdx = (waveIdx + 1) % WAVE_N; }

    if (amp > 25.0f) {
      if (armed && hp > 0.5f * amp && (t - lastBeat) > 300) {
        armed = false;
        if (lastBeat == 0) {
          lastBeat = t;
        } else {
          uint32_t ibi = t - lastBeat;
          bool accept = false;
          if (nI >= 4) {
            uint32_t med = medianOf(ibis, nI);
            if (ibi < med * 7 / 10) {
              accept = false;                 // extra pulse (dicrotic notch): ignore, keep old beat time
            } else if (ibi > med * 14 / 10) {
              lastBeat = t;                   // a beat was missed: resync, do not average this one
            } else {
              accept = true;
            }
          } else {
            accept = (ibi >= 300 && ibi <= 1500);
            if (!accept) lastBeat = t;
          }
          if (accept) {
            lastBeat = t;
            ibis[posI] = ibi; posI = (posI + 1) % 8; if (nI < 8) nI++;
            uint32_t med = medianOf(ibis, nI);
            uint32_t sum = 0; int c = 0;
            for (int i = 0; i < nI; i++) if (ibis[i] > med * 85 / 100 && ibis[i] < med * 115 / 100) { sum += ibis[i]; c++; }
            uint32_t avg = c ? sum / c : med;
            if (avg > 0) bpm = (int)(60000UL / avg);
            lastBeatMs = t;
            beatFlashMs = t;
          }
        }
      }
      if (hp < 0.2f * amp) armed = true;
    } else {
      armed = true;
    }
    if (lastBeat != 0 && (t - lastBeat) > 3000) { bpm = 0; nI = 0; posI = 0; lastBeat = 0; }
    if (amp <= 25.0f) bpm = 0;
    vTaskDelayUntil(&lastWake, 2 / portTICK_PERIOD_MS);
  }
}

// Runs from loop(): only the slow bookkeeping (history, unusual-reading warning).
void pulseTask(uint32_t now) {
#if !ENABLE_PULSE
  return;
#endif
  if (now - lastHistMs > 5000) {
    lastHistMs = now;
    int b = bpm;
    if (b > 0) {
      if (bpmHistN < 40) bpmHist[bpmHistN++] = b;
      else { for (int i = 1; i < 40; i++) bpmHist[i - 1] = bpmHist[i]; bpmHist[39] = b; }
      if (b < 45 || b > 130) unusualCount++; else { unusualCount = 0; unusualSent = false; }
      if (unusualCount >= 3 && !unusualSent) {
        unusualSent = true;
        banner("Unusual reading", String(b) + " BPM (not medical)", 5000, false);
        bleSend("EVT,HEALTH," + String(b) + "\n");
      }
    }
  }
}

// ============================== GPS =======================================
void gpsTask(uint32_t now) {
#if !ENABLE_SENSORS
  (void)now; gpsFix = false; gpsSats = 0; return;
#endif
  if (!gpsOn) { gpsFix = false; gpsSats = 0; return; }
  while (Serial2.available()) gps.encode(Serial2.read());
  gpsSats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
  gpsFix = gps.location.isValid() && gps.location.age() < 3000;
  if (gpsFix && now - lastLocSaveMs > 30000) {
    lastLocSaveMs = now;
    lastLat = gps.location.lat(); lastLon = gps.location.lng(); hasLoc = true; lastLocEpoch = nowUtc();
    if (now - lastLocPersistMs > 600000UL) saveLoc();
  }
  if (gps.date.isValid() && gps.time.isValid() && gps.date.year() >= 2024 && gps.time.age() < 2000 &&
      (!timeSet || now - lastGpsSyncMs > 600000UL)) {
    lastGpsSyncMs = now;
    uint32_t e = (uint32_t)(daysFromCivil(gps.date.year(), gps.date.month(), gps.date.day()) * 86400L +
                            gps.time.hour() * 3600L + gps.time.minute() * 60L + gps.time.second());
    setClockUtc(e);
  }
}

// ============================== PET LOGIC =================================
// 0 happy, 1 sad, 2 sleepy, 3 excited
int petMood() {
  uint32_t now = millis();
  if (now < excitedUntil) return 3;
  if (hasMusic && mPlay) return 3;                  // dances while music plays
  if (energy < 20 || now - lastInputMs > 120000UL) return 2;
  if (happy < 30) return 1;
  return 0;
}

void petTask(uint32_t now) {
  if (shakeEv) {
    if (petMood() == 2) { happy = min(100.0f, happy + 5); }
    excitedUntil = now + 3500; lastInputMs = now;
    if (page != PG_BALL && page != PG_SHAKE) shakeEv = false;
  }
  if (now - lastPetTick >= 30000UL) {
    lastPetTick = now;
    happy = max(0.0f, happy - 1.0f);
    if (petMood() == 2) energy = min(100.0f, energy + 3); else energy = max(0.0f, energy - 0.5f);
  }
  if (now - lastPetSave > 180000UL) savePet();
}

// ============================== TIMERS / ALARM ============================
void timersTask(uint32_t now) {
  if (tmRun && (int32_t)(now - tmEnd) >= 0) {
    tmRun = false; tmRemain = tmSetMs;
    banner("Timer", "Time's up!", 15000, true);
    bleSend("EVT,TIMER\n");
    if (page == PG_TIMER) fullDraw = true;
  }
  if (poRun && (int32_t)(now - poEnd) >= 0) {
    poWork = !poWork;
    if (!poWork) poCycles++;
    uint32_t dur = poWork ? 1500000UL : 300000UL;
    poEnd = now + dur; poRemain = dur;
    banner("Pomodoro", poWork ? "Focus time!" : "Break time", 12000, true);
    bleSend("EVT,POMO\n");
    if (page == PG_POMO) fullDraw = true;
  }
  static uint32_t lastChk = 0;
  if (now - lastChk > 1000) {
    lastChk = now;
    DT d = localTime();
    int stamp = (d.mo * 32 + d.d) * 1440 + d.h * 60 + d.mi;
    if (alOn && d.h == alH && d.mi == alM && lastAlarmDay != stamp) {
      lastAlarmDay = stamp;
      banner("Alarm", two(alH) + ":" + two(alM), 30000, true);
      bleSend("EVT,ALARM\n");
    }
  }
  if (now - lastEpochSave > 600000UL && timeSet) { prefs.putUInt("ep", nowUtc()); lastEpochSave = now; }
}

// ============================== DRAWING PRIMITIVES ========================
void drawPaw(int cx, int cy, uint16_t c) {
  tft.fillEllipse(cx, cy + 3, 5, 4, c);
  tft.fillCircle(cx - 6, cy - 3, 2, c); tft.fillCircle(cx - 2, cy - 6, 2, c);
  tft.fillCircle(cx + 2, cy - 6, 2, c); tft.fillCircle(cx + 6, cy - 3, 2, c);
}

void heart(lgfx::LGFXBase& g, int cx, int cy, int r, uint16_t col) {
  g.fillCircle(cx - r / 2, cy - r / 4, r / 2 + 1, col);
  g.fillCircle(cx + r / 2, cy - r / 4, r / 2 + 1, col);
  g.fillTriangle(cx - r - 1, cy, cx + r + 1, cy, cx, cy + r + r / 2, col);
}

void card(int x, int y, int w, int h) {
  tft.fillRoundRect(x, y, w, h, 10, Th->card);
  tft.drawRoundRect(x, y, w, h, 10, Th->line);
}
void chip(int x, int y, int w, const char* s, uint16_t fg, uint16_t bg) {
  tft.fillRoundRect(x, y, w, 16, 6, bg);
  txtC(tft, s, x + w / 2, y + 4, F0, fg, bg);
}

void drawHdrStatus(bool force) {
  if (bnUntil) return;
  String key = String((int)bleConnected) + "|" + String(gpsSats) + (gpsFix ? "f" : "n") + "|" + String(battPct) + "|" + String(unread) + "|" + String((int)mpuOk);
  if (!force && key == hdrKey) return;
  hdrKey = key;
  tft.fillRect(W - 160, 0, 160, 27, Th->bg);
  int x = W - 156;
  chip(x, 6, 28, "BT", bleConnected ? Th->bg : Th->dim, bleConnected ? Th->acc2 : Th->line); x += 32;
#if ENABLE_SENSORS
  String g = gpsOn ? (gpsFix ? ("GPS " + String(gpsSats)) : "GPS --") : "GPS off";
  chip(x, 6, 48, g.c_str(), gpsFix ? Th->bg : Th->dim, gpsFix ? Th->good : Th->line); x += 52;
#endif
  if (battPct >= 0) {
    String b = String(battPct) + "%";
    chip(x, 6, 36, b.c_str(), battPct < 15 ? WHITE : Th->bg, battPct < 15 ? RED_SOS : Th->good);
  } else {
    chip(x, 6, 36, "USB", Th->bg, Th->acc);
  }
#if ENABLE_SENSORS
  if (!mpuOk) chip(W - 34, 6, 30, "IMU!", WHITE, RED_SOS);
#endif
}

void drawHeader(const char* title) {
  tft.fillRect(0, 0, W, 27, Th->bg);
  if (page == PG_HOME || page == PG_BOOT) drawPaw(14, 14, Th->acc);
  else txt(tft, "<", 8, 1, F4, Th->acc, Th->bg);                       // tap = back
  txt(tft, title, 30, 1, F4, Th->fg, Th->bg);
  tft.drawFastHLine(0, 27, W, Th->line);
  drawHdrStatus(true);
}

// Footer text format "left|middle|right" shows the three touch zones; no '|' = plain centred text.
void drawFooter(const char* s) {
  tft.fillRect(0, H - 21, W, 21, Th->bg);
  tft.drawFastHLine(0, H - 21, W, Th->line);
  if (!strchr(s, '|')) { txtC(tft, s, W / 2, H - 19, F2, Th->dim, Th->bg); return; }
  char buf[64]; strncpy(buf, s, 63); buf[63] = 0;
  char* p[3];
  p[0] = buf;
  p[1] = strchr(buf, '|'); *p[1] = 0; p[1]++;
  p[2] = strchr(p[1], '|');
  if (p[2]) { *p[2] = 0; p[2]++; } else p[2] = (char*)"";
  int zw = W / 3;
  if (!p[0][0] && !p[2][0]) {            // only the middle: use the full width
    txtC(tft, p[1], W / 2, strlen(p[1]) <= 26 ? H - 19 : H - 15, strlen(p[1]) <= 26 ? F2 : F0, Th->dim, Th->bg);
    return;
  }
  for (int i = 0; i < 3; i++) {
    if (i > 0) tft.drawFastVLine(i * zw, H - 18, 15, Th->line);
    int len = strlen(p[i]);
    if (!len) continue;
    if (len <= 12) txtC(tft, p[i], i * zw + zw / 2, H - 19, F2, Th->dim, Th->bg);
    else txtC(tft, p[i], i * zw + zw / 2, H - 15, F0, Th->dim, Th->bg);
  }
}

void drawBase(const char* title, const char* footer) {
  tft.fillScreen(Th->bg);
  drawHeader(title);
  drawFooter(footer);
}

// --- cat ---
void drawCat(lgfx::LGFXBase& g, int cx, int cy, float s, int mood, bool blink, bool body, float tail) {
  uint16_t fur = Th->fur, ink = Th->fg, pink = Th->pink;
  auto P = [&](float v) { return (int)lroundf(v * s); };
  if (body) {
    // tail
    int tx0 = cx + P(26), ty0 = cy + P(62);
    for (int i = 0; i < 6; i++) {
      int x1 = tx0 + P(i * 5), y1 = ty0 - P(i * i * 0.9f) + (int)(sinf(tail + i * 0.6f) * P(3));
      int x2 = tx0 + P((i + 1) * 5), y2 = ty0 - P((i + 1) * (i + 1) * 0.9f) + (int)(sinf(tail + (i + 1) * 0.6f) * P(3));
      for (int t = -1; t <= 1; t++) g.drawLine(x1 + t, y1, x2 + t, y2, fur);
      g.drawLine(x1 + 2, y1, x2 + 2, y2, ink);
    }
    g.fillEllipse(cx, cy + P(52), P(30), P(26), fur);
    g.drawEllipse(cx, cy + P(52), P(30), P(26), ink);
    g.fillEllipse(cx - P(14), cy + P(74), P(10), P(5), fur); g.drawEllipse(cx - P(14), cy + P(74), P(10), P(5), ink);
    g.fillEllipse(cx + P(14), cy + P(74), P(10), P(5), fur); g.drawEllipse(cx + P(14), cy + P(74), P(10), P(5), ink);
  }
  // ears
  g.fillTriangle(cx - P(38), cy - P(10), cx - P(33), cy - P(54), cx - P(8), cy - P(28), fur);
  g.fillTriangle(cx + P(38), cy - P(10), cx + P(33), cy - P(54), cx + P(8), cy - P(28), fur);
  g.drawTriangle(cx - P(38), cy - P(10), cx - P(33), cy - P(54), cx - P(8), cy - P(28), ink);
  g.drawTriangle(cx + P(38), cy - P(10), cx + P(33), cy - P(54), cx + P(8), cy - P(28), ink);
  g.fillTriangle(cx - P(32), cy - P(18), cx - P(30), cy - P(44), cx - P(14), cy - P(28), pink);
  g.fillTriangle(cx + P(32), cy - P(18), cx + P(30), cy - P(44), cx + P(14), cy - P(28), pink);
  // head
  g.fillEllipse(cx, cy, P(42), P(34), fur);
  g.drawEllipse(cx, cy, P(42), P(34), ink);
  // eyes
  int ey = cy - P(3);
  for (int side = -1; side <= 1; side += 2) {
    int x = cx + side * P(16);
    if (mood == 2 || blink) {
      g.drawLine(x - P(6), ey, x + P(6), ey, ink); g.drawLine(x - P(6), ey + 1, x + P(6), ey + 1, ink);
    } else if (mood == 0) {
      g.drawLine(x - P(6), ey + P(3), x, ey - P(3), ink); g.drawLine(x, ey - P(3), x + P(6), ey + P(3), ink);
      g.drawLine(x - P(6), ey + P(3) + 1, x, ey - P(3) + 1, ink); g.drawLine(x, ey - P(3) + 1, x + P(6), ey + P(3) + 1, ink);
    } else if (mood == 3) {
      g.fillCircle(x, ey, P(7), ink);
      g.fillCircle(x + P(2), ey - P(2), P(3), WHITE); g.fillCircle(x - P(2), ey + P(2), P(1.5f) + 1, WHITE);
    } else {
      g.fillCircle(x, ey, P(6), ink); g.fillCircle(x + P(2), ey - P(2), P(2) + 1, WHITE);
      g.drawLine(x + side * P(7), ey - P(6), x - side * P(5), ey - P(11), ink);
      g.drawLine(x + side * P(7), ey - P(5), x - side * P(5), ey - P(10), ink);
    }
  }
  // blush, nose, mouth, whiskers
  g.fillEllipse(cx - P(28), cy + P(10), P(7), P(4), pink);
  g.fillEllipse(cx + P(28), cy + P(10), P(7), P(4), pink);
  g.fillTriangle(cx - P(3), cy + P(8), cx + P(3), cy + P(8), cx, cy + P(12), pink);
  if (mood == 0) {
    g.drawLine(cx - P(10), cy + P(14), cx - P(5), cy + P(18), ink); g.drawLine(cx - P(5), cy + P(18), cx, cy + P(13), ink);
    g.drawLine(cx, cy + P(13), cx + P(5), cy + P(18), ink); g.drawLine(cx + P(5), cy + P(18), cx + P(10), cy + P(14), ink);
  } else if (mood == 3) {
    g.fillEllipse(cx, cy + P(20), P(5), P(4), RGB(220, 90, 110));
  } else if (mood == 1) {
    g.drawLine(cx - P(8), cy + P(21), cx, cy + P(16), ink); g.drawLine(cx, cy + P(16), cx + P(8), cy + P(21), ink);
  } else {
    g.drawCircle(cx, cy + P(18), P(3), ink);
  }
  for (int side = -1; side <= 1; side += 2) {
    g.drawLine(cx + side * P(26), cy + P(6), cx + side * P(50), cy + P(2), ink);
    g.drawLine(cx + side * P(26), cy + P(10), cx + side * P(50), cy + P(12), ink);
  }
}

// --- icons ---
void drawIcon(int i, int cx, int cy, uint16_t c, uint16_t bg) {
  switch (i) {
    case 0: tft.fillTriangle(cx - 13, cy - 1, cx + 13, cy - 1, cx, cy - 13, c); tft.fillRect(cx - 9, cy - 1, 18, 13, c); tft.fillRect(cx - 3, cy + 4, 6, 8, bg); break;
    case 1: tft.fillCircle(cx - 5, cy + 8, 5, c); tft.fillRect(cx - 1, cy - 12, 3, 20, c); tft.fillTriangle(cx + 2, cy - 12, cx + 11, cy - 8, cx + 2, cy - 4, c); break;
    case 2: tft.fillRoundRect(cx - 14, cy - 8, 28, 16, 7, c); tft.fillRect(cx - 9, cy - 1, 7, 2, bg); tft.fillRect(cx - 7, cy - 3, 3, 6, bg); tft.fillCircle(cx + 6, cy - 2, 2, bg); tft.fillCircle(cx + 10, cy + 2, 2, bg); break;
    case 3: drawCat(tft, cx, cy + 3, 0.3f, 0, false, false, 0); break;
#if ENABLE_SENSORS
    case 4: tft.fillCircle(cx, cy - 5, 8, c); tft.fillTriangle(cx - 7, cy - 2, cx + 7, cy - 2, cx, cy + 12, c); tft.fillCircle(cx, cy - 5, 3, bg); break;
#else
    case 4: tft.fillRoundRect(cx - 13, cy - 11, 26, 22, 7, c); tft.fillCircle(cx - 6, cy - 3, 3, bg); tft.fillCircle(cx + 2, cy - 5, 3, bg); tft.fillCircle(cx + 7, cy + 3, 3, bg); tft.fillCircle(cx - 3, cy + 5, 3, bg); break;
#endif
    case 5: heart(tft, cx, cy - 3, 9, c); break;
    case 6: tft.fillCircle(cx, cy - 3, 8, c); tft.fillRect(cx - 8, cy - 3, 17, 9, c); tft.fillRect(cx - 11, cy + 5, 23, 3, c); tft.fillCircle(cx, cy + 11, 3, c); break;
    case 7: tft.fillCircle(cx, cy, 12, c); tft.fillCircle(cx, cy, 9, bg); tft.drawLine(cx, cy, cx, cy - 7, c); tft.drawLine(cx, cy, cx + 5, cy + 2, c); break;
    case 8:
      for (int a = 0; a < 8; a++) { float r = a * 0.7854f; tft.fillCircle(cx + (int)(cosf(r) * 11), cy + (int)(sinf(r) * 11), 3, c); }
      tft.fillCircle(cx, cy, 10, c); tft.fillCircle(cx, cy, 4, bg); break;
  }
}

void wxIcon(const String& cond, int cx, int cy) {
  uint16_t cloud = Th->acc2, bg = Th->card;
  if (cond == "clear" || cond == "sun" || cond == "sunny") {
    tft.fillCircle(cx, cy, 9, RGB(255, 196, 60));
    for (int a = 0; a < 8; a++) { float r = a * 0.7854f; tft.drawLine(cx + (int)(cosf(r) * 13), cy + (int)(sinf(r) * 13), cx + (int)(cosf(r) * 18), cy + (int)(sinf(r) * 18), RGB(255, 196, 60)); }
    return;
  }
  tft.fillCircle(cx - 8, cy + 2, 7, cloud); tft.fillCircle(cx + 2, cy - 4, 9, cloud); tft.fillCircle(cx + 10, cy + 2, 7, cloud);
  tft.fillRect(cx - 8, cy + 2, 19, 7, cloud);
  (void)bg;
  if (cond == "rain") { for (int i = 0; i < 3; i++) tft.drawLine(cx - 8 + i * 8, cy + 12, cx - 11 + i * 8, cy + 18, RGB(90, 160, 255)); }
  else if (cond == "snow") { for (int i = 0; i < 3; i++) tft.fillCircle(cx - 8 + i * 8, cy + 15, 2, WHITE); }
  else if (cond == "storm") { tft.fillTriangle(cx, cy + 8, cx + 6, cy + 8, cx + 1, cy + 19, RGB(255, 210, 60)); }
}

// ============================== BANNER ====================================
void drawBanner(uint32_t now) {
  if (!bnUntil) return;
  if ((int32_t)(now - bnUntil) >= 0) { bnUntil = 0; fullDraw = true; hdrKey = ""; return; }
  bool flash = bnAlarm && ((now / 400) % 2);
  static bool lastFlash = false;
  if (bnDrawn && flash == lastFlash) return;
  bnDrawn = true; lastFlash = flash;
  uint16_t bg = bnAlarm ? (flash ? Th->warn : Th->acc) : Th->acc2;
  uint16_t fg = Th->bg;
  tft.fillRoundRect(4, 2, W - 8, 30, 8, bg);
  txt(tft, fit(bnTitle, F2, W - 24).c_str(), 12, 2, F2, fg, bg);
  txt(tft, fit(bnBody, F2, W - 24).c_str(), 12, 16, F2, fg, bg);
}

// ============================== PAGE CONTROL ==============================
#if ENABLE_SENSORS
const char* MENU_NAMES[NMENU] = {"Home", "Music", "Games", "Pet", "GPS", ENABLE_PULSE ? "Health" : "Activity", "Alerts", "Tools", "Settings", "Clock", "Dice", "Habits", "Water", "Quote", "Camera", "Calls"};
const Page MENU_PAGES[NMENU] = {PG_HOME, PG_MUSIC, PG_GAMES, PG_PET, PG_GPS, PG_HEALTH, PG_ALERTS, PG_TOOLS, PG_SETTINGS, PG_CLOCK, PG_DICE, PG_HABIT, PG_WATER, PG_QUOTE, PG_CAM, PG_CALLS};
#else
const char* MENU_NAMES[NMENU] = {"Home", "Music", "Games", "Pet", "Themes", "Glow", "Alerts", "Tools", "Settings", "Clock", "Dice", "Habits", "Water", "Quote", "Camera", "Calls"};
const Page MENU_PAGES[NMENU] = {PG_HOME, PG_MUSIC, PG_GAMES, PG_PET, PG_THEMES, PG_GLOW, PG_ALERTS, PG_TOOLS, PG_SETTINGS, PG_CLOCK, PG_DICE, PG_HABIT, PG_WATER, PG_QUOTE, PG_CAM, PG_CALLS};
#endif
Page themesBack = PG_SETTINGS;

Page parentOf(Page p) {
  switch (p) {
    case PG_HOME: return PG_EYES;
    case PG_MENU: return PG_EYES;
    case PG_EYES: return PG_EYES;
    case PG_SNAKE: case PG_MEMORY: return PG_GAMES;
    case PG_NOTIF: return notifBack;
    case PG_CALL: return callPrev;
    case PG_BALL: case PG_SHAKE: case PG_REACT: case PG_MOUSE: case PG_TAPS: return PG_GAMES;
    case PG_GLOW: return PG_MENU;
    case PG_STOPW: case PG_TIMER: case PG_POMO: case PG_ALARM: case PG_COUNT: return PG_TOOLS;
    case PG_SOS: return PG_HOME;
    case PG_TTEST: return PG_SETTINGS;
    case PG_THEMES: return themesBack;
    default: return PG_MENU;
  }
}

void ballReset();
void shakeReset();
void reactReset();

void changePage(Page p) {
  Page oldPg = page;
  page = p; fullDraw = true; pageStartMs = millis(); invalidate(); hdrKey = "";
  if (p == PG_ALERTS) { unread = 0; alertScroll = 0; }
  if (p == PG_BALL) ballReset();
  if (p == PG_SHAKE) shakeReset();
  if (p == PG_REACT) reactReset();
  if (p == PG_MOUSE) { mzS = GS_READY; }
  if (p == PG_TAPS) { tpS = GS_READY; }
  if (p == PG_GLOW) { glowDirty = true; }
  if (p == PG_MENU) { menuPrev = -1; if (oldPg == PG_EYES || oldPg == PG_HOME) { menuPg = 0; menuSel = 0; } }
  if (p == PG_NOTIF) { notifScroll = 0; unread = 0; }
  if (p == PG_SNAKE) snakeReset();
  if (p == PG_MEMORY) memReset();
  if (p == PG_EYES) eKey = "";
  if (p == PG_SETTINGS) { setEdit = false; }
  if (p == PG_ALARM) alField = 0;
}

// ============================== PAGES: BOOT ===============================
void bootAnimation() {
  tft.fillScreen(Th->bg);
  const char* name = FW_NAME;
  for (int f = 0; f < 22; f++) {
    int cy = H / 2 - 18;
    tft.fillRect(W / 2 - 70, cy - 60, 140, 120, Th->bg);
    drawCat(tft, W / 2, cy, 1.0f, (f % 11 == 9) ? 2 : 0, (f % 11 == 9), false, 0);
    if (f > 4) {
      int n = min((int)strlen(name), f - 4);
      char buf[16]; memcpy(buf, name, n); buf[n] = 0;
      tft.fillRect(0, H / 2 + 34, W, 36, Th->bg);
      txtBig(tft, buf, W / 2, H / 2 + 36, F4, 1, Th->acc, Th->bg);
    }
    if (f > 12) txtC(tft, "your pocket companion", W / 2, H / 2 + 70, F2, Th->dim, Th->bg);
    delay(110);
  }
  delay(300);
}

// ============================== PAGES: HOME ===============================
void drawHome() {
  uint32_t now = millis();
  if (fullDraw) {
    drawBase(FW_NAME, "tap or swipe up: menu");
    card(8, 134, 150, 80);
    card(166, 134, 146, 80);
    txt(tft, "weather", 16, 138, F0, Th->dim, Th->card);
    txt(tft, "meowee", 174, 138, F0, Th->dim, Th->card);
  }
  DT d = localTime();
  String hm = two(d.h) + ":" + two(d.mi);
  tft.setFont(F6); tft.setTextSize(1);
  int tw = tft.textWidth(hm.c_str());
  int x0 = (W - tw - 40) / 2;
  field(0, x0, 34, tw + 4, 52, hm, F6, Th->fg, Th->bg, 0);
  field(1, x0 + tw + 8, 56, 40, 26, two(d.s), F4, Th->acc, Th->bg, 0);
  String date = String(DAYS[d.wd]) + ", " + two(d.d) + " " + String(MONS[(d.mo - 1) % 12]);
  field(2, 0, 90, W, 26, date, F4, Th->acc2, Th->bg, 1);
  field(3, 0, 116, W, 16, timeSet ? "" : "clock not synced - connect the phone", F2, Th->dim, Th->bg, 1);

  // weather card
  if (hasW) {
    String key = wCond + String((int)wTemp) + wCity;
    if (cache[4] != key) {
      cache[4] = key;
      tft.fillRect(12, 150, 142, 60, Th->card);
      wxIcon(wCond, 38, 172);
      String t = String((int)lroundf(wTemp));
      txt(tft, t.c_str(), 68, 150, F4, Th->fg, Th->card);
      int w = tft.textWidth(t.c_str());
      tft.drawCircle(68 + w + 5, 156, 2, Th->fg);
      txt(tft, "C", 68 + w + 11, 150, F4, Th->fg, Th->card);
      txt(tft, fit(wCond, F2, 84).c_str(), 68, 176, F2, Th->acc, Th->card);
      txt(tft, fit(wCity, F2, 84).c_str(), 68, 192, F2, Th->dim, Th->card);
    }
  } else if (cache[4] != "none") {
    cache[4] = "none";
    tft.fillRect(12, 150, 142, 60, Th->card);
    txtC(tft, "no weather yet", 83, 160, F2, Th->dim, Th->card);
    txtC(tft, "connect phone app", 83, 178, F2, Th->dim, Th->card);
  }
  // pet card
  int mood = petMood();
  bool blink = (now / 200) % 16 == 0;
  String key = String(mood) + (blink ? "b" : "o") + String((int)happy / 5);
  if (cache[5] != key) {
    cache[5] = key;
    tft.fillRect(170, 150, 138, 60, Th->card);
    drawCat(tft, 206, 182, 0.42f, mood, blink, false, 0);
    const char* mn[4] = {"happy", "sad", "sleepy", "excited"};
    txt(tft, mn[mood], 240, 156, F2, Th->acc, Th->card);
    tft.drawRoundRect(240, 182, 62, 8, 3, Th->line);
    tft.fillRoundRect(241, 183, (int)(60 * happy / 100.0f), 6, 2, Th->pink);
    txt(tft, "mood", 240, 194, F0, Th->dim, Th->card);
  }
  drawHdrStatus(false);
}

// ============================== PAGES: MENU ===============================
void drawMenuTile(int i, bool sel) {
  int gi = menuPg * 9 + i;
  if (gi >= NMENU) return;
  int x = 5 + (i % 3) * 106, y = 32 + (i / 3) * 62;
  tft.fillRoundRect(x, y, 98, 56, 10, Th->card);
  tft.drawRoundRect(x, y, 98, 56, 10, sel ? Th->acc : Th->line);
  if (sel) tft.drawRoundRect(x + 1, y + 1, 96, 54, 9, Th->acc);
  if (menuPg == 0) drawIcon(i, x + 49, y + 19, Th->acc, Th->card);
  else { char b[2] = {MENU_NAMES[gi][0], 0}; txtC(tft, b, x + 49, y + 5, F4, Th->acc, Th->card); }
  txtC(tft, MENU_NAMES[gi], x + 49, y + 37, F2, Th->fg, Th->card);
  if (gi == 6 && unread > 0) { tft.fillCircle(x + 86, y + 10, 5, RED_SOS); }
}

void drawMenu() {
  if (fullDraw) {
    drawBase("Menu", menuPg == 0 ? "swipe left: more apps" : "swipe right: first apps");
    for (int i = 0; i < 9; i++) drawMenuTile(i, i == menuSel);
    menuPrev = menuSel;
  } else if (menuPrev != menuSel) {
    if (menuPrev >= 0) drawMenuTile(menuPrev, false);
    drawMenuTile(menuSel, true);
    menuPrev = menuSel;
  }
  drawHdrStatus(false);
}

// ============================== PAGES: MUSIC ==============================
// ---- generated cover art: every song gets its own picture (iPhone does not send the real album art) ----
uint16_t hsv565(float h, float sat, float val) {
  h = fmodf(h, 360.0f); if (h < 0) h += 360.0f;
  float c = val * sat, xx = c * (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f)), m = val - c;
  float r, g, b;
  if (h < 60) { r = c; g = xx; b = 0; } else if (h < 120) { r = xx; g = c; b = 0; }
  else if (h < 180) { r = 0; g = c; b = xx; } else if (h < 240) { r = 0; g = xx; b = c; }
  else if (h < 300) { r = xx; g = 0; b = c; } else { r = c; g = 0; b = xx; }
  return RGB((int)((r + m) * 255), (int)((g + m) * 255), (int)((b + m) * 255));
}

uint32_t hashStr(const String& str) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < str.length(); i++) { h ^= (uint8_t)str[i]; h *= 16777619u; }
  return h;
}

void drawCover(int x, int y, int sz, uint32_t h, bool none) {
  if (none) {                                           // nothing playing: paw on a plain tile
    tft.fillRoundRect(x, y, sz, sz, 10, Th->acc2);
    drawPaw(x + sz / 2, y + sz / 2, Th->bg);
    tft.drawRoundRect(x, y, sz, sz, 10, Th->line);
    return;
  }
  float h1 = (float)(h & 0xFF) * 360.0f / 256.0f;
  float h2 = h1 + 40.0f + (float)((h >> 8) & 0x7F);
  for (int i = 0; i < sz; i++) {                        // gradient background
    float t = (float)i / (float)sz;
    tft.drawFastHLine(x, y + i, sz, hsv565(h1 + (h2 - h1) * t, 0.65f, 0.95f - 0.35f * t));
  }
  uint16_t c1 = hsv565(h1 + 180.0f, 0.45f, 1.0f), c2 = hsv565(h1 + 90.0f, 0.75f, 1.0f);
  int kind = (h >> 16) % 3, cx = x + sz / 2, cy = y + sz / 2;
  if (kind == 0) {                                      // sun + waves
    tft.fillCircle(x + sz * 2 / 3, y + sz / 3, sz / 5, c1);
    for (int w = 0; w < 3; w++)
      for (int xx = 0; xx < sz; xx++) {
        int yy = y + sz * 11 / 20 + w * 8 + (int)(sinf(xx * 0.28f + w * 1.3f) * 3.0f);
        if (yy < y + sz - 1) { tft.drawPixel(x + xx, yy, c2); tft.drawPixel(x + xx, yy + 1, c2); }
      }
  } else if (kind == 1) {                               // rings
    for (int r = sz / 2 - 3; r > 4; r -= 7) tft.drawCircle(cx, cy, r, ((r / 7) & 1) ? c1 : c2);
    tft.fillCircle(cx, cy, 4, c1);
  } else {                                              // diagonal stripes + dot
    for (int d = -sz; d < sz; d += 12) {
      int x0 = x + d, y0 = y, x1 = x + d + sz, y1 = y + sz;
      int ax0 = constrain(x0, x, x + sz - 1), ax1 = constrain(x1, x, x + sz - 1);
      if (ax0 != ax1) tft.drawLine(ax0, y0 + (ax0 - x0), ax1, y1 - (x1 - ax1), c1);
    }
    tft.fillCircle(cx, cy, sz / 6, c2);
  }
  tft.drawRect(x, y, sz, sz, Th->line);
}

void drawThemes() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  drawBase("Themes", THEMES[themeIdx].name);
  for (int i = 0; i < NTHEMES; i++) {
    int c = i % 5, r = i / 5;
    int x = 8 + c * 62, y = 36 + r * 44;
    const Theme& T = THEMES[i];
    tft.fillRoundRect(x, y, 56, 40, 8, T.bg);
    tft.drawRoundRect(x, y, 56, 40, 8, T.line);
    if (i == themeIdx) { tft.drawRoundRect(x, y, 56, 40, 8, Th->acc); tft.drawRoundRect(x + 1, y + 1, 54, 38, 7, Th->acc); }
    tft.fillRoundRect(x + 5, y + 5, 46, 13, 4, T.card);
    tft.fillCircle(x + 12, y + 11, 3, T.acc);
    tft.fillCircle(x + 22, y + 11, 3, T.acc2);
    tft.fillRect(x + 5, y + 24, 34, 4, T.fg);
    tft.fillRect(x + 5, y + 31, 20, 4, T.dim);
  }
  drawHdrStatus(false);
}

void drawMusic() {
  if (fullDraw) {
    drawBase("Music", "tap: play/pause   swipe: prev / next");
    card(8, 34, W - 16, 100);
  }
  uint32_t now = millis();
  if (!bleConnected && !hasMusic) {
    field(0, 12, 60, W - 24, 26, "Connect Meowee on your phone", F2, Th->dim, Th->card, 1);
    field(1, 12, 84, W - 24, 16, "BLE name: Meowee", F2, Th->acc2, Th->card, 1);
  } else {
    String t = hasMusic ? mTitle : "Nothing playing";
    String a = hasMusic ? mArtist : iosHint();
    String artKey = hasMusic ? (mTitle + "|" + mArtist) : String("none");
    if (cache[20] != artKey) {
      cache[20] = artKey;
      drawCover(16, 42, 56, hasMusic ? hashStr(artKey) : 0, !hasMusic);
    }
    field(0, 82, 42, W - 98, 28, fit(t, F4, W - 102), F4, Th->fg, Th->card, 0);
    field(1, 82, 74, W - 98, 18, fit(a, F2, W - 102), F2, Th->acc, Th->card, 0);
    int pos = mPos + ((mPlay && hasMusic) ? (int)((now - mMs) / 1000) : 0);
    if (mDur > 0 && pos > mDur) pos = mDur;
    int bw = W - 44;
    int fillw = (mDur > 0) ? (int)((long)bw * pos / mDur) : 0;
    String pk = String(fillw) + "|" + String(pos);
    if (cache[2] != pk) {
      cache[2] = pk;
      tft.fillRoundRect(22, 104, bw, 8, 4, Th->line);
      if (fillw > 2) tft.fillRoundRect(22, 104, fillw, 8, 4, Th->acc);
      tft.fillRect(22, 116, 60, 16, Th->card); tft.fillRect(W - 82, 116, 60, 16, Th->card);
      txt(tft, (String(pos / 60) + ":" + two(pos % 60)).c_str(), 22, 116, F2, Th->dim, Th->card);
      txtR(tft, (String(mDur / 60) + ":" + two(mDur % 60)).c_str(), W - 22, 116, F2, Th->dim, Th->card);
    }
  }
  // controls
  String ck = String((int)mPlay);
  if (cache[3] != ck) {
    cache[3] = ck;
    tft.fillRect(0, 140, W, 70, Th->bg);
    int cy = 176;
    tft.fillTriangle(W / 2 - 78, cy, W / 2 - 58, cy - 14, W / 2 - 58, cy + 14, Th->acc2);
    tft.fillRect(W / 2 - 86, cy - 14, 4, 28, Th->acc2);
    tft.fillTriangle(W / 2 + 78, cy, W / 2 + 58, cy - 14, W / 2 + 58, cy + 14, Th->acc2);
    tft.fillRect(W / 2 + 83, cy - 14, 4, 28, Th->acc2);
    tft.fillCircle(W / 2, cy, 26, Th->acc);
    if (mPlay) { tft.fillRect(W / 2 - 9, cy - 11, 6, 22, Th->bg); tft.fillRect(W / 2 + 3, cy - 11, 6, 22, Th->bg); }
    else tft.fillTriangle(W / 2 - 7, cy - 12, W / 2 - 7, cy + 12, W / 2 + 12, cy, Th->bg);
  }
  // little equaliser while music plays
  if (mPlay && hasMusic) {
    uint32_t t = now / 90;
    for (int i = 0; i < 14; i++) {
      int h = 3 + (int)(4.5f + 4.5f * sinf(t * 0.7f + i * 0.9f));
      int x = 22 + i * 20;
      tft.fillRect(x, 136, 12, 13, Th->bg);
      tft.fillRect(x, 149 - h, 12, h, (i & 1) ? Th->acc : Th->acc2);
    }
    cache[8] = "bars";
  } else if (cache[8] == "bars") { cache[8] = "off"; tft.fillRect(0, 134, W, 16, Th->bg); }
  drawHdrStatus(false);
}

// ============================== PAGES: LISTS ==============================
void drawList(const char* title, const char* footer, const char** items, int n, int sel) {
  drawBase(title, footer);
  int rh = min(44, (H - 56 - (n - 1) * 4) / n);
  for (int i = 0; i < n; i++) {
    int y = 34 + i * (rh + 4);
    bool s = (i == sel);
    tft.fillRoundRect(10, y, W - 20, rh, 10, Th->card);
    tft.drawRoundRect(10, y, W - 20, rh, 10, s ? Th->acc : Th->line);
    if (s) tft.fillRoundRect(10, y + 6, 4, rh - 12, 2, Th->acc);
    txt(tft, items[i], 26, y + (rh - 26) / 2, F4, Th->fg, Th->card);
  }
}

#if ENABLE_SENSORS
const char* GAME_NAMES[5] = {"Fish Chase", "Shake Rush", "Quick Paws", "Snake", "Memory Match"};
const Page GAME_PAGES[5] = {PG_BALL, PG_SHAKE, PG_REACT, PG_SNAKE, PG_MEMORY};
#else
const char* GAME_NAMES[5] = {"Catch Mouse", "Tap Rush", "Quick Paws", "Snake", "Memory Match"};
const Page GAME_PAGES[5] = {PG_MOUSE, PG_TAPS, PG_REACT, PG_SNAKE, PG_MEMORY};
#endif
void drawGames() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  drawList("Games", "tap a game", GAME_NAMES, 5, gamesSel);
  String hs[5] = {"best " + String(hsBall), "best " + String(hsShake), bestReact ? ("best " + String(bestReact) + " ms") : String("best --"),
                  "best " + String(hsSnake), hsMem ? ("best " + String(hsMem) + " mv") : String("best --")};
  int rh = min(44, (H - 56 - 16) / 5);
  for (int i = 0; i < 5; i++) {
    int y = 34 + i * (rh + 4);
    bool sel = (i == gamesSel);
    txtR(tft, hs[i].c_str(), W - 22, y + (rh - 16) / 2, F2, Th->dim, Th->card);
  }
}

const char* TOOL_NAMES[5] = {"Stopwatch", "Timer", "Pomodoro", "Alarm", "Counters"};
void drawTools() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  drawList("Tools", "tap a tool", TOOL_NAMES, 5, toolsSel);
}

// ============================== PAGES: PET ================================
void drawHat(lgfx::LGFXBase& g, int cx, int cy) {
  if (hatIdx == 1) {                                  // bow
    g.fillTriangle(cx + 22, cy - 40, cx + 42, cy - 52, cx + 42, cy - 28, Th->pink);
    g.fillTriangle(cx + 22, cy - 40, cx + 2, cy - 52, cx + 2, cy - 28, Th->pink);
    g.fillCircle(cx + 22, cy - 40, 5, Th->warn);
  } else if (hatIdx == 2) {                           // crown
    uint16_t gold = RGB(255, 205, 60);
    g.fillRect(cx - 18, cy - 48, 36, 12, gold);
    g.fillTriangle(cx - 18, cy - 48, cx - 8, cy - 48, cx - 13, cy - 62, gold);
    g.fillTriangle(cx - 5, cy - 48, cx + 5, cy - 48, cx, cy - 66, gold);
    g.fillTriangle(cx + 8, cy - 48, cx + 18, cy - 48, cx + 13, cy - 62, gold);
  } else if (hatIdx == 3) {                           // party hat
    g.fillTriangle(cx - 16, cy - 32, cx + 16, cy - 32, cx, cy - 74, Th->acc);
    g.drawLine(cx - 9, cy - 46, cx + 9, cy - 46, Th->bg); g.drawLine(cx - 5, cy - 58, cx + 5, cy - 58, Th->bg);
    g.fillCircle(cx, cy - 74, 4, Th->warn);
  }
}

void drawPet() {
  uint32_t now = millis();
  if (fullDraw) {
    drawBase("Meowee", "tap: pat   top-right: hat");
    txt(tft, "happy", 12, 176, F2, Th->dim, Th->bg);
    txt(tft, "energy", 172, 176, F2, Th->dim, Th->bg);
  }
  int mood = petMood();
  bool blink = (now / 150) % 20 == 0;
  petX += (tiltX * 30.0f - petX) * 0.2f;
  if (sprOk) {
    spr.fillSprite(Th->bg);
    int cx = 85 + (int)petX, cy = 58;
    float bob = sinf(now / 400.0f) * 2.0f;
    drawCat(spr, cx, cy + (int)bob, 1.0f, mood, blink, true, now / 250.0f);
    drawHat(spr, cx, cy + (int)bob);
    if (mood == 3) {
      for (int i = 0; i < 3; i++) {
        float ph = fmodf(now / 900.0f + i * 0.33f, 1.0f);
        heart(spr, cx - 50 + i * 50, cy - 40 - (int)(ph * 36), 5, Th->pink);
      }
    }
    if (mood == 2) {
      int zz = (now / 600) % 3;
      for (int i = 0; i <= zz; i++) txt(spr, "z", cx + 40 + i * 10, cy - 50 - i * 10, F2, Th->acc2, Th->bg);
    }
    spr.pushSprite((W - 170) / 2, 30);
  }
  const char* mn[4] = {"happy", "sad", "sleepy", "excited!"};
  field(0, 6, 34, 66, 18, mn[mood], F2, Th->acc, Th->bg, 0);
  // bars
  String bk = String((int)happy) + "|" + String((int)energy);
  if (cache[1] != bk) {
    cache[1] = bk;
    tft.fillRect(10, 194, 140, 12, Th->bg); tft.fillRect(170, 194, 140, 12, Th->bg);
    tft.drawRoundRect(10, 194, 140, 12, 5, Th->line); tft.fillRoundRect(12, 196, (int)(136 * happy / 100.0f), 8, 3, Th->pink);
    tft.drawRoundRect(170, 194, 140, 12, 5, Th->line); tft.fillRoundRect(172, 196, (int)(136 * energy / 100.0f), 8, 3, Th->acc2);
  }
  drawHdrStatus(false);
}

// ============================== PAGES: GPS ================================
String fmtAge(uint32_t sec) {
  if (sec < 90) return String(sec) + "s ago";
  if (sec < 5400) return String(sec / 60) + "m ago";
  if (sec < 172800UL) return String(sec / 3600) + "h ago";
  return String(sec / 86400UL) + "d ago";
}

void drawGps() {
  if (fullDraw) {
    drawBase("GPS", "tap: save + send location");
    card(8, 34, W - 16, 100);
    card(8, 140, W - 16, 74);
    txt(tft, "last known", 16, 144, F0, Th->dim, Th->card);
  }
  if (!gpsOn) {
    field(0, 12, 40, W - 24, 24, "GPS is off (Settings)", F4, Th->dim, Th->card, 1);
  } else {
    String st = gpsFix ? "Fix acquired" : "Searching satellites...";
    field(0, 14, 38, W - 28, 24, st, F4, gpsFix ? Th->good : Th->warn, Th->card, 0);
    String ll = gpsFix ? (String(gps.location.lat(), 5) + ", " + String(gps.location.lng(), 5)) : String("--.-----, --.-----");
    field(1, 14, 64, W - 28, 20, ll, F2, Th->fg, Th->card, 0);
    String s2 = "sats " + String(gpsSats);
    if (gps.hdop.isValid()) s2 += "   hdop " + String(gps.hdop.hdop(), 1);
    field(2, 14, 84, W - 28, 16, s2, F2, Th->dim, Th->card, 0);
    String s3 = gpsFix ? ("alt " + String(gps.altitude.meters(), 0) + " m   speed " + String(gps.speed.kmph(), 1) + " km/h") : "alt -- m   speed -- km/h";
    field(3, 14, 100, W - 28, 16, s3, F2, Th->dim, Th->card, 0);
    String s4 = "bytes " + String(gps.charsProcessed()) + "  bad " + String(gps.failedChecksum());
    field(4, 14, 116, W - 28, 14, s4, F0, Th->dim, Th->card, 0);
  }
  if (hasLoc) {
    String a = String(lastLat, 5) + ", " + String(lastLon, 5);
    field(5, 14, 156, W - 28, 20, a, F2, Th->acc2, Th->card, 0);
    uint32_t age = nowUtc() - lastLocEpoch; if (lastLocEpoch == 0 || !timeSet) age = 0;
    field(6, 14, 176, W - 28, 16, (timeSet && lastLocEpoch) ? ("saved " + fmtAge(age)) : String("saved"), F2, Th->dim, Th->card, 0);
    field(7, 14, 194, W - 28, 14, "maps.google.com/?q=" + String(lastLat, 5) + "," + String(lastLon, 5), F0, Th->dim, Th->card, 0);
  } else {
    field(5, 14, 160, W - 28, 20, "no location saved yet", F2, Th->dim, Th->card, 0);
  }
  drawHdrStatus(false);
}

// ============================== PAGES: HEALTH =============================
#if !ENABLE_PULSE
// Activity page (replaces Health when there is no pulse sensor): uses only the MPU6050.
void drawHealth() {
  uint32_t now = millis();
  if (fullDraw) {
    drawBase("Activity", "wellness only");
    card(8, 34, W - 16, 178);
  }
  field(0, 16, 40, W - 32, 18, "movements", F2, Th->dim, Th->card, 0);
  field(1, 16, 56, W - 32, 28, String(moveCount), F4, Th->acc, Th->card, 0);
  field(2, 16, 92, W - 32, 18, "shakes", F2, Th->dim, Th->card, 0);
  field(3, 16, 108, W - 32, 28, String(shakeCount), F4, Th->acc2, Th->card, 0);
  const char* st = !mpuOk ? "motion sensor NOT found" : ((now - lastMoveMs < 5000) ? "moving" : ((now - lastMoveMs < 60000) ? "still" : "resting"));
  field(4, 16, 144, W - 32, 18, "status", F2, Th->dim, Th->card, 0);
  field(5, 16, 160, W - 32, 28, st, F4, mpuOk ? Th->good : Th->warn, Th->card, 0);
  field(6, 16, 190, W - 32, 18, "tilt x " + String(tiltX, 2) + "   y " + String(tiltY, 2), F2, Th->dim, Th->card, 0);
  drawHdrStatus(false);
}
#else
void drawHealth() {
  uint32_t now = millis();
  if (fullDraw) {
    drawBase("Health", "wellness only - not medical");
    card(8, 94, W - 16, 66);
    card(8, 164, W - 16, 50);
    txt(tft, "recent", 16, 167, F0, Th->dim, Th->card);
  }
  bool beat = (now - beatFlashMs) < 160;
  int hr = beat ? 17 : 13;
  if (cache[0] != String(hr)) {
    cache[0] = String(hr);
    tft.fillRect(10, 32, 70, 58, Th->bg);
    heart(tft, 44, 52, hr, beat ? Th->acc : Th->pink);
  }
  bool sig = pAmp > 30 && (now - lastBeatMs) < 3000;
  String b = bpm > 0 ? String(bpm) : String("--");
  field(1, 84, 32, 100, 56, b, F6, Th->fg, Th->bg, 0);
  field(2, 188, 60, 40, 16, "BPM", F2, Th->dim, Th->bg, 0);
  String st; uint16_t sc = Th->dim;
  if (!sig && bpm == 0) { st = pAmp > 30 ? "reading..." : "place finger"; }
  else if (bpm < 45 || bpm > 130) { st = "unusual reading"; sc = Th->warn; }
  else { st = "steady"; sc = Th->good; }
  field(3, 188, 34, 128, 20, st, F2, sc, Th->bg, 0);
  // waveform (redraw ~12 fps)
  static uint32_t lastW = 0;
  if (fullDraw || now - lastW > 80) {
    lastW = now;
    uint16_t mn = 4095, mx = 0;
    for (int i = 0; i < WAVE_N; i++) { if (wave[i] < mn) mn = wave[i]; if (wave[i] > mx) mx = wave[i]; }
    if (mx - mn < 80) mx = mn + 80;
    tft.fillRect(12, 98, W - 24, 58, Th->card);
    int px = -1, py = 0;
    for (int i = 0; i < WAVE_N; i++) {
      int idx = (waveIdx + i) % WAVE_N;
      int x = 14 + (i * (W - 28)) / (WAVE_N - 1);
      int y = 154 - (int)((uint32_t)(wave[idx] - mn) * 52 / (mx - mn));
      if (px >= 0) tft.drawLine(px, py, x, y, Th->acc);
      px = x; py = y;
    }
  }
  // history bars
  String hk = String(bpmHistN) + "|" + String(bpmHistN ? bpmHist[bpmHistN - 1] : 0);
  if (cache[4] != hk) {
    cache[4] = hk;
    tft.fillRect(12, 178, W - 24, 34, Th->card);
    for (int i = 0; i < bpmHistN; i++) {
      int h = constrain((bpmHist[i] - 40) * 30 / 100, 2, 32);
      uint16_t c = (bpmHist[i] < 45 || bpmHist[i] > 130) ? Th->warn : Th->acc2;
      tft.fillRect(14 + i * 7, 211 - h, 5, h, c);
    }
  }
  drawHdrStatus(false);
}
#endif

// ============================== PAGES: ALERTS =============================
uint16_t appColor(String app) {
  String l = app; l.toLowerCase();
  if (l.indexOf("whatsapp") >= 0) return RGB(37, 211, 102);
  if (l.indexOf("instagram") >= 0) return RGB(225, 48, 108);
  if (l.indexOf("phone") >= 0 || l.indexOf("messages") >= 0) return RGB(52, 199, 89);
  if (l.indexOf("telegram") >= 0) return RGB(42, 171, 238);
  if (l.indexOf("gmail") >= 0 || l.indexOf("mail") >= 0) return RGB(234, 67, 53);
  if (l.indexOf("youtube") >= 0) return RGB(255, 40, 40);
  if (l.indexOf("snapchat") >= 0) return RGB(255, 220, 0);
  return Th->acc;
}

int wrapText(const String& s, FontP f, int maxW, String* out, int maxLines) {
  tft.setFont(f); tft.setTextSize(1);
  int n = 0, i = 0, L = s.length();
  String line = "";
  while (i <= L && n < maxLines) {
    int j = i; while (j < L && s[j] != ' ') j++;
    String word = s.substring(i, j);
    String test = line.length() ? (line + " " + word) : word;
    if (tft.textWidth(test.c_str()) <= maxW) line = test;
    else {
      if (line.length()) { out[n++] = line; line = ""; if (n >= maxLines) return n; }
      while (tft.textWidth(word.c_str()) > maxW && word.length() > 1) {      // very long word: cut it
        int k = word.length();
        while (k > 1 && tft.textWidth(word.substring(0, k).c_str()) > maxW) k--;
        out[n++] = word.substring(0, k); word = word.substring(k);
        if (n >= maxLines) return n;
      }
      line = word;
    }
    i = j + 1;
  }
  if (line.length() && n < maxLines) out[n++] = line;
  return n;
}

void drawAlerts() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  drawBase("Alerts", "swipe: scroll    tap here: clear all");
  if (notifN == 0) {
    card(10, 40, W - 20, 70);
    txtC(tft, "no notifications", W / 2, 58, F4, Th->dim, Th->card);
    txtC(tft, "pair the iPhone + Share System Notifications", W / 2, 88, F0, Th->dim, Th->card);
  } else {
    for (int i = 0; i < 3; i++) {
      int idx = alertScroll + i;
      if (idx >= notifN) break;
      int y = 34 + i * 58;
      card(8, y, W - 16, 54);
      tft.fillCircle(22, y + 12, 6, appColor(notifs[idx].app));
      txt(tft, fit(notifs[idx].app, F2, 180).c_str(), 34, y + 4, F2, Th->acc, Th->card);
      String age = fmtAge((millis() - notifs[idx].t) / 1000);
      txtR(tft, age.c_str(), W - 16, y + 4, F0, Th->dim, Th->card);
      String t = notifs[idx].text; t.replace("\x02", ": ");
      txt(tft, fit(t, F2, W - 40).c_str(), 16, y + 28, F2, Th->fg, Th->card);
    }
  }
}

void drawNotif() {
  if (!fullDraw) return;
  if (notifSel >= notifN) { drawBase("Message", "gone"); return; }
  Notif& n = notifs[notifSel];
  uint16_t ac = appColor(n.app);
  drawBase(n.app.c_str(), notifAutoMs ? "tap: close" : "swipe: scroll   tap: close");
  tft.fillCircle(W - 18, 14, 6, ac);
  String text = n.text, title = "", body = text;
  int sp = text.indexOf('\x02');
  if (sp >= 0) { title = text.substring(0, sp); body = text.substring(sp + 1); }
  int y = 34;
  if (title.length()) { txt(tft, fit(title, F4, W - 20).c_str(), 10, y, F4, ac, Th->bg); y += 32; }
  String ln[24];
  int cnt = wrapText(body, F2, W - 20, ln, 24);
  int per = (H - 26 - y) / 18;
  if (notifScroll > cnt - per) notifScroll = max(0, cnt - per);
  for (int i = 0; i < per && notifScroll + i < cnt; i++) txt(tft, ln[notifScroll + i].c_str(), 10, y + i * 18, F2, Th->fg, Th->bg);
  if (cnt > per) txtR(tft, (String(notifScroll + 1) + "/" + String(max(1, cnt - per + 1))).c_str(), W - 8, H - 38, F0, Th->dim, Th->bg);
  String age = fmtAge((millis() - n.t) / 1000);
  txtR(tft, age.c_str(), W - 30, 8, F0, Th->dim, Th->bg);
}

// ============================== PAGES: TOOLS ==============================
uint32_t swNow() { return swRun ? swAccum + (millis() - swStartMs) : swAccum; }

void drawStopw() {
  if (fullDraw) {
    drawBase("Stopwatch", "tap: start/stop   swipe: lap / reset");
    card(8, 40, W - 16, 110);
  }
  uint32_t t = swNow();
  field(0, 20, 60, W - 40, 56, mmss(t), F6, Th->fg, Th->card, 1);
  field(1, 20, 118, W - 40, 22, "." + String((t / 100) % 10) + (swRun ? "   running" : "   paused"), F4, swRun ? Th->good : Th->dim, Th->card, 1);
  field(2, 20, 160, W - 40, 22, swLap ? ("lap " + mmss(swLap)) : String(""), F4, Th->acc2, Th->bg, 1);
  drawHdrStatus(false);
}

void drawTimer() {
  if (fullDraw) {
    drawBase("Timer", tmRun ? "tap: pause   swipe left: reset" : "swipe up/down: minutes   tap: start");
    card(8, 40, W - 16, 110);
  }
  uint32_t rem = tmRun ? (uint32_t)max(0L, (long)(tmEnd - millis())) : tmRemain;
  field(0, 20, 64, W - 40, 56, mmss(rem), F6, Th->fg, Th->card, 1);
  field(1, 20, 122, W - 40, 22, tmRun ? "running" : "set with swipe up / down", F4, tmRun ? Th->good : Th->dim, Th->card, 1);
  drawHdrStatus(false);
}

void drawPomo() {
  if (fullDraw) {
    drawBase("Pomodoro", "tap: start/pause   swipe: skip / reset");
    card(8, 40, W - 16, 110);
  }
  uint32_t rem = poRun ? (uint32_t)max(0L, (long)(poEnd - millis())) : poRemain;
  field(0, 20, 64, W - 40, 56, mmss(rem), F6, poWork ? Th->fg : Th->good, Th->card, 1);
  field(1, 20, 122, W - 40, 22, String(poWork ? "focus" : "break") + (poRun ? "" : "  (paused)"), F4, poWork ? Th->acc : Th->good, Th->card, 1);
  field(2, 20, 160, W - 40, 22, "sessions done: " + String(poCycles), F4, Th->acc2, Th->bg, 1);
  drawHdrStatus(false);
}

void drawAlarm() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  drawBase("Alarm", "tap: next field   swipe: change");
  card(8, 40, W - 16, 110);
  String hs = two(alH), ms = two(alM);
  tft.setFont(F6); tft.setTextSize(1);
  int tw = tft.textWidth("00");
  int cx = W / 2;
  uint16_t hb = (alField == 0) ? Th->acc : Th->card, mb = (alField == 1) ? Th->acc : Th->card;
  tft.fillRoundRect(cx - tw - 24, 62, tw + 12, 56, 8, hb);
  tft.fillRoundRect(cx + 12, 62, tw + 12, 56, 8, mb);
  txt(tft, hs.c_str(), cx - tw - 18, 66, F6, (alField == 0) ? Th->bg : Th->fg, hb);
  txt(tft, ":", cx - 5, 66, F6, Th->fg, Th->card);
  txt(tft, ms.c_str(), cx + 18, 66, F6, (alField == 1) ? Th->bg : Th->fg, mb);
  uint16_t ob = (alField == 2) ? Th->acc : Th->card;
  tft.fillRoundRect(cx - 50, 164, 100, 32, 10, alOn ? (alField == 2 ? Th->acc : Th->good) : Th->line);
  txtC(tft, alOn ? "ON" : "OFF", cx, 168, F4, alOn ? Th->bg : Th->fg, alOn ? (alField == 2 ? Th->acc : Th->good) : Th->line);
  (void)ob;
}

void drawCount() {
  if (fullDraw) {
    drawBase("Counters", "tap: reset counters");
    card(8, 34, W - 16, 178);
  }
  uint32_t up = millis() / 1000;
  field(0, 16, 40, W - 32, 18, "shakes", F2, Th->dim, Th->card, 0);
  field(1, 16, 56, W - 32, 28, String(shakeCount), F4, Th->acc, Th->card, 0);
  field(2, 16, 92, W - 32, 18, "movements", F2, Th->dim, Th->card, 0);
  field(3, 16, 108, W - 32, 28, String(moveCount), F4, Th->acc2, Th->card, 0);
  field(4, 16, 144, W - 32, 18, "uptime", F2, Th->dim, Th->card, 0);
  String ut = two(up / 3600) + ":" + two((up / 60) % 60) + ":" + two(up % 60);
  field(5, 16, 160, W - 32, 28, ut, F4, Th->fg, Th->card, 0);
  field(6, 16, 190, W - 32, 18, (mpuOk || !ENABLE_SENSORS) ? (ENABLE_SENSORS ? "motion sensor ok" : "charm mode: no sensors") : "motion sensor NOT found", F2, (mpuOk || !ENABLE_SENSORS) ? Th->good : Th->warn, Th->card, 0);
  drawHdrStatus(false);
}

// ============================== PAGES: SETTINGS ===========================
String tzString() {
  int a = abs(tzMin);
  return String("UTC") + (tzMin < 0 ? "-" : "+") + String(a / 60) + ":" + two(a % 60);
}

void drawSettings() {
  uint32_t now = millis();
  static uint32_t lastLive = 0;
  if (fullDraw) {
    drawBase("Settings", setEdit ? "swipe up/down: change   tap: done" : "tap a row");
    const char* names[8] = {"Theme", "Difficulty", ENABLE_SENSORS ? "Tilt axes" : "Sensors", ENABLE_SENSORS ? "GPS" : "Sensors", "Time zone", "Hour", "Minute", "Touch"};
    DT d = localTime();
    String vals[8];
    vals[0] = Th->name;
    vals[1] = diff == 0 ? "Easy" : (diff == 1 ? "Normal" : "Hard");
    vals[2] = ENABLE_SENSORS ? ("mode " + String(tiltMode)) : String("none");
    vals[3] = ENABLE_SENSORS ? String(gpsOn ? "On" : "Off") : String("none");
    vals[4] = tzString();
    vals[5] = two(d.h);
    vals[6] = two(d.mi);
    vals[7] = "recalibrate";
    for (int i = 0; i < 8; i++) {
      int y = 32 + i * 23;
      bool s = (i == setSel);
      uint16_t bg = s ? (setEdit ? Th->acc2 : Th->acc) : Th->card;
      tft.fillRoundRect(8, y, W - 16, 21, 7, bg);
      tft.drawRoundRect(8, y, W - 16, 21, 7, s ? bg : Th->line);
      txt(tft, names[i], 16, y + 2, F2, s ? Th->bg : Th->fg, bg);
      txtR(tft, vals[i].c_str(), W - 16, y + 2, F2, s ? Th->bg : Th->acc, bg);
    }
    lastLive = now;
  } else if (setSel == 2 && now - lastLive > 250) {
    lastLive = now;
    String v = "mode " + String(tiltMode) + "  x" + String(tiltX, 1) + " y" + String(tiltY, 1);
    int y = 32 + 2 * 23;
    uint16_t bg = setEdit ? Th->acc2 : Th->acc;
    tft.fillRect(120, y + 2, W - 136, 17, bg);
    txtR(tft, v.c_str(), W - 16, y + 2, F2, Th->bg, bg);
  }
  drawHdrStatus(false);
}

void settingsChange(int dir) {
  DT d = localTime();
  switch (setSel) {
    case 0: themeIdx = (themeIdx + dir + NTHEMES) % NTHEMES; Th = &THEMES[themeIdx]; invalidate(); break;
    case 1: diff = constrain(diff + dir, 0, 2); break;
    case 2: tiltMode = (tiltMode + dir + 8) % 8; break;
    case 3:
      gpsOn = !gpsOn;
      if (gpsOn) Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, -1); else Serial2.end();
      break;
    case 4: tzMin = constrain(tzMin + dir * 30, -720, 840); break;
    case 5: { int h = (d.h + dir + 24) % 24; setClockUtc(utcFromLocal(d.y, d.mo, d.d, h, d.mi, d.s)); break; }
    case 6: { int m = (d.mi + dir + 60) % 60; setClockUtc(utcFromLocal(d.y, d.mo, d.d, d.h, m, 0)); break; }
  }
  saveSettings();
}

// ============================== PAGES: SOS ================================
void sendSos() {
  double la = 0, lo = 0; bool have = false; uint32_t age = 0;
  if (gpsFix) { la = gps.location.lat(); lo = gps.location.lng(); have = true; }
  else if (hasLoc) { la = lastLat; lo = lastLon; have = true; age = (timeSet && lastLocEpoch) ? nowUtc() - lastLocEpoch : 0; }
  String msg = have ? ("SOS," + String(la, 6) + "," + String(lo, 6) + "," + String(age) + "\n") : String("SOS,0,0,0\n");
  sosText = have ? (String(la, 5) + ", " + String(lo, 5) + (gpsFix ? "  (live)" : "  (last known)")) : String("location unknown");
  if (bleConnected) { bleSend(msg); sosSent = true; } else sosSent = false;
}

void drawSos() {
  if (fullDraw) {
    tft.fillScreen(RED_SOS);
    txtBig(tft, "SOS", W / 2, 24, F4, 4, WHITE, RED_SOS);
    txtC(tft, sosSent ? "Sent to your phone" : "Phone NOT connected", W / 2, 124, F4, WHITE, RED_SOS);
    txtC(tft, sosSent ? "the app will message your contacts" : "tap middle to retry", W / 2, 154, F2, WHITE, RED_SOS);
    txtC(tft, sosText.c_str(), W / 2, 178, F2, WHITE, RED_SOS);
    txtC(tft, "tap: send again   hold: close", W / 2, H - 19, F2, WHITE, RED_SOS);
  }
}

// ============================== PAGE: TOUCH TEST ==========================
void drawTtest() {
  if (fullDraw) {
    drawBase("Touch test", "touch anywhere   hold: back");
    card(8, 34, W - 16, H - 34 - 26);
    txtC(tft, "tap and swipe: dots show the trail", W / 2, 40, F2, Th->dim, Th->card);
    String about = String("v") + FW_VER + "   IMU " + (ENABLE_SENSORS ? (mpuOk ? "ok" : "MISSING") : "off") + "   " + String(ESP.getFreeHeap() / 1024) + "k free";
    txtC(tft, about.c_str(), W / 2, H - 46, F2, (mpuOk || !ENABLE_SENSORS) ? Th->good : Th->warn, Th->card);
    cache[0] = "\x01";
  }
  if (tDown) {
    tft.fillCircle(tSx, tSy, 4, Th->acc);   // leaves a trail, so you can judge the accuracy
    field(0, 12, 120, W - 24, 18, String(tSx) + "," + String(tSy), F2, Th->fg, Th->card, 1);
  }
  field(1, 12, 142, W - 24, 18, String("last: ") + gLastName, F2, Th->acc2, Th->card, 1);
  drawHdrStatus(false);
}

// ============================== GAME: FISH CHASE ==========================
void placeFish() {
  fishX = arX + 20 + random(0, arW - 40);
  fishY = arY + 20 + random(0, arH - 40);
  for (int i = 0; i < nHaz; i++) {
    do { hzx[i] = arX + 20 + random(0, arW - 40); hzy[i] = arY + 20 + random(0, arH - 40); }
    while (fabsf(hzx[i] - bx) < 50 && fabsf(hzy[i] - by) < 50);
  }
}

void ballReset() {
  arX = 6; arY = 32; arW = W - 12; arH = H - 32 - 24;
  ballS = GS_READY; bScore = 0;
  bx = arX + arW / 2; by = arY + arH / 2; bvx = bvy = 0; pbx = bx; pby = by;
}

void drawBallHud(uint32_t now) {
  if (bnUntil) return;
  String s = "score " + String(bScore);
  if (ballS == GS_PLAY) s += "   " + String(max(0L, (long)(bEnd - now) / 1000L)) + "s";
  field(0, W - 150, 4, 146, 20, s, F2, Th->fg, Th->bg, 2);
}

void drawBall() {
  uint32_t now = millis();
  if (fullDraw) {
    drawBase("Fish Chase", ballS == GS_PLAY ? "tilt to catch fish - avoid bombs" : "tap: start   hold: back");
    tft.fillRoundRect(arX, arY, arW, arH, 10, Th->card);
    tft.drawRoundRect(arX, arY, arW, arH, 10, Th->line);
    cache[0] = "\x01";
    pbx = bx; pby = by;
    if (ballS == GS_READY) {
      txtC(tft, mpuOk ? "Tilt to roll the ball" : "MPU6050 not found!", W / 2, arY + 60, F4, mpuOk ? Th->fg : Th->warn, Th->card);
      txtC(tft, "catch fish, dodge bombs", W / 2, arY + 92, F2, Th->dim, Th->card);
      txtC(tft, "tap middle to start", W / 2, arY + 118, F2, Th->acc, Th->card);
    } else if (ballS == GS_OVER) {
      txtC(tft, "Time!", W / 2, arY + 40, F4, Th->acc, Th->card);
      txtC(tft, ("score " + String(bScore)).c_str(), W / 2, arY + 76, F4, Th->fg, Th->card);
      txtC(tft, ("best " + String(hsBall)).c_str(), W / 2, arY + 108, F2, Th->acc2, Th->card);
      txtC(tft, "tap middle: play again", W / 2, arY + 134, F2, Th->dim, Th->card);
    }
  }
  drawBallHud(now);
  if (ballS != GS_PLAY) return;

  float dt = (now - bLast) / 1000.0f; if (dt > 0.05f) dt = 0.05f; if (dt <= 0) return;
  bLast = now;
  float k = 520.0f + diff * 140.0f;
  bvx += tiltX * k * dt; bvy += tiltY * k * dt;
  bvx *= 0.985f; bvy *= 0.985f;
  bx += bvx * dt; by += bvy * dt;
  const float R = 9;
  if (bx < arX + R) { bx = arX + R; bvx = -bvx * 0.4f; }
  if (bx > arX + arW - R) { bx = arX + arW - R; bvx = -bvx * 0.4f; }
  if (by < arY + R) { by = arY + R; bvy = -bvy * 0.4f; }
  if (by > arY + arH - R) { by = arY + arH - R; bvy = -bvy * 0.4f; }
  if (hypotf(bx - fishX, by - fishY) < R + 9) { bScore++; tft.fillCircle((int)fishX, (int)fishY, 12, Th->card); placeFish(); tft.fillRoundRect(arX, arY, arW, arH, 10, Th->card); }
  for (int i = 0; i < nHaz; i++) {
    if (hypotf(bx - hzx[i], by - hzy[i]) < R + 8) {
      bScore = max(0, bScore - 1); bFlashUntil = now + 300;
      tft.fillRoundRect(arX, arY, arW, arH, 10, Th->card);
      do { hzx[i] = arX + 20 + random(0, arW - 40); hzy[i] = arY + 20 + random(0, arH - 40); } while (hypotf(bx - hzx[i], by - hzy[i]) < 60);
    }
  }
  // draw
  tft.fillCircle((int)pbx, (int)pby, (int)R + 2, Th->card);
  // fish (little triangle tail + body)
  tft.fillEllipse((int)fishX, (int)fishY, 9, 5, Th->acc);
  tft.fillTriangle((int)fishX + 7, (int)fishY, (int)fishX + 15, (int)fishY - 6, (int)fishX + 15, (int)fishY + 6, Th->acc);
  tft.fillCircle((int)fishX - 4, (int)fishY - 1, 1, Th->bg);
  for (int i = 0; i < nHaz; i++) {
    tft.fillCircle((int)hzx[i], (int)hzy[i], 8, RGB(210, 60, 70));
    tft.drawLine((int)hzx[i] - 4, (int)hzy[i] - 4, (int)hzx[i] + 4, (int)hzy[i] + 4, WHITE);
    tft.drawLine((int)hzx[i] + 4, (int)hzy[i] - 4, (int)hzx[i] - 4, (int)hzy[i] + 4, WHITE);
  }
  tft.fillCircle((int)bx, (int)by, (int)R, now < bFlashUntil ? RED_SOS : Th->acc2);
  tft.fillCircle((int)bx - 3, (int)by - 3, 3, WHITE);
  pbx = bx; pby = by;
  if ((int32_t)(now - bEnd) >= 0) {
    ballS = GS_OVER;
    if (bScore > hsBall) { hsBall = bScore; prefs.putInt("hsb", hsBall); }
    happy = min(100.0f, happy + 4); excitedUntil = now + 2000;
    fullDraw = true;
  }
}

void ballStart() {
  ballReset();
  nHaz = (diff == 0) ? 0 : (diff == 1 ? 1 : 3);
  bEnd = millis() + (30000UL - diff * 5000UL);
  bLast = millis(); bScore = 0; ballS = GS_PLAY;
  placeFish();
  fullDraw = true;
}

// ============================== GAME: SHAKE RUSH ==========================
void shakeReset() { shS = GS_READY; shScore = 0; shakeEv = false; }

void drawShake() {
  uint32_t now = millis();
  if (fullDraw) {
    drawBase("Shake Rush", "tap: start   hold: back");
    card(8, 34, W - 16, 178);
    if (shS == GS_READY) {
      txtC(tft, mpuOk ? "Shake as fast as you can!" : "MPU6050 not found!", W / 2, 80, F4, mpuOk ? Th->fg : Th->warn, Th->card);
      txtC(tft, "10 seconds", W / 2, 116, F2, Th->dim, Th->card);
      txtC(tft, ("best " + String(hsShake)).c_str(), W / 2, 140, F2, Th->acc2, Th->card);
      txtC(tft, "tap middle to start", W / 2, 166, F2, Th->acc, Th->card);
    } else if (shS == GS_OVER) {
      txtC(tft, "Done!", W / 2, 60, F4, Th->acc, Th->card);
      txtBig(tft, String(shScore).c_str(), W / 2, 84, F4, 3, Th->fg, Th->card);
      txtC(tft, ("best " + String(hsShake)).c_str(), W / 2, 170, F2, Th->acc2, Th->card);
      txtC(tft, "tap middle: play again", W / 2, 192, F2, Th->dim, Th->card);
    }
  }
  if (shS == GS_CD) {
    int n = 3 - (int)((now - shCdStart) / 1000);
    if (n <= 0) { shS = GS_PLAY; shStart = now; shScore = 0; shakeEv = false; fullDraw = true; invalidate(); return; }
    String ck = String(n);
    if (cache[0] != ck) {
      cache[0] = ck;
      tft.fillRect(12, 40, W - 24, 166, Th->card);
      txtBig(tft, ck.c_str(), W / 2, 70, F4, 4, Th->acc, Th->card);
    }
  } else if (shS == GS_PLAY) {
    if (shakeEv) { shScore++; shakeEv = false; }
    long left = 10000L - (long)(now - shStart);
    if (left <= 0) {
      shS = GS_OVER;
      if (shScore > hsShake) { hsShake = shScore; prefs.putInt("hss", hsShake); }
      happy = min(100.0f, happy + 3); excitedUntil = now + 2000;
      fullDraw = true; return;
    }
    if (fullDraw) tft.fillRect(12, 40, W - 24, 166, Th->card);
    tft.setFont(F4); tft.setTextSize(1);
    field(1, 20, 150, W - 40, 26, String(left / 1000.0f, 1) + " s", F4, Th->dim, Th->card, 1);
    String sc = String(shScore);
    if (cache[2] != sc) {
      cache[2] = sc;
      tft.fillRect(20, 50, W - 40, 90, Th->card);
      txtBig(tft, sc.c_str(), W / 2, 60, F4, 3, Th->acc, Th->card);
    }
    int bw = (int)((W - 48) * left / 10000L);
    tft.fillRoundRect(24, 186, W - 48, 10, 4, Th->line);
    if (bw > 2) tft.fillRoundRect(24, 186, bw, 10, 4, Th->acc2);
  }
  drawHdrStatus(false);
}

// ============================== GAME: QUICK PAWS ==========================
void reactReset() { reS = RS_READY; }

void drawReact() {
  uint32_t now = millis();
  if (reS == RS_WAIT && (int32_t)(now - reTarget) >= 0) { reS = RS_GO; reGoMs = now; fullDraw = true; }
  if (fullDraw) {
    if (reS == RS_GO) {
      tft.fillScreen(Th->good);
      txtBig(tft, "TAP!", W / 2, H / 2 - 40, F4, 3, Th->bg, Th->good);
    } else {
      drawBase("Quick Paws", "tap: start   hold: back");
      card(8, 34, W - 16, 178);
      if (reS == RS_READY) {
        txtC(tft, "Wait for green, then tap", W / 2, 80, F4, Th->fg, Th->card);
        txtC(tft, "anywhere on the screen", W / 2, 112, F2, Th->dim, Th->card);
        txtC(tft, bestReact ? ("best " + String(bestReact) + " ms").c_str() : "best --", W / 2, 140, F2, Th->acc2, Th->card);
        txtC(tft, "tap middle to start", W / 2, 168, F2, Th->acc, Th->card);
      } else if (reS == RS_WAIT) {
        txtBig(tft, "wait...", W / 2, 100, F4, 2, Th->warn, Th->card);
      } else if (reS == RS_EARLY) {
        txtC(tft, "Too soon!", W / 2, 84, F4, Th->warn, Th->card);
        txtC(tft, "tap to try again", W / 2, 140, F2, Th->dim, Th->card);
      } else if (reS == RS_RES) {
        txtBig(tft, (String(reMs) + " ms").c_str(), W / 2, 80, F4, 2, Th->acc, Th->card);
        txtC(tft, ("best " + String(bestReact) + " ms").c_str(), W / 2, 140, F2, Th->acc2, Th->card);
        txtC(tft, "tap middle: again", W / 2, 168, F2, Th->dim, Th->card);
      }
    }
  }
  if (reS != RS_GO) drawHdrStatus(false);
}

void reactPress() {
  uint32_t now = millis();
  if (reS == RS_READY || reS == RS_RES || reS == RS_EARLY) {
    if (page == PG_REACT) { reS = RS_WAIT; reTarget = now + 1500 + random(0, 3000); fullDraw = true; }
  } else if (reS == RS_WAIT) {
    reS = RS_EARLY; fullDraw = true;
  } else if (reS == RS_GO) {
    reMs = now - reGoMs; reS = RS_RES;
    if (bestReact == 0 || reMs < bestReact) { bestReact = reMs; prefs.putInt("hsr", bestReact); }
    happy = min(100.0f, happy + 2);
    fullDraw = true;
  }
}

// ============================== INPUT -> PAGE LOGIC =======================

// ============================== TOUCH-ONLY GAMES + GLOW ====================
void drawMouseFace(int x, int y) {
  tft.fillCircle(x - 10, y - 10, 7, Th->pink); tft.fillCircle(x + 10, y - 10, 7, Th->pink);
  tft.fillCircle(x, y, 15, Th->dim);
  tft.fillCircle(x - 5, y - 3, 2, Th->bg); tft.fillCircle(x + 5, y - 3, 2, Th->bg);
  tft.fillCircle(x, y + 4, 2, Th->pink);
  tft.drawLine(x + 13, y + 8, x + 26, y + 15, Th->dim);
}

void drawMouse(uint32_t now) {
  bool full = fullDraw;
  if (mzS == GS_PLAY && now - mzStart >= 30000UL) {
    mzS = GS_OVER; full = true;
    if (mzScore > hsBall) { hsBall = mzScore; prefs.putInt("hsb", hsBall); }
  }
  if (full) {
    drawBase("Catch the Mouse", mzS == GS_PLAY ? "tap the mouse!" : "tap to play");
    card(8, 34, W - 16, H - 60);
    if (mzS == GS_READY) {
      txtC(tft, "Tap the mouse before it runs!", W / 2, 90, F4, Th->fg, Th->card);
      txtC(tft, "30 seconds, it gets faster", W / 2, 124, F2, Th->dim, Th->card);
      txtC(tft, ("best " + String(hsBall)).c_str(), W / 2, 150, F2, Th->acc2, Th->card);
    } else if (mzS == GS_OVER) {
      txtC(tft, "Time's up!", W / 2, 70, F4, Th->acc, Th->card);
      txtC(tft, (String("caught ") + String(mzScore)).c_str(), W / 2, 104, F4, Th->fg, Th->card);
      txtC(tft, ("best " + String(hsBall)).c_str(), W / 2, 140, F2, Th->acc2, Th->card);
      txtC(tft, "tap to play again", W / 2, 166, F2, Th->dim, Th->card);
    }
    mzOldX = -1;
  }
  if (mzS == GS_PLAY) {
    if (now >= mzMoveAt) {
      if (mzOldX >= 0) tft.fillRect(mzOldX - 30, mzOldY - 24, 64, 46, Th->card);
      mzX = 44 + (int)(esp_random() % (uint32_t)(W - 100));
      mzY = 70 + (int)(esp_random() % (uint32_t)(H - 140));
      mzOldX = mzX; mzOldY = mzY; mzMoveAt = now + mzHitMs;
      drawMouseFace(mzX, mzY);
    }
    field(0, 16, 38, W - 32, 18, String("caught ") + String(mzScore) + "    time " + String(30 - (int)((now - mzStart) / 1000)), F2, Th->fg, Th->card, 1);
  }
  drawHdrStatus(false);
}

void drawTaps(uint32_t now) {
  bool full = fullDraw;
  if (tpS == GS_PLAY && now - tpStart >= 10000UL) {
    tpS = GS_OVER; full = true;
    if (tpN > hsShake) { hsShake = tpN; prefs.putInt("hss", hsShake); }
  }
  if (full) {
    drawBase("Tap Rush", tpS == GS_PLAY ? "tap tap tap!" : "tap to play");
    card(8, 34, W - 16, H - 60);
    if (tpS == GS_READY) {
      txtC(tft, "Tap as fast as you can!", W / 2, 90, F4, Th->fg, Th->card);
      txtC(tft, "10 seconds", W / 2, 124, F2, Th->dim, Th->card);
      txtC(tft, ("best " + String(hsShake)).c_str(), W / 2, 150, F2, Th->acc2, Th->card);
    } else if (tpS == GS_OVER) {
      txtC(tft, "Done!", W / 2, 66, F4, Th->acc, Th->card);
      txtC(tft, (String(tpN) + " taps").c_str(), W / 2, 100, F4, Th->fg, Th->card);
      txtC(tft, ("best " + String(hsShake)).c_str(), W / 2, 140, F2, Th->acc2, Th->card);
      txtC(tft, "tap to play again", W / 2, 166, F2, Th->dim, Th->card);
    } else {
      drawCat(tft, W / 2, 168, 0.5f, 3, false, false, 0);
    }
  }
  if (tpS == GS_PLAY) {
    field(0, 16, 40, W - 32, 52, String(tpN), F6, Th->acc, Th->card, 1);
    field(1, 16, 96, W - 32, 18, String(10 - (int)((now - tpStart) / 1000)) + " s", F2, Th->dim, Th->card, 1);
  }
  drawHdrStatus(false);
}

void drawGlow() {
  if (!glowDirty && !fullDraw) return;
  glowDirty = false;
  uint16_t c = hsv565(glowHue, 0.55f, 1.0f);
  tft.fillScreen(c);
  heart(tft, W / 2, H / 2 - 6, 26, WHITE);
  txtC(tft, "swipe: colour    tap: jump    edge swipe: back", W / 2, H - 20, F2, WHITE, c);
}


// ============================== EYES (idle face) ============================
void setTheme(int i) {
  themeIdx = (i + NTHEMES) % NTHEMES; Th = &THEMES[themeIdx];
  saveSettings(); invalidate(); hdrKey = ""; fullDraw = true;
}

void eyeShape(int cx, int cy, int ex, float open, bool lightBg, bool rightEye) {
  uint16_t scl = lightBg ? (uint16_t)WHITE : Th->fg;
  uint16_t pup = lightBg ? Th->fg : Th->bg;
  uint16_t rim = lightBg ? Th->line : Th->dim;
  if (ex == 3) { int r = 26 + (int)((millis() / 220) % 2) * 3; heart(tft, cx, cy, r, Th->pink); return; }
  if (ex == 1 || (ex == 5 && rightEye)) { tft.fillArc(cx, cy + 14, 28, 40, 200.0f, 340.0f, Th->fg); return; }
  if (ex == 2) {                                       // sleepy
    tft.fillEllipse(cx, cy + 6, 46, 24, scl);
    tft.fillRect(cx - 48, cy - 20, 96, 26, Th->bg);
    tft.drawFastHLine(cx - 46, cy + 6, 92, Th->fg); tft.drawFastHLine(cx - 46, cy + 7, 92, Th->fg);
    tft.fillCircle(cx + (int)eX / 2, cy + 14, 10, pup);
    return;
  }
  int ry = (int)(50.0f * open); if (ry < 2) ry = 2;
  tft.fillEllipse(cx, cy, 46, ry, scl);
  tft.drawEllipse(cx, cy, 46, ry, rim);
  if (open > 0.8f) {
    int pr = (ex == 4) ? 11 : 22;
    int px = cx + (int)eX, py = cy + (int)eY;
    tft.fillCircle(px, py, pr, pup);
    tft.fillCircle(px - 7, py - 8, ex == 4 ? 3 : 7, scl);
    if (ex != 4) tft.fillCircle(px + 9, py + 8, 3, scl);
  } else tft.drawFastHLine(cx - 46, cy, 92, Th->fg);
}

String linkText() {
  if (!bleConnected) return "not connected";
  if (iosStatus >= 2 && iosDetail[0] == 0) return "iPhone linked";
  if (iosDetail[0]) return String(iosDetail);
  return "connected";
}

void drawEyes(uint32_t now) {
  bool full = fullDraw;
  if (full) { invalidate(); tft.fillScreen(Th->bg); eKey = ""; }
  int r5 = (Th->bg >> 11) & 31, g6 = (Th->bg >> 5) & 63, b5 = Th->bg & 31;
  bool lightBg = (r5 * 24 + g6 * 24 + b5 * 9) / 10 > 128;
  if (tDown) { eTX = constrain((tSx - 160) / 5, -20, 20); eTY = constrain((tSy - 100) / 6, -14, 14); }
  else if (now >= eNextGaze) {
    eTX = (float)((int)(esp_random() % 41) - 20); eTY = (float)((int)(esp_random() % 25) - 12);
    eNextGaze = now + 1200 + (esp_random() % 2800);
  }
  eX += (eTX - eX) * 0.4f; eY += (eTY - eY) * 0.4f;
  if (now >= eNextBlink) { eBlinkAt = now; eNextBlink = now + 2500 + (esp_random() % 3500); }
  uint32_t bt = now - eBlinkAt; float open = 1.0f;
  if (bt < 90) open = 1.0f - bt / 90.0f; else if (bt < 180) open = (bt - 90) / 90.0f;
  int ex = 0;
  if (now < eReactUntil) ex = eExpr;
  else if (now - lastInputMs > 90000UL) ex = 2;
  else if (mPlay && hasMusic && ((now / 1500) % 4) == 0) ex = 1;
  if (ex == 2 || ex == 3 || ex == 1) open = 1.0f;
  String key = String(ex) + "|" + String((int)lroundf(eX)) + "," + String((int)lroundf(eY)) + "|" + String((int)(open * 8)) + "|" +
               String((ex == 3) ? (int)((now / 220) % 2) : 0) + String((int)(mPlay && hasMusic));
  if (key != eKey) {
    eKey = key;
    tft.fillRect(6, 30, W - 12, 156, Th->bg);
    eyeShape(105, 100, ex, open, lightBg, false);
    eyeShape(215, 100, ex, open, lightBg, true);
    int my = 166;
    if (ex == 4) { tft.drawCircle(160, my, 7, Th->fg); tft.drawCircle(160, my, 6, Th->fg); }
    else if (ex == 2) { tft.drawFastHLine(150, my, 20, Th->fg); tft.drawFastHLine(150, my + 1, 20, Th->fg); }
    else if (ex == 1 || ex == 3 || ex == 5) tft.fillArc(160, my - 10, 14, 18, 20.0f, 160.0f, Th->fg);
    else tft.fillArc(160, my - 6, 9, 12, 25.0f, 155.0f, Th->fg);
    if (ex == 1 || ex == 3 || ex == 5) { tft.fillEllipse(58, 150, 14, 7, Th->pink); tft.fillEllipse(262, 150, 14, 7, Th->pink); }
    if (ex == 2) txt(tft, "z Z", 256, 40, F4, Th->acc2, Th->bg);
    if (mPlay && hasMusic) drawIcon(1, 292, 42, Th->acc, Th->bg);
  }
  DT d = localTime(); String hm = two(d.h) + ":" + two(d.mi);
  bool msgOn = now < eMsgUntil;
  field(0, 0, 192, W, 28, msgOn ? eMsg : hm, F4, msgOn ? Th->acc : Th->fg, Th->bg, 1);
  field(1, 0, 221, W, 16, linkText(), F2, Th->dim, Th->bg, 1);
}

// ============================== CALLS =======================================
void drawCall(uint32_t now) {
  if (fullDraw) {
    invalidate();
    tft.fillScreen(Th->bg);
    tft.fillCircle(W / 2, 48, 20, Th->good);
    tft.fillRoundRect(W / 2 - 11, 41, 22, 14, 5, Th->bg);
    txtC(tft, "Incoming call", W / 2, 84, F2, Th->dim, Th->bg);
    txtC(tft, fit(callName, F4, W - 20).c_str(), W / 2, 106, F4, Th->fg, Th->bg);
    tft.fillRoundRect(20, 150, 130, 54, 14, Th->good);
    txtC(tft, "Accept", 85, 166, F4, Th->bg, Th->good);
    tft.fillRoundRect(170, 150, 130, 54, 14, RED_SOS);
    txtC(tft, "Decline", 235, 166, F4, WHITE, RED_SOS);
    txtC(tft, "a call is answered on the iPhone itself", W / 2, 214, F0, Th->dim, Th->bg);
  }
  int ph = (int)((now / 450) % 2);
  String k = String(ph);
  if (cache[1] != k) {
    cache[1] = k;
    tft.drawCircle(W / 2, 48, 26, ph ? Th->good : Th->bg);
    tft.drawCircle(W / 2, 48, 30, ph ? Th->bg : Th->good);
  }
}

void drawCalls() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  drawBase("Calls", "since switch-on (iPhone log is private)");
  if (callN == 0) { card(10, 40, W - 20, 60); txtC(tft, "no calls yet", W / 2, 60, F4, Th->dim, Th->card); return; }
  for (int i = 0; i < callN; i++) {
    int y = 34 + i * 22;
    tft.fillCircle(18, y + 9, 5, callLog[i].type ? RED_SOS : Th->good);
    txt(tft, fit(callLog[i].name, F2, 200).c_str(), 32, y + 1, F2, Th->fg, Th->bg);
    String a = String(callLog[i].type ? "missed " : "") + fmtAge((millis() - callLog[i].t) / 1000);
    txtR(tft, a.c_str(), W - 8, y + 1, F2, Th->dim, Th->bg);
  }
}

// ============================== CLOCK FACES =================================
void drawClock(uint32_t now) {
  DT d = localTime();
  if (fullDraw) { invalidate(); drawBase("Clock", "swipe: change face"); }
  String k = String(faceIdx) + "|" + String(d.s) + "|" + String(d.mi);
  if (cache[7] == k) return;
  cache[7] = k;
  String date = String(DAYS[d.wd]) + ", " + two(d.d) + " " + String(MONS[(d.mo - 1) % 12]);
  if (faceIdx == 0 && sprOk) {                         // analog
    spr.fillSprite(Th->bg);
    spr.drawCircle(85, 70, 66, Th->line); spr.drawCircle(85, 70, 65, Th->line);
    for (int i = 0; i < 12; i++) {
      float a = i * 30.0f * 0.0174533f; int r1 = (i % 3 == 0) ? 54 : 58;
      spr.drawLine(85 + (int)(sinf(a) * r1), 70 - (int)(cosf(a) * r1), 85 + (int)(sinf(a) * 62), 70 - (int)(cosf(a) * 62), (i % 3 == 0) ? Th->acc : Th->dim);
    }
    float ah = ((d.h % 12) + d.mi / 60.0f) * 30.0f * 0.0174533f, am = (d.mi + d.s / 60.0f) * 6.0f * 0.0174533f, as = d.s * 6.0f * 0.0174533f;
    spr.drawWideLine(85, 70, 85 + (int)(sinf(ah) * 34), 70 - (int)(cosf(ah) * 34), 5, Th->acc2);
    spr.drawWideLine(85, 70, 85 + (int)(sinf(am) * 52), 70 - (int)(cosf(am) * 52), 3, Th->fg);
    spr.drawLine(85, 70, 85 + (int)(sinf(as) * 58), 70 - (int)(cosf(as) * 58), Th->pink);
    spr.fillCircle(85, 70, 5, Th->acc);
    spr.pushSprite((W - 170) / 2, 36);
    tft.fillRect(0, 184, W, 28, Th->bg); txtC(tft, date.c_str(), W / 2, 188, F4, Th->acc2, Th->bg);
  } else if (faceIdx == 1 && sprOk) {                  // cat clock
    spr.fillSprite(Th->bg);
    drawCat(spr, 85, 62, 0.95f, petMood(), (now / 200) % 16 == 0, false, 0);
    spr.pushSprite((W - 170) / 2, 34);
    String hm = two(d.h) + ":" + two(d.mi);
    tft.fillRect(0, 176, W, 36, Th->bg); txtBig(tft, hm.c_str(), W / 2, 178, F4, 1, Th->fg, Th->bg);
  } else {                                             // big digital
    String hm = two(d.h) + ":" + two(d.mi);
    tft.fillRect(0, 36, W, 176, Th->bg);
    txtBig(tft, hm.c_str(), W / 2, 70, F6, 2, Th->fg, Th->bg);
    txtC(tft, date.c_str(), W / 2, 150, F4, Th->acc2, Th->bg);
    tft.drawRoundRect(30, 190, W - 60, 10, 4, Th->line);
    tft.fillRoundRect(31, 191, (W - 62) * d.s / 59, 8, 3, Th->acc);
  }
}

// ============================== DICE / COIN =================================
const uint16_t PIPS[7] = {0, 0x010, 0x101, 0x111, 0x145, 0x155, 0x16D};
void drawDice(uint32_t now) {
  if (fullDraw) { invalidate(); drawBase("Dice & Coin", "tap: roll   swipe: dice / coin / d20"); }
  bool rolling = now < diceEnd;
  if (rolling && now - diceStep > 80) { diceStep = now; diceVal = 1 + (int)(esp_random() % (diceMode == 0 ? 6 : (diceMode == 1 ? 2 : 20))); }
  String k = String(diceMode) + "|" + String(diceVal) + "|" + String((int)rolling) + "|" + String(themeIdx);
  if (cache[2] == k) return;
  cache[2] = k;
  tft.fillRect(40, 34, W - 80, 180, Th->bg);
  int cx = W / 2, cy = 124;
  if (diceMode == 0) {
    tft.fillRoundRect(cx - 50, cy - 50, 100, 100, 18, Th->card); tft.drawRoundRect(cx - 50, cy - 50, 100, 100, 18, Th->acc);
    for (int b = 0; b < 9; b++) if (PIPS[diceVal] & (1 << b)) tft.fillCircle(cx - 26 + (b % 3) * 26, cy - 26 + (b / 3) * 26, 8, Th->fg);
  } else if (diceMode == 1) {
    tft.fillCircle(cx, cy, 52, Th->warn); tft.drawCircle(cx, cy, 52, Th->fg);
    txtC(tft, diceVal == 1 ? "HEADS" : "TAILS", cx, cy - 13, F4, Th->bg, Th->warn);
  } else {
    tft.fillRoundRect(cx - 60, cy - 40, 120, 80, 16, Th->card); tft.drawRoundRect(cx - 60, cy - 40, 120, 80, 16, Th->acc);
    txtC(tft, String(diceVal).c_str(), cx, cy - 24, F6, Th->fg, Th->card);
  }
}

// ============================== HABITS ======================================
const char* HABITS[4] = {"Drink water", "Study / work", "Walk or stretch", "Sleep on time"};
void loadHabits() {
  DT d = localTime(); int dn = (int)daysFromCivil(d.y, d.mo, d.d);
  if (prefs.getInt("habd", -1) != dn) { habBits = 0; prefs.putInt("habd", dn); prefs.putInt("hab", 0); }
  else habBits = prefs.getInt("hab", 0);
}
void drawHabits() {
  if (!fullDraw) { drawHdrStatus(false); return; }
  loadHabits();
  drawBase("Habits", "tap to tick - resets every day");
  for (int i = 0; i < 4; i++) {
    int y = 34 + i * 44; bool on = (habBits >> i) & 1;
    tft.fillRoundRect(10, y, W - 20, 40, 10, on ? Th->good : Th->card);
    tft.drawRoundRect(10, y, W - 20, 40, 10, on ? Th->good : Th->line);
    tft.drawCircle(32, y + 20, 11, on ? Th->bg : Th->dim);
    if (on) { tft.drawLine(26, y + 20, 31, y + 26, Th->bg); tft.drawLine(31, y + 26, 39, y + 14, Th->bg); tft.drawLine(26, y + 21, 31, y + 27, Th->bg); tft.drawLine(31, y + 27, 39, y + 15, Th->bg); }
    txt(tft, HABITS[i], 54, y + 7, F4, on ? Th->bg : Th->fg, on ? Th->good : Th->card);
  }
}

// ============================== WATER =======================================
void loadWater() {
  DT d = localTime(); int dn = (int)daysFromCivil(d.y, d.mo, d.d);
  if (prefs.getInt("watd", -1) != dn) { waterN = 0; prefs.putInt("watd", dn); prefs.putInt("wat", 0); }
  else waterN = prefs.getInt("wat", 0);
}
void drawWater() {
  if (fullDraw) { invalidate(); loadWater(); drawBase("Water", "tap: +1 glass   swipe: reminder"); }
  String k = String(waterN) + "|" + String(waterIv) + "|" + String(themeIdx);
  if (cache[2] == k) return;
  cache[2] = k;
  tft.fillRect(10, 34, W - 20, 182, Th->bg);
  int gx = 44, gy = 52, gw = 72, gh = 136;
  tft.drawRoundRect(gx, gy, gw, gh, 8, Th->fg); tft.drawRoundRect(gx + 1, gy + 1, gw - 2, gh - 2, 8, Th->fg);
  int fh = (gh - 6) * min(waterN, 8) / 8;
  if (fh > 0) tft.fillRect(gx + 3, gy + gh - 3 - fh, gw - 6, fh, Th->acc2);
  txtBig(tft, String(waterN).c_str(), 218, 70, F4, 3, Th->acc, Th->bg);
  txtC(tft, "glasses today (goal 8)", 218, 130, F2, Th->dim, Th->bg);
  String iv = WAT_IV[waterIv] ? ("reminder every " + String(WAT_IV[waterIv]) + " min") : String("reminder off");
  txtC(tft, iv.c_str(), 218, 160, F2, Th->fg, Th->bg);
}

// ============================== QUOTES ======================================
const char* QUOTES[16] = {"Be kind to yourself today.", "Small steps still count.", "You are doing better than you think.", "Drink water, stay cute.",
  "Today is a good day to start.", "Breathe. You have got this.", "Be the reason someone smiles.", "Rest is productive too.",
  "Make today ridiculously good.", "Stay curious, stay soft.", "Progress, not perfection.", "Take it one paw at a time.",
  "Dream big, nap often.", "Your vibe attracts your tribe.", "Believe in tiny magic.", "Be proud of how far you have come."};
void drawQuote() {
  if (fullDraw) { invalidate(); drawBase("Quote", "tap: next    swipe: more"); }
  String k = String(quoteIdx) + "|" + String(themeIdx);
  if (cache[2] == k) return;
  cache[2] = k;
  card(8, 36, W - 16, 170);
  String ln[8]; int n = wrapText(String(QUOTES[quoteIdx]), F4, W - 48, ln, 6);
  int y = 36 + (170 - n * 30) / 2;
  for (int i = 0; i < n; i++) txtC(tft, ln[i].c_str(), W / 2, y + i * 30, F4, Th->fg, Th->card);
}

// ============================== CAMERA REMOTE ===============================
void camShutter() {
#if ENABLE_HID
  if (hidIn && bleConnected) {
    uint8_t v = 1; hidIn->setValue(&v, 1); hidIn->notify(); delay(60);
    v = 0; hidIn->setValue(&v, 1); hidIn->notify();
  } else banner("Camera", "phone not connected", 2000, false);
#else
  banner("Camera remote is off", "set ENABLE_HID 1 in the code", 3000, false);
#endif
}
void drawCam() {
  if (!fullDraw) return;
  drawBase("Camera remote", "open Camera on the iPhone, then tap");
  tft.fillCircle(W / 2, 120, 64, Th->card); tft.drawCircle(W / 2, 120, 64, Th->line);
  tft.fillCircle(W / 2, 120, 50, Th->acc); tft.drawCircle(W / 2, 120, 55, Th->acc);
}

// ============================== SNAKE =======================================
void snakeFood() {
  for (int tries = 0; tries < 80; tries++) {
    int fx = (int)(esp_random() % SN_C), fy = (int)(esp_random() % SN_R); bool ok = true;
    for (int i = 0; i < snLen; i++) if (snX[i] == fx && snY[i] == fy) { ok = false; break; }
    if (ok) { snFx = fx; snFy = fy; return; }
  }
}
void snakeReset() {
  snLen = 3; snDir = snNext = 1; snScore = 0; snState = 0;
  for (int i = 0; i < 3; i++) { snX[i] = 5 - i; snY[i] = 4; }
  snakeFood(); snTick = millis();
}
void snCell(int cx, int cy, uint16_t col) { tft.fillRoundRect(10 + cx * 20 + 1, 34 + cy * 20 + 1, 18, 18, 5, col); }
void snFood() { heart(tft, 10 + snFx * 20 + 10, 34 + snFy * 20 + 9, 7, Th->pink); }
void drawSnake(uint32_t now) {
  bool full = fullDraw;
  if (snState == 1 && now - snTick >= (uint32_t)max(80, 230 - snScore * 6)) {
    snTick = now; snDir = snNext;
    int nx = snX[0] + (snDir == 1) - (snDir == 3), ny = snY[0] + (snDir == 2) - (snDir == 0);
    bool dead = nx < 0 || ny < 0 || nx >= SN_C || ny >= SN_R;
    for (int i = 0; !dead && i < snLen - 1; i++) if (snX[i] == nx && snY[i] == ny) dead = true;
    if (dead) {
      snState = 2; full = true;
      if (snScore > hsSnake) { hsSnake = snScore; prefs.putInt("hssn", hsSnake); }
    } else {
      bool eat = (nx == snFx && ny == snFy);
      int tx = snX[snLen - 1], ty = snY[snLen - 1];
      if (eat && snLen < SN_C * SN_R) snLen++;
      for (int i = snLen - 1; i > 0; i--) { snX[i] = snX[i - 1]; snY[i] = snY[i - 1]; }
      snX[0] = nx; snY[0] = ny;
      if (!eat) tft.fillRect(10 + tx * 20, 34 + ty * 20, 20, 20, Th->card);
      else { snScore++; snakeFood(); }
      if (snLen > 1) snCell(snX[1], snY[1], Th->acc2);
      snCell(nx, ny, Th->acc);
      snFood();
    }
  }
  if (full) {
    drawBase("Snake", snState == 1 ? ("score " + String(snScore)).c_str() : "swipe to steer");
    tft.fillRect(10, 34, 300, 180, Th->card);
    for (int i = snLen - 1; i >= 0; i--) snCell(snX[i], snY[i], i ? Th->acc2 : Th->acc);
    snFood();
    if (snState == 0) txtC(tft, "swipe to start", W / 2, 100, F4, Th->fg, Th->card);
    if (snState == 2) {
      txtC(tft, (String("Game over   ") + String(snScore)).c_str(), W / 2, 90, F4, Th->fg, Th->card);
      txtC(tft, ("best " + String(hsSnake)).c_str(), W / 2, 124, F2, Th->acc2, Th->card);
      txtC(tft, "tap or swipe to retry", W / 2, 146, F2, Th->dim, Th->card);
    }
  }
}

// ============================== MEMORY MATCH ================================
void memReset() {
  int a[12];
  for (int i = 0; i < 12; i++) a[i] = i / 2;
  for (int i = 11; i > 0; i--) { int j = (int)(esp_random() % (uint32_t)(i + 1)); int t = a[i]; a[i] = a[j]; a[j] = t; }
  for (int i = 0; i < 12; i++) { mmCard[i] = a[i]; mmUp[i] = 0; mmMatch[i] = 0; }
  mmA = mmB = -1; mmMoves = 0; mmLeft = 6; mmLock = 0;
}
void drawSym(int sy, int cx, int cy, uint16_t bg) {
  uint16_t cols[6] = {Th->acc, Th->pink, Th->good, Th->warn, Th->acc2, Th->fg};
  uint16_t c = cols[sy % 6];
  switch (sy % 6) {
    case 0: heart(tft, cx, cy - 2, 14, c); break;
    case 1: tft.fillCircle(cx, cy, 14, c); break;
    case 2: tft.fillTriangle(cx - 15, cy + 12, cx + 15, cy + 12, cx, cy - 14, c); break;
    case 3: tft.fillRoundRect(cx - 13, cy - 13, 26, 26, 5, c); break;
    case 4: tft.fillTriangle(cx - 15, cy, cx + 15, cy, cx, cy - 16, c); tft.fillTriangle(cx - 15, cy, cx + 15, cy, cx, cy + 16, c); break;
    default: tft.fillCircle(cx, cy, 14, c); tft.fillCircle(cx, cy, 7, bg); break;
  }
}
void mmDraw(int i) {
  int x = 10 + (i % 4) * 76, y = 36 + (i / 4) * 60;
  bool show = mmUp[i] || mmMatch[i];
  uint16_t bg = mmMatch[i] ? Th->line : (mmUp[i] ? Th->card : Th->acc2);
  tft.fillRoundRect(x, y, 72, 54, 8, bg); tft.drawRoundRect(x, y, 72, 54, 8, Th->line);
  if (show) drawSym(mmCard[i], x + 36, y + 27, bg); else drawPaw(x + 36, y + 27, Th->bg);
}
void drawMemory(uint32_t now) {
  if (mmLock && now >= mmLock) {
    if (mmA >= 0 && mmB >= 0) { mmUp[mmA] = mmUp[mmB] = 0; mmDraw(mmA); mmDraw(mmB); }
    mmA = mmB = -1; mmLock = 0;
  }
  if (fullDraw) { invalidate(); drawBase("Memory", "match the pairs"); for (int i = 0; i < 12; i++) mmDraw(i); }
  String k = String(mmMoves) + "|" + String(mmLeft);
  if (cache[9] != k) {
    cache[9] = k;
    String f = (mmLeft == 0) ? ("done in " + String(mmMoves) + " moves - tap to restart") : ("moves " + String(mmMoves));
    drawFooter(f.c_str());
  }
}

// ============================== EXTRA INPUT / TASKS =========================
bool extraInput(uint32_t now) {
  if (kAny && page == PG_NOTIF) notifAutoMs = 0;
  switch (page) {
    case PG_EYES:
      if (gU && kDown) { changePage(PG_MENU); return true; }
      if (gD && kUp) { changePage(PG_HOME); return true; }
      if (gR && kInc && kUp) { setTheme(themeIdx + 1); return true; }
      if (gL && kDec && kDown) { setTheme(themeIdx - 1); return true; }
      if (kOk) {
        static const int exs[4] = {1, 3, 4, 5};
        static const char* ms[4] = {"hehe!", "love you!", "boop!", "wink wink"};
        int r = (int)(esp_random() % 4);
        eExpr = exs[r]; eReactUntil = now + ((eExpr == 3) ? 2400 : 1600); eMsg = ms[r]; eMsgUntil = eReactUntil;
        happy = min(100.0f, happy + 2); eKey = "";
      }
      return true;
    case PG_NOTIF:
      if (kOk || kBack) { notifAutoMs = 0; changePage(notifBack); }
      else if (kDown) { notifScroll += 4; fullDraw = true; }
      else if (kUp && notifScroll > 0) { notifScroll = max(0, notifScroll - 4); fullDraw = true; }
      return true;
    case PG_CALL:
      if (kOk && gY0 >= 140 && gY0 <= 210) {
        pendActUid = callUid; pendAct = (gX0 < W / 2) ? 0 : 1;
        bool can = (callFlags & ((pendAct == 0) ? 0x08 : 0x10)) != 0;
        callOn = false; changePage(callPrev);
        banner(pendAct == 0 ? "Accepting on iPhone" : "Declining call", can ? "sent" : "iPhone may not allow it", 2500, false);
      } else if (kBack) changePage(callPrev);
      return true;
    case PG_CALLS:
      if (kBack) changePage(PG_MENU);
      return true;
    case PG_CLOCK:
      if (kBack) changePage(PG_MENU);
      else if (kInc) { faceIdx = (faceIdx + 1) % 3; cache[7] = "\x01"; fullDraw = true; }
      else if (kDec) { faceIdx = (faceIdx + 2) % 3; cache[7] = "\x01"; fullDraw = true; }
      return true;
    case PG_DICE:
      if (kBack) changePage(PG_MENU);
      else if (kOk) diceEnd = now + 700;
      else if (kInc) { diceMode = (diceMode + 1) % 3; diceVal = 1; cache[2] = "\x01"; }
      else if (kDec) { diceMode = (diceMode + 2) % 3; diceVal = 1; cache[2] = "\x01"; }
      return true;
    case PG_HABIT:
      if (kBack) changePage(PG_MENU);
      else if (kOk && gY0 >= 34) {
        int r = (gY0 - 34) / 44;
        if (r >= 0 && r < 4) { loadHabits(); habBits ^= (1 << r); prefs.putInt("hab", habBits); fullDraw = true; }
      }
      return true;
    case PG_WATER:
      if (kBack) changePage(PG_MENU);
      else if (kOk) { loadWater(); waterN++; prefs.putInt("wat", waterN); lastWaterMs = now; cache[2] = "\x01"; }
      else if (kInc) { waterIv = min(4, waterIv + 1); prefs.putInt("wativ", waterIv); cache[2] = "\x01"; }
      else if (kDec) { waterIv = max(0, waterIv - 1); prefs.putInt("wativ", waterIv); cache[2] = "\x01"; }
      return true;
    case PG_QUOTE:
      if (kBack) changePage(PG_MENU);
      else if (kOk || kDown) { quoteIdx = (quoteIdx + 1) % 16; cache[2] = "\x01"; }
      else if (kUp) { quoteIdx = (quoteIdx + 15) % 16; cache[2] = "\x01"; }
      return true;
    case PG_CAM:
      if (kBack) changePage(PG_MENU);
      else if (kOk) { camShutter(); tft.fillCircle(W / 2, 120, 50, WHITE); delay(90); fullDraw = true; }
      return true;
    case PG_SNAKE: {
      if (kBack) { changePage(PG_GAMES); return true; }
      int nd = -1;
      if (gU) nd = 0; else if (gR) nd = 1; else if (gD) nd = 2; else if (gL) nd = 3;
      if (snState == 1) { if (nd >= 0 && (nd + 2) % 4 != snDir) snNext = nd; }
      else if (kOk || nd >= 0) {
        if (snState == 2) snakeReset();
        snState = 1; snTick = now; fullDraw = true;
        if (nd >= 0 && (nd + 2) % 4 != snDir) snNext = nd;
      }
      return true;
    }
    case PG_MEMORY:
      if (kBack) { changePage(PG_GAMES); return true; }
      if (kOk) {
        if (mmLeft == 0) { memReset(); fullDraw = true; }
        else if (!mmLock && gY0 >= 36) {
          int c = (gX0 - 10) / 76, r = (gY0 - 36) / 60, i = r * 4 + c;
          if (gX0 >= 10 && c >= 0 && c < 4 && r >= 0 && r < 3 && !mmUp[i] && !mmMatch[i]) {
            mmUp[i] = 1; mmDraw(i);
            if (mmA < 0) mmA = i;
            else {
              mmB = i; mmMoves++;
              if (mmCard[mmA] == mmCard[mmB]) {
                mmMatch[mmA] = mmMatch[mmB] = 1; mmDraw(mmA); mmDraw(mmB); mmLeft--; mmA = mmB = -1;
                if (mmLeft == 0 && (hsMem == 0 || mmMoves < hsMem)) { hsMem = mmMoves; prefs.putInt("hsmem", hsMem); }
              } else mmLock = now + 800;
            }
          }
        }
      }
      return true;
    default: break;
  }
  return false;
}

void extraTask(uint32_t now) {
  if (WAT_IV[waterIv] && now - lastWaterMs >= (uint32_t)WAT_IV[waterIv] * 60000UL) {
    lastWaterMs = now; banner("Drink water", "stay hydrated!", 5000, false);
  }
  if (page == PG_NOTIF && notifAutoMs && (int32_t)(now - notifAutoMs) >= 0) { notifAutoMs = 0; changePage(notifBack); }
  if (callOn && now - callMs > 60000UL) callOn = false;
}

void handleInput(uint32_t now) {
  // SOS hold (any page except SOS)
  if (bSos.stable && page != PG_SOS && now - bSos.pressMs > 300) {
    int w = (int)((long)W * (now - bSos.pressMs) / 2000L); if (w > W) w = W;
    tft.fillRect(0, H - 5, W, 5, RED_SOS);
    tft.fillRect(0, H - 5, w, 5, WHITE);
    sosBarShown = true;
  } else if (sosBarShown) { sosBarShown = false; fullDraw = true; }
  if (bSos.longEv && page != PG_SOS) { sendSos(); changePage(PG_SOS); return; }

  if (kBack && page == PG_SOS) { changePage(PG_HOME); return; }
  if (extraInput(now)) return;

  switch (page) {
    case PG_HOME:
      if (kOk || kUp || kDown) changePage(PG_MENU);
      else if (kBack) changePage(PG_EYES);
      break;
    case PG_MENU:
      if (kOk) {                                                       // tap an app tile
        int col = (gX0 - 5) / 106, row = (gY0 - 32) / 62;
        if (gX0 >= 5 && gY0 >= 32 && col >= 0 && col < 3 && row >= 0 && row < 3 && menuPg * 9 + row * 3 + col < NMENU) {
          menuSel = row * 3 + col; Page tp = MENU_PAGES[menuPg * 9 + menuSel];
          if (tp == PG_THEMES) themesBack = PG_MENU;
          changePage(tp);
        }
      }
      else if (kDown && menuPg == 0) { menuPg = 1; menuSel = 0; fullDraw = true; }
      else if (kUp && menuPg == 1) { menuPg = 0; menuSel = 0; fullDraw = true; }
      else if (kBack) changePage(PG_EYES);
      break;
    case PG_MUSIC:
      if (kUp) { bleSend("CMD,PREV\n"); mediaCmd(4); }
      if (kDown) { bleSend("CMD,NEXT\n"); mediaCmd(3); }
      if (kOk) { bleSend("CMD,PLAYPAUSE\n"); mediaCmd(2); mPlay = !mPlay; mPos += (int)((now - mMs) / 1000); mMs = now; cache[3] = "\x01"; }
      if (kBack) changePage(PG_MENU);
      break;
    case PG_GAMES:
      if (kOk) {                                                       // tap a game row
        int rh = min(44, (H - 56 - 16) / 5);
        int r = (gY0 - 34) / (rh + 4);
        if (gY0 >= 34 && r >= 0 && r < 5) { gamesSel = r; changePage(GAME_PAGES[r]); }
      }
      else if (kBack) changePage(PG_MENU);
      break;
    case PG_BALL:
      if (kOk && ballS != GS_PLAY) ballStart();
      if (kBack) changePage(PG_GAMES);
      break;
    case PG_SHAKE:
      if (kOk && (shS == GS_READY || shS == GS_OVER)) { shS = GS_CD; shCdStart = now; shakeEv = false; fullDraw = true; }
      if (kBack) changePage(PG_GAMES);
      break;
    case PG_REACT:
      if (kBack) { changePage(PG_GAMES); break; }
      if (kOk || kUp || kDown || tPressEv) reactPress();
      break;
    case PG_PET:
      if (kUp) { if (now - treatCool > 1500) { treatCool = now; happy = min(100.0f, happy + 8); energy = min(100.0f, energy + 4); excitedUntil = now + 2500; } }
      if (kOk) {
        if (gX0 > W - 80 && gY0 < 90) { hatIdx = (hatIdx + 1) % 4; prefs.putInt("hat", hatIdx); }
        else { happy = min(100.0f, happy + 3); excitedUntil = now + 2000; }
      }
      if (kDown) { if (energy > 8) { energy -= 6; happy = min(100.0f, happy + 6); excitedUntil = now + 2500; } }
      if (kBack) { savePet(); changePage(PG_MENU); }
      break;
    case PG_GPS:
      if (kOk) {
        if (gpsFix) { lastLat = gps.location.lat(); lastLon = gps.location.lng(); hasLoc = true; lastLocEpoch = nowUtc(); }
        if (hasLoc) { saveLoc(); bleSend("LOC," + String(lastLat, 6) + "," + String(lastLon, 6) + "\n"); banner("Location saved", gpsFix ? "live fix" : "last known", 2000, false); }
        cache[5] = "\x01";
      }
      if (kBack) changePage(PG_MENU);
      break;
    case PG_HEALTH:
      if (kBack) changePage(PG_MENU);
      break;
    case PG_ALERTS:
      if (kUp && alertScroll > 0) { alertScroll--; fullDraw = true; }
      if (kDown && alertScroll < notifN - 1) { alertScroll++; fullDraw = true; }
      if (kOk) {
        if (gY0 > 208) { notifN = 0; alertScroll = 0; fullDraw = true; }
        else if (gY0 >= 34) {
          int r = (gY0 - 34) / 58, idx = alertScroll + r;
          if (r < 3 && idx < notifN) { notifSel = idx; notifBack = PG_ALERTS; notifAutoMs = 0; changePage(PG_NOTIF); }
        }
      }
      if (kBack) changePage(PG_MENU);
      break;
    case PG_TOOLS:
      if (kOk) {                                                       // tap a tool row
        int rh = min(44, (H - 56 - 4 * 4) / 5);
        int r = (gY0 - 34) / (rh + 4);
        if (gY0 >= 34 && r >= 0 && r < 5) { toolsSel = r; Page t[5] = {PG_STOPW, PG_TIMER, PG_POMO, PG_ALARM, PG_COUNT}; changePage(t[r]); }
      }
      else if (kBack) changePage(PG_MENU);
      break;
    case PG_STOPW:
      if (kOk) { if (swRun) { swAccum += now - swStartMs; swRun = false; } else { swStartMs = now; swRun = true; } }
      if (kUp) swLap = swNow();
      if (kDown) { swRun = false; swAccum = 0; swLap = 0; cache[2] = "\x01"; }
      if (kBack) changePage(PG_TOOLS);
      break;
    case PG_TIMER:
      if (!tmRun) {
        if (kInc) { if (tmSetMs < 5940000u) tmSetMs += 60000u; tmRemain = tmSetMs; }
        if (kDec) { if (tmSetMs > 60000u) tmSetMs -= 60000u; tmRemain = tmSetMs; }
        if (kOk) { tmEnd = now + tmRemain; tmRun = true; fullDraw = true; }
      } else {
        if (kOk) { tmRemain = (uint32_t)max(0L, (long)(tmEnd - now)); tmRun = false; fullDraw = true; }
        if (kDec) { tmRun = false; tmRemain = tmSetMs; fullDraw = true; }
      }
      if (kBack) changePage(PG_TOOLS);
      break;
    case PG_POMO:
      if (kOk) { if (poRun) { poRemain = (uint32_t)max(0L, (long)(poEnd - now)); poRun = false; } else { poEnd = now + poRemain; poRun = true; } }
      if (kDown) { poRun = false; poWork = true; poRemain = 1500000UL; poCycles = 0; }
      if (kUp) { poRun = false; poWork = !poWork; poRemain = poWork ? 1500000UL : 300000UL; }
      if (kBack) changePage(PG_TOOLS);
      break;
    case PG_ALARM:
      if (kInc || kDec) {
        int dir = kInc ? 1 : -1;
        if (alField == 0) alH = (alH + dir + 24) % 24;
        else if (alField == 1) alM = (alM + dir + 60) % 60;
        else alOn = !alOn;
        saveSettings(); fullDraw = true;
      }
      if (kOk) { alField = (alField + 1) % 3; fullDraw = true; }
      if (kBack) changePage(PG_TOOLS);
      break;
    case PG_COUNT:
      if (kOk) { shakeCount = 0; moveCount = 0; cache[1] = "\x01"; cache[3] = "\x01"; }
      if (kBack) changePage(PG_TOOLS);
      break;
    case PG_SETTINGS:
      if (!setEdit) {
        if (kOk) {                                                     // tap a row
          int r = (gY0 - 32) / 23;
          if (gY0 >= 32 && r >= 0 && r < 8) {
            setSel = r;
            if (r == 0) { themesBack = PG_SETTINGS; changePage(PG_THEMES); return; }
            else if (r < 7) { setEdit = true; fullDraw = true; }
            else { calibrateTouch(); changePage(PG_TTEST); return; }
          }
        }
        if (kBack) changePage(PG_MENU);
      } else {
        if (kInc) { settingsChange(1); fullDraw = true; }
        if (kDec) { settingsChange(-1); fullDraw = true; }
        if (kOk || kBack) { setEdit = false; fullDraw = true; }
      }
      break;
    case PG_SOS:
      if (kOk) { sendSos(); fullDraw = true; }
      break;
    case PG_TTEST:
      if (kBack) changePage(PG_SETTINGS);
      break;
    case PG_MOUSE:
      if (kBack) { changePage(PG_GAMES); break; }
      if (kOk) {
        if (mzS == GS_READY || mzS == GS_OVER) { mzS = GS_PLAY; mzStart = now; mzScore = 0; mzHitMs = 1100; mzMoveAt = 0; mzOldX = -1; fullDraw = true; }
        else if (mzS == GS_PLAY) {
          long dx = gX0 - mzX, dy = gY0 - mzY;
          if (dx * dx + dy * dy < 34L * 34L) { mzScore++; mzMoveAt = 0; if (mzHitMs > 480) mzHitMs -= 30; }
        }
      }
      break;
    case PG_TAPS:
      if (kBack) { changePage(PG_GAMES); break; }
      if (kOk) {
        if (tpS == GS_READY || tpS == GS_OVER) { tpS = GS_PLAY; tpStart = now; tpN = 0; fullDraw = true; }
        else if (tpS == GS_PLAY) tpN++;
      }
      break;
    case PG_GLOW:
      if (kInc) { glowHue += 20.0f; glowDirty = true; }
      else if (kDec) { glowHue -= 20.0f; glowDirty = true; }
      if (kOk) { glowHue += 60.0f; glowDirty = true; }
      if (kBack) changePage(PG_MENU);
      break;
    case PG_THEMES:
      if (kOk) {                                                       // tap a colour set
        int c = (gX0 - 8) / 62, r = (gY0 - 36) / 44;
        int i = r * 5 + c;
        if (gX0 >= 8 && gY0 >= 36 && c >= 0 && c < 5 && r >= 0 && r < 4 && i < NTHEMES) {
          themeIdx = i; Th = &THEMES[i]; saveSettings(); invalidate(); hdrKey = ""; fullDraw = true;
        }
      }
      if (kBack) changePage(themesBack);
      break;
    default: break;
  }
}

// ============================== DRAW DISPATCH =============================
void drawPage(uint32_t now) {
  static uint32_t lastDraw = 0;
  uint32_t interval = 40;
  if (page == PG_HOME || page == PG_MUSIC || page == PG_GPS || page == PG_STOPW || page == PG_TIMER ||
      page == PG_POMO || page == PG_COUNT) interval = 120;
  if (!fullDraw && now - lastDraw < interval) return;
  lastDraw = now;
  switch (page) {
    case PG_HOME: drawHome(); break;
    case PG_MENU: drawMenu(); break;
    case PG_MUSIC: drawMusic(); break;
    case PG_GAMES: drawGames(); break;
    case PG_BALL: drawBall(); break;
    case PG_SHAKE: drawShake(); break;
    case PG_REACT: drawReact(); break;
    case PG_PET: drawPet(); break;
    case PG_GPS: drawGps(); break;
    case PG_HEALTH: drawHealth(); break;
    case PG_ALERTS: drawAlerts(); break;
    case PG_TOOLS: drawTools(); break;
    case PG_STOPW: drawStopw(); break;
    case PG_TIMER: drawTimer(); break;
    case PG_POMO: drawPomo(); break;
    case PG_ALARM: drawAlarm(); break;
    case PG_COUNT: drawCount(); break;
    case PG_SETTINGS: drawSettings(); break;
    case PG_SOS: drawSos(); break;
    case PG_TTEST: drawTtest(); break;
    case PG_THEMES: drawThemes(); break;
    case PG_MOUSE: drawMouse(now); break;
    case PG_TAPS: drawTaps(now); break;
    case PG_GLOW: drawGlow(); break;
    case PG_EYES: drawEyes(now); break;
    case PG_CLOCK: drawClock(now); break;
    case PG_DICE: drawDice(now); break;
    case PG_HABIT: drawHabits(); break;
    case PG_WATER: drawWater(); break;
    case PG_QUOTE: drawQuote(); break;
    case PG_CAM: drawCam(); break;
    case PG_SNAKE: drawSnake(now); break;
    case PG_MEMORY: drawMemory(now); break;
    case PG_NOTIF: drawNotif(); break;
    case PG_CALL: drawCall(now); break;
    case PG_CALLS: drawCalls(); break;
    default: break;
  }
  fullDraw = false;
}

// ============================== SETUP / LOOP ==============================
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\n" FW_NAME " " FW_VER " starting");

#if ENABLE_PULSE
  pinMode(PIN_PULSE, INPUT);
#endif
  analogReadResolution(12);
#if ENABLE_BATTERY
  pinMode(PIN_BATT, INPUT);
#endif

  prefs.begin("meowee", false);
  loadPrefs();

  // clock: start from the newest of "compiled at" and "last saved"
  uint32_t comp = (uint32_t)((long)compileEpochLocal() - (long)tzMin * 60L);
  uint32_t saved = prefs.getUInt("ep", 0);
  baseEpoch = (saved > comp) ? saved : comp; baseMs = millis(); timeSet = false;

#if ENABLE_SENSORS
  i2cBegin(PIN_SDA, PIN_SCL);
  delay(100);                                   // let the MPU6050 power up
  int nDev = i2cScan();
  Serial.printf("I2C scan: %d device(s) found\n", nDev);
  mpuOk = mpuFind();
  Serial.printf("MPU6050: %s\n", mpuOk ? "ok" : "NOT FOUND - check VCC(3V3) GND SDA(33) SCL(21), AD0 to GND");
  if (gpsOn) Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, -1);
#else
  Serial.println("charm mode: no sensors");
#endif

  tft.init();
  tft.setRotation(SCREEN_ROTATION);
  W = tft.width(); H = tft.height();
  tft.fillScreen(TFT_RED); delay(200); Serial.println("STAGE 1: tft.init done (screen RED)");
  F0 = &lgfx::fonts::Font0; F2 = &lgfx::fonts::Font2; F4 = &lgfx::fonts::Font4; F6 = &lgfx::fonts::Font6;
  spr.setColorDepth(16);
  sprOk = (spr.createSprite(170, 140) != nullptr);
  Serial.printf("screen %dx%d  sprite %s\n", W, H, sprOk ? "ok" : "FAILED");
  tft.fillScreen(TFT_GREEN); delay(200); Serial.println("STAGE 2: sprite done (screen GREEN)");

#if ENABLE_TOUCH
  loadCal();
  delay(300);
  bool wantCal = false;
  { int rx = 0, ry = 0;
    if (touchRaw(rx, ry)) { delay(40); if (touchRaw(rx, ry)) wantCal = true; } }   // finger on screen at power-up
  if (!calOk || wantCal) calibrateTouch();
#endif

  for (int i = 0; i < WAVE_N; i++) wave[i] = 2048;
#if ENABLE_PULSE
  xTaskCreatePinnedToCore(pulseSampler, "pulse", 4096, nullptr, 3, nullptr, 0);
#endif

  randomSeed(micros() ^ (uint32_t)esp_random());
  tft.fillScreen(TFT_YELLOW); delay(200); Serial.println("STAGE 3: before BLE (screen YELLOW)");
#if ENABLE_BLE
  bleInit();
  iosStart();
#endif
  tft.fillScreen(TFT_BLUE); delay(200); Serial.println("STAGE 4: BLE done (screen BLUE)");

  bootAnimation();
  Serial.println("STAGE 5: boot animation done");
  lastInputMs = millis(); lastPetTick = millis(); lastPetSave = millis();
  changePage(PG_EYES);
}

void loop() {
  uint32_t now = millis();
  inputTask(now);
  motionTask(now);
  pulseTask(now);
  gpsTask(now);
  bleTask();
  iosDrain();
  timersTask(now);
  petTask(now);
  extraTask(now);

#if ENABLE_BATTERY
  static uint32_t lastBatt = 0;
  if (now - lastBatt > 5000) {
    lastBatt = now;
    float v = analogReadMilliVolts(PIN_BATT) * 2.0f / 1000.0f;
    battPct = constrain((int)((v - 3.3f) / (4.15f - 3.3f) * 100.0f), 0, 100);
    static bool warned = false;
    if (battPct < 15 && !warned) { warned = true; banner("Low battery", String(battPct) + "% - please charge", 6000, false); }
    if (battPct > 25) warned = false;
  }
#endif

  handleInput(now);
  bool wasFull = fullDraw;
  drawPage(now);
  if (wasFull) bnDrawn = false;
  drawBanner(now);
  delay(5);
}
