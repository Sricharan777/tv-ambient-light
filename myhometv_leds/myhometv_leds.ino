/*
 * ================================================================
 *  MYHOMETV - NODE B: LED BRAIN  (ESP32 WROOM-32, 30-pin)
 *  Split architecture - brain node
 * ================================================================
 *
 *  WHAT THIS NODE DOES:
 *  - Drives 224 WS2812B LEDs on GPIO5
 *  - Hosts full web UI at http://myhometv.local
 *  - Stores all settings in NVS flash
 *  - WiFi captive portal (button GPIO13 long press 3s)
 *  - Forwards camera settings to Node A via ESP-NOW
 *  - Receives RGB frames from Node A via ESP-NOW
 *  - Runs all 11 effects engine
 *  - OTA updates at hostname: myhometv-leds
 *
 *  BOARD:    ESP32 WROOM-32 (30-pin)
 *  LIBRARY:  FastLED, esp_now (built-in)
 *  LED PIN:  GPIO5 -> 470ohm resistor -> DIN of WS2812B strip
 *  BUTTON:   GPIO13 -> button -> GND (no resistor, internal pullup)
 *            Short press (<3s): cycle modes
 *            Long press  (>=3s): open WiFi captive portal
 *  ACCESS:   http://myhometv.local  or  192.168.1.100
 *  OTA:      myhometv-leds | password: ambient123
 * ================================================================
 */

#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <FastLED.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_task_wdt.h"

// ----------------------------------------------------------------
//  IDENTITY
// ----------------------------------------------------------------
#define SETUP_AP_SSID  "MyHomeTV-Setup"
#define SETUP_AP_PASS  ""
#define FALLBACK_SSID  "AmbientLight"
#define FALLBACK_PASS  "ambient123"
const char* OTA_PASSWORD = "ambient123";
const char* OTA_HOSTNAME = "myhometv-leds";
const char* MDNS_NAME    = "myhometv";       // keeps myhometv.local working

// Runtime WiFi credentials (loaded from NVS)
char wifiSSID[64]     = "";
char wifiPassword[64] = "";
bool wifiConfigured   = false;

IPAddress staticIP(192, 168, 1, 100);
IPAddress gateway (192, 168, 1,   1);
IPAddress subnet  (255, 255, 255,  0);
IPAddress dns     (8,   8,   8,   8);

// ----------------------------------------------------------------
//  LED SETTINGS  (GPIO5 replaces GPIO2 from phase5)
// ----------------------------------------------------------------
#define LED_PIN      18         // <-- GPIO5 on WROOM-32, no conflicts
#define LED_TYPE     WS2812B
#define COLOR_ORDER  GRB
#define NUM_LEDS     224
#define BRIGHTNESS   150

#define LEDS_BOTTOM  72
#define LEDS_LEFT    40
#define LEDS_TOP     72
#define LEDS_RIGHT   40

// ----------------------------------------------------------------
//  PHYSICAL BUTTON (GPIO13, 3s long press = WiFi portal)
// ----------------------------------------------------------------
#define BTN_PIN      13
#define BTN_LONG_MS  3000     // <-- 3 seconds (was 800ms in phase5)

// ----------------------------------------------------------------
//  DEFAULT CALIBRATION VALUES (identical to phase5)
// ----------------------------------------------------------------
#define DEF_BRIGHTNESS  150
#define DEF_SMOOTHING   4
#define DEF_EXPOSURE    250
#define DEF_SATURATION  20
#define DEF_CONTRAST    3
#define DEF_BLACKCUT    15
#define DEF_BLEND       35
#define DEF_QUALITY     1

// ----------------------------------------------------------------
//  MODES (identical to phase5)
// ----------------------------------------------------------------
#define MODE_AMBILIGHT   0
#define MODE_SOLID       1
#define MODE_OFF         2
#define MODE_EFFECT      3
#define MODE_AMBI_BLEND  4

// ----------------------------------------------------------------
//  EFFECTS (identical to phase5)
// ----------------------------------------------------------------
#define FX_RAINBOW    0
#define FX_FIRE       1
#define FX_BREATHE    2
#define FX_METEOR     3
#define FX_WIPE       4
#define FX_TWINKLE    5
#define FX_POLICE     6
#define FX_CANDLE     7
#define FX_AURORA     8
#define FX_COMET      9
#define FX_LAVA      10
#define FX_COUNT     11

const char* FX_NAMES[FX_COUNT] = {
  "Rainbow Wave","Fire Flame","Breathing Pulse","Meteor Shower",
  "Color Wipe","Twinkle Stars","Police Strobe","Warm Candlelight",
  "Aurora","Comet Trail","Lava Lamp"
};

// ----------------------------------------------------------------
//  ESP-NOW PROTOCOL (must be identical in both files)
// ----------------------------------------------------------------
#define PKT_RGB_CHUNK   0xAB
#define PKT_CMD         0xCD
#define PKT_MAC_HELLO   0xBE
#define PKT_MAC_ACK     0xBF

#define CMD_EXPOSURE    0x01
#define CMD_SATURATION  0x02
#define CMD_CONTRAST    0x03
#define CMD_BLACKCUT    0x04
#define CMD_ROTATION    0x05
#define CMD_QUALITY     0x06
#define CMD_ROI         0x07
#define CMD_SMOOTHING   0x08

#define CHUNK0_START   0
#define CHUNK0_COUNT  75
#define CHUNK1_START  75
#define CHUNK1_COUNT  75
#define CHUNK2_START 150
#define CHUNK2_COUNT  74

// ----------------------------------------------------------------
//  RUNTIME STATE (identical to phase5)
// ----------------------------------------------------------------
bool  otaBusy      = false;
bool  mdnsStarted  = false;

int   appMode      = MODE_AMBILIGHT;
int   fxIndex      = FX_RAINBOW;
CRGB  fxColor      = CRGB(0, 180, 255);
CRGB  solidColor   = CRGB(255, 180, 80);
int   fxSpeed      = 5;
float blendAmount  = 0.35f;

int   ambiQuality  = DEF_QUALITY;
int   camRotation  = 0;

int   favMode      = MODE_AMBILIGHT;
int   favFx        = FX_RAINBOW;
CRGB  favColor     = CRGB(0, 180, 255);

float smoothingVal  = DEF_SMOOTHING * 0.05f;
float saturationVal = DEF_SATURATION / 10.0f;
int   blackCut      = DEF_BLACKCUT;
int   ledBrightness = DEF_BRIGHTNESS;
int   exposureVal   = DEF_EXPOSURE;
int   contrastVal   = DEF_CONTRAST;

int   sliderSmooth  = DEF_SMOOTHING;
int   sliderExp     = DEF_EXPOSURE;
int   sliderSat     = DEF_SATURATION;
int   sliderCon     = DEF_CONTRAST;
int   sliderBlk     = DEF_BLACKCUT;
int   sliderBr      = DEF_BRIGHTNESS;
int   sliderBlend   = DEF_BLEND;
int   sliderFxSpd   = 5;

float roi_x0=0, roi_y0=0, roi_x1=1, roi_y1=1;
bool  roiSet=false;

CRGB  leds[NUM_LEDS];
CRGB  ambileds[NUM_LEDS];

// ----------------------------------------------------------------
//  ESP-NOW STATE
// ----------------------------------------------------------------
uint8_t nodeAMac[6]    = {0};
bool    peerRegistered = false;
bool    handshakeDone  = false;

// Frame assembly buffer: collects 3 chunks per frame
uint8_t incomingRgb[NUM_LEDS * 3];
uint8_t  lastFrameId = 255;
uint8_t  chunksGot   = 0;         // bitmask: bit0=chunk0, bit1=chunk1, bit2=chunk2
volatile bool frameReady = false; // volatile: written by WiFi task, read by loop()
bool pendingSync = false;         // schedule syncSettingsToCAM() from loop(), not callback

// ----------------------------------------------------------------
//  WiFi WATCHDOG
// ----------------------------------------------------------------
#define WIFI_CHECK_MS 30000
unsigned long lastWiFiCheck = 0;

Preferences prefs;
WebServer server(80);
bool inCaptivePortal = false;
WebServer portalServer(80);

// ================================================================
//  PERSISTENT SETTINGS (identical to phase5)
// ================================================================
void saveSettings() {
  prefs.begin("cfg", false);
  prefs.putInt("mode",    appMode);
  prefs.putInt("fx",      fxIndex);
  prefs.putInt("fxspd",   fxSpeed);
  prefs.putUChar("fxr",   fxColor.r);
  prefs.putUChar("fxg",   fxColor.g);
  prefs.putUChar("fxb",   fxColor.b);
  prefs.putUChar("sr",    solidColor.r);
  prefs.putUChar("sg",    solidColor.g);
  prefs.putUChar("sb",    solidColor.b);
  prefs.putInt("br",      sliderBr);
  prefs.putInt("smooth",  sliderSmooth);
  prefs.putInt("exp",     sliderExp);
  prefs.putInt("sat",     sliderSat);
  prefs.putInt("con",     sliderCon);
  prefs.putInt("blk",     sliderBlk);
  prefs.putInt("blend",   sliderBlend);
  prefs.putFloat("roi_x0", roi_x0);
  prefs.putFloat("roi_y0", roi_y0);
  prefs.putFloat("roi_x1", roi_x1);
  prefs.putFloat("roi_y1", roi_y1);
  prefs.putBool("roiSet", roiSet);
  prefs.putInt("camrot",  camRotation);
  prefs.putInt("quality", ambiQuality);
  prefs.end();
}

void loadSettings() {
  prefs.begin("cfg", true);
  if (!prefs.isKey("mode")) { prefs.end(); return; }
  appMode     = prefs.getInt("mode",    MODE_AMBILIGHT);
  fxIndex     = prefs.getInt("fx",      FX_RAINBOW);
  fxSpeed     = prefs.getInt("fxspd",   5);
  fxColor     = CRGB(prefs.getUChar("fxr",0), prefs.getUChar("fxg",180), prefs.getUChar("fxb",255));
  solidColor  = CRGB(prefs.getUChar("sr",255), prefs.getUChar("sg",180), prefs.getUChar("sb",80));
  sliderBr    = prefs.getInt("br",     DEF_BRIGHTNESS);
  sliderSmooth= prefs.getInt("smooth", DEF_SMOOTHING);
  sliderExp   = prefs.getInt("exp",    DEF_EXPOSURE);
  sliderSat   = prefs.getInt("sat",    DEF_SATURATION);
  sliderCon   = prefs.getInt("con",    DEF_CONTRAST);
  sliderBlk   = prefs.getInt("blk",   DEF_BLACKCUT);
  sliderBlend = prefs.getInt("blend",  DEF_BLEND);
  sliderFxSpd = fxSpeed;
  roi_x0 = prefs.getFloat("roi_x0", 0.0f);
  roi_y0 = prefs.getFloat("roi_y0", 0.0f);
  roi_x1 = prefs.getFloat("roi_x1", 1.0f);
  roi_y1 = prefs.getFloat("roi_y1", 1.0f);
  roiSet = prefs.getBool("roiSet", false);
  camRotation = prefs.getInt("camrot", 0);
  ambiQuality = prefs.getInt("quality", DEF_QUALITY);
  prefs.end();
  ledBrightness = sliderBr;
  smoothingVal  = sliderSmooth * 0.05f;
  exposureVal   = sliderExp;
  saturationVal = sliderSat / 10.0f;
  contrastVal   = sliderCon;
  blackCut      = sliderBlk;
  blendAmount   = sliderBlend / 100.0f;
}

void resetToDefaults() {
  appMode=MODE_AMBILIGHT; fxIndex=FX_RAINBOW; fxSpeed=5;
  fxColor=CRGB(0,180,255); solidColor=CRGB(255,180,80);
  sliderBr=DEF_BRIGHTNESS; sliderSmooth=DEF_SMOOTHING;
  sliderExp=DEF_EXPOSURE; sliderSat=DEF_SATURATION;
  sliderCon=DEF_CONTRAST; sliderBlk=DEF_BLACKCUT;
  sliderBlend=DEF_BLEND; sliderFxSpd=5;
  roi_x0=0; roi_y0=0; roi_x1=1; roi_y1=1; roiSet=false;
  camRotation=0; ambiQuality=DEF_QUALITY;
  ledBrightness=DEF_BRIGHTNESS; smoothingVal=DEF_SMOOTHING*0.05f;
  saturationVal=DEF_SATURATION/10.0f; blackCut=DEF_BLACKCUT;
  blendAmount=DEF_BLEND/100.0f;
  saveSettings();
  FastLED.setBrightness(ledBrightness);
  // Send reset values to Node A
  sendCommandToCAM(CMD_EXPOSURE,   DEF_EXPOSURE);
  sendCommandToCAM(CMD_SATURATION, DEF_SATURATION);
  sendCommandToCAM(CMD_CONTRAST,   DEF_CONTRAST);
  sendCommandToCAM(CMD_BLACKCUT,   DEF_BLACKCUT);
  sendCommandToCAM(CMD_ROTATION,   0);
  sendCommandToCAM(CMD_QUALITY,    DEF_QUALITY);
  sendCommandToCAM(CMD_SMOOTHING,  DEF_SMOOTHING * 5);
}

// ================================================================
//  WIFI CREDENTIALS (NVS - identical to phase5)
// ================================================================
void saveWiFiCreds(const char* ssid, const char* pass) {
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.putBool("ok", true);
  prefs.end();
  strncpy(wifiSSID, ssid, 63);
  strncpy(wifiPassword, pass, 63);
  wifiConfigured = true;
}

bool loadWiFiCreds() {
  prefs.begin("wifi", true);
  bool ok = prefs.getBool("ok", false);
  if (ok) {
    String s = prefs.getString("ssid", "");
    String p = prefs.getString("pass", "");
    strncpy(wifiSSID,     s.c_str(), 63);
    strncpy(wifiPassword, p.c_str(), 63);
  }
  prefs.end();
  wifiConfigured = ok;
  return ok;
}

void forgetWiFiCreds() {
  prefs.begin("wifi", false);
  prefs.remove("ssid"); prefs.remove("pass");
  prefs.putBool("ok", false);
  prefs.end();
  wifiSSID[0]=0; wifiPassword[0]=0;
  wifiConfigured = false;
}

// ================================================================
//  CAPTIVE PORTAL (identical to phase5)
// ================================================================
void handlePortalRoot() {
  int n = WiFi.scanNetworks();
  String opts = "";
  for (int i = 0; i < n; i++) {
    String esc = WiFi.SSID(i);
    esc.replace("\"", "&quot;");
    opts += "<option value=\"" + esc + "\">" + esc +
            " (" + String(WiFi.RSSI(i)) + " dBm)</option>";
  }
  WiFi.scanDelete();
  String h = "<!DOCTYPE html><html><head>";
  h += "<meta charset=UTF-8><meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<title>MyHomeTV WiFi Setup</title><style>";
  h += "*{margin:0;padding:0;box-sizing:border-box}";
  h += "body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:100vh;padding:1.5rem}";
  h += ".card{background:#12161e;border:1px solid #1c2235;border-radius:14px;padding:1.4rem;width:100%;max-width:360px}";
  h += "h1{font-size:1.2rem;font-weight:700;margin-bottom:.2rem}h1 span{color:#00d4ff}";
  h += ".sub{color:#3a4260;font-size:.78rem;margin-bottom:1.2rem}";
  h += "label{display:block;font-size:.75rem;color:#5a6480;margin-bottom:.3rem;margin-top:.8rem}";
  h += "select,input[type=text],input[type=password]{width:100%;padding:.65rem .8rem;background:#0d1018;border:1px solid #1c2235;border-radius:8px;color:#e0e6f0;font-size:.85rem}";
  h += "select:focus,input:focus{outline:none;border-color:#00d4ff}";
  h += ".btn{margin-top:1.2rem;width:100%;padding:.85rem;border-radius:9px;border:none;background:#00d4ff;color:#000;font-size:.9rem;font-weight:700;cursor:pointer}";
  h += ".btn:active{opacity:.85}";
  h += ".note{margin-top:.8rem;font-size:.7rem;color:#2a3350;text-align:center}";
  h += "#manual{display:none}</style></head><body><div class=card>";
  h += "<h1>MyHome<span>TV</span></h1>";
  h += "<p class=sub>Connect to your home WiFi</p>";
  h += "<form method=POST action='/savewifi'>";
  h += "<label>Select network</label>";
  h += "<select name=ssid id=sel onchange='chk()'><option value=''>-- choose --</option>";
  h += opts;
  h += "<option value='__manual__'>Other / type manually...</option></select>";
  h += "<div id=manual><label>Network name (SSID)</label>";
  h += "<input type=text name=ssid2 placeholder='Enter SSID'></div>";
  h += "<label>Password</label>";
  h += "<input type=password name=pass placeholder='Leave blank if open network'>";
  h += "<button class=btn type=submit>Save and Connect</button></form>";
  h += "<p class=note>Device will reboot and connect. If connection fails it will return here.</p>";
  h += "</div><script>function chk(){var v=document.getElementById('sel').value;";
  h += "document.getElementById('manual').style.display=(v=='__manual__')?'block':'none';}";
  h += "</script></body></html>";
  portalServer.send(200, "text/html", h);
}

void handlePortalSave() {
  String ssid = portalServer.arg("ssid");
  String pass = portalServer.arg("pass");
  if (ssid == "__manual__") ssid = portalServer.arg("ssid2");
  ssid.trim(); pass.trim();
  if (ssid.length() == 0) { portalServer.send(400,"text/plain","SSID cannot be empty"); return; }
  String h = "<!DOCTYPE html><html><head><meta charset=UTF-8>";
  h += "<meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<style>body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;align-items:center;justify-content:center;min-height:100vh;text-align:center;padding:2rem}";
  h += "h2{color:#00d4ff;margin-bottom:.5rem}.sub{color:#5a6480;font-size:.85rem}</style></head><body>";
  h += "<div><h2>Connecting...</h2><p class=sub>Saved credentials for <b>" + ssid + "</b><br>";
  h += "Device is rebooting. Reconnect to your home WiFi<br>and visit <b>http://myhometv.local</b></p></div></body></html>";
  portalServer.send(200, "text/html", h);
  portalServer.handleClient();
  delay(500);
  saveWiFiCreds(ssid.c_str(), pass.c_str());
  delay(300);
  ESP.restart();
}

void handlePortalNotFound() {
  portalServer.sendHeader("Location", "http://192.168.4.1", true);
  portalServer.send(302, "text/plain", "");
}

void startCaptivePortal() {
  inCaptivePortal = true;
  Serial.println("[PORTAL] Starting: MyHomeTV-Setup");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(SETUP_AP_SSID, SETUP_AP_PASS);
  delay(300);
  // Flash orange to signal portal mode
  for (int i=0; i<3; i++) {
    fill_solid(leds, NUM_LEDS, CRGB(255,80,0)); FastLED.show(); delay(300);
    fill_solid(leds, NUM_LEDS, CRGB::Black);     FastLED.show(); delay(300);
  }
  fill_solid(leds, NUM_LEDS, CRGB(80,30,0)); FastLED.show();
  portalServer.on("/", handlePortalRoot);
  portalServer.on("/savewifi", HTTP_POST, handlePortalSave);
  portalServer.onNotFound(handlePortalNotFound);
  portalServer.begin();
}

// ================================================================
//  PRESET STORAGE (identical to phase5)
// ================================================================
struct Preset {
  char    name[24];
  int     mode;
  int     fx;
  uint8_t r, g, b;
  int     speed;
  bool    used;
};
#define MAX_PRESETS 5
Preset presets[MAX_PRESETS];

void loadPresets() {
  prefs.begin("presets", true);
  for (int i=0; i<MAX_PRESETS; i++) {
    String key = "p" + String(i);
    if (prefs.isKey(key.c_str())) {
      if (prefs.getBytesLength(key.c_str()) == sizeof(Preset))
        prefs.getBytes(key.c_str(), &presets[i], sizeof(Preset));
    } else { presets[i].used = false; }
  }
  prefs.end();
}

void savePreset(int slot) {
  if (slot<0||slot>=MAX_PRESETS) return;
  prefs.begin("presets", false);
  prefs.putBytes(("p"+String(slot)).c_str(), &presets[slot], sizeof(Preset));
  prefs.end();
}

void deletePreset(int slot) {
  if (slot<0||slot>=MAX_PRESETS) return;
  presets[slot].used = false;
  prefs.begin("presets", false);
  prefs.remove(("p"+String(slot)).c_str());
  prefs.end();
}

// ================================================================
//  FAVORITE (identical to phase5)
// ================================================================
void saveFav() {
  prefs.begin("fav", false);
  prefs.putInt("mode", favMode); prefs.putInt("fx", favFx);
  prefs.putUChar("r", favColor.r); prefs.putUChar("g", favColor.g); prefs.putUChar("b", favColor.b);
  prefs.end();
}

void loadFav() {
  prefs.begin("fav", true);
  if (prefs.isKey("mode")) {
    favMode  = prefs.getInt("mode", MODE_AMBILIGHT);
    favFx    = prefs.getInt("fx",   FX_RAINBOW);
    favColor = CRGB(prefs.getUChar("r",0), prefs.getUChar("g",180), prefs.getUChar("b",255));
  }
  prefs.end();
}

// ================================================================
//  EFFECTS ENGINE (identical to phase5)
// ================================================================
unsigned long fxTimer = 0;
uint16_t fxStep = 0;
uint8_t  fxHue  = 0;

int speedToMs(int spd) { return map(constrain(spd,1,10),1,10,80,4); }
void resetFxState() { fxStep=0; fxHue=0; }

void fx_rainbow() {
  if (millis()-fxTimer < (unsigned long)speedToMs(fxSpeed)) return;
  fxTimer=millis();
  for (int i=0; i<NUM_LEDS; i++) leds[i]=CHSV((fxHue+(i*256/NUM_LEDS))&0xFF,255,255);
  fxHue++;
}

static uint8_t heat[NUM_LEDS];
void fx_fire() {
  if (millis()-fxTimer < (unsigned long)speedToMs(fxSpeed)) return;
  fxTimer=millis();
  for (int i=0; i<NUM_LEDS; i++) heat[i]=qsub8(heat[i],random8(0,((55*10)/NUM_LEDS)+2));
  for (int i=NUM_LEDS-1; i>=2; i--) heat[i]=(heat[i-1]+heat[i-2]+heat[i-2])/3;
  if (random8()<120) { int y=random8(7); heat[y]=qadd8(heat[y],random8(160,255)); }
  for (int i=0; i<NUM_LEDS; i++) {
    CRGB c=HeatColor(heat[i]);
    leds[i]=blend(c,CRGB((c.r*fxColor.r)>>8,(c.g*fxColor.g)>>8,(c.b*fxColor.b)>>8),120);
  }
}

static float breathPhase=0;
void fx_breathe() {
  if (millis()-fxTimer < 16) return;
  fxTimer=millis();
  breathPhase+=(fxSpeed*0.002f);
  float br=(sin(breathPhase)+1.0f)*0.5f; br=br*br;
  fill_solid(leds,NUM_LEDS,CRGB((uint8_t)(fxColor.r*br),(uint8_t)(fxColor.g*br),(uint8_t)(fxColor.b*br)));
}

static int   meteorPos=0;
static bool  meteorDir=true;
#define METEOR_LEN  8
#define METEOR_FADE 192
void fx_meteor() {
  if (millis()-fxTimer < (unsigned long)speedToMs(fxSpeed)) return;
  fxTimer=millis();
  for (int i=0; i<NUM_LEDS; i++) { leds[i].r=(leds[i].r*METEOR_FADE)>>8; leds[i].g=(leds[i].g*METEOR_FADE)>>8; leds[i].b=(leds[i].b*METEOR_FADE)>>8; }
  for (int j=0; j<METEOR_LEN; j++) {
    int idx=meteorDir?meteorPos-j:meteorPos+j;
    if (idx>=0&&idx<NUM_LEDS) { float bright=1.0f-(float)j/METEOR_LEN; leds[idx]=CRGB((uint8_t)(fxColor.r*bright),(uint8_t)(fxColor.g*bright),(uint8_t)(fxColor.b*bright)); }
  }
  meteorPos+=meteorDir?1:-1;
  if (meteorPos>=NUM_LEDS+METEOR_LEN) { meteorPos=0; meteorDir=true; }
  if (meteorPos<-METEOR_LEN) { meteorPos=NUM_LEDS-1; meteorDir=false; }
}

static int  wipePos=0;
static bool wipePhase=false;
void fx_wipe() {
  if (millis()-fxTimer < (unsigned long)speedToMs(fxSpeed)) return;
  fxTimer=millis();
  leds[wipePos]=wipePhase?CRGB::Black:fxColor;
  wipePos++;
  if (wipePos>=NUM_LEDS) { wipePos=0; wipePhase=!wipePhase; }
}

void fx_twinkle() {
  if (millis()-fxTimer < (unsigned long)speedToMs(fxSpeed)) return;
  fxTimer=millis();
  for (int i=0; i<NUM_LEDS; i++) fadeToBlackBy(&leds[i],1,20);
  int count=map(fxSpeed,1,10,1,4);
  for (int i=0; i<count; i++) {
    int pos=random16(NUM_LEDS);
    leds[pos]=CRGB(random8(fxColor.r/2,fxColor.r?fxColor.r:1),random8(fxColor.g/2,fxColor.g?fxColor.g:1),random8(fxColor.b/2,fxColor.b?fxColor.b:1));
  }
}

static int policeState=0;
void fx_police() {
  if (millis()-fxTimer < (unsigned long)map(fxSpeed,1,10,120,30)) return;
  fxTimer=millis();
  fill_solid(leds,NUM_LEDS,CRGB::Black);
  int half=NUM_LEDS/2;
  switch(policeState%4) {
    case 0: fill_solid(leds,half,CRGB::Red); break;
    case 1: break;
    case 2: fill_solid(leds+half,NUM_LEDS-half,CRGB::Blue); break;
    case 3: break;
  }
  policeState++;
}

void fx_candle() {
  if (millis()-fxTimer < (unsigned long)map(fxSpeed,1,10,60,15)) return;
  fxTimer=millis();
  for (int i=0; i<NUM_LEDS; i++) {
    uint8_t flicker=random8(120,255);
    leds[i]=CRGB((255*flicker)>>8,(100*flicker)>>8,(10*flicker)>>8);
  }
}

static float auroraPhase[4]={0,1.5f,3.0f,4.5f};
void fx_aurora() {
  if (millis()-fxTimer < 20) return;
  fxTimer=millis();
  float spd=fxSpeed*0.001f;
  for (int i=0; i<4; i++) auroraPhase[i]+=spd;
  for (int i=0; i<NUM_LEDS; i++) {
    float pos=(float)i/NUM_LEDS, wave=0;
    for (int j=0; j<4; j++) wave+=sin(auroraPhase[j]+pos*(j+2)*2.5f);
    wave=(wave/4.0f+1.0f)*0.5f;
    leds[i]=CHSV((uint8_t)(85+wave*120),(uint8_t)(200+wave*55),(uint8_t)(80+wave*175));
  }
}

static float cometPos=0;
#define COMET_LEN 12
void fx_comet() {
  if (millis()-fxTimer < 12) return;
  fxTimer=millis();
  for (int i=0; i<NUM_LEDS; i++) fadeToBlackBy(&leds[i],1,40);
  cometPos+=fxSpeed*0.3f;
  if (cometPos>=NUM_LEDS) cometPos=0;
  for (int j=0; j<COMET_LEN; j++) {
    int idx=((int)cometPos-j+NUM_LEDS)%NUM_LEDS;
    float bright=1.0f-(float)j/COMET_LEN; bright=bright*bright;
    leds[idx]=CRGB((uint8_t)(fxColor.r*bright),(uint8_t)(fxColor.g*bright),(uint8_t)(fxColor.b*bright));
  }
}

static float lavaPhase=0, lavaPhase2=2.1f;
void fx_lava() {
  if (millis()-fxTimer < 25) return;
  fxTimer=millis();
  lavaPhase+=fxSpeed*0.0008f; lavaPhase2+=fxSpeed*0.0005f;
  for (int i=0; i<NUM_LEDS; i++) {
    float pos=(float)i/NUM_LEDS;
    float v1=(sin(lavaPhase+pos*3.7f)+1.0f)*0.5f;
    float v2=(sin(lavaPhase2+pos*2.1f)+1.0f)*0.5f;
    float v=(v1+v2)*0.5f;
    uint8_t hue=(uint8_t)(v*60);
    if (v>0.7f) hue=(uint8_t)(200+(v-0.7f)*100);
    leds[i]=CHSV(hue,255,(uint8_t)(v*255));
  }
}

void runEffect() {
  switch(fxIndex) {
    case FX_RAINBOW: fx_rainbow(); break; case FX_FIRE:    fx_fire();    break;
    case FX_BREATHE: fx_breathe(); break; case FX_METEOR:  fx_meteor();  break;
    case FX_WIPE:    fx_wipe();    break; case FX_TWINKLE: fx_twinkle(); break;
    case FX_POLICE:  fx_police();  break; case FX_CANDLE:  fx_candle();  break;
    case FX_AURORA:  fx_aurora();  break; case FX_COMET:   fx_comet();   break;
    case FX_LAVA:    fx_lava();    break;
  }
}

void applyBlend() {
  for (int i=0; i<NUM_LEDS; i++)
    leds[i]=blend(ambileds[i], leds[i], (uint8_t)(blendAmount*255));
}

// ================================================================
//  ESP-NOW: SEND COMMANDS TO NODE A
// ================================================================
void lockEspNowChannel() {
  uint8_t ch = WiFi.channel();
  if (ch == 0) ch = 1;
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  Serial.printf("[ESPNOW] Locked to WiFi channel %d\n", ch);
}

void sendCommandToCAM(uint8_t cmdId, int32_t value) {
  if (!peerRegistered) return;
  uint8_t pkt[6];
  pkt[0] = PKT_CMD;
  pkt[1] = cmdId;
  memcpy(pkt + 2, &value, 4);
  esp_now_send(nodeAMac, pkt, 6);
}

void sendROIToCAM(float x0, float y0, float x1, float y1) {
  if (!peerRegistered) return;
  uint8_t pkt[10];
  pkt[0] = PKT_CMD; pkt[1] = CMD_ROI; pkt[9] = 0;
  memcpy(pkt+2, &x0, 4); memcpy(pkt+6, &y0, 4);
  esp_now_send(nodeAMac, pkt, 10);
  delay(5);
  pkt[9] = 1;
  memcpy(pkt+2, &x1, 4); memcpy(pkt+6, &y1, 4);
  esp_now_send(nodeAMac, pkt, 10);
}

// Push all current settings to Node A — call from loop() only, never from callback
void syncSettingsToCAM() {
  sendCommandToCAM(CMD_EXPOSURE,   exposureVal);
  sendCommandToCAM(CMD_SATURATION, sliderSat);
  sendCommandToCAM(CMD_CONTRAST,   contrastVal);
  sendCommandToCAM(CMD_BLACKCUT,   blackCut);
  sendCommandToCAM(CMD_ROTATION,   camRotation);
  sendCommandToCAM(CMD_QUALITY,    ambiQuality);
  sendCommandToCAM(CMD_SMOOTHING,  sliderSmooth * 5);
  sendROIToCAM(roi_x0, roi_y0, roi_x1, roi_y1);
  Serial.println("[ESPNOW] Settings synced to Node A");
}

// ================================================================
//  ESP-NOW: RECEIVE CALLBACK
//  Handles: hello from Node A, RGB frame chunks
// ================================================================
void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len < 1) return;

  // Handshake: Node A broadcasting hello
  if (data[0] == PKT_MAC_HELLO && len == 7 && !handshakeDone) {
    // Register Node A as peer
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, info->src_addr, 6);
    peer.channel = WiFi.channel();
    peer.encrypt  = false;
    if (!esp_now_is_peer_exist(info->src_addr)) esp_now_add_peer(&peer);
    memcpy(nodeAMac, info->src_addr, 6);
    peerRegistered = true;

    // Send ACK
    uint8_t ack[1] = {PKT_MAC_ACK};
    esp_now_send(nodeAMac, ack, 1);
    handshakeDone = true;
    pendingSync   = true;  // sync from loop() — delay() inside callback crashes ESP32
    Serial.printf("[ESPNOW] Node A found: %02X:%02X:%02X:%02X:%02X:%02X\n",
      nodeAMac[0],nodeAMac[1],nodeAMac[2],nodeAMac[3],nodeAMac[4],nodeAMac[5]);
    return;
  }

  // RGB chunk from Node A
  if (data[0] == PKT_RGB_CHUNK && len >= 4) {
    uint8_t frameId  = data[1];
    uint8_t chunkIdx = data[2];
    uint8_t payLen   = data[3];

    if (chunkIdx > 2 || payLen == 0) return;
    if (len < 4 + payLen) return;

    // New frame: reset assembly
    if (frameId != lastFrameId) {
      lastFrameId = frameId;
      chunksGot   = 0;
      frameReady  = false;
    }

    int offset = (chunkIdx == 0) ? CHUNK0_START * 3 :
                 (chunkIdx == 1) ? CHUNK1_START * 3 :
                                   CHUNK2_START * 3;
    memcpy(incomingRgb + offset, data + 4, payLen);
    chunksGot |= (1 << chunkIdx);

    if (chunksGot == 0x07) frameReady = true;
  }
}

void initEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESPNOW] Init FAILED");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);
  Serial.println("[ESPNOW] Init OK - waiting for Node A hello");
}

// Apply completed RGB frame to leds[] or ambileds[]
void applyIncomingFrame(bool writeToLeds) {
  for (int i = 0; i < NUM_LEDS; i++) {
    CRGB c(incomingRgb[i*3], incomingRgb[i*3+1], incomingRgb[i*3+2]);
    if (writeToLeds) leds[i]     = c;
    else             ambileds[i] = c;
  }
  frameReady = false;
}

// ================================================================
//  ROI HANDLERS (snapshot URL changed to myhometv-cam.local)
// ================================================================
void handleSetROI() {
  if (!server.hasArg("x0")) { server.send(400); return; }
  roi_x0=constrain(server.arg("x0").toFloat(),0.0f,1.0f);
  roi_y0=constrain(server.arg("y0").toFloat(),0.0f,1.0f);
  roi_x1=constrain(server.arg("x1").toFloat(),0.0f,1.0f);
  roi_y1=constrain(server.arg("y1").toFloat(),0.0f,1.0f);
  if (roi_x0>roi_x1) { float t=roi_x0; roi_x0=roi_x1; roi_x1=t; }
  if (roi_y0>roi_y1) { float t=roi_y0; roi_y0=roi_y1; roi_y1=t; }
  roiSet=true;
  saveSettings();
  sendROIToCAM(roi_x0, roi_y0, roi_x1, roi_y1);  // forward to Node A
  server.send(200,"text/plain","OK");
}

void handleResetROI() {
  roi_x0=0; roi_y0=0; roi_x1=1; roi_y1=1; roiSet=false;
  saveSettings();
  sendROIToCAM(0.0f, 0.0f, 1.0f, 1.0f);
  server.send(200,"text/plain","OK");
}

void handleROIPage() {
  int rot = camRotation;
  String h="<!DOCTYPE html><html><head>";
  h+="<meta charset=UTF-8><meta name=viewport content='width=device-width,initial-scale=1'>";
  h+="<title>Select Screen Area</title><style>";
  h+="*{margin:0;padding:0;box-sizing:border-box}";
  h+="body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;flex-direction:column;align-items:center;padding:1rem}";
  h+="h2{color:#00d4ff;margin-bottom:.4rem;font-size:1.1rem}";
  h+=".sub{color:#5a6480;font-size:.8rem;margin-bottom:.8rem;text-align:center}";
  h+=".wrap{position:relative;display:inline-block;cursor:crosshair;border:2px solid #1c2235;border-radius:8px;overflow:hidden}";
  h+="#snap{display:block;background:#12161e}";
  h+="#box{position:absolute;border:2px solid #00d4ff;background:rgba(0,212,255,0.15);display:none;pointer-events:none}";
  h+=".btns{display:flex;gap:.5rem;margin-top:.8rem;width:min(95vw,640px)}";
  h+=".btn{flex:1;padding:.8rem;border-radius:9px;border:none;font-size:.85rem;font-weight:600;cursor:pointer}";
  h+=".confirm{background:#00d4ff;color:#000}.reset{background:#1c2235;color:#5a6480}.back{background:#12161e;color:#3a4260;border:1px solid #1c2235}";
  h+=".msg{margin-top:.6rem;font-size:.8rem;color:#2dff7f;min-height:1.2rem;text-align:center}";
  h+="#ref{margin-top:.6rem;padding:.5rem 1.4rem;background:#12161e;color:#00d4ff;border:1px solid #1c2235;border-radius:7px;cursor:pointer;font-size:.8rem}";
  h+=".rbadge{display:inline-block;margin-bottom:.5rem;padding:.2rem .7rem;border-radius:20px;font-size:.72rem;background:#1a1030;color:#a855f7;border:1px solid #2a1850}";
  h+=".loader{display:inline-block;width:18px;height:18px;border:2px solid #1c2235;border-top-color:#00d4ff;border-radius:50%;animation:spin 0.8s linear infinite;vertical-align:middle;margin-right:6px}";
  h+="@keyframes spin{to{transform:rotate(360deg)}}";
  h+="</style></head><body>";
  h+="<h2>Select Screen Area</h2>";
  const char* rotNames[]={"0 deg normal","90 deg CW","180 deg","270 deg CW"};
  h+="<div class=rbadge>Camera rotation: "; h+=rotNames[rot]; h+="</div>";
  h+="<p class=sub>Image corrected for rotation. Drag box over TV screen.</p>";
  h+="<div class=wrap id=wrap><img id=snap src='' alt=''><div id=box></div></div>";
  h+="<button id=ref onclick='refreshSnap()'>Refresh Snapshot</button>";
  h+="<div class=btns><button class='btn confirm' onclick='confirmROI()'>Use This Selection</button><button class='btn reset' onclick='resetROI()'>Full Frame</button></div>";
  h+="<div class=btns><button class='btn back' onclick=\"location.href='/'\">Back to Main</button></div>";
  h+="<div class=msg id=msg><span class=loader></span>Loading snapshot...</div>";
  h+="<script>";
  h+="var ROT="; h+=String(rot); h+=";";
  h+="var dr=false,sx=0,sy=0,ex=0,ey=0,done=false;";
  h+="var wrap=document.getElementById('wrap'),box=document.getElementById('box'),msg=document.getElementById('msg'),snap=document.getElementById('snap');";
  h+="function setMsg(t,c){msg.innerHTML='<span style=color:'+c+'>'+t+'</span>';}";
  h+="function applyRotation(){";
  h+="var nw=snap.naturalWidth||800,nh=snap.naturalHeight||600;";
  h+="var deg=[0,90,180,270][ROT];";
  h+="var maxW=Math.min(window.innerWidth*0.95,640);";
  h+="if(ROT==1||ROT==3){";
  h+="var scale=maxW/nh;";
  h+="var vw=nh*scale,vh=nw*scale,sw=nw*scale,sh=nh*scale;";
  h+="wrap.style.width=vw+'px';wrap.style.height=vh+'px';";
  h+="snap.style.width=sw+'px';snap.style.height=sh+'px';";
  h+="snap.style.position='absolute';snap.style.top='0';snap.style.left='0';";
  h+="snap.style.transformOrigin='center center';";
  h+="snap.style.transform='translate('+((vw-sw)/2)+'px,'+((vh-sh)/2)+'px) rotate('+deg+'deg)';";
  h+="}else{";
  h+="var scale=maxW/nw,vw=nw*scale,vh=nh*scale;";
  h+="wrap.style.width=vw+'px';wrap.style.height=vh+'px';";
  h+="snap.style.width=vw+'px';snap.style.height=vh+'px';";
  h+="snap.style.position='';snap.style.top='';snap.style.left='';";
  h+="snap.style.transformOrigin='center center';";
  h+="snap.style.transform='rotate('+deg+'deg)';";
  h+="}}";
  h+="function pos(e,r){return{x:e.clientX-r.left,y:e.clientY-r.top}}";
  h+="function tpos(e,r){return{x:e.touches[0].clientX-r.left,y:e.touches[0].clientY-r.top}}";
  h+="function drawBox(){var x=Math.min(sx,ex),y=Math.min(sy,ey);box.style.cssText='position:absolute;border:2px solid #00d4ff;background:rgba(0,212,255,.15);pointer-events:none;display:block;left:'+x+'px;top:'+y+'px;width:'+Math.abs(ex-sx)+'px;height:'+Math.abs(ey-sy)+'px'}";
  h+="wrap.addEventListener('mousedown',function(e){var r=wrap.getBoundingClientRect(),p=pos(e,r);sx=p.x;sy=p.y;dr=true;done=false;box.style.display='none';e.preventDefault()});";
  h+="wrap.addEventListener('mousemove',function(e){if(!dr)return;var r=wrap.getBoundingClientRect(),p=pos(e,r);ex=p.x;ey=p.y;drawBox()});";
  h+="wrap.addEventListener('mouseup',function(){dr=false;done=true;setMsg('Ready. Tap Use This Selection.','#2dff7f')});";
  h+="wrap.addEventListener('touchstart',function(e){var r=wrap.getBoundingClientRect(),p=tpos(e,r);sx=p.x;sy=p.y;dr=true;done=false;box.style.display='none';e.preventDefault()},{passive:false});";
  h+="wrap.addEventListener('touchmove',function(e){if(!dr)return;var r=wrap.getBoundingClientRect(),p=tpos(e,r);ex=p.x;ey=p.y;drawBox();e.preventDefault()},{passive:false});";
  h+="wrap.addEventListener('touchend',function(){dr=false;done=true;setMsg('Ready. Tap Use This Selection.','#2dff7f')});";
  h+="function confirmROI(){";
  h+="if(!done){setMsg('Please drag a selection first.','#ff3e5e');return;}";
  h+="var vw=wrap.offsetWidth,vh=wrap.offsetHeight;";
  h+="var vx0=Math.min(sx,ex)/vw,vy0=Math.min(sy,ey)/vh,vx1=Math.max(sx,ex)/vw,vy1=Math.max(sy,ey)/vh;";
  h+="var rx0,ry0,rx1,ry1;";
  h+="if(ROT==0){rx0=vx0;ry0=vy0;rx1=vx1;ry1=vy1;}";
  h+="else if(ROT==1){rx0=vy0;ry0=1-vx1;rx1=vy1;ry1=1-vx0;}";
  h+="else if(ROT==2){rx0=1-vx1;ry0=1-vy1;rx1=1-vx0;ry1=1-vy0;}";
  h+="else{rx0=1-vy1;ry0=vx0;rx1=1-vy0;ry1=vx1;}";
  h+="rx0=Math.max(0,Math.min(1,rx0));ry0=Math.max(0,Math.min(1,ry0));";
  h+="rx1=Math.max(0,Math.min(1,rx1));ry1=Math.max(0,Math.min(1,ry1));";
  h+="if(rx1-rx0<0.05||ry1-ry0<0.05){setMsg('Too small - try again.','#ff3e5e');return;}";
  h+="setMsg('Saving...','#3a4260');";
  h+="fetch('/setroi?x0='+rx0.toFixed(4)+'&y0='+ry0.toFixed(4)+'&x1='+rx1.toFixed(4)+'&y1='+ry1.toFixed(4))";
  h+=".then(function(){setMsg('Saved! Going back...','#2dff7f');setTimeout(function(){location.href='/'},1200);});}";
  h+="function resetROI(){fetch('/resetroi').then(function(){setMsg('Reset to full frame.','#2dff7f');setTimeout(function(){location.href='/'},1000);})}";
  h+="function refreshSnap(){";
  h+="setMsg('<span class=loader></span>Capturing... (~2 sec)','#3a4260');";
  h+="done=false;box.style.display='none';";
  h+="snap.onload=function(){applyRotation();setMsg('Drag a box over your TV screen.','#2dff7f')};";
  h+="snap.onerror=function(){setMsg('Failed - ensure myhometv-cam.local is reachable, then tap Refresh.','#ff3e5e')};";
  // KEY CHANGE: snapshot fetched from Node A's own web server
  h+="snap.src='http://myhometv-cam.local/snapshot?t='+Date.now();}";
  h+="setTimeout(refreshSnap,300);";
  h+="</script></body></html>";
  server.send(200,"text/html",h);
}

// ================================================================
//  PRESET HANDLERS (identical to phase5)
// ================================================================
void handleSavePreset() {
  if (!server.hasArg("slot")||!server.hasArg("name")) { server.send(400); return; }
  int slot=constrain(server.arg("slot").toInt(),0,MAX_PRESETS-1);
  String name=server.arg("name");
  if (name.length()==0) name="Preset "+String(slot+1);
  strncpy(presets[slot].name, name.c_str(), 23); presets[slot].name[23]=0;
  presets[slot].mode=appMode; presets[slot].fx=fxIndex;
  presets[slot].r=fxColor.r; presets[slot].g=fxColor.g; presets[slot].b=fxColor.b;
  presets[slot].speed=fxSpeed; presets[slot].used=true;
  savePreset(slot);
  server.send(200,"text/plain","OK");
}

void handleLoadPreset() {
  if (!server.hasArg("slot")) { server.send(400); return; }
  int slot=constrain(server.arg("slot").toInt(),0,MAX_PRESETS-1);
  if (!presets[slot].used) { server.send(404,"text/plain","Empty"); return; }
  appMode=presets[slot].mode; fxIndex=presets[slot].fx;
  fxColor=CRGB(presets[slot].r,presets[slot].g,presets[slot].b);
  fxSpeed=presets[slot].speed; sliderFxSpd=fxSpeed;
  resetFxState(); saveSettings();
  server.send(200,"text/plain","OK");
}

void handleDeletePreset() {
  if (!server.hasArg("slot")) { server.send(400); return; }
  deletePreset(constrain(server.arg("slot").toInt(),0,MAX_PRESETS-1));
  server.send(200,"text/plain","OK");
}

// ================================================================
//  FAVORITE HANDLERS (identical to phase5)
// ================================================================
void handleSetFav() {
  favMode=appMode; favFx=fxIndex; favColor=fxColor;
  saveFav(); server.send(200,"text/plain","OK");
}

void handleLoadFav() {
  appMode=favMode; fxIndex=favFx; fxColor=favColor;
  resetFxState(); saveSettings(); server.send(200,"text/plain","OK");
}

// ================================================================
//  MAIN PAGE (identical to phase5, status row shows ESP-NOW link)
// ================================================================
String sl(String lbl, String endpoint, String unit, int mn, int mx, int val, String extra="") {
  String sv = unit.length() ? (String(val)+unit) : String(val);
  String h="<div class=sr><span class=slbl>"+lbl+"</span>";
  h+="<input type=range min="+String(mn)+" max="+String(mx)+" value="+String(val)+" "+extra;
  h+=" oninput=\"slv(this,'"+unit+"')\"";
  h+=" onchange=\"send('"+endpoint+"?v='+this.value)\">";
  h+="<span class=sv>"+sv+"</span></div>";
  return h;
}

String buildPage() {
  String h="<!DOCTYPE html><html><head>";
  h+="<meta charset=UTF-8><meta name=viewport content='width=device-width,initial-scale=1'>";
  h+="<title>MyHomeTV</title><style>";
  h+="*{margin:0;padding:0;box-sizing:border-box}";
  h+="body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;min-height:100vh;padding:1rem;display:flex;flex-direction:column;align-items:center}";
  h+="h1{font-size:1.3rem;font-weight:700;margin-bottom:.15rem}h1 span{color:#00d4ff}";
  h+=".sub{color:#3a4260;font-size:.78rem;margin-bottom:.8rem}";
  h+=".online{color:#2dff7f;font-size:.72rem;font-family:monospace;display:flex;align-items:center;gap:5px;margin-bottom:.8rem}";
  h+=".dot{width:7px;height:7px;background:#2dff7f;border-radius:50%;animation:p 2s infinite}@keyframes p{0%,100%{opacity:1}50%{opacity:.2}}";
  h+=".card{background:#12161e;border:1px solid #1c2235;border-radius:12px;padding:.9rem 1.1rem;width:100%;max-width:390px;margin-bottom:.7rem}";
  h+=".ct{font-size:.62rem;letter-spacing:.1em;text-transform:uppercase;color:#2a3350;margin-bottom:.7rem;font-weight:700;display:flex;justify-content:space-between;align-items:center}";
  h+=".rst{background:none;border:1px solid #1c2235;color:#2a3350;font-size:.62rem;padding:.2rem .5rem;border-radius:5px;cursor:pointer}";
  h+=".rst:hover{color:#5a6480;border-color:#2a3350}";
  h+=".row{display:flex;justify-content:space-between;padding:.35rem 0;border-bottom:1px solid #1c2235;font-size:.83rem}.row:last-child{border-bottom:none}";
  h+=".lbl{color:#5a6480}.val{font-family:monospace;color:#00d4ff;font-size:.78rem}";
  h+=".ok{background:rgba(45,255,127,.1);color:#2dff7f;border:1px solid rgba(45,255,127,.2);padding:.1rem .45rem;border-radius:100px;font-size:.7rem}";
  h+=".warn{background:rgba(255,180,0,.1);color:#ffb400;border:1px solid rgba(255,180,0,.2);padding:.1rem .45rem;border-radius:100px;font-size:.7rem}";
  h+=".err{background:rgba(255,62,94,.1);color:#ff3e5e;border:1px solid rgba(255,62,94,.2);padding:.1rem .45rem;border-radius:100px;font-size:.7rem}";
  h+=".g2{display:grid;grid-template-columns:1fr 1fr;gap:.45rem}";
  h+=".btn{padding:.7rem .4rem;border-radius:9px;border:2px solid transparent;font-size:.82rem;font-weight:600;cursor:pointer;width:100%;transition:transform .1s,border-color .15s;text-align:center}";
  h+=".btn:active{transform:scale(.95)}.btn.active{border-color:#ffffff66}";
  h+=".full{grid-column:1/-1}";
  h+=".amb{background:#0d2030;color:#00d4ff}.sol{background:#0d200d;color:#2dff7f}";
  h+=".off{background:#1c2235;color:#5a6480}.fxb{background:#1a1030;color:#a855f7}";
  h+=".blb{background:#1a2520;color:#2dff7f}.cam{background:#1a1030;color:#a855f7;border:1px solid #2a1850}";
  h+=".favbtn{background:linear-gradient(135deg,#1a2030,#1a1535);color:#ffd60a;border:1px solid #2a2515}";
  h+=".setfav{background:#12161e;color:#3a4260;border:1px solid #1c2235;font-size:.72rem;padding:.45rem}";
  h+=".sr{display:flex;align-items:center;gap:.5rem;margin-bottom:.65rem}.sr:last-child{margin-bottom:0}";
  h+=".slbl{color:#5a6480;font-size:.76rem;width:78px;flex-shrink:0}";
  h+="input[type=range]{flex:1;-webkit-appearance:none;height:4px;border-radius:2px;background:#1c2235;outline:none}";
  h+="input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:16px;height:16px;border-radius:50%;background:#00d4ff;cursor:pointer}";
  h+=".sv{font-family:monospace;color:#00d4ff;font-size:.76rem;width:38px;text-align:right;flex-shrink:0}";
  h+=".sw8{display:grid;grid-template-columns:repeat(4,1fr);gap:.4rem;margin-bottom:.55rem}";
  h+=".sw{height:34px;border-radius:6px;cursor:pointer;transition:transform .1s}.sw:active{transform:scale(.92)}";
  h+=".cprow{display:flex;gap:.5rem;align-items:center;margin-top:.4rem}";
  h+=".cprow input[type=color]{flex:1;height:38px;border:none;border-radius:7px;background:none;cursor:pointer;padding:0}";
  h+=".okbtn{padding:.5rem .9rem;border-radius:7px;border:none;background:#00d4ff;color:#000;font-size:.8rem;font-weight:700;cursor:pointer;flex-shrink:0}";
  h+=".okbtn:active{transform:scale(.95)}";
  h+=".fxgrid{display:grid;grid-template-columns:1fr 1fr;gap:.4rem}";
  h+=".fxbtn{padding:.6rem .3rem;border-radius:8px;border:2px solid transparent;font-size:.78rem;font-weight:600;cursor:pointer;background:#0f0a1a;color:#7a4aaa;transition:border-color .15s,transform .1s;text-align:center}";
  h+=".fxbtn:active{transform:scale(.95)}.fxbtn.active{border-color:#a855f7;color:#c084fc}";
  h+=".pslot{display:flex;align-items:center;gap:.4rem;padding:.4rem 0;border-bottom:1px solid #1c2235;font-size:.8rem}";
  h+=".pslot:last-child{border-bottom:none}";
  h+=".pname{flex:1;color:#e0e6f0}.pbtn{padding:.3rem .6rem;border-radius:6px;border:none;cursor:pointer;font-size:.72rem;font-weight:600}";
  h+=".pload{background:#1a2030;color:#00d4ff}.pdel{background:#1a0a0a;color:#ff3e5e}";
  h+=".note{font-size:.68rem;color:#2a3350;text-align:center;margin-top:.3rem;line-height:1.9}";
  h+="</style></head><body>";

  h+="<div class=online><div class=dot></div>ONLINE</div>";
  h+="<h1>MyHome<span>TV</span></h1>";
  h+="<p class=sub>Ambient Light - Split Mode (55\" LG OLED)</p>";

  // STATUS
  h+="<div class=card><div class=ct>Status</div>";
  h+="<div class=row><span class=lbl>Camera Link</span>";
  h+=handshakeDone?"<span class=ok>Linked</span>":"<span class=warn>Waiting...</span>";
  h+="</div><div class=row><span class=lbl>Mode</span><span class=val>";
  const char* modeNames[]={"Ambilight","Solid","Off","Effect","Ambi+Effect"};
  h+=modeNames[constrain(appMode,0,4)];
  h+="</span></div>";
  if (appMode==MODE_EFFECT||appMode==MODE_AMBI_BLEND) {
    h+="<div class=row><span class=lbl>Effect</span><span class=val>"+String(FX_NAMES[fxIndex])+"</span></div>";
  }
  h+="<div class=row><span class=lbl>Screen Area</span>";
  h+=roiSet?"<span class=ok>Custom</span>":"<span class=warn>Full Frame</span>";
  h+="</div>";
  h+="<div class=row><span class=lbl>LEDs</span><span class=val>"+String(NUM_LEDS)+" ("+String(LEDS_BOTTOM)+"/"+String(LEDS_LEFT)+"/"+String(LEDS_TOP)+"/"+String(LEDS_RIGHT)+")</span></div>";
  h+="<div class=row><span class=lbl>Camera IP</span><span class=val>192.168.1.101</span></div>";
  h+="</div>";

  // FAVORITE
  h+="<div class=card><div class=ct>Favorite</div><div class=g2>";
  h+="<button class='btn favbtn' onclick=\"loadFav()\">Jump to Favorite</button>";
  h+="<button class='btn setfav' onclick=\"setFav()\">Save Current as Fav</button>";
  h+="</div></div>";

  // MODE
  h+="<div class=card><div class=ct>Mode</div><div class=g2>";
  h+="<button class='btn amb"; if(appMode==MODE_AMBILIGHT) h+=" active"; h+="' onclick=\"setMode(0)\">Ambilight</button>";
  h+="<button class='btn fxb"; if(appMode==MODE_EFFECT) h+=" active"; h+="' onclick=\"setMode(3)\">Effects</button>";
  h+="<button class='btn blb"; if(appMode==MODE_AMBI_BLEND) h+=" active"; h+="' onclick=\"setMode(4)\">Ambi + Effect</button>";
  h+="<button class='btn sol"; if(appMode==MODE_SOLID) h+=" active"; h+="' onclick=\"setMode(1)\">Solid Color</button>";
  h+="<button class='btn off full"; if(appMode==MODE_OFF) h+=" active"; h+="' onclick=\"setMode(2)\">Off</button>";
  h+="</div></div>";

  // EFFECTS
  h+="<div class=card><div class=ct>Effects</div><div class=fxgrid>";
  for (int i=0; i<FX_COUNT; i++) {
    h+="<button class='fxbtn"; if(fxIndex==i) h+=" active";
    h+="' onclick=\"setFX("+String(i)+")\">"+String(FX_NAMES[i])+"</button>";
  }
  h+="</div><div style='margin-top:.6rem'>";
  h+=sl("FX Speed","/fxspeed","",1,10,sliderFxSpd);
  h+="</div></div>";

  // EFFECT COLOR
  h+="<div class=card><div class=ct>Effect Color</div><div class=sw8>";
  h+="<div class=sw style='background:#ff3e5e' onclick=\"setFXColor('ff3e5e')\"></div>";
  h+="<div class=sw style='background:#ff7a30' onclick=\"setFXColor('ff7a30')\"></div>";
  h+="<div class=sw style='background:#ffd60a' onclick=\"setFXColor('ffd60a')\"></div>";
  h+="<div class=sw style='background:#2dff7f' onclick=\"setFXColor('2dff7f')\"></div>";
  h+="<div class=sw style='background:#00d4ff' onclick=\"setFXColor('00d4ff')\"></div>";
  h+="<div class=sw style='background:#a855f7' onclick=\"setFXColor('a855f7')\"></div>";
  h+="<div class=sw style='background:#ffffff' onclick=\"setFXColor('ffffff')\"></div>";
  h+="<div class=sw style='background:#ffb480' onclick=\"setFXColor('ffb480')\"></div>";
  h+="</div><div class=cprow>";
  h+="<input type=color id=fxcp value='#00b4ff' oninput=\"previewFXColor(this.value.substring(1))\">";
  h+="<button class=okbtn onclick=\"confirmFXColor()\">Set</button>";
  h+="</div></div>";

  // SOLID COLOR
  h+="<div class=card><div class=ct>Solid Color</div><div class=sw8>";
  h+="<div class=sw style='background:#ffffff' onclick=\"setSolid('ffffff')\"></div>";
  h+="<div class=sw style='background:#ffe5b4' onclick=\"setSolid('ffe5b4')\"></div>";
  h+="<div class=sw style='background:#ffb480' onclick=\"setSolid('ffb480')\"></div>";
  h+="<div class=sw style='background:#ff7a30' onclick=\"setSolid('ff7a30')\"></div>";
  h+="<div class=sw style='background:#ff3e5e' onclick=\"setSolid('ff3e5e')\"></div>";
  h+="<div class=sw style='background:#a855f7' onclick=\"setSolid('a855f7')\"></div>";
  h+="<div class=sw style='background:#00d4ff' onclick=\"setSolid('00d4ff')\"></div>";
  h+="<div class=sw style='background:#2dff7f' onclick=\"setSolid('2dff7f')\"></div>";
  h+="</div><div class=cprow>";
  h+="<input type=color id=solcp value='#ffffff' oninput=\"previewSolid(this.value.substring(1))\">";
  h+="<button class=okbtn onclick=\"confirmSolid()\">Set</button>";
  h+="</div></div>";

  // BLEND
  h+="<div class=card><div class=ct>Ambi + Effect Blend</div>";
  h+=sl("Effect Mix","/blend","%",5,95,sliderBlend);
  h+="<div style='font-size:.72rem;color:#3a4260;margin-top:.3rem'>Low = more ambilight &nbsp;|&nbsp; High = more effect</div>";
  h+="</div>";

  // LED SETTINGS
  h+="<div class=card><div class=ct><span>LED Settings</span><button class=rst onclick=\"resetLED()\">Reset</button></div>";
  h+=sl("Brightness","/br","",10,255,sliderBr);
  h+=sl("Smoothing","/speed","",1,9,sliderSmooth);
  h+="</div>";

  // AMBILIGHT QUALITY
  h+="<div class=card><div class=ct>Ambilight Quality</div>";
  h+="<div style='font-size:.72rem;color:#5a6480;margin-bottom:.6rem'>Higher = better colour accuracy, lower = smoother on fast scenes</div>";
  h+="<div class=g2>";
  const char* qLabels[]={"Fast","Balanced","Best"};
  for (int i=0; i<3; i++) {
    h+="<button class='btn fxb"; if(ambiQuality==i) h+=" active";
    h+="' onclick=\"setQuality("+String(i)+")\">"+String(qLabels[i])+"</button>";
  }
  h+="</div>";
  h+="<div style='font-size:.68rem;color:#2a3350;margin-top:.4rem'>";
  if(ambiQuality==0) h+="QVGA 320x240 &middot; step 3 &middot; fastest, fine for most content";
  else if(ambiQuality==1) h+="VGA 640x480 &middot; step 2 &middot; 7x more samples, better colour";
  else h+="VGA 640x480 &middot; step 1 &middot; 28x more samples, richest colour";
  h+="</div></div>";

  // CAMERA ROTATION
  h+="<div class=card><div class=ct>Camera Rotation</div>";
  h+="<div style='font-size:.72rem;color:#5a6480;margin-bottom:.6rem'>Set this to match how your camera arm is physically mounted</div>";
  h+="<div class=g2>";
  const char* rotLabels[]={"0 deg Normal","90 deg CW","180 deg","270 deg CW"};
  for (int i=0; i<4; i++) {
    h+="<button class='btn fxb"; if(camRotation==i) h+=" active";
    h+="' onclick=\"setRotation("+String(i)+")\">"+String(rotLabels[i])+"</button>";
  }
  h+="</div>";
  h+="<div style='font-size:.68rem;color:#2a3350;margin-top:.5rem'>After changing: use Refresh Snapshot in ROI page to verify alignment</div>";
  h+="</div>";

  // CAMERA CALIBRATION
  h+="<div class=card><div class=ct><span>Camera Calibration</span><button class=rst onclick=\"resetCam()\">Reset</button></div>";
  h+=sl("Exposure","/exp","",50,600,sliderExp);
  h+=sl("Saturation","/sat","x",5,40,sliderSat," oninput=\"slvSat(this)\" onchange=\"send('/sat?v='+this.value)\"");
  h+=sl("Contrast","/con","",0,4,sliderCon,"step=1");
  h+=sl("Black cut","/blk","",0,80,sliderBlk);
  h+="<div style='margin-top:.6rem'>";
  h+="<button class='btn cam full' onclick=\"location.href='/roi'\">View Camera + Select Screen Area</button>";
  h+="</div></div>";

  // PRESETS
  h+="<div class=card><div class=ct>Custom Presets (5 slots)</div>";
  for (int i=0; i<MAX_PRESETS; i++) {
    h+="<div class=pslot>";
    if (presets[i].used) {
      h+="<span class=pname>"+String(presets[i].name)+"</span>";
      h+="<button class='pbtn pload' onclick=\"loadPreset("+String(i)+")\">Load</button>";
      h+="<button class='pbtn pdel' onclick=\"delPreset("+String(i)+")\">Del</button>";
    } else {
      h+="<span class=pname style='color:#2a3350'>Slot "+String(i+1)+" - empty</span>";
      h+="<button class='pbtn pload' onclick=\"savePreset("+String(i)+")\">Save Here</button>";
    }
    h+="</div>";
  }
  h+="</div>";

  // WIFI SETTINGS
  h+="<div class=card><div class=ct>WiFi</div>";
  h+="<div class=row><span class=lbl>Network</span><span class=val>";
  if (WiFi.status()==WL_CONNECTED) {
    h+=WiFi.SSID();
    h+="</span></div>";
    h+="<div class=row><span class=lbl>Signal</span><span class=val>"+String(WiFi.RSSI())+" dBm</span></div>";
    h+="<div class=row><span class=lbl>IP</span><span class=val>"+WiFi.localIP().toString()+"</span></div>";
    h+="<div class=g2 style='margin-top:.6rem'>";
    h+="<button class='btn off' onclick=\"if(confirm('Forget WiFi and open setup portal?'))location.href='/forgetwifi'\">Forget WiFi</button>";
    h+="<button class='btn cam' onclick=\"location.href='/wifisetup'\">Change WiFi</button>";
    h+="</div>";
  } else {
    h+="<span class=err>Not connected</span></span></div>";
    h+="<div style='margin-top:.6rem'><button class='btn cam full' onclick=\"location.href='/wifisetup'\">Setup WiFi</button></div>";
  }
  h+="</div>";

  h+="<div class=card><div class=ct>System</div><div class=g2>";
  h+="<button class='btn off' onclick=\"resetAll()\">Reset All Defaults</button>";
  h+="<button class='btn off' onclick=\"location.reload()\">Refresh Page</button>";
  h+="</div></div>";

  h+="<p class=note>myhometv.local &nbsp;|&nbsp; 192.168.1.100<br>";
  h+="Camera: myhometv-cam.local &nbsp;|&nbsp; 192.168.1.101<br>";
  h+="Button: short=cycle modes &nbsp;|&nbsp; 3s hold=WiFi portal</p>";

  h+="<script>";
  h+="var _fxPreview='',_solPreview='';";
  h+="function send(u){fetch(u)}";
  h+="function slv(el,unit){var v=el.value;el.nextElementSibling.innerText=(unit=='x')?(v/10).toFixed(1)+'x':v+unit;}";
  h+="function slvSat(el){el.nextElementSibling.innerText=(el.value/10).toFixed(1)+'x';}";
  h+="function setMode(m){fetch('/mode?v='+m).then(()=>location.reload())}";
  h+="function setFX(i){fetch('/fx?v='+i).then(()=>location.reload())}";
  h+="function previewFXColor(c){_fxPreview=c;fetch('/fxcolor?c='+c)}";
  h+="function confirmFXColor(){var c=document.getElementById('fxcp').value.substring(1);fetch('/fxcolor?c='+c).then(()=>fetch('/savecfg'))}";
  h+="function setFXColor(c){document.getElementById('fxcp').value='#'+c;fetch('/fxcolor?c='+c).then(()=>fetch('/savecfg'))}";
  h+="function previewSolid(c){fetch('/solidprev?c='+c)}";
  h+="function confirmSolid(){var c=document.getElementById('solcp').value.substring(1);fetch('/solid?c='+c).then(()=>location.reload())}";
  h+="function setSolid(c){document.getElementById('solcp').value='#'+c;fetch('/solid?c='+c).then(()=>location.reload())}";
  h+="function setFav(){fetch('/setfav').then(()=>{var b=document.querySelector('.setfav');b.innerText='Saved!';setTimeout(()=>b.innerText='Save Current as Fav',1500)})}";
  h+="function loadFav(){fetch('/loadfav').then(()=>location.reload())}";
  h+="function savePreset(s){var n=prompt('Name this preset:','My Preset');if(!n)return;fetch('/savepreset?slot='+s+'&name='+encodeURIComponent(n)).then(()=>location.reload())}";
  h+="function loadPreset(s){fetch('/loadpreset?slot='+s).then(()=>location.reload())}";
  h+="function delPreset(s){if(confirm('Delete this preset?'))fetch('/delpreset?slot='+s).then(()=>location.reload())}";
  h+="function resetLED(){fetch('/resetled').then(()=>location.reload())}";
  h+="function resetCam(){fetch('/resetcam').then(()=>location.reload())}";
  h+="function resetAll(){if(confirm('Reset ALL settings to defaults?'))fetch('/resetall').then(()=>location.reload())}";
  h+="function setRotation(r){fetch('/camrot?v='+r).then(()=>location.reload())}";
  h+="function setQuality(q){fetch('/quality?v='+q).then(()=>location.reload())}";
  h+="</script></body></html>";
  return h;
}

// ================================================================
//  WEB HANDLERS
//  Camera-touching handlers now call sendCommandToCAM() instead
// ================================================================
void handleRoot() { server.send(200,"text/html",buildPage()); }

void handleMode() {
  if (!server.hasArg("v")) { server.send(400); return; }
  appMode = constrain(server.arg("v").toInt(), 0, 4);
  if (appMode==MODE_OFF)   { fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show(); }
  if (appMode==MODE_SOLID) { fill_solid(leds,NUM_LEDS,solidColor);  FastLED.show(); }
  resetFxState();
  // Reset frame assembly so ambilight starts clean on every mode switch
  frameReady  = false;
  chunksGot   = 0;
  lastFrameId = 255;
  saveSettings();
  server.send(200,"text/plain","OK");
}

void handleFX() {
  if (!server.hasArg("v")) { server.send(400); return; }
  fxIndex = constrain(server.arg("v").toInt(), 0, FX_COUNT-1);
  resetFxState(); saveSettings();
  server.send(200,"text/plain","OK");
}

void handleFXColor() {
  if (!server.hasArg("c")) { server.send(400); return; }
  long c = strtol(server.arg("c").c_str(), NULL, 16);
  fxColor = CRGB((c>>16)&0xFF,(c>>8)&0xFF,c&0xFF);
  server.send(200,"text/plain","OK");
}

void handleFXSpeed() {
  if (!server.hasArg("v")) { server.send(400); return; }
  fxSpeed = constrain(server.arg("v").toInt(), 1, 10);
  sliderFxSpd = fxSpeed; saveSettings();
  server.send(200,"text/plain","OK");
}

void handleSolid() {
  if (!server.hasArg("c")) { server.send(400); return; }
  long c = strtol(server.arg("c").c_str(), NULL, 16);
  solidColor = CRGB((c>>16)&0xFF,(c>>8)&0xFF,c&0xFF);
  appMode = MODE_SOLID;
  fill_solid(leds, NUM_LEDS, solidColor); FastLED.show();
  saveSettings();
  server.send(200,"text/plain","OK");
}

void handleSolidPreview() {
  if (!server.hasArg("c")) { server.send(400); return; }
  long c = strtol(server.arg("c").c_str(), NULL, 16);
  CRGB prev((c>>16)&0xFF,(c>>8)&0xFF,c&0xFF);
  fill_solid(leds, NUM_LEDS, prev); FastLED.show();
  server.send(200,"text/plain","OK");
}

void handleBrightness() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderBr = constrain(server.arg("v").toInt(), 10, 255);
  ledBrightness = sliderBr;
  FastLED.setBrightness(ledBrightness); FastLED.show();
  saveSettings();
  server.send(200,"text/plain","OK");
}

void handleSpeed() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderSmooth = constrain(server.arg("v").toInt(), 1, 9);
  smoothingVal = sliderSmooth * 0.05f;
  saveSettings();
  sendCommandToCAM(CMD_SMOOTHING, sliderSmooth * 5);  // Node A decodes as val/100
  server.send(200,"text/plain","OK");
}

void handleBlend() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderBlend = constrain(server.arg("v").toInt(), 5, 95);
  blendAmount = sliderBlend / 100.0f;
  saveSettings();
  server.send(200,"text/plain","OK");
}

void handleExposure() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderExp = constrain(server.arg("v").toInt(), 50, 600);
  exposureVal = sliderExp;
  saveSettings();
  sendCommandToCAM(CMD_EXPOSURE, exposureVal);  // forward to Node A
  server.send(200,"text/plain","OK");
}

void handleSaturation() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderSat = constrain(server.arg("v").toInt(), 5, 40);
  saturationVal = sliderSat / 10.0f;
  saveSettings();
  sendCommandToCAM(CMD_SATURATION, sliderSat);  // forward to Node A
  server.send(200,"text/plain","OK");
}

void handleContrast() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderCon = constrain(server.arg("v").toInt(), 0, 4);
  contrastVal = sliderCon;
  saveSettings();
  sendCommandToCAM(CMD_CONTRAST, contrastVal);  // forward to Node A
  server.send(200,"text/plain","OK");
}

void handleBlack() {
  if (!server.hasArg("v")) { server.send(400); return; }
  sliderBlk = constrain(server.arg("v").toInt(), 0, 80);
  blackCut = sliderBlk;
  saveSettings();
  sendCommandToCAM(CMD_BLACKCUT, blackCut);  // forward to Node A
  server.send(200,"text/plain","OK");
}

void handleResetLED() {
  sliderBr=DEF_BRIGHTNESS; ledBrightness=DEF_BRIGHTNESS;
  sliderSmooth=DEF_SMOOTHING; smoothingVal=DEF_SMOOTHING*0.05f;
  FastLED.setBrightness(ledBrightness);
  saveSettings();
  server.send(200,"text/plain","OK");
}

void handleResetCam() {
  sliderExp=DEF_EXPOSURE;    exposureVal=DEF_EXPOSURE;
  sliderSat=DEF_SATURATION;  saturationVal=DEF_SATURATION/10.0f;
  sliderCon=DEF_CONTRAST;    contrastVal=DEF_CONTRAST;
  sliderBlk=DEF_BLACKCUT;    blackCut=DEF_BLACKCUT;
  saveSettings();
  // Push reset values to Node A
  sendCommandToCAM(CMD_EXPOSURE,   DEF_EXPOSURE);
  sendCommandToCAM(CMD_SATURATION, DEF_SATURATION);
  sendCommandToCAM(CMD_CONTRAST,   DEF_CONTRAST);
  sendCommandToCAM(CMD_BLACKCUT,   DEF_BLACKCUT);
  server.send(200,"text/plain","OK");
}

void handleResetAll() {
  resetToDefaults();
  server.send(200,"text/plain","OK");
}

void handleSaveCfg() {
  saveSettings();
  server.send(200,"text/plain","OK");
}

void handleQuality() {
  if (!server.hasArg("v")) { server.send(400); return; }
  ambiQuality = constrain(server.arg("v").toInt(), 0, 2);
  saveSettings();
  sendCommandToCAM(CMD_QUALITY, ambiQuality);  // Node A reinits camera at new resolution
  server.send(200, "text/plain", "OK");
}

void handleCamRotation() {
  if (!server.hasArg("v")) { server.send(400); return; }
  camRotation = constrain(server.arg("v").toInt(), 0, 3);
  saveSettings();
  sendCommandToCAM(CMD_ROTATION, camRotation);  // Node A flushes smooth buffers and rotates
  server.send(200,"text/plain","OK");
}

// ================================================================
//  PHYSICAL BUTTON (GPIO13)
//  Short press (<3s): cycle modes
//  Long press  (>=3s): open WiFi portal
// ================================================================
unsigned long btnPressTime  = 0;
bool          btnWasPressed = false;
bool          btnLongFired  = false;

void handleButton() {
  bool pressed = (digitalRead(BTN_PIN) == LOW);

  if (pressed && !btnWasPressed) {
    btnPressTime = millis(); btnWasPressed = true; btnLongFired = false;
  }

  if (btnWasPressed && pressed) {
    if (!btnLongFired && (millis() - btnPressTime >= BTN_LONG_MS)) {
      btnLongFired = true;
      Serial.println("[BTN] Long press - opening WiFi portal");
      // Flash red 3x to signal portal reboot
      for (int i=0; i<3; i++) {
        fill_solid(leds,NUM_LEDS,CRGB::Red); FastLED.show(); delay(200);
        fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show(); delay(200);
      }
      forgetWiFiCreds();
      delay(300);
      ESP.restart();
    }
  }

  if (!pressed && btnWasPressed) {
    btnWasPressed = false;
    if (!btnLongFired) {
      // Short press: cycle modes
      int next = appMode;
      switch (appMode) {
        case MODE_AMBILIGHT:  next = MODE_EFFECT;    break;
        case MODE_EFFECT:     next = MODE_SOLID;     break;
        case MODE_SOLID:      next = MODE_OFF;       break;
        case MODE_OFF:        next = MODE_AMBILIGHT; break;
        case MODE_AMBI_BLEND: next = MODE_AMBILIGHT; break;
        default:              next = MODE_AMBILIGHT; break;
      }
      appMode = next;
      resetFxState();
      if (appMode==MODE_SOLID) { fill_solid(leds,NUM_LEDS,solidColor); FastLED.show(); }
      if (appMode==MODE_OFF)   { fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show(); }
      saveSettings();
      Serial.printf("[BTN] Short press: mode -> %d\n", appMode);
    }
  }
}

// ================================================================
//  WIFI CONFIG HANDLERS (identical to phase5)
// ================================================================
void handleWiFiSetupPage() {
  int n = WiFi.scanNetworks();
  String opts = "";
  for (int i = 0; i < n; i++) {
    String esc = WiFi.SSID(i);
    esc.replace("\"", "&quot;");
    opts += "<option value=\"" + esc + "\">" + esc +
            " (" + String(WiFi.RSSI(i)) + " dBm)</option>";
  }
  WiFi.scanDelete();
  String h = "<!DOCTYPE html><html><head>";
  h += "<meta charset=UTF-8><meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<title>WiFi Settings</title><style>";
  h += "*{margin:0;padding:0;box-sizing:border-box}";
  h += "body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;flex-direction:column;align-items:center;padding:1.5rem}";
  h += ".card{background:#12161e;border:1px solid #1c2235;border-radius:14px;padding:1.4rem;width:100%;max-width:360px;margin-bottom:.8rem}";
  h += "h2{color:#00d4ff;font-size:1.1rem;margin-bottom:.4rem}";
  h += ".sub{color:#3a4260;font-size:.78rem;margin-bottom:1rem}";
  h += "label{display:block;font-size:.75rem;color:#5a6480;margin-bottom:.3rem;margin-top:.8rem}";
  h += "select,input[type=text],input[type=password]{width:100%;padding:.65rem .8rem;background:#0d1018;border:1px solid #1c2235;border-radius:8px;color:#e0e6f0;font-size:.85rem}";
  h += ".btn{margin-top:.8rem;width:100%;padding:.8rem;border-radius:9px;border:none;font-size:.88rem;font-weight:600;cursor:pointer}";
  h += ".save{background:#00d4ff;color:#000}.back{background:#12161e;color:#3a4260;border:1px solid #1c2235;margin-top:.4rem}";
  h += ".cur{background:#0d1a10;border:1px solid #1c2d1c;border-radius:8px;padding:.5rem .8rem;font-size:.8rem;color:#2dff7f;margin-bottom:.4rem}";
  h += "#manual{display:none}</style></head><body><div class=card>";
  h += "<h2>Change WiFi</h2>";
  if (WiFi.status()==WL_CONNECTED) {
    h += "<div class=cur>Currently: " + WiFi.SSID() + " (" + WiFi.localIP().toString() + ")</div>";
  }
  h += "<p class=sub>Device will reboot after saving.</p>";
  h += "<form method=POST action='/savewificfg'>";
  h += "<label>Select network</label>";
  h += "<select name=ssid id=sel onchange='chk()'><option value=''>-- choose --</option>";
  h += opts;
  h += "<option value='__manual__'>Other / type manually...</option></select>";
  h += "<div id=manual><label>Network name (SSID)</label>";
  h += "<input type=text name=ssid2 placeholder='Enter SSID'></div>";
  h += "<label>Password</label>";
  h += "<input type=password name=pass placeholder='Leave blank if open network'>";
  h += "<button class='btn save' type=submit>Save and Reboot</button></form>";
  h += "<button class='btn back' onclick=\"location.href='/'\">Cancel</button></div>";
  h += "<script>function chk(){var v=document.getElementById('sel').value;";
  h += "document.getElementById('manual').style.display=(v=='__manual__')?'block':'none';}</script>";
  h += "</body></html>";
  server.send(200, "text/html", h);
}

void handleSaveWiFiCfg() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  if (ssid == "__manual__") ssid = server.arg("ssid2");
  ssid.trim(); pass.trim();
  if (ssid.length() == 0) { server.send(400,"text/plain","SSID empty"); return; }
  String h = "<!DOCTYPE html><html><head><meta charset=UTF-8>";
  h += "<style>body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;align-items:center;justify-content:center;min-height:100vh;text-align:center;padding:2rem}";
  h += "h2{color:#00d4ff;margin-bottom:.5rem}.s{color:#5a6480;font-size:.85rem}</style></head><body>";
  h += "<div><h2>Saved!</h2><p class=s>Connecting to <b>" + ssid + "</b><br>";
  h += "Rebooting now... reconnect to your WiFi<br>then visit <b>myhometv.local</b></p></div></body></html>";
  server.send(200, "text/html", h);
  server.handleClient();
  delay(500);
  saveWiFiCreds(ssid.c_str(), pass.c_str());
  delay(300);
  ESP.restart();
}

void handleForgetWiFi() {
  forgetWiFiCreds();
  String h = "<!DOCTYPE html><html><head><meta charset=UTF-8>";
  h += "<style>body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;align-items:center;justify-content:center;min-height:100vh;text-align:center;padding:2rem}";
  h += "h2{color:#ff3e5e;margin-bottom:.5rem}.s{color:#5a6480;font-size:.85rem}</style></head><body>";
  h += "<div><h2>WiFi Forgotten</h2><p class=s>Rebooting into setup mode...<br>";
  h += "Connect to <b>MyHomeTV-Setup</b> WiFi<br>then visit <b>192.168.4.1</b></p></div></body></html>";
  server.send(200, "text/html", h);
  server.handleClient();
  delay(800);
  ESP.restart();
}

// ================================================================
//  SELF TEST (R/G/B sweep on boot)
// ================================================================
void selfTest() {
  for(int i=0;i<NUM_LEDS;i++){leds[i]=CRGB::Red;  FastLED.show();delay(12);}  delay(200);
  for(int i=0;i<NUM_LEDS;i++){leds[i]=CRGB::Green;FastLED.show();delay(12);}  delay(200);
  for(int i=0;i<NUM_LEDS;i++){leds[i]=CRGB::Blue; FastLED.show();delay(12);}  delay(200);
  fill_solid(leds,NUM_LEDS,CRGB::Black);FastLED.show();
}

// ================================================================
//  mDNS + WiFi WATCHDOG
// ================================================================
void startMDNS() {
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http","tcp",80);
    mdnsStarted = true;
    Serial.printf("[mDNS] http://%s.local\n", MDNS_NAME);
  }
}

void wifiWatchdog() {
  if (millis()-lastWiFiCheck < WIFI_CHECK_MS) return;
  lastWiFiCheck = millis();
  if (WiFi.status()==WL_CONNECTED) return;
  Serial.println("[WiFi] Dropped - reconnecting...");
  fill_solid(leds,NUM_LEDS,CRGB(180,80,0)); FastLED.show();
  WiFi.disconnect(); delay(500);
  WiFi.config(staticIP,gateway,subnet,dns);
  WiFi.begin(wifiSSID, wifiPassword);
  int n=0;
  while (WiFi.status()!=WL_CONNECTED && n<10) { delay(1000); n++; }
  if (WiFi.status()==WL_CONNECTED) {
    Serial.printf("[WiFi] Reconnected: %s\n", WiFi.localIP().toString().c_str());
    startMDNS(); ArduinoOTA.begin();
    fill_solid(leds,NUM_LEDS,CRGB::Green); FastLED.show(); delay(300);
  }
  if (appMode==MODE_SOLID) { fill_solid(leds,NUM_LEDS,solidColor); FastLED.show(); }
  else if (appMode==MODE_OFF) { fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show(); }
}

void setupWiFi() {
  if (!wifiConfigured) { startCaptivePortal(); return; }
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(FALLBACK_SSID, FALLBACK_PASS);
  fill_solid(leds,NUM_LEDS,CRGB(0,140,140)); FastLED.show(); delay(400);
  WiFi.config(staticIP,gateway,subnet,dns);
  WiFi.begin(wifiSSID, wifiPassword);
  int n=0;
  while (WiFi.status()!=WL_CONNECTED && n<40) {
    fill_solid(leds,NUM_LEDS,CRGB::Blue);  FastLED.show(); delay(220);
    fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show(); delay(220);
    n++;
  }
  if (WiFi.status()==WL_CONNECTED) {
    Serial.printf("[WiFi] Connected: %s\n", WiFi.localIP().toString().c_str());
    fill_solid(leds,NUM_LEDS,CRGB::Green); FastLED.show(); delay(600);
    startMDNS();
  } else {
    Serial.println("[WiFi] Failed - starting portal");
    fill_solid(leds,NUM_LEDS,CRGB::Red); FastLED.show(); delay(600);
    startCaptivePortal(); return;
  }
  fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show();
}

// ================================================================
//  OTA
// ================================================================
void setupOTA() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.setTimeout(30000);
  ArduinoOTA.onStart([](){
    otaBusy=true; server.stop(); esp_task_wdt_delete(NULL);
    fill_solid(leds,NUM_LEDS,CRGB::Purple); FastLED.show();
  });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t){
    int f=map(p,0,t,0,NUM_LEDS);
    for(int i=0;i<NUM_LEDS;i++) leds[i]=(i<f)?CRGB(90,0,220):CRGB(12,0,28);
    FastLED.show();
  });
  ArduinoOTA.onEnd([](){
    for(int i=0;i<3;i++){fill_solid(leds,NUM_LEDS,CRGB::White);FastLED.show();delay(140);fill_solid(leds,NUM_LEDS,CRGB::Black);FastLED.show();delay(140);}
  });
  ArduinoOTA.onError([](ota_error_t e){
    otaBusy=false; fill_solid(leds,NUM_LEDS,CRGB::Red); FastLED.show(); delay(1500);
    fill_solid(leds,NUM_LEDS,CRGB::Black); FastLED.show(); server.begin();
  });
  ArduinoOTA.begin();
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n== MyHomeTV Node B: LED Brain ==");
  setCpuFrequencyMhz(160);

  pinMode(BTN_PIN, INPUT_PULLUP);

  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear(); FastLED.show();

  selfTest();

  loadWiFiCreds();
  loadSettings();
  loadPresets();
  loadFav();
  FastLED.setBrightness(ledBrightness);

  setupWiFi();

  if (!inCaptivePortal) {
    lockEspNowChannel();
    initEspNow();
    setupOTA();

    server.on("/",           handleRoot);
    server.on("/mode",       handleMode);
    server.on("/fx",         handleFX);
    server.on("/fxcolor",    handleFXColor);
    server.on("/fxspeed",    handleFXSpeed);
    server.on("/solid",      handleSolid);
    server.on("/solidprev",  handleSolidPreview);
    server.on("/br",         handleBrightness);
    server.on("/speed",      handleSpeed);
    server.on("/blend",      handleBlend);
    server.on("/exp",        handleExposure);
    server.on("/sat",        handleSaturation);
    server.on("/con",        handleContrast);
    server.on("/blk",        handleBlack);
    server.on("/roi",        handleROIPage);
    server.on("/setroi",     handleSetROI);
    server.on("/resetroi",   handleResetROI);
    server.on("/savepreset", handleSavePreset);
    server.on("/loadpreset", handleLoadPreset);
    server.on("/delpreset",  handleDeletePreset);
    server.on("/setfav",     handleSetFav);
    server.on("/loadfav",    handleLoadFav);
    server.on("/resetled",   handleResetLED);
    server.on("/resetcam",   handleResetCam);
    server.on("/resetall",   handleResetAll);
    server.on("/savecfg",    handleSaveCfg);
    server.on("/camrot",     handleCamRotation);
    server.on("/quality",    handleQuality);
    server.on("/wifisetup",  handleWiFiSetupPage);
    server.on("/savewificfg",HTTP_POST, handleSaveWiFiCfg);
    server.on("/forgetwifi", handleForgetWiFi);
    server.onNotFound([](){server.send(404,"text/plain","404");});
    server.begin();

    Serial.println("[LEDS] Ready!");
    Serial.printf("[LEDS] http://%s.local  or  http://192.168.1.100\n", MDNS_NAME);
  }
}

// ================================================================
//  LOOP
// ================================================================
void loop() {
  if (inCaptivePortal) { portalServer.handleClient(); return; }

  ArduinoOTA.handle();

  // Sync settings to Node A from main loop (safe) after handshake
  if (pendingSync) {
    pendingSync = false;
    delay(200);  // give Node A's ESP-NOW stack time to settle after ACK
    syncSettingsToCAM();
  }

  if (!otaBusy) {
    handleButton();
    server.handleClient();
    wifiWatchdog();

    switch (appMode) {

      case MODE_AMBILIGHT:
        if (frameReady) {
          applyIncomingFrame(true);
          FastLED.show();
        }
        break;

      case MODE_EFFECT:
        runEffect();
        FastLED.show();
        break;

      case MODE_AMBI_BLEND:
        if (frameReady) applyIncomingFrame(false);
        runEffect();
        applyBlend();
        FastLED.show();
        break;

      case MODE_SOLID:
      case MODE_OFF:
      default:
        break;
    }
  }
  delay(2);
}
