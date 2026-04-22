/*
 * ================================================================
 *  MYHOMETV - NODE A: CAMERA  (ESP32-CAM AI Thinker)
 *  Split architecture - camera only node
 * ================================================================
 *
 *  WHAT THIS NODE DOES:
 *  - Captures frames from OV2640 camera
 *  - Processes RGB zones (224 LEDs worth of colour data)
 *  - Streams RGB via ESP-NOW to DevKit (Node B) in 3 packets/frame
 *  - Serves JPEG snapshot at http://myhometv-cam.local/snapshot
 *  - Receives settings commands from Node B (exposure, rotation, etc.)
 *  - OTA updates at hostname: myhometv-cam
 *
 *  WHAT THIS NODE DOES NOT DO:
 *  - Drive any LEDs (no FastLED)
 *  - Host the main web UI
 *  - Store app settings in NVS (receives them from Node B at boot)
 *
 *  BOARD:    AI Thinker ESP32-CAM
 *  LIBRARY:  esp_now (built-in), esp_camera (built-in)
 *  OTA:      myhometv-cam | password: ambient123
 *  SNAPSHOT: http://myhometv-cam.local/snapshot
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
#include "esp_camera.h"
#include "esp_task_wdt.h"

// ----------------------------------------------------------------
//  IDENTITY
// ----------------------------------------------------------------
#define SETUP_AP_SSID  "MyHomeTV-Cam-Setup"
#define SETUP_AP_PASS  ""
#define FALLBACK_SSID  "MyHomeTV-Cam"
#define FALLBACK_PASS  "ambient123"
const char* OTA_PASSWORD = "ambient123";
const char* OTA_HOSTNAME = "myhometv-cam";
const char* MDNS_NAME    = "myhometv-cam";

// Runtime WiFi credentials (loaded from NVS)
char wifiSSID[64]     = "";
char wifiPassword[64] = "";
bool wifiConfigured   = false;

IPAddress staticIP(192, 168, 1, 101);  // CAM gets .101, DevKit keeps .100
IPAddress gateway (192, 168, 1,   1);
IPAddress subnet  (255, 255, 255,  0);
IPAddress dns     (8,   8,   8,   8);

// ----------------------------------------------------------------
//  CAMERA PINS - AI Thinker ESP32-CAM (unchanged from phase5)
// ----------------------------------------------------------------
#define CAM_PIN_PWDN    32
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK     0
#define CAM_PIN_SIOD    26
#define CAM_PIN_SIOC    27
#define CAM_PIN_D7      35
#define CAM_PIN_D6      34
#define CAM_PIN_D5      39
#define CAM_PIN_D4      36
#define CAM_PIN_D3      21
#define CAM_PIN_D2      19
#define CAM_PIN_D1      18
#define CAM_PIN_D0       5
#define CAM_PIN_VSYNC   25
#define CAM_PIN_HREF    23
#define CAM_PIN_PCLK    22

// ----------------------------------------------------------------
//  OV2640 GREEN CHANNEL CORRECTION (identical to phase5)
// ----------------------------------------------------------------
#define CAM_R_GAIN  1.08f
#define CAM_G_GAIN  0.90f
#define CAM_B_GAIN  1.04f

// ----------------------------------------------------------------
//  LED COUNTS - used for processFrame() math only, no LEDs here
// ----------------------------------------------------------------
#define NUM_LEDS     224
#define LEDS_BOTTOM   72
#define LEDS_LEFT     40
#define LEDS_TOP      72
#define LEDS_RIGHT    40

// ----------------------------------------------------------------
//  DEFAULT CAMERA SETTINGS (Node B will override these via ESP-NOW)
// ----------------------------------------------------------------
#define DEF_SMOOTHING   4
#define DEF_EXPOSURE    250
#define DEF_SATURATION  20
#define DEF_CONTRAST    3
#define DEF_BLACKCUT    15
#define DEF_QUALITY     1

// ----------------------------------------------------------------
//  ESP-NOW PROTOCOL (must be identical in both Node A and Node B)
// ----------------------------------------------------------------
#define PKT_RGB_CHUNK   0xAB  // Node A -> Node B: frame chunk
#define PKT_CMD         0xCD  // Node B -> Node A: settings command
#define PKT_MAC_HELLO   0xBE  // Node A -> broadcast: discovery
#define PKT_MAC_ACK     0xBF  // Node B -> Node A:  handshake ack

#define CMD_EXPOSURE    0x01
#define CMD_SATURATION  0x02
#define CMD_CONTRAST    0x03
#define CMD_BLACKCUT    0x04
#define CMD_ROTATION    0x05
#define CMD_QUALITY     0x06
#define CMD_ROI         0x07
#define CMD_SMOOTHING   0x08

// RGB chunk layout: [PKT_RGB_CHUNK][frameId][chunkIdx][payLen][RGB bytes...]
// Chunk 0: LEDs 0-74   = 75 LEDs = 225 payload bytes, 229 total
// Chunk 1: LEDs 75-149 = 75 LEDs = 225 payload bytes, 229 total
// Chunk 2: LEDs 150-223= 74 LEDs = 222 payload bytes, 226 total
#define CHUNK0_START   0
#define CHUNK0_COUNT  75
#define CHUNK1_START  75
#define CHUNK1_COUNT  75
#define CHUNK2_START 150
#define CHUNK2_COUNT  74

// Command layout: [PKT_CMD][cmdId][val: 4 bytes little-endian]  = 6 bytes
// ROI layout:     [PKT_CMD][CMD_ROI][float_a: 4][float_b: 4][subIdx: 1] = 10 bytes

// ----------------------------------------------------------------
//  RUNTIME SETTINGS (received from Node B, applied immediately)
// ----------------------------------------------------------------
int   ambiQuality  = DEF_QUALITY;
int   camRotation  = 0;
int   exposureVal  = DEF_EXPOSURE;
int   sliderSat    = DEF_SATURATION;
float saturationVal= DEF_SATURATION / 10.0f;
int   contrastVal  = DEF_CONTRAST;
int   blackCut     = DEF_BLACKCUT;
float smoothingVal = DEF_SMOOTHING * 0.05f;
int   sampleStep   = 2;

float roi_x0 = 0.0f, roi_y0 = 0.0f;
float roi_x1 = 1.0f, roi_y1 = 1.0f;

// Smooth buffers for ambilight processing
float smoothR[NUM_LEDS];
float smoothG[NUM_LEDS];
float smoothB[NUM_LEDS];

// RGB output buffer: 672 bytes, packed R,G,B per LED
uint8_t rgbBuf[NUM_LEDS * 3];

// ----------------------------------------------------------------
//  RUNTIME STATE
// ----------------------------------------------------------------
bool  cameraOK    = false;
bool  camInJpeg   = false;
bool  otaBusy     = false;
bool  mdnsStarted = false;

// ----------------------------------------------------------------
//  ESP-NOW STATE
// ----------------------------------------------------------------
uint8_t nodeBMac[6]       = {0};
bool    peerRegistered    = false;
bool    handshakeDone     = false;
uint8_t frameCounter      = 0;
uint8_t broadcastMac[6]   = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
unsigned long lastHello   = 0;

// ----------------------------------------------------------------
//  WiFi WATCHDOG
// ----------------------------------------------------------------
#define WIFI_CHECK_MS 30000
unsigned long lastWiFiCheck = 0;

Preferences prefs;
WebServer camServer(80);
bool inCaptivePortal = false;
WebServer portalServer(80);

// ================================================================
//  WIFI CREDENTIALS (NVS)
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
  wifiSSID[0] = 0; wifiPassword[0] = 0;
  wifiConfigured = false;
}

// ================================================================
//  CAPTIVE PORTAL (identical logic to phase5, no LED calls)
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
  h += "<title>MyHomeTV Camera Setup</title><style>";
  h += "*{margin:0;padding:0;box-sizing:border-box}";
  h += "body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:100vh;padding:1.5rem}";
  h += ".card{background:#12161e;border:1px solid #1c2235;border-radius:14px;padding:1.4rem;width:100%;max-width:360px}";
  h += "h1{font-size:1.2rem;font-weight:700;margin-bottom:.2rem}h1 span{color:#00d4ff}";
  h += ".sub{color:#3a4260;font-size:.78rem;margin-bottom:1.2rem}";
  h += "label{display:block;font-size:.75rem;color:#5a6480;margin-bottom:.3rem;margin-top:.8rem}";
  h += "select,input[type=text],input[type=password]{width:100%;padding:.65rem .8rem;background:#0d1018;border:1px solid #1c2235;border-radius:8px;color:#e0e6f0;font-size:.85rem}";
  h += "select:focus,input:focus{outline:none;border-color:#00d4ff}";
  h += ".btn{margin-top:1.2rem;width:100%;padding:.85rem;border-radius:9px;border:none;background:#00d4ff;color:#000;font-size:.9rem;font-weight:700;cursor:pointer}";
  h += ".note{margin-top:.8rem;font-size:.7rem;color:#2a3350;text-align:center}";
  h += "#manual{display:none}</style></head><body><div class=card>";
  h += "<h1>MyHome<span>TV</span> Camera</h1>";
  h += "<p class=sub>Connect camera node to your home WiFi</p>";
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
  h += "<p class=note>Device will reboot. Then visit myhometv-cam.local</p>";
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
  if (ssid.length() == 0) { portalServer.send(400, "text/plain", "SSID cannot be empty"); return; }

  String h = "<!DOCTYPE html><html><head><meta charset=UTF-8>";
  h += "<style>body{background:#0a0c10;color:#e0e6f0;font-family:system-ui;display:flex;align-items:center;justify-content:center;min-height:100vh;text-align:center;padding:2rem}";
  h += "h2{color:#00d4ff;margin-bottom:.5rem}.sub{color:#5a6480;font-size:.85rem}</style></head><body>";
  h += "<div><h2>Connecting...</h2>";
  h += "<p class=sub>Saved credentials for <b>" + ssid + "</b><br>";
  h += "Device is rebooting. Visit <b>http://myhometv-cam.local</b></p></div></body></html>";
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
  Serial.println("[PORTAL] Starting: MyHomeTV-Cam-Setup");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(SETUP_AP_SSID, SETUP_AP_PASS);
  delay(300);
  Serial.printf("[PORTAL] IP: %s\n", WiFi.softAPIP().toString().c_str());
  portalServer.on("/", handlePortalRoot);
  portalServer.on("/savewifi", HTTP_POST, handlePortalSave);
  portalServer.onNotFound(handlePortalNotFound);
  portalServer.begin();
}

// ================================================================
//  CAMERA INIT & SETTINGS (identical to phase5)
// ================================================================
void applyCameraSettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  s->set_exposure_ctrl(s, 0);
  s->set_aec2(s, 0);
  s->set_aec_value(s, exposureVal);
  s->set_gain_ctrl(s, 0);
  s->set_agc_gain(s, 2);
  s->set_whitebal(s, 0);
  s->set_awb_gain(s, 0);
  s->set_wb_mode(s, 0);
  s->set_raw_gma(s, 1);
  s->set_lenc(s, 1);
  s->set_hmirror(s, 0);
  s->set_vflip(s, 0);
  s->set_brightness(s, -1);
  s->set_contrast(s, contrastVal - 2);
  s->set_saturation(s, 2);
  s->set_sharpness(s, 1);
  s->set_denoise(s, 1);
}

bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0=CAM_PIN_D0; config.pin_d1=CAM_PIN_D1;
  config.pin_d2=CAM_PIN_D2; config.pin_d3=CAM_PIN_D3;
  config.pin_d4=CAM_PIN_D4; config.pin_d5=CAM_PIN_D5;
  config.pin_d6=CAM_PIN_D6; config.pin_d7=CAM_PIN_D7;
  config.pin_xclk=CAM_PIN_XCLK; config.pin_pclk=CAM_PIN_PCLK;
  config.pin_vsync=CAM_PIN_VSYNC; config.pin_href=CAM_PIN_HREF;
  config.pin_sscb_sda=CAM_PIN_SIOD; config.pin_sscb_scl=CAM_PIN_SIOC;
  config.pin_pwdn=CAM_PIN_PWDN; config.pin_reset=CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 10;
  config.fb_count     = 1;
  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("[CAM] Init FAILED");
    return false;
  }
  applyCameraSettings();
  camInJpeg = false;
  Serial.println("[CAM] Init OK");
  return true;
}

void applyQualityMode() {
  esp_camera_deinit();
  delay(40);
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0; config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0=CAM_PIN_D0; config.pin_d1=CAM_PIN_D1;
  config.pin_d2=CAM_PIN_D2; config.pin_d3=CAM_PIN_D3;
  config.pin_d4=CAM_PIN_D4; config.pin_d5=CAM_PIN_D5;
  config.pin_d6=CAM_PIN_D6; config.pin_d7=CAM_PIN_D7;
  config.pin_xclk=CAM_PIN_XCLK; config.pin_pclk=CAM_PIN_PCLK;
  config.pin_vsync=CAM_PIN_VSYNC; config.pin_href=CAM_PIN_HREF;
  config.pin_sscb_sda=CAM_PIN_SIOD; config.pin_sscb_scl=CAM_PIN_SIOC;
  config.pin_pwdn=CAM_PIN_PWDN; config.pin_reset=CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.jpeg_quality = 10;
  config.fb_count     = 1;
  if (ambiQuality == 0) {
    config.frame_size = FRAMESIZE_QVGA; sampleStep = 3;
  } else {
    config.frame_size = FRAMESIZE_VGA;
    sampleStep = (ambiQuality == 2) ? 1 : 2;
  }
  if (esp_camera_init(&config) == ESP_OK) {
    applyCameraSettings(); cameraOK = true;
  } else {
    config.frame_size = FRAMESIZE_QVGA; sampleStep = 3; ambiQuality = 0;
    if (esp_camera_init(&config) == ESP_OK) { applyCameraSettings(); cameraOK = true; }
    else { cameraOK = false; }
  }
  camInJpeg = false;
  Serial.printf("[CAM] Quality %d: %s step=%d\n", ambiQuality,
    ambiQuality == 0 ? "QVGA" : "VGA", sampleStep);
}

void restoreCameraRGB565() {
  applyQualityMode();
  camInJpeg = false;
}

// ================================================================
//  SNAPSHOT HANDLER (identical to phase5, served from mini webserver)
// ================================================================
void handleSnapshot() {
  esp_camera_deinit();
  delay(50);
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0; config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0=CAM_PIN_D0; config.pin_d1=CAM_PIN_D1;
  config.pin_d2=CAM_PIN_D2; config.pin_d3=CAM_PIN_D3;
  config.pin_d4=CAM_PIN_D4; config.pin_d5=CAM_PIN_D5;
  config.pin_d6=CAM_PIN_D6; config.pin_d7=CAM_PIN_D7;
  config.pin_xclk=CAM_PIN_XCLK; config.pin_pclk=CAM_PIN_PCLK;
  config.pin_vsync=CAM_PIN_VSYNC; config.pin_href=CAM_PIN_HREF;
  config.pin_sscb_sda=CAM_PIN_SIOD; config.pin_sscb_scl=CAM_PIN_SIOC;
  config.pin_pwdn=CAM_PIN_PWDN; config.pin_reset=CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_SVGA;
  config.jpeg_quality = 12;
  config.fb_count     = 1;
  if (esp_camera_init(&config) != ESP_OK) {
    camServer.send(500, "text/plain", "Camera init failed");
    restoreCameraRGB565(); return;
  }
  camInJpeg = true;
  for (int i = 0; i < 3; i++) {
    camera_fb_t* d = esp_camera_fb_get();
    if (d) esp_camera_fb_return(d);
    delay(60);
  }
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    camServer.send(500, "text/plain", "Capture failed");
    restoreCameraRGB565(); return;
  }
  size_t jpegLen = fb->len;
  uint8_t* jpegBuf = (uint8_t*)malloc(jpegLen);
  if (!jpegBuf) {
    esp_camera_fb_return(fb);
    camServer.send(500, "text/plain", "Out of memory");
    restoreCameraRGB565(); return;
  }
  memcpy(jpegBuf, fb->buf, jpegLen);
  esp_camera_fb_return(fb);
  restoreCameraRGB565();
  camServer.sendHeader("Cache-Control", "no-cache, no-store");
  camServer.sendHeader("Access-Control-Allow-Origin", "*");
  camServer.send_P(200, "image/jpeg", (const char*)jpegBuf, jpegLen);
  free(jpegBuf);
}

// ================================================================
//  SATURATION BOOST (identical to phase5)
// ================================================================
CRGB boostSaturation(CRGB in, float sat) {
  if (sat <= 1.0f) return in;
  uint8_t cmax = max(in.r, max(in.g, in.b));
  uint8_t cmin = min(in.r, min(in.g, in.b));
  if ((cmax - cmin) < 30 && cmax > 160) return in;
  if (cmax == 0) return in;
  float r=in.r/255.0f, g=in.g/255.0f, b=in.b/255.0f;
  float delta=(cmax-cmin)/255.0f;
  float v=cmax/255.0f;
  float s=delta/v;
  float h;
  if      (in.r==cmax) h=60.0f*fmod((g-b)/delta,6.0f);
  else if (in.g==cmax) h=60.0f*((b-r)/delta+2.0f);
  else                 h=60.0f*((r-g)/delta+4.0f);
  if (h<0) h+=360.0f;
  s=min(s*sat, 1.0f);
  float c=v*s, x=c*(1.0f-fabs(fmod(h/60.0f,2.0f)-1.0f)), m=v-c;
  float ro,go,bo;
  if      (h<60)  {ro=c;go=x;bo=0;}
  else if (h<120) {ro=x;go=c;bo=0;}
  else if (h<180) {ro=0;go=c;bo=x;}
  else if (h<240) {ro=0;go=x;bo=c;}
  else if (h<300) {ro=x;go=0;bo=c;}
  else            {ro=c;go=0;bo=x;}
  return CRGB(
    (uint8_t)constrain((ro+m)*255,0,255),
    (uint8_t)constrain((go+m)*255,0,255),
    (uint8_t)constrain((bo+m)*255,0,255));
}

// ================================================================
//  SAMPLE ZONE (identical to phase5)
// ================================================================
CRGB sampleZone(uint8_t* buf, int W, int H, int x0, int y0, int x1, int y1) {
  long r=0, g=0, b=0, n=0;
  int step = sampleStep;
  x0=max(0,x0); y0=max(0,y0); x1=min(W-1,x1); y1=min(H-1,y1);
  for (int y=y0; y<=y1; y+=step)
    for (int x=x0; x<=x1; x+=step) {
      int idx=(y*W+x)*2;
      uint16_t px=((uint16_t)buf[idx]<<8)|buf[idx+1];
      r+=((px>>11)&0x1F)*8;
      g+=((px>>5) &0x3F)*4;
      b+=( px     &0x1F)*8;
      n++;
    }
  if (n==0) return CRGB::Black;
  uint8_t cr = (uint8_t)constrain((r/n) * CAM_R_GAIN, 0, 255);
  uint8_t cg = (uint8_t)constrain((g/n) * CAM_G_GAIN, 0, 255);
  uint8_t cb = (uint8_t)constrain((b/n) * CAM_B_GAIN, 0, 255);
  CRGB raw(cr, cg, cb);
  if (max(raw.r,max(raw.g,raw.b)) < blackCut) return CRGB::Black;
  return boostSaturation(raw, saturationVal);
}

// ================================================================
//  PROCESS FRAME -> writes to rgbBuf instead of leds[]
//  Identical rotation logic to phase5.
//  Only the final output loop changes: writes rgbBuf, not leds[].
// ================================================================
void processFrameToBuffer(camera_fb_t* fb) {
  int W=fb->width, H=fb->height;
  uint8_t* buf=fb->buf;

  int rx0=(int)(roi_x0*W), ry0=(int)(roi_y0*H);
  int rx1=(int)(roi_x1*W), ry1=(int)(roi_y1*H);
  int rW=rx1-rx0, rH=ry1-ry0;
  int edgeW=max(4,(int)(rW*0.15f));
  int edgeH=max(4,(int)(rH*0.15f));
  int offset=0;

  switch (camRotation) {
    default:
    case 0:
    {
      for (int i=0; i<LEDS_BOTTOM; i++) {
        int x0=rx0+(i*rW)/LEDS_BOTTOM, x1=rx0+((i+1)*rW)/LEDS_BOTTOM-1;
        CRGB c=sampleZone(buf,W,H,x0,ry1-edgeH,x1,ry1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_BOTTOM;
      for (int i=0; i<LEDS_LEFT; i++) {
        int y0=ry1-((i+1)*rH)/LEDS_LEFT, y1=ry1-(i*rH)/LEDS_LEFT-1;
        CRGB c=sampleZone(buf,W,H,rx0,y0,rx0+edgeW,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_LEFT;
      for (int i=0; i<LEDS_TOP; i++) {
        int x0=rx1-((i+1)*rW)/LEDS_TOP, x1=rx1-(i*rW)/LEDS_TOP-1;
        CRGB c=sampleZone(buf,W,H,x0,ry0,x1,ry0+edgeH);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_TOP;
      for (int i=0; i<LEDS_RIGHT; i++) {
        int y0=ry0+(i*rH)/LEDS_RIGHT, y1=ry0+((i+1)*rH)/LEDS_RIGHT-1;
        CRGB c=sampleZone(buf,W,H,rx1-edgeW,y0,rx1,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      }
      break;
    }
    case 1:
    {
      for (int i=0; i<LEDS_BOTTOM; i++) {
        int y0=ry0+(i*rH)/LEDS_BOTTOM, y1=ry0+((i+1)*rH)/LEDS_BOTTOM-1;
        CRGB c=sampleZone(buf,W,H,rx0,y0,rx0+edgeW,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_BOTTOM;
      for (int i=0; i<LEDS_LEFT; i++) {
        int x0=rx1-((i+1)*rW)/LEDS_LEFT, x1=rx1-(i*rW)/LEDS_LEFT-1;
        CRGB c=sampleZone(buf,W,H,x0,ry0,x1,ry0+edgeH);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_LEFT;
      for (int i=0; i<LEDS_TOP; i++) {
        int y0=ry1-((i+1)*rH)/LEDS_TOP, y1=ry1-(i*rH)/LEDS_TOP-1;
        CRGB c=sampleZone(buf,W,H,rx1-edgeW,y0,rx1,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_TOP;
      for (int i=0; i<LEDS_RIGHT; i++) {
        int x0=rx0+(i*rW)/LEDS_RIGHT, x1=rx0+((i+1)*rW)/LEDS_RIGHT-1;
        CRGB c=sampleZone(buf,W,H,x0,ry1-edgeH,x1,ry1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      }
      break;
    }
    case 2:
    {
      for (int i=0; i<LEDS_BOTTOM; i++) {
        int x0=rx1-((i+1)*rW)/LEDS_BOTTOM, x1=rx1-(i*rW)/LEDS_BOTTOM-1;
        CRGB c=sampleZone(buf,W,H,x0,ry0,x1,ry0+edgeH);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_BOTTOM;
      for (int i=0; i<LEDS_LEFT; i++) {
        int y0=ry0+(i*rH)/LEDS_LEFT, y1=ry0+((i+1)*rH)/LEDS_LEFT-1;
        CRGB c=sampleZone(buf,W,H,rx1-edgeW,y0,rx1,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_LEFT;
      for (int i=0; i<LEDS_TOP; i++) {
        int x0=rx0+(i*rW)/LEDS_TOP, x1=rx0+((i+1)*rW)/LEDS_TOP-1;
        CRGB c=sampleZone(buf,W,H,x0,ry1-edgeH,x1,ry1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_TOP;
      for (int i=0; i<LEDS_RIGHT; i++) {
        int y0=ry1-((i+1)*rH)/LEDS_RIGHT, y1=ry1-(i*rH)/LEDS_RIGHT-1;
        CRGB c=sampleZone(buf,W,H,rx0,y0,rx0+edgeW,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      }
      break;
    }
    case 3:
    {
      for (int i=0; i<LEDS_BOTTOM; i++) {
        int y0=ry1-((i+1)*rH)/LEDS_BOTTOM, y1=ry1-(i*rH)/LEDS_BOTTOM-1;
        CRGB c=sampleZone(buf,W,H,rx1-edgeW,y0,rx1,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_BOTTOM;
      for (int i=0; i<LEDS_LEFT; i++) {
        int x0=rx0+(i*rW)/LEDS_LEFT, x1=rx0+((i+1)*rW)/LEDS_LEFT-1;
        CRGB c=sampleZone(buf,W,H,x0,ry1-edgeH,x1,ry1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_LEFT;
      for (int i=0; i<LEDS_TOP; i++) {
        int y0=ry0+(i*rH)/LEDS_TOP, y1=ry0+((i+1)*rH)/LEDS_TOP-1;
        CRGB c=sampleZone(buf,W,H,rx0,y0,rx0+edgeW,y1);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      } offset+=LEDS_TOP;
      for (int i=0; i<LEDS_RIGHT; i++) {
        int x0=rx1-((i+1)*rW)/LEDS_RIGHT, x1=rx1-(i*rW)/LEDS_RIGHT-1;
        CRGB c=sampleZone(buf,W,H,x0,ry0,x1,ry0+edgeH);
        smoothR[offset+i]+=(c.r-smoothR[offset+i])*smoothingVal;
        smoothG[offset+i]+=(c.g-smoothG[offset+i])*smoothingVal;
        smoothB[offset+i]+=(c.b-smoothB[offset+i])*smoothingVal;
      }
      break;
    }
  }

  // Pack smooth buffers into rgbBuf (replaces leds[] write in phase5)
  for (int i = 0; i < NUM_LEDS; i++) {
    rgbBuf[i*3]   = (uint8_t)constrain(smoothR[i], 0, 255);
    rgbBuf[i*3+1] = (uint8_t)constrain(smoothG[i], 0, 255);
    rgbBuf[i*3+2] = (uint8_t)constrain(smoothB[i], 0, 255);
  }
}

// ================================================================
//  ESP-NOW
// ================================================================
void lockEspNowChannel() {
  uint8_t ch = WiFi.channel();
  if (ch == 0) ch = 1;
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  Serial.printf("[ESPNOW] Locked to WiFi channel %d\n", ch);
}

void registerPeer(const uint8_t* mac) {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WiFi.channel();
  peer.encrypt  = false;
  if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);
  esp_now_add_peer(&peer);
  memcpy(nodeBMac, mac, 6);
  peerRegistered = true;
  Serial.printf("[ESPNOW] Node B registered: %02X:%02X:%02X:%02X:%02X:%02X\n",
    mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
}

void sendChunk(uint8_t chunkIdx, int startLed, int count) {
  uint8_t pkt[4 + count * 3];
  pkt[0] = PKT_RGB_CHUNK;
  pkt[1] = frameCounter;
  pkt[2] = chunkIdx;
  pkt[3] = (uint8_t)(count * 3);
  memcpy(pkt + 4, rgbBuf + startLed * 3, count * 3);
  esp_now_send(nodeBMac, pkt, sizeof(pkt));
}

void sendHello() {
  uint8_t myMac[6];
  esp_wifi_get_mac(WIFI_IF_STA, myMac);
  uint8_t pkt[7];
  pkt[0] = PKT_MAC_HELLO;
  memcpy(pkt + 1, myMac, 6);
  esp_now_send(broadcastMac, pkt, 7);
}

// Receive callback: handles ACK from Node B and settings commands
void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len < 1) return;

  // Handshake ACK from Node B
  if (data[0] == PKT_MAC_ACK && !handshakeDone) {
    registerPeer(info->src_addr);
    handshakeDone = true;
    Serial.println("[ESPNOW] Handshake complete with Node B");
    return;
  }

  // Settings command from Node B — minimum 6 bytes: [PKT_CMD][cmdId][val:4]
  if (data[0] != PKT_CMD || len < 6) return;

  // ROI is 10 bytes: [PKT_CMD][CMD_ROI][float_a:4][float_b:4][subIdx:1]
  if (data[1] == CMD_ROI && len >= 10) {
    float a, b;
    memcpy(&a, data + 2, 4);
    memcpy(&b, data + 6, 4);
    uint8_t sub = data[9];
    if (sub == 0) { roi_x0 = a; roi_y0 = b; }
    else           { roi_x1 = a; roi_y1 = b; }
    Serial.printf("[CAM] ROI sub%d: %.3f %.3f\n", sub, a, b);
    return;
  }

  // All other commands are 6 bytes with a single int32 value
  int32_t val;
  memcpy(&val, data + 2, 4);
  switch (data[1]) {
    case CMD_EXPOSURE:
      exposureVal = (int)val;
      { sensor_t* s = esp_camera_sensor_get();
        if (s) s->set_aec_value(s, exposureVal); }
      Serial.printf("[CAM] Exposure -> %d\n", exposureVal);
      break;
    case CMD_SATURATION:
      sliderSat     = (int)val;
      saturationVal = sliderSat / 10.0f;
      Serial.printf("[CAM] Saturation -> %d (%.1fx)\n", sliderSat, saturationVal);
      break;
    case CMD_CONTRAST:
      contrastVal = (int)val;
      { sensor_t* s = esp_camera_sensor_get();
        if (s) s->set_contrast(s, contrastVal - 2); }
      Serial.printf("[CAM] Contrast -> %d\n", contrastVal);
      break;
    case CMD_BLACKCUT:
      blackCut = (int)val;
      Serial.printf("[CAM] BlackCut -> %d\n", blackCut);
      break;
    case CMD_ROTATION:
      camRotation = constrain((int)val, 0, 3);
      for (int i=0; i<NUM_LEDS; i++) { smoothR[i]=0; smoothG[i]=0; smoothB[i]=0; }
      Serial.printf("[CAM] Rotation -> %d\n", camRotation);
      break;
    case CMD_QUALITY:
      ambiQuality = constrain((int)val, 0, 2);
      for (int i=0; i<NUM_LEDS; i++) { smoothR[i]=0; smoothG[i]=0; smoothB[i]=0; }
      applyQualityMode();
      Serial.printf("[CAM] Quality -> %d\n", ambiQuality);
      break;
    case CMD_SMOOTHING:
      smoothingVal = val / 100.0f;
      Serial.printf("[CAM] Smoothing -> %.2f\n", smoothingVal);
      break;
    default:
      Serial.printf("[CAM] Unknown CMD 0x%02X\n", data[1]);
      break;
  }
}

void initEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESPNOW] Init FAILED");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);
  // Register broadcast peer for hello packets
  esp_now_peer_info_t bcast = {};
  memcpy(bcast.peer_addr, broadcastMac, 6);
  bcast.channel = WiFi.channel();
  bcast.encrypt  = false;
  esp_now_add_peer(&bcast);
  Serial.println("[ESPNOW] Init OK, starting handshake");
}

void runHandshake() {
  if (handshakeDone) return;
  if (millis() - lastHello > 2000) {
    lastHello = millis();
    sendHello();
    Serial.println("[ESPNOW] Hello broadcast...");
  }
}

// ================================================================
//  WIFI SETUP
// ================================================================
void startMDNS() {
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    mdnsStarted = true;
    Serial.printf("[mDNS] http://%s.local\n", MDNS_NAME);
  }
}

void wifiWatchdog() {
  if (millis() - lastWiFiCheck < WIFI_CHECK_MS) return;
  lastWiFiCheck = millis();
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.println("[WiFi] Dropped - reconnecting...");
  WiFi.disconnect(); delay(500);
  WiFi.config(staticIP, gateway, subnet, dns);
  WiFi.begin(wifiSSID, wifiPassword);
  int n = 0;
  while (WiFi.status() != WL_CONNECTED && n < 10) { delay(1000); n++; }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] Reconnected: %s\n", WiFi.localIP().toString().c_str());
    startMDNS(); ArduinoOTA.begin();
  }
}

void setupWiFi() {
  if (!wifiConfigured) {
    startCaptivePortal();
    return;
  }
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(FALLBACK_SSID, FALLBACK_PASS);
  WiFi.config(staticIP, gateway, subnet, dns);
  WiFi.begin(wifiSSID, wifiPassword);
  int n = 0;
  while (WiFi.status() != WL_CONNECTED && n < 40) { delay(220); n++; }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] Connected: %s\n", WiFi.localIP().toString().c_str());
    startMDNS();
  } else {
    Serial.println("[WiFi] Failed - starting portal");
    startCaptivePortal();
  }
}

// ================================================================
//  OTA
// ================================================================
void setupOTA() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.setTimeout(30000);
  ArduinoOTA.onStart([](){
    otaBusy = true; camServer.stop(); esp_task_wdt_delete(NULL);
  });
  ArduinoOTA.onEnd([](){
    delay(200);
  });
  ArduinoOTA.onError([](ota_error_t e){
    otaBusy = false; camServer.begin();
  });
  ArduinoOTA.begin();
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\n== MyHomeTV Node A: Camera ==");
  setCpuFrequencyMhz(160);

  for (int i = 0; i < NUM_LEDS; i++) { smoothR[i]=0; smoothG[i]=0; smoothB[i]=0; }

  loadWiFiCreds();

  cameraOK = initCamera();
  if (cameraOK) applyQualityMode();

  setupWiFi();

  if (!inCaptivePortal) {
    lockEspNowChannel();
    initEspNow();
    setupOTA();

    camServer.on("/snapshot", handleSnapshot);
    camServer.on("/", [](){
      camServer.send(200, "text/plain",
        "MyHomeTV Camera Node\n"
        "Snapshot: http://myhometv-cam.local/snapshot\n"
        "OTA:      myhometv-cam | ambient123\n"
        "Camera:   " + String(cameraOK ? "OK" : "FAILED") + "\n"
        "Peer:     " + String(handshakeDone ? "Linked to DevKit" : "Waiting..."));
    });
    camServer.onNotFound([](){
      camServer.send(404, "text/plain", "404");
    });
    camServer.begin();
    Serial.printf("[CAM] Ready: http://%s.local/snapshot\n", MDNS_NAME);
  }
}

// ================================================================
//  LOOP
// ================================================================
unsigned long lastStatPrint = 0;
uint32_t framesSent = 0;

void loop() {
  if (inCaptivePortal) {
    portalServer.handleClient();
    return;
  }

  ArduinoOTA.handle();

  if (!otaBusy) {
    camServer.handleClient();
    wifiWatchdog();
    runHandshake();

    if (cameraOK && !camInJpeg && handshakeDone) {
      camera_fb_t* fb = esp_camera_fb_get();
      if (fb) {
        processFrameToBuffer(fb);
        esp_camera_fb_return(fb);

        // Send 3 chunks back-to-back with brief gap between each
        sendChunk(0, CHUNK0_START, CHUNK0_COUNT);
        delayMicroseconds(500);
        sendChunk(1, CHUNK1_START, CHUNK1_COUNT);
        delayMicroseconds(500);
        sendChunk(2, CHUNK2_START, CHUNK2_COUNT);
        frameCounter++;
        framesSent++;
      }
    }

    // Print frame rate and first LED colour every 5 seconds for diagnostics
    if (millis() - lastStatPrint > 5000) {
      lastStatPrint = millis();
      Serial.printf("[CAM] Frames sent: %u | LED0 RGB: %d,%d,%d | blackCut: %d\n",
        framesSent,
        rgbBuf[0], rgbBuf[1], rgbBuf[2],
        blackCut);
      framesSent = 0;
    }
  }
  delay(2);
}
