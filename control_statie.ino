#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <time.h>
#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <radio.h>
#include <SI4703.h>
#include <SI47xx.h>
#include <RDSParser.h>
#include <Preferences.h>
// NOTE: display is driven by Adafruit_ST7789 (pins TFT_CS/TFT_DC/TFT_RST below).
// TFT_eSPI is intentionally NOT included: it was unused and its User_Setup.h injected
// conflicting pin macros (TFT_DC=2, TOUCH_CS=33, HSPI 12/13/14).
#include <XPT2046_Touchscreen.h>
#include <RTClib.h>
#include <TDA7439.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <IRremote.h> // Add this at the top if not already present
#include <Adafruit_MCP23X17.h>
#if defined(ARDUINO_ARCH_ESP32)
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#endif

// Loop watchdog timeout (seconds). See end of setup().
#define LOOP_WDT_TIMEOUT_S 60

// Network watchdog: reboot after this long without WiFi, and only while in standby
// (see maintainWiFiConnection). Audio and the display keep working without network.
#define WIFI_DOWN_REBOOT_MS (10UL * 60UL * 1000UL)

// WebServer serves ONE connection at a time and waits up to HTTP_MAX_DATA_WAIT (5 s) for a
// client to send its request. Browsers open idle "preconnect" sockets that never send anything,
// so every such socket froze the whole Web UI for ~5 s (measured: 98 ms -> 4933 ms).
// This subclass drops a connection that sent nothing for WEB_IDLE_DROP_MS; the browser simply
// opens a new one when it actually needs it. The library itself is not modified.
#define WEB_IDLE_DROP_MS 300
class FastWebServer : public WebServer {
public:
  explicit FastWebServer(int port) : WebServer(port) {}
  void handleClient() override {
    if (_currentStatus == HC_WAIT_READ && _currentClient && !_currentClient.available() &&
        millis() - _statusChange > WEB_IDLE_DROP_MS) {
      _currentClient.stop();
      _currentClient = WiFiClient();
      _currentStatus = HC_NONE;
    }
    WebServer::handleClient();
  }
  // TCP_NODELAY for every accepted connection (applied by WiFiServer on accept). With Nagle on,
  // each segment waited for Windows' delayed ACK (~140 ms/segment => 40 KB page in ~3.9 s).
  void enableNoDelay() { _server.setNoDelay(true); }
};

// Debug logging can make WebUI feel sluggish (Serial can block).
// Set to 1 only while diagnosing.
#ifndef DEBUG_SERIAL_LOGS
#define DEBUG_SERIAL_LOGS 0
#endif

// PC bridge polling can be frequent; keep its Serial logs off by default.
// Turn on only while debugging PC bridge networking.
#ifndef DEBUG_PC_BRIDGE_SERIAL
#define DEBUG_PC_BRIDGE_SERIAL 0
#endif

// 1 = PC /state polling in FreeRTOS task (recommended; avoids long HTTP in loop contending with WebServer WiFi).
// 0 = poll from main loop via tickSourceTransitionsAndBridgeIo() (debug only; can add multi-second /api/v2 lag).
#ifndef ENABLE_PC_BRIDGE_POLLING
#define ENABLE_PC_BRIDGE_POLLING 1  // task-based: blocking HTTP in loop() froze the UI/VU ~1x/s
#endif

// USB Serial: la runtime, printf-urile pot bloca loop-ul dacă bufferul e plin și încetinesc Web UI-ul.
// Păstrăm loguri utile la boot: setup(), connectToWiFi(), initRpiSerial, scanI2CBus, test TDA7439, OTA callbacks.
// Web UI: POST-uri scurte; starea se reîncarcă cu refreshState (un singur GET în zbor, coalesce) + kickSync după mutații
// (EQ/volum/frecvență se aplică în loop, nu în handler HTTP — altfel UI „nu se actualizează” fără refresh).

#define TDA7439_ADDRESS 0x44

// Web UI server/task enable.
#define ENABLE_WEBUI 1

// WiFi / mDNS / OTA / NTP-over-WiFi. Set to 0 only for temporary RF-isolation test.
#ifndef ENABLE_WIFI
#define ENABLE_WIFI 1
#endif

// PC-only mode: disable all Raspberry/Moode UART bridge work.
// Useful when diagnosing sluggish WebUI / foobar bridge issues.
#ifndef PC_ONLY_FOOBAR
#define PC_ONLY_FOOBAR 0
#endif

// Forward declarations
class FMRadioController;
void showTime();
void drawsetScreen();
void showTime();  // redraw time/date on top
void checkTouch();
void testTDA7439Comms();
bool reinitSI4703();
bool resetSI4703Hardware();
void initI2CBus();
void i2cBusRecover();
static void bootEnterStandbyAtEnd();
void refreshI2cPresence();
bool tryExitStandby();
void enterStandby(bool bootEntry = false);
void exitStandby();
void showtimestandBy();
bool syncRTCWithNTP();
bool syncRTCWithNTPRetries();
void maintainWiFiConnection();
void setTDA7439Balance(int8_t bal);
void initRpiSerial();
void pollRpiSerial();
bool sendRpiCommand(const char *cmd);
void processRpiLine(const char *line);
static void setRpiUartEnabled(bool enabled);
void updateRpiTitleTicker(bool forceRedraw);
void updateRpiTransportPlayIcon(bool forceRedraw);
void updateRpiPlayIndicator(bool forceRedraw);
void updatePcPlayIndicator(bool forceRedraw);
bool sendPcCommand(const char *cmd);
void pollPcBridge();
void processPcStatLine(const char *line);
void updatePcNowPlayingUi(bool forceRedraw);
void updatePcArtistTicker(bool forceRedraw);
void drawSourceBadge(const char *name, const char *state, bool online, int maxW, bool force);
void vuBegin();
void vuTick();
void vuInvalidate();
bool vuHandleTouch(int x, int y);
void setPcAnalogUi(bool enabled, bool persistPrefs = true);
void handlePc();
extern bool standbyState;
extern bool rpiBridgeArmed;

// Standby control pins
#define POWER_INDICATOR_PIN 33  // OUTPUT: always HIGH — audio PSU enable (standby = TDA mute only, never cuts rail)
#define STANDBY_CTRL_PIN 32     // GPIO button to toggle standby
#define RADIO_LED_PIN 17        // OUTPUT: HIGH = FM radio active, LOW = radio off
#define STANDBY_DEBOUNCE_MS 50  // Debounce interval (ms)
#define RPI_SERIAL_RX_PIN 25    // ESP32 RX <- Raspberry TX
#define RPI_SERIAL_TX_PIN 27    // ESP32 TX -> Raspberry RX
#define RPI_SERIAL_BAUD 115200
// Transport touch uses mappedX directly (same coords as top source bar). Do not apply X offset.

// Windows / foobar2000 bridge (LAN).
// Expected to be a small HTTP server running on the PC.
static const char *PC_BRIDGE_HOST = "192.168.7.77"; // set to your PC IP
static const uint16_t PC_BRIDGE_PORT = 8765;
// Too small timeouts can cause intermittent -11 (connect fail) during brief WiFi/PC stalls.
static const uint16_t PC_BRIDGE_TIMEOUT_MS = 800;

// PC audio routing:
// - PCA: PC audio via XMOS/USB path (current setup: keep TDA input same as Raspberry)
// - PCD: PC audio "analog" path (legacy PC input on TDA7439)
//
// If you wire a hardware mux/relay, set PC_AUDIO_SEL_PIN to the GPIO that selects XMOS vs analog.
// - PCA (XMOS) => LOW, PCD (analog) => HIGH (invert with PC_AUDIO_SEL_ACTIVE_HIGH if needed)
static const int PC_AUDIO_SEL_PIN = -1;  // set to a valid GPIO when hardware is wired
static const bool PC_AUDIO_SEL_ACTIVE_HIGH = true;

// Optional I2S selector output (for external DAC boards like Audiophonics ES9038):
// - PCD (source id=5) is the "PC digital" mode (foobar UI) but still uses the RPi transport path in the UI.
// - Hardware often needs a GPIO to switch I2S input between Amanero (PC) and Raspberry (RPi).
//
// Configure this pin to drive your I2S mux/relay:
// - Set to 13 or 14 (or any free GPIO) to enable; set to -1 to disable.
// - Polarity is board-dependent. Configure which level selects Amanero:
//    - true  => Amanero selected with HIGH, Raspberry with LOW
//    - false => Amanero selected with LOW,  Raspberry with HIGH (common)
static const int PC_DIGITAL_STATUS_PIN = 14;
static const bool PC_DIGITAL_STATUS_AMANERO_LEVEL_HIGH = true;

// Persisted preferences keys (stored in NVS via FMRadioController::saveSettingsNow)
static bool pcAnalogUi = false;      // true => show big "PC ANALOG" overlay (hides metadata)

static void fmtShorten(const char *s, size_t maxLen, char *out, size_t outCap) {
  if (!out || outCap == 0) return;
  if (!s) s = "";
  size_t len = strlen(s);
  if (len < maxLen) maxLen = len;
  if (maxLen >= outCap) maxLen = outCap - 1;
  if (len <= maxLen) {
    memcpy(out, s, maxLen);
    out[maxLen] = '\0';
    return;
  }
  if (maxLen <= 3) {
    memcpy(out, s, maxLen);
    out[maxLen] = '\0';
    return;
  }
  size_t keep = maxLen - 3;
  memcpy(out, s, keep);
  memcpy(out + keep, "...", 4); // includes NUL
}

static bool streqLower(const char *a, const char *b) {
  if (!a || !b) return false;
  while (*a && *b) {
    char ca = *a++;
    char cb = *b++;
    if (ca >= 'A' && ca <= 'Z') ca = (char)(ca - 'A' + 'a');
    if (cb >= 'A' && cb <= 'Z') cb = (char)(cb - 'A' + 'a');
    if (ca != cb) return false;
  }
  return *a == *b;
}

static bool rpiPlayingFromState(const char *state) {
  return streqLower(state, "play") || streqLower(state, "playing");
}

static void appendJsonEscaped(String &json, const char *raw) {
  if (!raw) raw = "";
  json += '"';
  for (const char *p = raw; *p; p++) {
    char c = *p;
    if (c == '\\' || c == '"') {
      json += '\\';
      json += c;
    } else {
      json += c;
    }
  }
  json += '"';
}

static void printJsonEscaped(Print &out, const char *raw) {
  if (!raw) raw = "";
  out.print('"');
  for (const char *p = raw; *p; p++) {
    char c = *p;
    if (c == '\\' || c == '"') {
      out.print('\\');
      out.print(c);
    } else if (c == '\n') {
      out.print("\\n");
    } else if (c == '\r') {
      out.print("\\r");
    } else if (c == '\t') {
      out.print("\\t");
    } else {
      out.print(c);
    }
  }
  out.print('"');
}

static void sendJsonEscapedContent(WebServer &srv, const char *raw) {
  if (!raw) raw = "";
  // Batch into RAM buffer — per-character sendContent() was hundreds of TCP segments per /status.
  uint8_t buf[192];
  size_t pos = 0;
  auto flush = [&]() {
    if (pos) {
      srv.sendContent((const char *)buf, pos);
      pos = 0;
    }
  };
  auto room = [&](size_t need) {
    if (pos + need > sizeof(buf)) flush();
  };

  room(1);
  buf[pos++] = (uint8_t)'"';
  for (const char *p = raw; *p; p++) {
    unsigned char c = (unsigned char)*p;
    if (c == '\\' || c == '"') {
      room(2);
      buf[pos++] = (uint8_t)'\\';
      buf[pos++] = c;
    } else if (c == '\n') {
      room(2);
      buf[pos++] = (uint8_t)'\\';
      buf[pos++] = (uint8_t)'n';
    } else if (c == '\r') {
      room(2);
      buf[pos++] = (uint8_t)'\\';
      buf[pos++] = (uint8_t)'r';
    } else if (c == '\t') {
      room(2);
      buf[pos++] = (uint8_t)'\\';
      buf[pos++] = (uint8_t)'t';
    } else {
      room(1);
      buf[pos++] = c;
    }
  }
  room(1);
  buf[pos++] = (uint8_t)'"';
  flush();
}

// Buffer repeated sendContent() calls to avoid many tiny TCP segments (big impact on WebUI "Content Download" time).
// Designed for chunked responses (CONTENT_LENGTH_UNKNOWN) where we already use sendContent() streaming.
class WebChunkedWriter {
public:
  explicit WebChunkedWriter(WebServer &srv) : srv_(srv) {}

  inline void write(const char *s) {
    if (!s) return;
    while (*s) writeChar(*s++);
  }

  inline void writeChar(char c) {
    if (pos_ >= sizeof(buf_)) flush();
    buf_[pos_++] = (uint8_t)c;
  }

  inline void writeInt(long v) {
    char tmp[24];
    snprintf(tmp, sizeof(tmp), "%ld", v);
    write(tmp);
  }

  inline void writeFloat2(double v) {
    char tmp[32];
    snprintf(tmp, sizeof(tmp), "%.2f", v);
    write(tmp);
  }

  inline void writeJsonEscaped(const char *raw) {
    if (!raw) raw = "";
    writeChar('"');
    for (const char *p = raw; *p; p++) {
      unsigned char c = (unsigned char)*p;
      if (c == '\\' || c == '"') {
        writeChar('\\');
        writeChar((char)c);
      } else if (c == '\n') {
        writeChar('\\');
        writeChar('n');
      } else if (c == '\r') {
        writeChar('\\');
        writeChar('r');
      } else if (c == '\t') {
        writeChar('\\');
        writeChar('t');
      } else {
        writeChar((char)c);
      }
    }
    writeChar('"');
  }

  inline void flush() {
    if (!pos_) return;
    srv_.sendContent((const char *)buf_, pos_);
    pos_ = 0;
  }

private:
  WebServer &srv_;
  uint8_t buf_[1536];
  size_t pos_ = 0;
};

static void sendContentInt(WebServer &srv, long v) {
  char buf[24];
  snprintf(buf, sizeof(buf), "%ld", v);
  srv.sendContent(buf);
}

static void sendContentFloat2(WebServer &srv, double v) {
  char buf[32];
  snprintf(buf, sizeof(buf), "%.2f", v);
  srv.sendContent(buf);
}

// Defined later (after globals like fmRadio / rpi buffers exist).
static void sendStatusJson(WebServer &srv);
static void sendStateV2Json(WebServer &srv);

// ESP32 lwIP: one client + keep-alive often leaves sockets wedged; close after each response for reliability.
static void webHeadersNoCacheClose(WebServer &srv) {
  srv.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  srv.sendHeader("Pragma", "no-cache");
  srv.sendHeader("Connection", "close");
}

static void webBeginJsonStream(WebServer &srv) {
  webHeadersNoCacheClose(srv);
  srv.setContentLength(CONTENT_LENGTH_UNKNOWN);
  srv.send(200, "application/json", "");
}

// Static HTML pages: one write with Content-Length (the 1 KB chunked version took ~3.3 s for
// 40 KB) + ETag = firmware build time, so the browser re-downloads only after a reflash.
// `variant` distinguishes the pages served on the same URL ("/" = standby or main page).
#define WEB_BUILD_TAG __DATE__ " " __TIME__
// Page-send diagnostics (reported in /api/v2/state diag.page): last full send, worst single
// stall (a write that made no progress), writes that sent 0 bytes, and incomplete sends.
static volatile uint32_t webPageLastMs = 0, webPageMaxMs = 0, webPageMaxStallMs = 0;
static volatile uint32_t webPageZeroWrites = 0, webPageIncomplete = 0, webPageSends = 0;
static void webSendProgmemPage(WebServer &srv, const char *contentType, const char *progmem, const char *variant) {
  String etag = String("\"") + WEB_BUILD_TAG + "-" + variant + "\"";
  srv.sendHeader("ETag", etag);
  srv.sendHeader("Cache-Control", "no-cache");  // always revalidate (cheap 304), never stale
  srv.sendHeader("Connection", "close");
  if (srv.hasHeader("If-None-Match") && srv.header("If-None-Match") == etag) {
    srv.send(304);
    return;
  }
  // Headers with the exact Content-Length, then the body written by us in MSS-sized pieces,
  // checking how much each write really sent. send_P() hands the whole 40 KB to one
  // WiFiClient::write(), which gives up after a few retries when the socket is busy and
  // silently truncates the page ("loads incompletely").
  const size_t total = strlen_P(progmem);
  srv.setContentLength(total);
  srv.send(200, contentType, "");
  WiFiClient client = srv.client();
  static uint8_t piece[1436];
  size_t off = 0;
  const uint32_t t0 = millis();
  uint32_t lastProgressMs = t0;
  while (off < total && client.connected()) {
    const size_t n = (total - off < sizeof(piece)) ? (total - off) : sizeof(piece);
    memcpy_P(piece, progmem + off, n);
    const uint32_t tw = millis();
    const size_t w = client.write(piece, n);
    const uint32_t wDur = millis() - tw;
    if (wDur > webPageMaxStallMs) webPageMaxStallMs = wDur;
    if (w > 0) {
      off += w;
      lastProgressMs = millis();
    } else {
      webPageZeroWrites++;
      if (millis() - lastProgressMs > 5000) break;  // peer stalled: give up, don't hang the web task
      delay(2);
    }
  }
  webPageSends++;
  webPageLastMs = millis() - t0;
  if (webPageLastMs > webPageMaxMs) webPageMaxMs = webPageLastMs;
  if (off < total) webPageIncomplete++;
}

static void webSendProgmemChunked(WebServer &srv, const char *contentType, const char *progmem) {
  if (!progmem) {
    webSendText(srv, 500, "missing content");
    return;
  }
  webHeadersNoCacheClose(srv);
  srv.sendHeader("Expires", "0");
  srv.setContentLength(CONTENT_LENGTH_UNKNOWN);
  srv.send(200, contentType ? contentType : "text/plain", "");

  const size_t total = strlen_P(progmem);
  const size_t CHUNK = 1024;
  for (size_t off = 0; off < total; off += CHUNK) {
    size_t n = total - off;
    if (n > CHUNK) n = CHUNK;
    srv.sendContent_P(progmem + off, n);
    yield();
  }
  webEndStream(srv);
}

// When using CONTENT_LENGTH_UNKNOWN (chunked), we must terminate the response body.
static inline void webEndStream(WebServer &srv) {
  srv.sendContent("");
}

// Tiny JSON for /rpi and /pc — full sendStatusJson() here was heavy and stacked with Moode STAT traffic.
static void webSendJsonOk(WebServer &srv) {
  webBeginJsonStream(srv);
  srv.sendContent("{\"ok\":true}");
  webEndStream(srv);
}

static inline void webSendStateV2(WebServer &srv) {
  webBeginJsonStream(srv);
  sendStateV2Json(srv);
  webEndStream(srv);
}

static inline void webSendText(WebServer &srv, int code, const char *msg) {
  webHeadersNoCacheClose(srv);
  srv.send(code, "text/plain", msg ? msg : "");
}

static inline void webSendBadRequest(WebServer &srv, const char *msg) {
  webSendText(srv, 400, msg);
}

static inline void webSendConflict(WebServer &srv, const char *msg) {
  webSendText(srv, 409, msg);
}

static volatile bool webStatusBusy = false;
static volatile bool webSystemInfoBusy = false;
static volatile bool webPresetsBusy = false;

static bool webRejectIfStandby(WebServer &srv) {
  if (!standbyState) return false;
  webSendText(srv, 403, "Device is in standby");
  return true;
}

#if defined(ARDUINO_ARCH_ESP32)
static bool popPendingCommand(volatile bool &pendingFlag, char *sharedBuf, size_t sharedCap, char *outBuf, size_t outCap, portMUX_TYPE *mux) {
  bool have = false;
  portENTER_CRITICAL(mux);
  if (pendingFlag) {
    size_t n = (sharedCap < outCap) ? sharedCap : outCap;
    memcpy(outBuf, (const void *)sharedBuf, n);
    outBuf[outCap - 1] = '\0';
    pendingFlag = false;
    have = true;
  }
  portEXIT_CRITICAL(mux);
  return have;
}

static void setPendingCommand(volatile bool &pendingFlag, char *sharedBuf, size_t sharedCap, const char *cmd, portMUX_TYPE *mux) {
  portENTER_CRITICAL(mux);
  strncpy(sharedBuf, cmd ? cmd : "", sharedCap - 1);
  sharedBuf[sharedCap - 1] = '\0';
  pendingFlag = true;
  portEXIT_CRITICAL(mux);
}
#else
static bool popPendingCommand(volatile bool &pendingFlag, char *sharedBuf, size_t sharedCap, char *outBuf, size_t outCap) {
  if (!pendingFlag) return false;
  size_t n = (sharedCap < outCap) ? sharedCap : outCap;
  memcpy(outBuf, (const void *)sharedBuf, n);
  outBuf[outCap - 1] = '\0';
  pendingFlag = false;
  return true;
}

static void setPendingCommand(volatile bool &pendingFlag, char *sharedBuf, size_t sharedCap, const char *cmd) {
  strncpy(sharedBuf, cmd ? cmd : "", sharedCap - 1);
  sharedBuf[sharedCap - 1] = '\0';
  pendingFlag = true;
}
#endif

bool inStandby = false;  // track our current mode

#if defined(ARDUINO_ARCH_ESP32)
// Forward declaration for global web server instance
extern FastWebServer server;
// Globals defined later; used by background tasks.
extern bool standbyState;
extern volatile int lastPcHttpCode;
extern volatile bool pcBridgeOk;
// PC bridge diagnostics (defined later; updated by pcBridgeTask and reported via /api/v2/state)
extern volatile uint32_t pcOkCount;
extern volatile uint32_t pcFailCount;
extern volatile uint32_t pcConnectFailCount;
extern volatile uint32_t pcReadFailCount;
extern volatile uint32_t pcLastOkMs;
extern volatile uint32_t pcLastFailMs;
extern volatile int pcLastFailCode;
extern volatile uint32_t pcLastDtMs;

// Web task diagnostics (helps debug "WebUI sluggish" without Serial spam)
static volatile uint32_t webTaskLastUs = 0;
static volatile uint32_t webTaskMaxUs = 0;
static volatile uint32_t webTaskLoops = 0;
static volatile uint32_t webTaskLastMs = 0;
// VU diagnostics: packets received, and the longest gap between two vuTick() calls (= longest
// main-loop stall the VU suffered) since the last /api/v2/state read (reset on read).
static volatile uint32_t vuDiagPackets = 0;
static volatile uint32_t vuDiagMaxGapMs = 0;

static TaskHandle_t webServerTaskHandle = nullptr;
static void webServerTask(void *param) {
  for (;;) {
    uint32_t t0 = micros();
#if ENABLE_WIFI
    ArduinoOTA.handle();
#endif
    server.handleClient();
    uint32_t dt = micros() - t0;
    webTaskLastUs = dt;
    if (dt > webTaskMaxUs) webTaskMaxUs = dt;
    webTaskLoops++;
    webTaskLastMs = (uint32_t)millis();
    vTaskDelay(1);
  }
}

// PC bridge polling: keep blocking HTTP out of loop().
static TaskHandle_t pcBridgeTaskHandle = nullptr;
static portMUX_TYPE pcStatMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool pcStatPending = false;
static char pcStatPendingLine[220];

// Snapshot of UI state for background tasks (avoid referencing `fmRadio` here; it is defined later).
static volatile int pcUiSource = 0;
static volatile bool pcUiUtilMode = false;

static void pcSetPendingStatLine(const char *line) {
  if (!line) return;
  portENTER_CRITICAL(&pcStatMux);
  strncpy(pcStatPendingLine, line, sizeof(pcStatPendingLine) - 1);
  pcStatPendingLine[sizeof(pcStatPendingLine) - 1] = '\0';
  pcStatPending = true;
  portEXIT_CRITICAL(&pcStatMux);
}

static bool pcPopPendingStatLine(char *out, size_t outCap) {
  if (!out || outCap == 0) return false;
  bool have = false;
  portENTER_CRITICAL(&pcStatMux);
  if (pcStatPending) {
    strncpy(out, pcStatPendingLine, outCap - 1);
    out[outCap - 1] = '\0';
    pcStatPending = false;
    have = true;
  }
  portEXIT_CRITICAL(&pcStatMux);
  return have;
}

static int pcFetchStateLine(char *outLine, size_t outCap, uint32_t timeoutMs) {
  if (!outLine || outCap == 0) return -1;
  outLine[0] = '\0';
  if (WiFi.status() != WL_CONNECTED) return -1;
  if (!PC_BRIDGE_HOST || !PC_BRIDGE_HOST[0]) return -1;

  WiFiClient client;
  // ESP32 core 2.0.x: setTimeout() takes WHOLE SECONDS and is also used as the connect timeout.
  // The old `setTimeout(0.85f)` truncated to 0 => every connect() gave up instantly (-11).
  client.setTimeout((timeoutMs + 999) / 1000);  // read timeout, rounded up to >= 1 s

  const uint32_t t0 = millis();
  // Prefer numeric IP connect (avoids any hostname parsing/DNS edge cases on ESP32).
  // Retry connect until timeout to reduce "flapping" during short WiFi/PC stalls.
  bool connected = false;
  IPAddress ip;
  const bool isIp = ip.fromString(PC_BRIDGE_HOST);
  while ((millis() - t0) <= timeoutMs) {
    const int32_t left = (int32_t)timeoutMs - (int32_t)(millis() - t0);
    const int32_t connMs = left > 50 ? left : 50;  // explicit ms timeout per attempt
    if (isIp) connected = client.connect(ip, PC_BRIDGE_PORT, connMs);
    else connected = client.connect(PC_BRIDGE_HOST, PC_BRIDGE_PORT, connMs);
    if (connected) break;
    delay(10);
  }
  if (!connected) {
    return -11; // connect failure
  }

  client.print("GET /state HTTP/1.1\r\nHost: ");
  client.print(PC_BRIDGE_HOST);
  client.print("\r\nConnection: close\r\n\r\n");

  // Read the WHOLE response until the server closes (Connection: close) or the deadline,
  // then parse it. Line-by-line reads with readStringUntil() raced the arrival of the body
  // and returned empty lines (~10% "-12" failures).
  char resp[640];
  size_t n = 0;
  const uint32_t deadline = timeoutMs + 700;  // connect + response budget
  while ((millis() - t0) <= deadline) {
    int avail = client.available();
    if (avail > 0) {
      while (avail-- > 0 && n < sizeof(resp) - 1) {
        const int c = client.read();
        if (c < 0) break;
        resp[n++] = (char)c;
      }
      if (n >= sizeof(resp) - 1) break;
      continue;
    }
    if (!client.connected()) break;  // server closed and nothing left to read
    delay(5);
  }
  resp[n] = '\0';
  client.stop();
  if (n == 0) return -12;

  // Status code from "HTTP/1.x 200 ...".
  int code = -1;
  if (strncmp(resp, "HTTP/", 5) == 0) {
    const char *sp = strchr(resp, ' ');
    if (sp) code = atoi(sp + 1);
  }
  // Body = first non-empty line after the blank line that ends the headers.
  const char *body = strstr(resp, "\r\n\r\n");
  body = body ? body + 4 : nullptr;
  if (!body) {
    const char *lf = strstr(resp, "\n\n");
    body = lf ? lf + 2 : nullptr;
  }
  if (!body || !*body) return (code > 0) ? code : -12;
  while (*body == '\r' || *body == '\n' || *body == ' ') body++;
  size_t len = strcspn(body, "\r\n");
  if (len == 0) return (code > 0) ? code : -12;
  if (len >= outCap) len = outCap - 1;
  memcpy(outLine, body, len);
  outLine[len] = '\0';
  return (code > 0) ? code : 200;
}

static void pcBridgeTask(void *param) {
  (void)param;
  uint8_t failStreak = 0;
  uint32_t lastOkMs = 0;
  for (;;) {
    if (!ENABLE_PC_BRIDGE_POLLING) {
      vTaskDelay(500 / portTICK_PERIOD_MS);
      continue;
    }
    // Poll foobar on every active source (PCD green dot + metadata when on PCA/PCD).
    // NOTE: `utilMode` is a touchscreen-only mode; it shouldn't disable foobar polling,
    // otherwise WebUI can get stuck showing Offline with transport disabled.
    const bool active = (!standbyState) && (WiFi.status() == WL_CONNECTED);
    if (!active || WiFi.status() != WL_CONNECTED) {
      vTaskDelay(200 / portTICK_PERIOD_MS);
      continue;
    }

    const uint32_t now = millis();
    // Runs in its own task, so a generous timeout costs nothing (loop() is never blocked).
    const uint32_t timeoutMs = 1500;
    char line[220];
    uint32_t t0 = millis();
    int code = pcFetchStateLine(line, sizeof(line), timeoutMs);
    uint32_t dt = millis() - t0;

    lastPcHttpCode = code;
    pcLastDtMs = (uint32_t)dt;
    // HTTP OK means the bridge is reachable; body may be empty on a slow read.
    if (code >= 200 && code < 300) {
      pcBridgeOk = true;
      failStreak = 0;
      lastOkMs = (uint32_t)millis();
      pcLastOkMs = lastOkMs;
      pcOkCount++;
      if (line[0]) pcSetPendingStatLine(line);
      // Reduce socket churn (each poll opens a new TCP connection).
      // 650ms was still aggressive on ESP32 + WebUI traffic; use ~1.5s with small jitter.
      vTaskDelay((1500 + (esp_random() % 150)) / portTICK_PERIOD_MS);
    } else {
      // Avoid flapping the UI Offline on a single transient connect/read failure.
      // Keep last known ONLINE for a short grace window after the last success.
      const uint32_t nowMs = (uint32_t)millis();
      const bool inGrace = (lastOkMs != 0) && ((uint32_t)(nowMs - lastOkMs) < 6000U);  // ~3 missed polls
      if (!inGrace) pcBridgeOk = false;
      if (failStreak < 20) failStreak++;
      pcFailCount++;
      pcLastFailMs = nowMs;
      pcLastFailCode = code;
      if (code == -11) pcConnectFailCount++;
      else pcReadFailCount++;
      // Recover quickly when the PC bridge comes back:
      // - first few failures: retry fast (250ms)
      // - after that: ramp to a modest max (5s), not 60s
      uint32_t backoff = 250UL;
      if (failStreak > 6) {
        backoff = 250UL * (uint32_t)(failStreak - 5); // 250,500,750,...
        if (backoff > 5000UL) backoff = 5000UL;
      }
      // Also add a tiny jitter while failing so retries don't phase-lock with WebUI refresh.
      vTaskDelay((backoff + (esp_random() % 80)) / portTICK_PERIOD_MS);
    }
  }
}
#endif

//------------------------------------
// Pin Definitions & Constants
//------------------------------------
#define TFT_CS 15
#define TFT_RST -1
#define TFT_DC 26
#define RESET_PIN 4

#define TOUCH_CS_PIN 16
#define TOUCH_IRQ 255
#define TOUCH_MIN_X 300
#define TOUCH_MAX_X 3800
#define TOUCH_MIN_Y 300
#define TOUCH_MAX_Y 3700
// Touch panel orientation.
// Coordinate system expected by hitboxes: (0,0) = top-left.
// User measurement: bottom-right reports (0,0) and top-left reports (320,240),
// so we must mirror BOTH axes to get UI coordinates.
#define TOUCH_MIRROR_X 1
#define TOUCH_MIRROR_Y 1

// MCP23017: INT A = GPIO36, INT B = GPIO39; SDA/SCL shared with I2C bus
#define MCP_INT_A_PIN 36
#define MCP_INT_B_PIN 39
#define MCP23017_ADDR 0x27

// MCP23017 pin numbers (Adafruit: 0-7 = GPA, 8-15 = GPB); all inputs, pull-up
// Port A: PA4=A encoder, PA5=B encoder, PA7-PA0 = MEM1..MEM6 (statii radio memorate)
#define MCP_PA4_ENC_A    4
#define MCP_PA5_ENC_B    5
#define MCP_PA7_MEM1     7
#define MCP_PA6_MEM2     6
#define MCP_PA0_MEM3     0
#define MCP_PA1_MEM4     1
#define MCP_PA2_MEM5     2
#define MCP_PA3_MEM6     3
// Port B: PB0=RPI, PB1=PC, PB2=encoder switch, PB4=MUTE, PB5=MODE, PB6=TUN, PB7=BT (surse)
#define MCP_PB0_RPI      8
#define MCP_PB1_PC       9
#define MCP_PB2_ENC_SW  10
#define MCP_PB4_MUTE    12
#define MCP_PB5_MODE    13
#define MCP_PB6_TUN     14
#define MCP_PB7_BT      15

#define RADIO_SCLPIN 22
#define RADIO_SDAPIN 21
#define RADIO_BAND RADIO_BAND_FM
#define MIN_FREQ 8750
#define MAX_FREQ 10800
#define DEFAULT_FREQ 10060
#define MIN_VOLUME 0
#define MAX_VOLUME 48
#define DEFAULT_VOLUME 5
#define DEFAULT_SURSA 1

#define SCREEN_WIDTH 320
#define SCREEN_HEIGHT 240

// Transport row (RPI/PCD): draw rects and touch hitboxes use the same mappedX as the top source bar.
#define TRANSPORT_ROW_Y     149
#define TRANSPORT_ROW_H     45
#define TRANSPORT_BTN_W     70
#define TRANSPORT_BTN_GAP   2
#define TRANSPORT_BTN0_X    0
#define TRANSPORT_BTN1_X    (TRANSPORT_BTN0_X + TRANSPORT_BTN_W + TRANSPORT_BTN_GAP)
#define TRANSPORT_BTN2_X    (TRANSPORT_BTN1_X + TRANSPORT_BTN_W + TRANSPORT_BTN_GAP)
#define TRANSPORT_BTN0_X_MAX (TRANSPORT_BTN0_X + TRANSPORT_BTN_W)
#define TRANSPORT_BTN1_X_MAX (TRANSPORT_BTN1_X + TRANSPORT_BTN_W)
#define TRANSPORT_BTN2_X_MAX (TRANSPORT_BTN2_X + TRANSPORT_BTN_W)

// RPI / PCD metadata rows (size-1 font, 8 px tall): status ("PCD: ONLINE play") and file/format.
// Kept high, right under the source bar underline (y<65), to leave air above the title (y 99..123).
#define META_STATUS_Y      67
#define META_FILE_Y        79

// VU meter (PCD screen only): right column between the TUN button (top bar) and Util (bottom right).
// Levels come from the PC over UDP (windows_foobar_bridge.py -> bridge_core/vu_sender.py).
#define VU_UDP_PORT        4210
#define VU_X0              (TRANSPORT_BTN2_X_MAX + 6)   // 220: right of the transport buttons
#define VU_X1              (SCREEN_WIDTH - 2)           // 318
#define VU_Y0              64                            // below the top source bar + underline
#define VU_Y1              196                           // above the volume bar / Util button
#define VU_TEXT_W          TRANSPORT_BTN2_X_MAX          // PCD text rows must stay left of the VU column
#define VU_SEGMENTS        22                            // segments per bar (6 px each: 5 lit + 1 gap)
#define VU_SEG_PITCH       6
// Look (purely decorative meter): colors are a gradient green -> yellow -> orange -> red
// computed per segment; unlit segments are a very dark tint of their color.
#define VU_UNLIT_SHIFT     3                             // unlit = lit color >> this (1/8 brightness)
#define VU_TIMEOUT_MS      500                           // no packet for this long => bars fall to 0
#define VU_FRAME_MS        20                            // max ~50 redraws/s (incremental, cheap)
#define VU_FALL_ACCEL      600.0f                        // bar "gravity", segments/s^2 (full drop ~0.25 s)
#define VU_FALL_V0         25.0f                         // bar initial fall speed, segments/s
#define VU_PEAK_HOLD_MS    500                           // peak line holds, then falls
#define VU_PEAK_ACCEL      160.0f                        // peak line gravity, segments/s^2
#define VU_PEAK_COLOR      ST77XX_WHITE
#define VU_PEAK_LINE_H     2                             // peak marker thickness
// Spectrum analyser (same column, tap it to switch): one bar per band, laid out left to right
// (bass -> treble), rising from the bottom like the VU bars.
#define VU_MAX_BANDS       16                            // upper limit for what the PC may send
#define VU_MAX_CELLS       (2 * VU_MAX_BANDS)            // stereo spectrum = 2 rows of bands
#define VU_ROW_GAP         4                             // gap between the L and R rows
#define VU_COL_GAP         6                             // gap between the two VU bars
#define VU_BAND_GAP        1                             // gap between spectrum bands (they are narrow)

#define CUSTOM_GREY 0x7BEF
#define CUSTOM_LIGHTGREY 0xC618
#define CUSTOM_DARKGREEN 0x03E0
#define CUSTOM_LIGHTBLUE 0x7DDF
#define CUSTOM_CYAN 0x07FF

#define DEBOUNCE_DELAY 50  // Debounce delay in milliseconds
constexpr unsigned long AUTO_MODE_SWITCH_DELAY = 10000;

// Seek buttons (triangles) are drawn in drawSeekButton() around y=160..190 on the right side.
// Use bounding boxes that cover the triangles.
#define SEEK_UP_X_MIN   270
#define SEEK_UP_X_MAX   (SCREEN_WIDTH - 1)
#define SEEK_UP_Y_MIN   155
#define SEEK_UP_Y_MAX   195
#define SEEK_DN_X_MIN   205
#define SEEK_DN_X_MAX   265
#define SEEK_DN_Y_MIN   155
#define SEEK_DN_Y_MAX   195

#define SETUP_BUTTON_X_MIN 260
#define SETUP_BUTTON_Y_MIN 200
#define SETUP_BUTTON_WIDTH 60
#define SETUP_BUTTON_HEIGHT 40

// Bottom volume bar + left-side mode triangles (must match updateVolumeDisplay / updateModeDisplay).
#define VOL_BAR_Y           200
#define VOL_BAR_H           40
#define VOL_BAR_MAX_WIDTH   (SCREEN_WIDTH - SETUP_BUTTON_WIDTH)
#define VOL_TRI_LEFT_X      0
#define VOL_TRI_APEX_X      20
#define VOL_TRI_Y_TOP       (VOL_BAR_Y + 6)
#define VOL_TRI_Y_MID       (VOL_BAR_Y + (VOL_BAR_H / 2))
#define VOL_TRI_Y_BOT       (VOL_BAR_Y + VOL_BAR_H - 6)
#define FREQ_TRI_LEFT_X     0
#define FREQ_TRI_APEX_X     20
#define FREQ_TRI_Y_TOP      160
#define FREQ_TRI_Y_MID      175
#define FREQ_TRI_Y_BOT      190
// Narrow wipe for TUN freq marker only — transport PREV icons start at x=20 (RPI/PCD).
#define FREQ_IND_CLEAR_W    (FREQ_TRI_APEX_X - 2)
// UTIL EQ screen: must match FMRadioController::drawsetScreen() plus/minus rects.
#define UTIL_EQ_PLUS_Y_MIN   88
#define UTIL_EQ_PLUS_Y_MAX   127
#define UTIL_EQ_MINUS_Y_MIN  156
#define UTIL_EQ_MINUS_Y_MAX  195

#define SI4703_ADDR 0x10  // Default I2C address for SI4703

//------------------------------------
// Global Objects & Structures
//------------------------------------
RTC_DS3231 rtc;
Preferences preferences;
FastWebServer server(80);  // Web server on port 80 (drops idle preconnect sockets, see FastWebServer)

// for our "software RTC" in Standby
static DateTime standbyStartTime;
static uint32_t standbyStartMs;

// near the top, with your other globals:
bool standbyState = false;            // false = active, true = standby
static unsigned long bootUiReadyMs = 0; // ignore accidental standby GPIO right after boot
static bool lastStandbyState = HIGH;  // for buttonPressed()
static unsigned long lastStandbyPressTime = 0;

TDA7439 tda7439;

// Global variable to prevent sensors from overwriting web-set frequency
unsigned long lastWebFreqChange = 0;

// Track last activity in util mode
unsigned long lastUtilActivity = 0;

// Add a global flag to indicate if SI4703 is powered
bool si4703Powered = true;

// Encoder state for volume mode (global, not inside any class)
int32_t encoderLastEncVal = 0;

// MCP23017: expander object and encoder count (PA4/PA5 = quadrature)
Adafruit_MCP23X17 mcp;
bool mcpOk = false;
uint8_t mcpI2cAddr = 0;  // 0 = not found, else 0x20..0x27
int32_t mcpEncoderCount = 0;
// Cache pentru /systemInfo ca handler-ul sa nu faca I2C (evita blocarea web UI)
static bool cachedTdaOk = false, cachedRtcOk = false, cachedMcpOk = false, cachedSi47Ok = false;
static bool i2cAllDevicesPresent = false;
// Touch controller health (see touchHealthSample()); not I2C but shown in the same banner.
static bool touchMissing = false;
static unsigned long touchImplausibleSinceMs = 0;
static const unsigned long TOUCH_MISSING_AFTER_MS = 1500;
#define STBY_I2C_MSG_Y 168  // between day/date (y~167) and IP bar (y=202)
#define STBY_I2C_MSG_H 30
static unsigned long lastSystemInfoCacheMs = 0;
static uint8_t mcpLastEncA = 1, mcpLastEncB = 1;  // pull-up = released
static unsigned long lastMcpPresetPress[6] = { 0 };
static int lastMcpPresetIndex = -1;
static bool mcpPresetWasActive = false;

// Set in setup() from I2C probe; when false, skip all tda7439.* writes (chip unpowered).
bool tda7439Present = false;

// Add IR volume repeat state variables near the top with other globals:
static unsigned long irVolumePressTime = 0;
static bool irVolumeHeld = false;
static bool irVolumeRepeatActive = false;
static uint8_t lastIrVolumeCode = 0xFF; // 0x05 for up, 0x00 for down
static unsigned long lastIrVolumeRepeat = 0;

// Add at the top with other globals:
const uint32_t IR_REPEAT_CODE = 0xFFFFFFFF;
static unsigned long lastIrRepeatReceived = 0;

// Post-boot delayed audio settings re-apply to ensure gain latches
static bool postBootAudioApplyPending = false;
// Defer heavy I2C/UI work from HTTP handlers to the main loop
volatile bool volumeApplyPending = false;
volatile int pendingVolume = 0;
volatile bool eqApplyPending = false;
volatile bool freqApplyPending = false;
volatile float pendingFreq = 0.0f;
volatile int8_t pendingSeekDir = 0; // -1 = down, 1 = up, 0 = none
volatile bool uiRefreshPending = false;
volatile bool powerOnPending = false;
volatile bool powerOffPending = false;
// Cached values computed in main loop to avoid I2C from HTTP task
volatile int lastFmRssi = -1;            // SI4703 RSSI (0..127), -1 if N/A
static unsigned long lastFmRssiPoll = 0;  // millis for throttling RSSI sampling
static unsigned long postBootAudioApplyAt = 0;
static unsigned long lastRpiPollMs = 0;
static unsigned long lastRpiRxMs = 0;
static bool rpiConnected = false;
static char rpiRxLine[300];
static uint16_t rpiRxLen = 0;
static char rpiStateBuf[16] = "unknown";
static char rpiTitleBuf[96] = "-";
static char rpiArtistBuf[96] = "-";
static char rpiFileBuf[96] = "-";
static unsigned long lastRpiCmdTxMs = 0;
static char lastRpiCmdTxBuf[16] = "";
static unsigned long rpiForceGetAtMs = 0;
static unsigned long lastRpiBlinkMs = 0;
static bool rpiBlinkOn = false;
static unsigned long lastPcBlinkMs = 0;
static bool pcBlinkOn = false;

// Top-bar play dots (5×64px buttons: PCA, PCD, RPI, BT, TUN).
#define RPI_PLAY_DOT_X  182  // Moode — on RPI button
#define PCD_PLAY_DOT_X  (RPI_PLAY_DOT_X - 64)  // Foobar — on PCD button, 64px left of Moode dot
#define PLAY_DOT_Y      13
#define PLAY_DOT_R      6

// PC (foobar) metadata via windows_foobar_bridge.py (/state -> STAT|... line)
static char pcStateBuf[16] = "unknown";
static char pcTitleBuf[96] = "-";
static char pcArtistBuf[96] = "-";
static char pcExtraBuf[96] = "-";
volatile bool pcBridgeOk = false;
static unsigned long lastPcPollMs = 0;
static unsigned long pcForcePollAtMs1 = 0;
static unsigned long pcForcePollAtMs2 = 0;
static unsigned long lastPcRxMs = 0;
volatile int lastPcHttpCode = 0;
// PC bridge diagnostics (helps root-cause intermittent -11/-12 without Serial spam)
volatile uint32_t pcOkCount = 0;
volatile uint32_t pcFailCount = 0;
volatile uint32_t pcConnectFailCount = 0; // -11
volatile uint32_t pcReadFailCount = 0;    // -12 or other non-2xx without body
volatile uint32_t pcLastOkMs = 0;
volatile uint32_t pcLastFailMs = 0;
volatile int pcLastFailCode = 0;
volatile uint32_t pcLastDtMs = 0;

// WiFi.RSSI() can block the web server task; refresh from main loop (~1 Hz).
static volatile int webStatusWifiRssi = -127;
static unsigned long webStatusWifiRssiAtMs = 0;

// Web UI -> PC bridge transport: run HTTPClient in loop(), never in the web server task
// (blocking WiFi client freezes /, /status, and causes partial page loads).
static const size_t WEB_CMD_BUF_CAP = 16;
volatile bool pcWebCmdPending = false;
static char pcWebCmdBuf[WEB_CMD_BUF_CAP];
#if defined(ARDUINO_ARCH_ESP32)
static portMUX_TYPE pcWebCmdMux = portMUX_INITIALIZER_UNLOCKED;
#endif

// Web UI -> UART: never call Serial2 from the HTTP task (TX can block; RPi off => Web UI freeze).
volatile bool rpiWebCmdPending = false;
static char rpiWebCmdBuf[WEB_CMD_BUF_CAP];
#if defined(ARDUINO_ARCH_ESP32)
static portMUX_TYPE rpiWebCmdMux = portMUX_INITIALIZER_UNLOCKED;
#endif
// After failed UART TX, wait before retry (avoid tight spin on full TX buffer).
static unsigned long rpiWebCmdNextTryMs = 0;

// PCD mode: uses source 3 (RPi input) but shows/controls foobar via PC bridge.
static bool pcdMode = false;

// #region agent log: periodic UI freeze profiler (ESP32 Serial)
static uint32_t profDrawUsMax = 0;
static uint32_t profMainContentUsMax = 0;
static uint32_t profLoopUsMax = 0;
static uint32_t profPollUsMax = 0;
static uint32_t profFmUpdateUsMax = 0;
static uint32_t profTouchUsMax = 0;
static uint32_t profShowTimeUsMax = 0;
static uint32_t profStatMiniUsMax = 0;
static uint32_t profStatUsMax = 0;
static uint32_t profTickerUsMax = 0;
static uint16_t profTickerDraws = 0;
static uint32_t profHeapMin = 0xFFFFFFFFu;
static uint32_t profHeapNow = 0;
static uint32_t profPrintUsMax = 0;
static uint32_t profApplyTdaUsMax = 0;
static uint16_t profProfSkipped = 0;
static uint16_t profProfSent = 0;
static uint16_t profSysInfoRuns = 0;
static uint16_t profNvsWrites = 0;
static uint32_t profStatCount = 0;
static unsigned long profWindowStartMs = 0;
// #endregion

// Short-deferred TDA apply to avoid blocking HTTP handlers
static bool audioApplyPending = false;
static unsigned long audioApplyAt = 0;

// --- Audio debug snapshot (visible in /api/v2/state) ---
static volatile unsigned long lastTdaWriteMs = 0;
static volatile int lastTdaInput = -1;
static volatile int lastTdaVolume = -1;
static char lastTdaWhy[16] = "boot";

// Boot-time TDA volume reporter: prints every 10s for 5 minutes after boot.
#ifndef BOOT_TDA_VOLUME_LOG
#define BOOT_TDA_VOLUME_LOG 0
#endif
static bool bootTdaLogActive = false;
static unsigned long bootTdaLogUntilMs = 0;
static unsigned long bootTdaLogNextMs = 0;

static inline void log_tda_event(const char *why, int input, int vol) {
#if !DEBUG_SERIAL_LOGS
  (void)why; (void)input; (void)vol;
  return;
#else
  // Throttle to avoid making performance worse.
  static unsigned long lastLogMs = 0;
  unsigned long now = millis();
  if (now - lastLogMs < 750UL) return;
  lastLogMs = now;

  Serial.print("[AUDIO] t=");
  Serial.print(now);
  Serial.print(" why=");
  Serial.print(why ? why : "?");
  if (input >= 0) { Serial.print(" in="); Serial.print(input); }
  if (vol >= 0) { Serial.print(" vol="); Serial.print(vol); }
  Serial.println();
#endif
}

static inline void noteTdaWrite(const char *why, int input, int vol) {
  lastTdaWriteMs = millis();
  if (input >= 0) lastTdaInput = input;
  if (vol >= 0) lastTdaVolume = vol;
  if (why && why[0]) {
    strncpy(lastTdaWhy, why, sizeof(lastTdaWhy) - 1);
    lastTdaWhy[sizeof(lastTdaWhy) - 1] = '\0';
  }
  log_tda_event(why, input, vol);
}

static inline void tickBootTdaVolumeLog(int uiVol, bool muted) {
#if !BOOT_TDA_VOLUME_LOG
  (void)uiVol;
  (void)muted;
  return;
#else
  if (!bootTdaLogActive) return;
  const unsigned long now = millis();
  if ((long)(now - bootTdaLogUntilMs) >= 0) {
    bootTdaLogActive = false;
    return;
  }
  if ((long)(now - bootTdaLogNextMs) < 0) return;
  bootTdaLogNextMs = now + 10000UL;
  if (Serial.availableForWrite() < 64) return;
  Serial.print("[BOOT][TDA] t=");
  Serial.print(now);
  Serial.print(" uiVol=");
  Serial.print(uiVol);
  Serial.print(" muted=");
  Serial.print(muted ? 1 : 0);
  Serial.print(" lastTdaVol=");
  Serial.print(lastTdaVolume);
  Serial.print(" lastWriteMs=");
  Serial.print(lastTdaWriteMs);
  Serial.print(" why=");
  Serial.println(lastTdaWhy);
#endif
}

bool buttonPressed(uint8_t pin, bool &lastState, unsigned long &lastPressTime) {
  bool currentState = digitalRead(pin);
  unsigned long now = millis();

  if (currentState == LOW && lastState == HIGH && (now - lastPressTime > DEBOUNCE_DELAY)) {
    lastPressTime = now;
    lastState = currentState;
    return true;
  }
  lastState = currentState;
  return false;
}

// MCP23017: cached port state (updated in readMcp()); LOW = pressed (pull-up)
static uint8_t cachedPortA = 0xFF, cachedPortB = 0xFF;
static uint32_t mainLoopCounter = 0;
static uint32_t mcpLastReadLoopCounter = 0;
static int lastSourceSeen = -1;

bool buttonPressedMcp(uint8_t mcpPin, bool &lastState, unsigned long &lastPressTime) {
  bool currentState;
  if (mcpPin <= 7)
    currentState = (cachedPortA & (1u << mcpPin)) ? HIGH : LOW;
  else
    currentState = (cachedPortB & (1u << (mcpPin - 8))) ? HIGH : LOW;
  unsigned long now = millis();
  if (currentState == LOW && lastState == HIGH && (now - lastPressTime > DEBOUNCE_DELAY)) {
    lastPressTime = now;
    lastState = currentState;
    return true;
  }
  lastState = currentState;
  return false;
}

int32_t getEncoderCount() { return mcpEncoderCount; }
void setEncoderCount(int32_t v) { mcpEncoderCount = v; }

// Read MCP ports, update encoder count (half-quad on PA4/PA5), update cachedPortA/B
// MCP23017: readGPIOAB() low byte = GPIOA, high byte = GPIOB (datasheet order)
void readMcp(bool forceRead = false) {
  if (!mcpOk) return;
  // Avoid multiple I2C transactions per main loop; forceRead bypasses the cache
  // (used in blocking wait loops like "wait until key released").
  if (!forceRead && mcpLastReadLoopCounter == mainLoopCounter) return;
  mcpLastReadLoopCounter = mainLoopCounter;
  uint16_t ab = mcp.readGPIOAB();
  uint8_t portA = ab & 0xFF;
  uint8_t portB = (ab >> 8) & 0xFF;
  cachedPortA = portA;
  cachedPortB = portB;
  yield();
  // Half-quadrature: encoder A=PA4, B=PA5
  uint8_t a = (portA >> 5) & 1, b = (portA >> 4) & 1;  // A=PA5, B=PA4 (inversat)
  if (a != mcpLastEncA) {
    if (a == b) mcpEncoderCount++; else mcpEncoderCount--;
    mcpLastEncA = a;
  }
  if (b != mcpLastEncB) {
    if (b != a) mcpEncoderCount++; else mcpEncoderCount--;
    mcpLastEncB = b;
  }
}

// Default preset freqs (6 memorii radio MEM1..MEM6: PA7,PA6,PA0..PA3); no voltage/channel selection
static const float defaultPresetFreqs[6] = { 93.5f, 96.9f, 100.2f, 105.3f, 92.8f, 96.1f };

// Source id mapping:
// 1=TUN, 2=BT, 3=RPI, 4=PCA, 5=PCD
const char *sourceNames[] = { "", "TUN", "Bluetooth", "Raspberry PI", "PCA", "PCD" };

int Bass = 0;
int Middle = 0;
int Treble = 0;
int Gain = -30;
int Balance = 0;

bool forceFullTimeRedraw = true;
static bool standbyFullRedrawPending = true;

//------------------------------------
// FMRadioController Class
//------------------------------------
class FMRadioController {
public:
  Adafruit_ST7789 tft;
  XPT2046_Touchscreen ts;
  SI4703 radio;
  RDSParser rds;
  // Encoder: MCP23017 PA4(A)/PA5(B), count in getEncoderCount()/setEncoderCount()

  uint16_t rds_b1 = 0, rds_b2 = 0, rds_b3 = 0, rds_b4 = 0;
  int sursa = 1, sursaVeche = 1;
  float currentFrequency = 93.5, oldFrequency = 0;
  int32_t currentVolume = 10, oldVolume = -1;
  bool isMuted = false, isInVolumeMode = true;
  float SET_FREQ = 93.5;
  unsigned long lastMutePress = 0, lastModePress = 0,
                lastSeekPressUp = 0, lastSeekPressDown = 0;
  unsigned long lastFrequencyChangeTime = 0, bootTime = 0;
  unsigned long lastSourceChangeMs = 0;
  unsigned long lastPresetActionMs = 0;
  bool utilMode = false, wasSetup = true;
  bool eqEditMode = false;
  int eqIndex = 0;

  char days[7][3];
  char daysFull[7][12];  // ziua saptamanii cuvant intreg (standby)
  float sensor1MemFreq[6];
  char radioText[65] = { 0 };
  char radioTextnow[65] = { 0 };
  bool rtUpdated = false;

  static FMRadioController *instance;

  unsigned long rtcUpdateMsgMillis = 0;
  bool rtcUpdateSuccess = false;
  bool setMessageActive = false;
  unsigned long setMessageStart = 0;

  // Debounced NVS writes (Preferences). Many UI actions call saveSettings();
  // we coalesce them and write after a short quiet period to reduce lag and flash wear.
  bool settingsDirty = false;
  unsigned long settingsDirtySinceMs = 0;
  unsigned long lastSettingsWriteMs = 0;

  FMRadioController()
    : tft(TFT_CS, TFT_DC, TFT_RST),
      ts(TOUCH_CS_PIN, TOUCH_IRQ),
      currentFrequency(DEFAULT_FREQ / 100.0),
      currentVolume(DEFAULT_VOLUME),
      SET_FREQ(DEFAULT_FREQ / 100.0) {
    // day names (short)
    strcpy(days[0], "Du");
    strcpy(days[1], "Lu");
    strcpy(days[2], "Ma");
    strcpy(days[3], "Mi");
    strcpy(days[4], "Jo");
    strcpy(days[5], "Vi");
    strcpy(days[6], "Sa");
    // day names full (standby)
    strcpy(daysFull[0], "Duminica");
    strcpy(daysFull[1], "Luni");
    strcpy(daysFull[2], "Marti");
    strcpy(daysFull[3], "Miercuri");
    strcpy(daysFull[4], "Joi");
    strcpy(daysFull[5], "Vineri");
    strcpy(daysFull[6], "Sambata");
    for (int i = 0; i < 6; i++) sensor1MemFreq[i] = defaultPresetFreqs[i];
    instance = this;
  }

  // Encoder switch (MCP PB2): push-release for EQ cycle in util mode
  bool eqButtonPressed() {
    if (!mcpOk) return false;
    if ((cachedPortB & (1u << (MCP_PB2_ENC_SW - 8))) == 0) {
      delay(50);
      while (mcpOk && (cachedPortB & (1u << (MCP_PB2_ENC_SW - 8))) == 0) {
        readMcp(true);
        delay(10);
      }
      return true;
    }
    return false;
  }

  // Cycle EQ parameter and update display labels accordingly
  void cycleEqParameter() {
    if (!eqEditMode) {
      eqEditMode = true;
      eqIndex = 0;
      // Serial.println("EQ mode activated: Bass");
    } else {
      eqIndex = (eqIndex + 1) % 4;
      if (eqIndex == 0) {
        // Serial.println("Switched to Bass");
      } else if (eqIndex == 1) {
        // Serial.println("Switched to Mids");
      } else if (eqIndex == 2) {
        // Serial.println("Switched to Treble");
      } else if (eqIndex == 3) {
        // Serial.println("Switched to Gain");
      }
    }
    // Redraw the full EQ setup screen when cycling parameters.
    drawsetScreen();
    showTime();  // redraw time/date on top
  }

  // Update only the numeric value display for the active EQ parameter.
  void updateCurrentEqValueDisplay() {
    const int valueY = 134;
    const int valueX[4] = { 14, 94, 174, 259 };
    int currentVal = 0;
    switch (eqIndex) {
      case 0: currentVal = Bass; break;
      case 1: currentVal = Middle; break;
      case 2: currentVal = Treble; break;
      case 3: currentVal = Gain; break;
    }
    // Clear only the area where the value is shown.
    tft.fillRect(valueX[eqIndex], valueY, 40, 20, ST77XX_BLACK);
    tft.setCursor(valueX[eqIndex], valueY);
    tft.setTextColor(ST77XX_YELLOW);
    char buf[5];
    sprintf(buf, "%3d", currentVal);
    tft.print(buf);
  }

  // New function: When switching sursa in util mode, only clear/update the EQ values.
  void updateUtilSursaChange() {
    const int valueY = 134;
    const int valueX[4] = { 14, 94, 174, 259 };
    int values[4] = { Bass, Middle, Treble, Gain };
    tft.setTextSize(2);
    for (int i = 0; i < 4; i++) {
      // Only clear the numeric value area (no full redraw of top bars).
      tft.fillRect(valueX[i], valueY, 40, 20, ST77XX_BLACK);
      tft.setCursor(valueX[i], valueY);
      // Highlight the active parameter if in EQ edit mode.
      if (eqEditMode && (i == eqIndex))
        tft.setTextColor(ST77XX_YELLOW);
      else
        tft.setTextColor(ST77XX_WHITE);
      char buf[5];
      sprintf(buf, "%3d", values[i]);
      tft.print(buf);
    }
  }

  void drawUtilButton() {
    tft.fillRect(0, 60, 320, 200, ST77XX_BLACK);
    // RTC button (bottom left)
    tft.fillRect(0, 200, 60, 40, ST77XX_BLUE);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(8, 212);
    tft.print("RTC");
    // Util/Back button (bottom right)
    tft.fillRect(SETUP_BUTTON_X_MIN, SETUP_BUTTON_Y_MIN, SETUP_BUTTON_WIDTH, SETUP_BUTTON_HEIGHT, ST77XX_RED);
    tft.setTextColor(ST77XX_GREEN);
    tft.setTextSize(2);
    tft.setCursor(267, 212);
    tft.print("Back");
    // Center zone between RTC (x 0..59) and Back (x SETUP_BUTTON_X_MIN..319).
    // Text is centered with getTextBounds so a long IP (e.g. 192.168.100.100) never runs into Back.
    if (rtcUpdateSuccess && millis() - rtcUpdateMsgMillis < 2000) {
      drawUtilCenterText("RTC Updated!", ST77XX_GREEN);
      return;  // do NOT show IP address while RTC message is visible
    }
    if (WiFi.status() == WL_CONNECTED) {
      IPAddress ip = WiFi.localIP();
      char ipStr[20];
      snprintf(ipStr, sizeof(ipStr), "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
      drawUtilCenterText(ipStr, ST77XX_YELLOW);
    }
  }

  // Util bottom row, center zone: clear it and draw `msg` centered (size 2).
  void drawUtilCenterText(const char *msg, uint16_t color) {
    const int zoneX = 60;                          // right edge of RTC button
    const int zoneW = SETUP_BUTTON_X_MIN - zoneX;  // up to the Back button
    const int zoneY = SETUP_BUTTON_Y_MIN;
    const int zoneH = SETUP_BUTTON_HEIGHT;
    tft.fillRect(zoneX, zoneY, zoneW, zoneH, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.setTextColor(color);
    int16_t x1, y1;
    uint16_t w, h;
    tft.getTextBounds(msg, 0, 0, &x1, &y1, &w, &h);
    int x = zoneX + (zoneW - (int)w) / 2;
    if (x < zoneX) x = zoneX;
    const int y = zoneY + (zoneH - (int)h) / 2;
    tft.setCursor(x, y);
    tft.print(msg);
  }

  void initDisplay() {
    tft.init(SCREEN_HEIGHT, SCREEN_WIDTH);
    tft.setRotation(1);
    tft.fillScreen(ST77XX_BLACK);
    tft.invertDisplay(false);
  }

  bool initRadio() {
    Serial.println("[SI4703] Starting radio init...");
    
    Wire.beginTransmission(SI4703_ADDR);
    byte error = Wire.endTransmission();
    if (error != 0) {
      Serial.print("[SI4703] Not on I2C (err ");
      Serial.print(error);
      Serial.println(") — skip");
      si4703Powered = false;
      return false;
    }
    
    Serial.println("[SI4703] I2C OK, calling radio.setup...");
    radio.setup(RADIO_SDAPIN, RADIO_SCLPIN);
    radio.setup(RADIO_FMSPACING, RADIO_FMSPACING_100);
    radio.setup(RADIO_DEEMPHASIS, RADIO_DEEMPHASIS_50);
    radio.initWire(Wire);
    
    // Verify radio initialization
    Wire.beginTransmission(SI4703_ADDR);
    error = Wire.endTransmission();
    
    if (error != 0) {
      Serial.print("[I2C] Error after radio initialization: ");
      Serial.println(error);
      si4703Powered = false;
      return false;
    }
    
    Serial.println("[SI4703] Radio library OK");
    radio.setBandFrequency(RADIO_BAND, DEFAULT_FREQ);
    radio.setMono(false);
    radio.setMute(false);
    radio.setVolume(DEFAULT_VOLUME);
    radio.setup(RADIO_RESETPIN, RESET_PIN);
    si4703Powered = true;
    return true;
  }

  void initButtons() {
    pinMode(MCP_INT_A_PIN, INPUT);
    pinMode(MCP_INT_B_PIN, INPUT);
    lastMutePress = lastModePress = lastSeekPressUp = lastSeekPressDown = 0;
  }

  void drawInitialScreen() {
    drawSourceBar();
    drawSetupButton();
    updateMainContent();
    updateVolumeDisplay();
    updateRpiPlayIndicator(true);
    updatePcPlayIndicator(true);
  }

  // Top source bar — the ONLY definition of its layout (main screen + util mode).
  // Must match touch hit-test in checkTouch(): 5 buttons × 64px, order PCA, PCD, RPI, BT, TUN.
  // The red "selected" underline is drawn separately by updateSelectedSourceDisplay().
  void drawSourceBar() {
    tft.setTextWrap(false);
    const int w = 64;
    tft.fillRect(0 * w, 0, w, 60, CUSTOM_DARKGREEN); // PCA
    tft.fillRect(1 * w, 0, w, 60, ST77XX_RED);      // PCD
    tft.fillRect(2 * w, 0, w, 60, CUSTOM_GREY);     // RPI
    tft.fillRect(3 * w, 0, w, 60, ST77XX_BLUE);     // BT
    tft.fillRect(4 * w, 0, w, 60, ST77XX_ORANGE);   // TUN
    // Underline band
    tft.fillRect(0, 50, 320, 15, ST77XX_BLACK);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(6, 20);   tft.print("PCA");
    tft.setCursor(70, 20);  tft.print("PCD");
    tft.setCursor(138, 20); tft.print("RPI");
    tft.setCursor(214, 20); tft.print("BT");
    tft.setCursor(270, 20); tft.print("TUN");
  }

  void drawSetupButton() {
    tft.fillRect(SETUP_BUTTON_X_MIN, SETUP_BUTTON_Y_MIN, SETUP_BUTTON_WIDTH, SETUP_BUTTON_HEIGHT, ST77XX_RED);
    tft.setTextColor(ST77XX_GREEN);
    tft.setTextSize(2);
    tft.setCursor(268, 212);
    tft.print("Util");
  }

  // Redraw the full EQ setup screen.
  void drawsetScreen() {
    tft.fillRect(0, 100, SCREEN_WIDTH, 100, ST77XX_BLACK);
    tft.setTextSize(2);
    const int labelY = 67;
    const char *labels[] = { "Bass", "Mids", "Treb", "Gain" };
    const int labelX[] = { 17, 97, 177, 257 };
    for (int i = 0; i < 4; i++) {
      tft.setCursor(labelX[i], labelY);
      if (utilMode && (i == eqIndex))
        tft.setTextColor(ST77XX_YELLOW);
      else
        tft.setTextColor(ST77XX_WHITE);
      tft.print(labels[i]);
    }
    // tft.setCursor(17, 210);
    // tft.setTextColor(ST77XX_WHITE);
    // tft.print("Link settings");

    const int rectWidth = 76;
    const int rectHeight = 40;
    const int xStep = 80;
    const int plusRectY = 88;
    tft.setTextSize(3);
    tft.setTextColor(ST77XX_BLACK);
    for (int i = 0; i < 4; i++) {
      int rectX = i * xStep;
      tft.fillRect(rectX, plusRectY, rectWidth, rectHeight, ST77XX_WHITE);
      tft.setCursor(rectX + 30, plusRectY + 10);
      tft.print("+");
    }
    const int minusRectY = 156;
    for (int i = 0; i < 4; i++) {
      int rectX = i * xStep;
      tft.fillRect(rectX, minusRectY, rectWidth, rectHeight, CUSTOM_LIGHTGREY);
      tft.setCursor(rectX + 30, minusRectY + 12);
      tft.print("-");
    }
    tft.setTextSize(2);
    const int valueY = 134;
    int values[] = { Bass, Middle, Treble, Gain };
    const int valueX[] = { 14, 94, 174, 259 };
    for (int i = 0; i < 4; i++) {
      tft.setCursor(valueX[i], valueY);
      char buf[5];
      sprintf(buf, "%3d", values[i]);
      if (utilMode && (i == eqIndex))
        tft.setTextColor(ST77XX_YELLOW);
      else
        tft.setTextColor(ST77XX_WHITE);
      tft.print(buf);
    }
  }

  void toggleUtilMode() {
    static unsigned long lastToggle = 0;
    if (millis() - lastToggle < 700) return;  // debounce mai mare ca sa nu se faca ecran alb
    lastToggle = millis();
    yield();
    if (utilMode) {
        // Intrare mod util: golim zona, apoi desenam (evita ecran alb / garbage)
        eqEditMode = false;
        setEncoderCount(0);
        tft.fillRect(0, 60, SCREEN_WIDTH, SCREEN_HEIGHT - 60, ST77XX_BLACK);
        yield();
        drawUtilButton();
        yield();
        drawsetScreen();
        yield();
        showTime();
        wasSetup = true;
        lastUtilActivity = millis();
    } else {
        // Exiting util mode
        tft.fillRect(0, 60, 320, 200, ST77XX_BLACK);
        drawInitialScreen();
        updateMainContent();
        updateVolumeDisplay();
        updateSelectedSourceDisplay();
        showTime();
        wasSetup = false;
        setEncoderCount(currentVolume);
        encoderLastEncVal = currentVolume;
    }
    // Print IP address to Serial when util mode is activated
    if (utilMode && WiFi.status() == WL_CONNECTED) {
        IPAddress ip = WiFi.localIP();
        char ipStr[20];
        sprintf(ipStr, "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
        // Serial.print("Device IP address: ");
        // Serial.println(ipStr);
    }
  }

  void updateSelectedSourceDisplay() {
    // Red underline under selected source in the 5-button top bar.
    const int w = 64;
    tft.fillRect(0, 50, 320, 15, ST77XX_BLACK);
    int idx = 0;
    if (sursa == 4) idx = 0;       // PCA
    else if (sursa == 5) idx = 1;  // PCD
    else if (sursa == 3) idx = 2;  // RPI
    else if (sursa == 2) idx = 3;  // BT
    else if (sursa == 1) idx = 4;  // TUN
    tft.fillRect(idx * w, 50, w, 15, ST77XX_RED);
  }

  void updateMainContent() {
    static int lastRenderedSource = -1;
    // On any source change, clear the full content area once
    // to prevent leftovers between differently laid out screens.
    if (lastRenderedSource != -1 && lastRenderedSource != sursa) {
      tft.fillRect(0, 60, 320, 140, ST77XX_BLACK);
      // Force full time/date repaint after leaving/entering RPI layouts.
      forceFullTimeRedraw = true;
    }
    tft.fillRect(0, 110, 320, 50, ST77XX_BLACK);
    if (sursa == 1) {
      tft.fillRect(25, 160, 220, 40, ST77XX_BLACK);
      tft.setTextColor(ST77XX_ORANGE);
      tft.setTextSize(3);
      tft.setCursor(25, 165);
      tft.print(currentFrequency, 2);
      tft.print(" MHz");
      drawSeekButton();
      if (rtUpdated) {
        displayRadioText();
        rtUpdated = false;
      }
    } else if (sursa == 3) {
      tft.fillRect(0, 60, 320, 140, ST77XX_BLACK);
      // Transport row: 3×70px (touch hitboxes = TRANSPORT_BTN*_X .. *_X_MAX on mappedX).
      tft.fillRect(TRANSPORT_BTN0_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, CUSTOM_DARKGREEN);
      tft.fillRect(TRANSPORT_BTN1_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, ST77XX_ORANGE);
      tft.fillRect(TRANSPORT_BTN2_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, CUSTOM_DARKGREEN);
      redrawTransportPrevNextIcons();
      updateRpiTransportPlayIcon(true);
      {
        // RPI source: badge "Moode" (colored by player state) instead of the small status/file rows.
        drawSourceBadge(rpiConnected ? "Moode" : "Moode offline", rpiStateBuf, rpiConnected, SCREEN_WIDTH, true);
        tft.setTextColor(ST77XX_CYAN);

        updateRpiTitleTicker(true);
        tft.fillRect(0, 123, SCREEN_WIDTH, 20, ST77XX_BLACK);
        tft.setTextSize(2);
        tft.setTextColor(ST77XX_WHITE);
        tft.setCursor(0, 125);
        {
          char artistDisp[40];
          fmtShorten(rpiArtistBuf, 30, artistDisp, sizeof(artistDisp));
          tft.print(artistDisp);
        }
      }
    } else if (sursa == 4) {
      // PCA: analog input (IN1) - show "PC analogic" overlay.
      tft.fillRect(0, 60, 320, 140, ST77XX_BLACK);
      // No transport buttons on PCA.
      tft.setTextSize(3);
      tft.setTextColor(ST77XX_WHITE);
      const char *msg = "PC analogic";
      int16_t x1, y1;
      uint16_t w, h;
      tft.getTextBounds(msg, 0, 0, &x1, &y1, &w, &h);
      const int cx = (SCREEN_WIDTH - (int)w) / 2;
      const int cy = 60 + (140 - (int)h) / 2;
      tft.setCursor(cx, cy);
      tft.print(msg);
      pcAnalogUi = true;
    } else if (sursa == 5) {
      // PCD: foobar metadata/controls.
      pcAnalogUi = false;
      tft.fillRect(0, 60, 320, 140, ST77XX_BLACK);
      tft.fillRect(TRANSPORT_BTN0_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, CUSTOM_DARKGREEN);
      tft.fillRect(TRANSPORT_BTN1_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, ST77XX_ORANGE);
      tft.fillRect(TRANSPORT_BTN2_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, CUSTOM_DARKGREEN);
      redrawTransportPrevNextIcons();
      updateRpiTransportPlayIcon(true);
      updatePcNowPlayingUi(true);
      vuInvalidate();  // the content clear above wiped the VU column; vuTick() repaints it
    } else {
      tft.setTextColor(ST77XX_WHITE);
      tft.setTextSize(3);
      tft.setCursor(60, 135);
      tft.fillRect(0, 120, 320, 70, ST77XX_BLACK);
      tft.print(sourceNames[sursa]);
    }
    lastRenderedSource = sursa;
  }

  void drawSeekButton() {
    tft.fillTriangle(280, 160, 310, 175, 280, 190, CUSTOM_DARKGREEN);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setCursor(285, 172);
    tft.print("UP");
    tft.fillTriangle(245, 160, 215, 175, 245, 190, CUSTOM_DARKGREEN);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setCursor(230, 172);
    tft.print("DN");
  }

  void drawVolumeBarTriangle(uint16_t color) {
    tft.fillTriangle(VOL_TRI_LEFT_X, VOL_TRI_Y_BOT, VOL_TRI_APEX_X, VOL_TRI_Y_MID,
                     VOL_TRI_LEFT_X, VOL_TRI_Y_TOP, color);
  }

  // TUN only: erase freq marker on the left edge without touching transport PREV (x>=20).
  void clearFrequencyBarTriangle() {
    tft.fillRect(FREQ_TRI_LEFT_X, FREQ_TRI_Y_TOP, FREQ_IND_CLEAR_W,
                 FREQ_TRI_Y_BOT - FREQ_TRI_Y_TOP + 1, ST77XX_BLACK);
  }

  void redrawTransportPrevNextIcons() {
    if (sursa != 3 && sursa != 5) return;
    tft.setTextColor(ST77XX_WHITE);
    tft.fillTriangle(20, 171, 34, 161, 34, 181, ST77XX_WHITE);
    tft.fillTriangle(38, 171, 52, 161, 52, 181, ST77XX_WHITE);
    tft.fillTriangle(166, 161, 166, 181, 180, 171, ST77XX_WHITE);
    tft.fillTriangle(184, 161, 184, 181, 198, 171, ST77XX_WHITE);
  }

  void updateVolumeDisplay() {
    if (utilMode) return;
    int barWidth = map(currentVolume, MIN_VOLUME, MAX_VOLUME, 0, VOL_BAR_MAX_WIDTH);
    tft.fillRect(barWidth, VOL_BAR_Y, SCREEN_WIDTH - barWidth - SETUP_BUTTON_WIDTH, VOL_BAR_H, CUSTOM_GREY);
    tft.fillRect(0, VOL_BAR_Y, barWidth, VOL_BAR_H, (isMuted ? ST77XX_RED : ST77XX_BLUE));
    updateModeDisplay();
  }

  void updateModeDisplay() {
    if (utilMode) return;
    if (sursa == 1) {
      if (isInVolumeMode) {
        clearFrequencyBarTriangle();
        drawVolumeBarTriangle(ST77XX_RED);
      } else {
        tft.fillTriangle(FREQ_TRI_LEFT_X, FREQ_TRI_Y_BOT, FREQ_TRI_APEX_X, FREQ_TRI_Y_MID,
                         FREQ_TRI_LEFT_X, FREQ_TRI_Y_TOP, ST77XX_RED);
        int barWidth = map(currentVolume, MIN_VOLUME, MAX_VOLUME, 0, VOL_BAR_MAX_WIDTH);
        drawVolumeBarTriangle(barWidth > 20 ? ST77XX_BLUE : CUSTOM_GREY);
      }
    } else {
      // No freq marker on RPI/PCD/BT/PCA — never black-fill over the transport row.
      drawVolumeBarTriangle(isMuted ? ST77XX_WHITE : ST77XX_RED);
      if (sursa == 3 || sursa == 5) {
        redrawTransportPrevNextIcons();
        updateRpiTransportPlayIcon(false);
      }
    }
  }

  void displayRadioText() {
    if (sursa != 1) return;
    tft.fillRect(5, 110, SCREEN_WIDTH - 10, 40, ST77XX_BLACK);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    const int maxCharsPerRow = 25;
    int len = strlen(radioText);
    if (len <= maxCharsPerRow) {
      tft.setCursor(5, 120);
      tft.print(radioText);
    } else {
      char row1[maxCharsPerRow + 1] = { 0 };
      char row2[maxCharsPerRow + 1] = { 0 };
      strncpy(row1, radioText, maxCharsPerRow);
      strncpy(row2, radioText + maxCharsPerRow, maxCharsPerRow);
      tft.setCursor(5, 110);
      tft.print(row1);
      tft.setCursor(5, 130);
      tft.print(row2);
    }
  }

  bool buttonPressed(uint8_t pin, bool &lastState, unsigned long &lastPressTime) {
    bool currentState = digitalRead(pin);
    unsigned long now = millis();

    if (currentState == LOW && lastState == HIGH && (now - lastPressTime > DEBOUNCE_DELAY)) {
      lastPressTime = now;
      lastState = currentState;
      return true;
    }
    lastState = currentState;
    return false;
  }

  void handleButtons() {
    readMcp();
    static bool lastNormalState = HIGH;
    static bool lastMuteState = HIGH, lastMode3State = HIGH;
    // In standby: doar MODE (PB5) poate trezi; restul se ignora
    if (inStandby) {
      if (mcpOk && buttonPressedMcp(MCP_PB5_MODE, lastMode3State, lastModePress)) {
        tryExitStandby();
      }
      return;
    }
    if (mcpOk && buttonPressedMcp(MCP_PB4_MUTE, lastMuteState, lastMutePress))
      toggleMute();
    // Buton MODE (PB5) = intrare in standby
    if (mcpOk && buttonPressedMcp(MCP_PB5_MODE, lastMode3State, lastModePress)) {
      enterStandby();
    }
    if (utilMode == 1) {
      if (eqButtonPressed())
        cycleEqParameter();
    } else {
      if (mcpOk && buttonPressedMcp(MCP_PB2_ENC_SW, lastNormalState, lastModePress) && !isMuted)
        toggleMode();
    }
    if (sursa != 1) return;
    if (utilMode == 1) return;
  }

  void handleEncoder() {
    if (inStandby) return;
    readMcp();
    if (utilMode) {
        static unsigned long lastEncoderUtilMs = 0;
        static int encoderUtilAccum = 0;  // divizare cu 2: 2 pasi encoder = 1 pas valoare
        const unsigned long ENCODER_UTIL_COOLDOWN_MS = 250;
        int32_t encVal = getEncoderCount();
        int step = (encVal > 0) ? 1 : ((encVal < 0) ? -1 : 0);
        if (step != 0) {
            setEncoderCount(0);
            encoderUtilAccum += step;
        }
        int applyStep = 0;
        if (encoderUtilAccum >= 2) { applyStep = 1; encoderUtilAccum -= 2; }
        else if (encoderUtilAccum <= -2) { applyStep = -1; encoderUtilAccum += 2; }
        if (applyStep != 0 && (millis() - lastEncoderUtilMs) >= ENCODER_UTIL_COOLDOWN_MS) {
            lastEncoderUtilMs = millis();
            step = applyStep;
            eqEditMode = true;
            if (eqIndex == 0) {  // Bass
                Bass = constrain(Bass + step, -7, 7);
                tda7439.setSnd(Bass, 1);
            } else if (eqIndex == 1) {  // Mids
                Middle = constrain(Middle + step, -7, 7);
                tda7439.setSnd(Middle, 2);
            } else if (eqIndex == 2) {  // Treble
                Treble = constrain(Treble + step, -7, 7);
                tda7439.setSnd(Treble, 3);
            } else if (eqIndex == 3) {  // Gain
                Gain = constrain(Gain + step, -45, 0);
                tda7439.inputGain((Gain + 45) / 3);
            }
            updateCurrentEqValueDisplay();
            saveSettings();
            flushSettingsIfDue(true);
            lastUtilActivity = millis();
        }
        return;
    }
    if (isMuted) {
        setEncoderCount(currentVolume);
        return;
    }
    if (isInVolumeMode) {
        int32_t encVal = getEncoderCount();
        int32_t diff = encVal - encoderLastEncVal;
        int32_t steps = diff / 2; // 2 pulses per step
        steps = constrain(steps, -1, 1);  // max 1 pas per citire ca sa nu sara volumul
        if (steps != 0) {
            int32_t newVolume = currentVolume + steps;
            if (newVolume < MIN_VOLUME) newVolume = MIN_VOLUME;
            if (newVolume > MAX_VOLUME) newVolume = MAX_VOLUME;
            if (newVolume != currentVolume) {
                currentVolume = newVolume;
                updateVolumeDisplay();
                oldVolume = currentVolume;
                
                Wire.beginTransmission(0x44);
                byte error = Wire.endTransmission();
                if (error == 0) {
                    tda7439.setVolume(currentVolume);
                    delay(10);
                } else {
                    // Serial.print("TDA7439 Error during encoder volume change: ");
                    // Serial.println(error);
                }
                
                saveSettings();
            }
            encoderLastEncVal += steps * 2;
        }
    } else {
        int32_t encoderValue = getEncoderCount();
        float newFreq = constrain(encoderValue * 0.1, MIN_FREQ / 100.0, MAX_FREQ / 100.0);
        if (fabs(newFreq - currentFrequency) >= 0.1) {
            currentFrequency = newFreq;
            if (si4703Powered) radio.setFrequency(currentFrequency * 100);
            clearRDSData();
            updateMainContent();
            updateModeDisplay();
            oldFrequency = currentFrequency;
            lastFrequencyChangeTime = millis();
            saveSettings();
            lastWebFreqChange = millis();
        }
    }
  }

  void readSensors() {
    readMcp();
    if (!mcpOk) return;
    static bool skipNotified = false;
    if (millis() - lastWebFreqChange < 2000) {
      if (!skipNotified) { skipNotified = true; }
      return;
    } else {
      skipNotified = false;
    }
    if (isMuted) return;

    // MEM = statie radio memorata: PA7=MEM1, PA6=MEM2, PA0=MEM3, PA1=MEM4, PA2=MEM5, PA3=MEM6
    static const uint8_t memPin[6] = { MCP_PA7_MEM1, MCP_PA6_MEM2, MCP_PA0_MEM3, MCP_PA1_MEM4, MCP_PA2_MEM5, MCP_PA3_MEM6 };
    bool presetActive = false;
    int presetIndex = -1;
    for (int i = 0; i < 6; i++) {
      if (!(cachedPortA & (1u << memPin[i]))) {
        presetActive = true;
        presetIndex = i;
        clearRDSData();
        break;
      }
    }
    if (presetActive) {
      if (lastMcpPresetIndex != presetIndex) {
        lastMcpPresetPress[presetIndex] = millis();
        lastMcpPresetIndex = presetIndex;
        clearRDSData();
      } else {
        if (millis() - lastMcpPresetPress[presetIndex] >= 3000) {
          sensor1MemFreq[presetIndex] = currentFrequency;
          tft.setCursor(249, 140);
          tft.setTextColor(ST77XX_GREEN);
          tft.setTextSize(2);
          tft.print("Set");
          setMessageActive = true;
          setMessageStart = millis();
          lastMcpPresetPress[presetIndex] = millis() + 10000;
        }
      }
      mcpPresetWasActive = true;
    } else {
      if (mcpPresetWasActive && lastMcpPresetIndex >= 0 && lastMcpPresetIndex < 6) {
        unsigned long duration = millis() - lastMcpPresetPress[lastMcpPresetIndex];
        if (duration < 3000 && millis() - lastPresetActionMs > 500) {
          lastPresetActionMs = millis();
          float newFreq = sensor1MemFreq[lastMcpPresetIndex];
          if (fabs(newFreq - currentFrequency) >= 0.1) {
            currentFrequency = newFreq;
            yield();
            if (si4703Powered) radio.setFrequency(currentFrequency * 100);
            yield();
            updateMainContent();
            yield();
            saveSettings();
          }
        }
      }
      lastMcpPresetIndex = -1;
      mcpPresetWasActive = false;
    }

    // Surse: PB6=TUN(1), PB7=BT(2), PB0=RPI(3), PB1=PC — toggle PCA(4) <-> PCD(5) (LOW = pressed)
    static bool pcBtnWasPressed = false;
    const bool pcBtnPressed = !(cachedPortB & (1u << 1));
    int newSource = sursa;
    if (!(cachedPortB & (1u << 6))) newSource = 1;   // TUN
    else if (!(cachedPortB & (1u << 7))) newSource = 2;  // BT
    else if (!(cachedPortB & (1u << 0))) newSource = 3;  // RPI
    else if (pcBtnPressed) {
      if (!pcBtnWasPressed) {
        if (sursa == 4) newSource = 5;
        else if (sursa == 5) newSource = 4;
        else newSource = 4;
      } else {
        newSource = (sursa == 4 || sursa == 5) ? sursa : 4;
      }
    }
    pcBtnWasPressed = pcBtnPressed;
    if (newSource >= 1 && newSource <= 5 && newSource != sursaVeche) {
      unsigned long now = millis();
      if (now - lastSourceChangeMs < 500) return;
      lastSourceChangeMs = now;
      pcdMode = false;
      sursa = newSource;
      if (sursa == 4) pcAnalogUi = true;
      else if (sursa == 5) pcAnalogUi = false;
      if (sursa == 3) {
        // User explicitly selected RPI on the physical panel; arm the bridge.
        rpiBridgeArmed = true;
      }
      yield();
      Wire.beginTransmission(0x44);
      byte error = Wire.endTransmission();
      if (error == 0) {
        tda7439.setVolume(currentVolume);
        tda7439.setSnd(Bass, 1);
        tda7439.setSnd(Middle, 2);
        tda7439.setSnd(Treble, 3);
        tda7439.inputGain((Gain + 45) / 3);
        setTDA7439InputForSource(sursa);
        // No extra PC audio routing mux.
      }
      yield();
      updateVolumeDisplay();
      yield();
      updateSelectedSourceDisplay();
      yield();
      updateMainContent();
      yield();
      loadEqualizer();
      sursaVeche = sursa;
      yield();
      saveSettings();
    }

    if (presetActive && lastMcpPresetIndex >= 0 && lastMcpPresetIndex == presetIndex && millis() - lastMcpPresetPress[presetIndex] >= 3000) {
      if (millis() - lastPresetActionMs > 400) {
        lastPresetActionMs = millis();
        sensor1MemFreq[presetIndex] = currentFrequency;
        saveSettings();
      }
    }
  }

  void toggleMute() {
    if (utilMode) return;
    isMuted = !isMuted;
    
    // Check TDA7439 before applying mute
    Wire.beginTransmission(0x44);
    byte error = Wire.endTransmission();
    if (error == 0) {
      // Apply mute/unmute to TDA7439
      if (isMuted) {
        tda7439.setVolume(0);
        noteTdaWrite("mute", -1, 0);
        // Serial.println("[TDA7439] Muted");
      } else {
        tda7439.setVolume(currentVolume);
        noteTdaWrite("mute", -1, currentVolume);
        // Serial.print("[TDA7439] Unmuted, restoring volume: ");
        // Serial.println(currentVolume);
      }
    } else {
      // Serial.print("[TDA7439] NACK Error during mute toggle! Error code: ");
      // Serial.println(error);
    }
    
    if (isMuted) {
        setEncoderCount(currentVolume);
    } else {
        setEncoderCount(currentVolume);
        encoderLastEncVal = currentVolume;
    }
    updateVolumeDisplay();
    saveSettings();
  }

  void toggleMode() {
    static unsigned long lastModeToggle = 0;
    const unsigned long debounceTime = 100;

    if (sursa != 1) return;

    unsigned long now = millis();
    if (now - lastModeToggle < debounceTime) return;
    lastModeToggle = now;

    isInVolumeMode = !isInVolumeMode;

    if (!isMuted) {
        if (isInVolumeMode) {
            setEncoderCount(currentVolume);
            encoderLastEncVal = getEncoderCount();
        } else {
            setEncoderCount(currentFrequency * 10);
            lastFrequencyChangeTime = millis();
        }
    }
    updateModeDisplay();
  }

  void seekUp() {
    if (sursa != 1) return;
    // Serial.println("[SEEK] Starting seek up");
    // Preflight: if bus/device not OK, try reinit to avoid freezes
    if (!detectSI4703()) {
      // Serial.println("[SEEK] SI4703 not responding; attempting reinit...");
      if (!reinitSI4703()) {
        // Serial.println("[SEEK] Reinit failed; aborting seek.");
        return;
      }
    }
    if (si4703Powered) {
      radio.seekUp(true);
      delay(100); // Give radio time to seek
      currentFrequency = radio.getFrequency() / 100.0;
      // Serial.print("[SEEK] Found frequency: ");
      // Serial.println(currentFrequency);
      oldFrequency = currentFrequency;
      clearRDSData();
      updateMainContent();
      saveSettings();
      lastWebFreqChange = millis();
    } else {
      // Serial.println("[SEEK] Radio not powered, cannot seek");
    }
  }


  void seekDown() {
    if (sursa != 1) return;
    // Serial.println("[SEEK] Starting seek down");
    // Preflight: if bus/device not OK, try reinit to avoid freezes
    if (!detectSI4703()) {
      // Serial.println("[SEEK] SI4703 not responding; attempting reinit...");
      if (!reinitSI4703()) {
        // Serial.println("[SEEK] Reinit failed; aborting seek.");
        return;
      }
    }
    if (si4703Powered) {
      radio.seekDown(true);
      delay(100); // Give radio time to seek
      currentFrequency = radio.getFrequency() / 100.0;
      // Serial.print("[SEEK] Found frequency: ");
      // Serial.println(currentFrequency);
      oldFrequency = currentFrequency;
      clearRDSData();
      updateMainContent();
      saveSettings();
      lastWebFreqChange = millis();
    } else {
      // Serial.println("[SEEK] Radio not powered, cannot seek");
    }
  }

  void clearRDSData() {
    tft.fillRect(5, 110, SCREEN_WIDTH - 10, 40, ST77XX_BLACK);
    memset(radioText, 0, sizeof(radioText));
    memset(radioTextnow, 0, sizeof(radioTextnow));
    rtUpdated = false;
    rds_b1 = rds_b2 = rds_b3 = rds_b4 = 0;
    strcpy(radioText, " ");
    strcpy(radioTextnow, " ");
  }

  void mapTouch(int rawX, int rawY, int &mappedX, int &mappedY) {
    // Keep mapped coordinates inside display bounds.
    mappedX = map(rawX, TOUCH_MIN_X, TOUCH_MAX_X, 0, SCREEN_WIDTH - 1);
    mappedY = map(rawY, TOUCH_MIN_Y, TOUCH_MAX_Y, 0, SCREEN_HEIGHT - 1);
    mappedX = constrain(mappedX, 0, SCREEN_WIDTH - 1);
    mappedY = constrain(mappedY, 0, SCREEN_HEIGHT - 1);
#if TOUCH_MIRROR_X
    mappedX = (SCREEN_WIDTH - 1) - mappedX;
#endif
#if TOUCH_MIRROR_Y
    mappedY = (SCREEN_HEIGHT - 1) - mappedY;
#endif
  }

  void saveSettings() {
    settingsDirty = true;
    settingsDirtySinceMs = millis();
  }

  void flushSettingsIfDue(bool force = false) {
    if (!settingsDirty) return;
    const unsigned long QUIET_MS = 900UL;
    const unsigned long MIN_INTERVAL_MS = 1200UL;
    unsigned long now = millis();
    if (!force) {
      if (now - settingsDirtySinceMs < QUIET_MS) return;
      if (now - lastSettingsWriteMs < MIN_INTERVAL_MS) return;
    }
    saveSettingsNow();
    lastSettingsWriteMs = now;
    settingsDirty = false;
  }

  void saveSettingsNow() {
    // #region agent log: H3 count NVS writes
    profNvsWrites++;
    // #endregion
    preferences.begin("settings", false);
    preferences.putInt("sursa", sursa);
    preferences.putInt("freq", (int)(currentFrequency * 100));
    // Per-source volume (include PCD virtual id=5); keep legacy "volume" for backward compat.
    int sid = sursa;
    preferences.putInt(("vol" + String(sid)).c_str(), currentVolume);
    preferences.putInt("volume", currentVolume);
    // Legacy flag kept for backward compatibility.
    preferences.putBool("pcdMode", (sursa == 5));

    String keyBass = "bass" + String(sid);
    String keyMiddle = "mid" + String(sid);
    String keyTreble = "treble" + String(sid);
    String keyGain = "gain" + String(sid);
    String keyBalance = "bal" + String(sid);
    preferences.putInt(keyBass.c_str(), Bass);
    preferences.putInt(keyMiddle.c_str(), Middle);
    preferences.putInt(keyTreble.c_str(), Treble);
    preferences.putInt(keyGain.c_str(), Gain);
    preferences.putInt(keyBalance.c_str(), Balance);
    for (int i = 0; i < 6; i++) {
      preferences.putFloat(("p" + String(i) + "f").c_str(), sensor1MemFreq[i]);
    }
    preferences.end();
  }

  void loadSettings() {
    preferences.begin("settings", true);
    sursa = preferences.getInt("sursa", 2);
    int freqInt = preferences.getInt("freq", DEFAULT_FREQ);
    currentFrequency = freqInt / 100.0;
    // Migrate legacy pcdMode (old: sursa=3 + pcdMode=true) to real source id=5.
    pcdMode = preferences.getBool("pcdMode", false);
    if (sursa == 3 && pcdMode) {
      sursa = 5;
      pcdMode = false;
    }
    int sid = sursa;
    currentVolume = preferences.getInt(("vol" + String(sid)).c_str(), preferences.getInt("volume", DEFAULT_VOLUME));
    // Do not force "PC analogic" overlay on PCA; keep it off by default.
    pcAnalogUi = false;
    for (int i = 0; i < 6; i++) {
      sensor1MemFreq[i] = preferences.getFloat(("p" + String(i) + "f").c_str(), defaultPresetFreqs[i]);
    }

    String keyBass = "bass" + String(sid);
    String keyMiddle = "mid" + String(sid);
    String keyTreble = "treble" + String(sid);
    String keyGain = "gain" + String(sid);
    String keyBalance = "bal" + String(sid);
    Bass = preferences.getInt(keyBass.c_str(), 0);
    Middle = preferences.getInt(keyMiddle.c_str(), 0);
    Treble = preferences.getInt(keyTreble.c_str(), 0);
    Gain = preferences.getInt(keyGain.c_str(), -30);
    Balance = preferences.getInt(keyBalance.c_str(), 0);

    preferences.end();
  }

  void loadEqualizer() {
    preferences.begin("settings", true);
    int sid = (sursa == 3 && pcdMode) ? 5 : sursa;
    String keyBass = "bass" + String(sid);
    String keyMiddle = "mid" + String(sid);
    String keyTreble = "treble" + String(sid);
    String keyGain = "gain" + String(sid);
    String keyBalance = "bal" + String(sid);
    Bass = preferences.getInt(keyBass.c_str(), 0);
    Middle = preferences.getInt(keyMiddle.c_str(), 0);
    Treble = preferences.getInt(keyTreble.c_str(), 0);
    Gain = preferences.getInt(keyGain.c_str(), -30);
    Balance = preferences.getInt(keyBalance.c_str(), 0);
    preferences.end();
  }

  void processRDSGroup(uint16_t b1, uint16_t b2, uint16_t b3, uint16_t b4) {
    if (sursa != 1) return;
    rds_b1 = b1;
    rds_b2 = b2;
    rds_b3 = b3;
    rds_b4 = b4;
    uint8_t groupType = (b2 >> 12) & 0x0F;
    if (groupType == 2) {
      uint8_t segmentAddress = b2 & 0x0F;
      char segment[5] = { char(b3 >> 8), char(b3 & 0xFF), char(b4 >> 8), char(b4 & 0xFF), '\0' };
      strncpy(&radioText[segmentAddress * 4], segment, 4);
      if (strcmp(radioText, radioTextnow) != 0) {
        strcpy(radioTextnow, " ");
        rtUpdated = true;
        strcpy(radioTextnow, radioText);
      } else {
        rtUpdated = false;
      }
    }
  }

  static void RDS_process(uint16_t b1, uint16_t b2, uint16_t b3, uint16_t b4) {
    if (instance)
      instance->processRDSGroup(b1, b2, b3, b4);
  }

  void update() {
    handleButtons();
    handleEncoder();
    if (!utilMode) {
      if (!isMuted && !isInVolumeMode && (millis() - lastFrequencyChangeTime > AUTO_MODE_SWITCH_DELAY)) {
        toggleMode();
        lastFrequencyChangeTime = millis();
      }
      // Poll RDS only when radio source is active, and throttle to ~100ms
      static unsigned long lastRdsPoll = 0;
      if (si4703Powered && sursa == 1) {
        unsigned long now = millis();
        if (now - lastRdsPoll >= 100) {
          radio.checkRDS();
          lastRdsPoll = now;
        }
        // Sample RSSI in main loop (avoid I2C from HTTP task)
        if (now - lastFmRssiPoll >= 200) {
          RADIO_INFO info;
          radio.getRadioInfo(&info);
          lastFmRssi = (int)info.rssi;
          lastFmRssiPoll = now;
        }
      }
      if (rtUpdated) updateMainContent();
      readSensors();
    }
    if (setMessageActive && millis() - setMessageStart > 3000) {
      tft.fillRect(249, 140, 35, 15, ST77XX_BLACK);
      setMessageActive = false;
    }
    // Auto-exit util mode after 20 seconds of inactivity
    if (utilMode && (millis() - lastUtilActivity > 20000)) {
      utilMode = false;
      toggleUtilMode();
    }
  }
};


//------------------------------------
// Enter/Exit Standby Helpers
//------------------------------------
FMRadioController *FMRadioController::instance = nullptr;
FMRadioController fmRadio;

static void sendStatusJson(WebServer &srv) {
  // Stream response body via sendContent to avoid heap fragmentation.
  // NOTE: caller must have already set headers + sent the 200 with empty body.
  int rssi = (!standbyState && si4703Powered && fmRadio.sursa == 1) ? (int)lastFmRssi : -1;
  int wifi = webStatusWifiRssi;
  const int sid = fmRadio.sursa;

  WebChunkedWriter w(srv);
  w.write("{");
  w.write("\"power\":\""); w.write(standbyState ? "off" : "on"); w.write("\",");
  w.write("\"mute\":\""); w.write(fmRadio.isMuted ? "on" : "off"); w.write("\",");
  w.write("\"volume\":"); w.writeInt((long)fmRadio.currentVolume); w.write(",");
  w.write("\"source\":"); w.writeInt((long)sid); w.write(",");
  w.write("\"freq\":"); w.writeFloat2((double)fmRadio.currentFrequency); w.write(",");
  w.write("\"rssi\":"); w.writeInt((long)rssi); w.write(",");
  w.write("\"wifi\":"); w.writeInt((long)wifi); w.write(",");

  w.write("\"rds\":");
  if (!standbyState && si4703Powered && fmRadio.sursa == 1) {
    w.writeJsonEscaped(fmRadio.radioTextnow);
  } else {
    w.write("\"\"");
  }
  w.write(",");

  w.write("\"rpiOnline\":"); w.write(rpiConnected ? "true" : "false"); w.write(",");
  w.write("\"rpiState\":");  w.writeJsonEscaped(rpiStateBuf);  w.write(",");
  w.write("\"rpiTitle\":");  w.writeJsonEscaped(rpiTitleBuf);  w.write(",");
  w.write("\"rpiArtist\":"); w.writeJsonEscaped(rpiArtistBuf); w.write(",");
  w.write("\"rpiFile\":");   w.writeJsonEscaped(rpiFileBuf);   w.write(",");

  w.write("\"pcOnline\":"); w.write(pcBridgeOk ? "true" : "false"); w.write(",");
  w.write("\"pcHttpCode\":"); w.writeInt((long)lastPcHttpCode); w.write(",");
  w.write("\"pcState\":");  w.writeJsonEscaped(pcStateBuf);  w.write(",");
  w.write("\"pcTitle\":");  w.writeJsonEscaped(pcTitleBuf);  w.write(",");
  w.write("\"pcArtist\":"); w.writeJsonEscaped(pcArtistBuf); w.write(",");
  w.write("\"pcExtra\":");  w.writeJsonEscaped(pcExtraBuf);  w.write(",");

  w.write("\"bass\":"); w.writeInt((long)Bass); w.write(",");
  w.write("\"middle\":"); w.writeInt((long)Middle); w.write(",");
  w.write("\"treble\":"); w.writeInt((long)Treble); w.write(",");
  w.write("\"gain\":"); w.writeInt((long)Gain); w.write(",");
  w.write("\"balance\":"); w.writeInt((long)Balance);
  w.write("}");
  w.flush();
}

// v2: minimal, non-blocking state snapshot for WebUI.
static void sendStateV2Json(WebServer &srv) {
  const int wifi = webStatusWifiRssi;
  const int rssi = (!standbyState && si4703Powered && fmRadio.sursa == 1) ? (int)lastFmRssi : -1;

  WebChunkedWriter w(srv);

  w.write("{");
  w.write("\"power\":"); w.write(standbyState ? "0" : "1"); w.write(",");
  w.write("\"mute\":"); w.write(fmRadio.isMuted ? "1" : "0"); w.write(",");
  w.write("\"volume\":"); w.writeInt((long)fmRadio.currentVolume); w.write(",");
  w.write("\"source\":"); w.writeInt((long)fmRadio.sursa); w.write(",");

  w.write("\"wifiRssi\":"); w.writeInt((long)wifi); w.write(",");

  // Diagnostics
  w.write("\"diag\":{");
  w.write("\"webTaskLastUs\":"); w.writeInt((long)webTaskLastUs); w.write(",");
  w.write("\"webTaskMaxUs\":"); w.writeInt((long)webTaskMaxUs); w.write(",");
  w.write("\"webTaskLoops\":"); w.writeInt((long)webTaskLoops); w.write(",");
  w.write("\"webTaskLastMs\":"); w.writeInt((long)webTaskLastMs); w.write(",");
  w.write("\"page\":{\"sends\":"); w.writeInt((long)webPageSends);
  w.write(",\"lastMs\":"); w.writeInt((long)webPageLastMs);
  w.write(",\"maxMs\":"); w.writeInt((long)webPageMaxMs);
  w.write(",\"maxStallMs\":"); w.writeInt((long)webPageMaxStallMs);
  w.write(",\"zeroWrites\":"); w.writeInt((long)webPageZeroWrites);
  w.write(",\"incomplete\":"); w.writeInt((long)webPageIncomplete); w.write("},");
  w.write("\"vu\":{\"packets\":"); w.writeInt((long)vuDiagPackets);
  w.write(",\"maxLoopGapMs\":"); w.writeInt((long)vuDiagMaxGapMs); w.write("},");
  vuDiagMaxGapMs = 0;
  w.write("\"pc\":{");
  w.write("\"okCount\":"); w.writeInt((long)pcOkCount); w.write(",");
  w.write("\"failCount\":"); w.writeInt((long)pcFailCount); w.write(",");
  w.write("\"connectFail\":"); w.writeInt((long)pcConnectFailCount); w.write(",");
  w.write("\"readFail\":"); w.writeInt((long)pcReadFailCount); w.write(",");
  w.write("\"lastOkMs\":"); w.writeInt((long)pcLastOkMs); w.write(",");
  w.write("\"lastFailMs\":"); w.writeInt((long)pcLastFailMs); w.write(",");
  w.write("\"lastFailCode\":"); w.writeInt((long)pcLastFailCode); w.write(",");
  w.write("\"lastDtMs\":"); w.writeInt((long)pcLastDtMs);
  w.write("}");
  w.write("},");

  // Audio debug snapshot (last TDA write that could affect sound)
  w.write("\"audio\":{");
  w.write("\"tdaInput\":"); w.writeInt((long)lastTdaInput); w.write(",");
  w.write("\"tdaVolume\":"); w.writeInt((long)lastTdaVolume); w.write(",");
  w.write("\"lastWriteMs\":"); w.writeInt((long)lastTdaWriteMs); w.write(",");
  w.write("\"why\":"); w.writeJsonEscaped(lastTdaWhy);
  w.write("},");

  // Tuner
  w.write("\"tuner\":{");
  w.write("\"freq\":"); w.writeFloat2((double)fmRadio.currentFrequency); w.write(",");
  w.write("\"rssi\":"); w.writeInt((long)rssi); w.write(",");
  w.write("\"rds\":");
  if (!standbyState && si4703Powered && fmRadio.sursa == 1) w.writeJsonEscaped(fmRadio.radioTextnow);
  else w.write("\"\"");
  w.write("},");

  // RPi
  w.write("\"rpi\":{");
  w.write("\"online\":"); w.write(rpiConnected ? "true" : "false"); w.write(",");
  w.write("\"state\":");  w.writeJsonEscaped(rpiStateBuf);  w.write(",");
  w.write("\"title\":");  w.writeJsonEscaped(rpiTitleBuf);  w.write(",");
  w.write("\"artist\":"); w.writeJsonEscaped(rpiArtistBuf); w.write(",");
  w.write("\"file\":");   w.writeJsonEscaped(rpiFileBuf);
  w.write("},");

  // PC / foobar
  w.write("\"pc\":{");
  w.write("\"online\":"); w.write(pcBridgeOk ? "true" : "false"); w.write(",");
  w.write("\"httpCode\":"); w.writeInt((long)lastPcHttpCode); w.write(",");
  w.write("\"state\":");  w.writeJsonEscaped(pcStateBuf);  w.write(",");
  w.write("\"title\":");  w.writeJsonEscaped(pcTitleBuf);  w.write(",");
  w.write("\"artist\":"); w.writeJsonEscaped(pcArtistBuf); w.write(",");
  w.write("\"extra\":");  w.writeJsonEscaped(pcExtraBuf);
  w.write("},");

  // EQ
  w.write("\"eq\":{");
  w.write("\"bass\":"); w.writeInt((long)Bass); w.write(",");
  w.write("\"middle\":"); w.writeInt((long)Middle); w.write(",");
  w.write("\"treble\":"); w.writeInt((long)Treble); w.write(",");
  w.write("\"gain\":"); w.writeInt((long)Gain); w.write(",");
  w.write("\"balance\":"); w.writeInt((long)Balance);
  w.write("}");

  w.write("}");
  w.flush();
}

// Generic one-line text ticker for long titles/artists, with pauses (continuous scrolling is tiring):
//   show the start for TICKER_HOLD_START_MS -> scroll one char every TICKER_STEP_MS until the end
//   is visible -> hold TICKER_HOLD_END_MS -> jump back to the start -> repeat.
// step() returns true when `view` (windowLen chars + NUL) must be (re)drawn.
#define TICKER_STEP_MS        250UL
#define TICKER_HOLD_START_MS  3000UL
#define TICKER_HOLD_END_MS    2000UL
struct TextTicker {
  char base[96] = "";
  size_t idx = 0;          // first visible char
  uint8_t phase = 0;       // 0 = hold at start, 1 = scrolling, 2 = hold at end
  unsigned long phaseMs = 0;
  unsigned long lastStepMs = 0;
  // Member (not a free function) so the Arduino prototype generator can't hoist it above the struct.
  bool step(const char *text, size_t windowLen, bool force, char *view, size_t viewCap);
};

bool TextTicker::step(const char *text, size_t windowLen, bool force, char *view, size_t viewCap) {
  if (windowLen + 1 > viewCap) windowLen = viewCap - 1;
  // Trimmed copy of the input ("-" when empty).
  char cur[sizeof(base)];
  const char *s = text ? text : "";
  while (*s == ' ' || *s == '\t') s++;
  strncpy(cur, s, sizeof(cur) - 1);
  cur[sizeof(cur) - 1] = '\0';
  size_t n = strlen(cur);
  while (n > 0 && (cur[n - 1] == ' ' || cur[n - 1] == '\t')) cur[--n] = '\0';
  if (n == 0) strcpy(cur, "-");

  const unsigned long now = millis();
  bool redraw = force || strcmp(cur, base) != 0;
  if (redraw) {
    strcpy(base, cur);
    idx = 0;
    phase = 0;
    phaseMs = now;
  }
  const size_t len = strlen(base);
  if (len > windowLen) {
    const size_t lastIdx = len - windowLen;  // end of text just visible
    if (phase == 0 && now - phaseMs >= TICKER_HOLD_START_MS) {
      phase = 1;
      lastStepMs = now - TICKER_STEP_MS;  // first step right away
    }
    if (phase == 1 && now - lastStepMs >= TICKER_STEP_MS) {
      lastStepMs = now;
      if (idx < lastIdx) idx++;
      if (idx >= lastIdx) {
        phase = 2;
        phaseMs = now;
      }
      redraw = true;
    }
    if (phase == 2 && now - phaseMs >= TICKER_HOLD_END_MS) {
      idx = 0;
      phase = 0;
      phaseMs = now;
      redraw = true;
    }
  }
  if (!redraw) return false;
  memset(view, ' ', windowLen);
  const size_t vis = (len - idx < windowLen) ? (len - idx) : windowLen;
  memcpy(view, base + idx, vis);
  view[windowLen] = '\0';
  return true;
}

// Title row (yellow, y 99..123). RPI (3) shows the Moode title, PCD (5) the foobar title.
// On PCD the row shares space with the VU column, so the window is narrower (VU_TEXT_W).
static TextTicker titleTicker;
void updateRpiTitleTicker(bool forceRedraw) {
  if (standbyState || fmRadio.utilMode || (fmRadio.sursa != 3 && fmRadio.sursa != 5)) return;
  const bool onPcd = (fmRadio.sursa == 5);
  static bool lastOnPcd = false;
  if (onPcd != lastOnPcd) forceRedraw = true;  // window width changed
  lastOnPcd = onPcd;
  const size_t windowLen = onPcd ? (size_t)(VU_TEXT_W / 12) : 26;  // size-2 font = 12 px/char
  char view[40];
  if (!titleTicker.step(onPcd ? pcTitleBuf : rpiTitleBuf, windowLen, forceRedraw, view, sizeof(view))) return;

  // #region agent log: H5 ticker redraw spikes
  uint32_t t0 = micros();
  // #endregion
  fmRadio.tft.fillRect(0, 99, onPcd ? VU_TEXT_W : SCREEN_WIDTH, 24, ST77XX_BLACK);
  fmRadio.tft.setTextColor(ST77XX_YELLOW);
  fmRadio.tft.setTextSize(2);
  fmRadio.tft.setCursor(0, 101);
  fmRadio.tft.print(view);
  // #region agent log: H5 ticker redraw spikes
  uint32_t dt = micros() - t0;
  if (dt > profTickerUsMax) profTickerUsMax = dt;
  profTickerDraws++;
  // #endregion
}

void updateRpiPlayIndicator(bool forceRedraw) {
  static bool lastActive = false;
  static bool lastShown = false;

  // În standby nu atingem TFT-ul aici — altfel fillCircle gri la y~13 suprascrie header-ul ceasului.
  if (standbyState) {
    lastActive = false;
    lastShown = false;
    rpiBlinkOn = false;
    return;
  }

  bool activeScreen = !standbyState && !fmRadio.utilMode;
  bool rpiPlaying = rpiPlayingFromState(rpiStateBuf);
  bool active = activeScreen && rpiConnected && rpiPlaying;

  unsigned long now = millis();
  if (active && (forceRedraw || (now - lastRpiBlinkMs >= 500UL))) {
    rpiBlinkOn = !rpiBlinkOn;
    lastRpiBlinkMs = now;
    forceRedraw = true;
  }
  if (!active) {
    rpiBlinkOn = false;
  }

  bool showDot = active && rpiBlinkOn;
  if (!forceRedraw && active == lastActive && showDot == lastShown) return;

  fmRadio.tft.fillCircle(RPI_PLAY_DOT_X, PLAY_DOT_Y, PLAY_DOT_R + 1, CUSTOM_GREY);
  if (showDot) {
    fmRadio.tft.fillCircle(RPI_PLAY_DOT_X, PLAY_DOT_Y, PLAY_DOT_R, ST77XX_RED);
  }

  lastActive = active;
  lastShown = showDot;
}

void updatePcPlayIndicator(bool forceRedraw) {
  static bool lastActive = false;
  static bool lastShown = false;

  if (standbyState) {
    lastActive = false;
    lastShown = false;
    pcBlinkOn = false;
    return;
  }

  bool activeScreen = !standbyState && !fmRadio.utilMode;
  bool pcPlaying = rpiPlayingFromState(pcStateBuf);
  bool active = activeScreen && pcBridgeOk && pcPlaying;

  unsigned long now = millis();
  if (active && (forceRedraw || (now - lastPcBlinkMs >= 500UL))) {
    pcBlinkOn = !pcBlinkOn;
    lastPcBlinkMs = now;
    forceRedraw = true;
  }
  if (!active) {
    pcBlinkOn = false;
  }

  bool showDot = active && pcBlinkOn;
  if (!forceRedraw && active == lastActive && showDot == lastShown) return;

  // PCD button uses ST77XX_RED in the top bar — restore with red, not grey.
  fmRadio.tft.fillCircle(PCD_PLAY_DOT_X, PLAY_DOT_Y, PLAY_DOT_R + 1, ST77XX_RED);
  if (showDot) {
    fmRadio.tft.fillCircle(PCD_PLAY_DOT_X, PLAY_DOT_Y, PLAY_DOT_R, ST77XX_GREEN);
  }

  lastActive = active;
  lastShown = showDot;
}

void updateRpiTransportPlayIcon(bool forceRedraw) {
  static bool lastValid = false;
  static bool lastPlaying = false;

  // Transport play/pause only on RPI + PCD — never on PCA (analog-only screen).
  bool activeScreen = !standbyState && !fmRadio.utilMode && (fmRadio.sursa == 3 || fmRadio.sursa == 5);
  if (!activeScreen) {
    // Only wipe the transport row while the MAIN screen is shown (source switched away from RPI/PCD).
    // In standby that area holds the day/date line, in Util the EQ "-" buttons — this is called
    // from loop() every iteration, so wiping there erased "Sambata"/date and the util buttons.
    if (lastValid && !standbyState && !fmRadio.utilMode) {
      const int x0 = TRANSPORT_BTN0_X;
      const int w = (TRANSPORT_BTN2_X + TRANSPORT_BTN_W) - x0;
      fmRadio.tft.fillRect(x0, TRANSPORT_ROW_Y, w, TRANSPORT_ROW_H, ST77XX_BLACK);
    }
    lastValid = false;
    return;
  }

  const char *st = (fmRadio.sursa == 5) ? pcStateBuf : rpiStateBuf;
  bool rpiIsPlaying = rpiPlayingFromState(st);
  if (!forceRedraw && lastValid && (lastPlaying == rpiIsPlaying)) return;

  // Middle transport button: orange background + icon that indicates next action.
  fmRadio.tft.fillRect(TRANSPORT_BTN1_X, TRANSPORT_ROW_Y, TRANSPORT_BTN_W, TRANSPORT_ROW_H, ST77XX_ORANGE);
  if (rpiIsPlaying) {
    fmRadio.tft.fillRect(99, 161, 6, 20, ST77XX_WHITE);
    fmRadio.tft.fillRect(111, 161, 6, 20, ST77XX_WHITE);
  } else {
    fmRadio.tft.fillTriangle(100, 161, 100, 181, 118, 171, ST77XX_WHITE);
  }

  lastPlaying = rpiIsPlaying;
  lastValid = true;
}

//------------------------------------
// Enter/Exit Standby Helpers
//------------------------------------

static bool i2cProbeAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool i2cProbeMcpAddr() {
  if (mcpI2cAddr != 0 && i2cProbeAddr(mcpI2cAddr)) {
    cachedMcpOk = true;
    return true;
  }
  for (uint8_t addr = 0x20; addr <= 0x27; addr++) {
    if (i2cProbeAddr(addr)) {
      mcpI2cAddr = addr;
      cachedMcpOk = true;
      return true;
    }
  }
  cachedMcpOk = false;
  return false;
}

void refreshI2cPresence() {
  tda7439Present = i2cProbeAddr(0x44);
  cachedTdaOk = tda7439Present;
  cachedRtcOk = i2cProbeAddr(0x68);
  i2cProbeMcpAddr();
  mcpOk = cachedMcpOk;
  cachedSi47Ok = i2cProbeAddr(SI4703_ADDR);
  i2cAllDevicesPresent = cachedTdaOk && cachedRtcOk && cachedMcpOk && cachedSi47Ok;
  lastSystemInfoCacheMs = millis();
}

static void assertAudioPowerRailOn() {
  digitalWrite(POWER_INDICATOR_PIN, HIGH);
}

static void muteTdaIfPresent() {
  refreshI2cPresence();
  if (tda7439Present) {
    tda7439.setVolume(0);
  }
}

bool tryExitStandby() {
  if (!inStandby && !standbyState) {
    return true;
  }
  exitStandby();
  return true;
}

void enterStandby(bool bootEntry) {
  if (!bootEntry) {
    fmRadio.flushSettingsIfDue(true);
  }
  inStandby = true;
  standbyState = true;
  if (cachedRtcOk) {
    standbyStartTime = rtc.now();
  } else {
    standbyStartTime = DateTime(2020, 1, 1, 0, 0, 0);
  }
  standbyStartMs = millis();
  fmRadio.tft.fillScreen(ST77XX_BLACK);
  forceFullTimeRedraw = true;  // Force full redraw on next time update
  standbyFullRedrawPending = true;  // Ensure full standby layout repaint

  // Reset encoder count so movement during standby is ignored
  setEncoderCount(0);
  encoderLastEncVal = 0;

  // Standby = TDA mute only; GPIO33 stays HIGH permanently.
  assertAudioPowerRailOn();
  fmRadio.isMuted = true;
  muteTdaIfPresent();
  if (!bootEntry) {
    setEncoderCount(fmRadio.currentVolume);
    fmRadio.saveSettings();
    Serial.println("[STBY] Standby — TDA mute only (GPIO33=HIGH)");
  }

  showtimestandBy();
}

void exitStandby() {
  assertAudioPowerRailOn();

  inStandby = false;
  standbyState = false;
  standbyFullRedrawPending = true;
  rtc.begin();
  delay(10);

  refreshI2cPresence();
  if (!cachedSi47Ok) {
    resetSI4703Hardware();
    delay(40);
    refreshI2cPresence();
  }

  delay(100);

  // Reinit I2C si initializeaza SI4703 la power ON
  Wire.begin(RADIO_SDAPIN, RADIO_SCLPIN);
  delay(100);
  reinitSI4703();

  // Now reinitialize display and touch so TFT is not left in reset state
  fmRadio.tft.init(SCREEN_HEIGHT, SCREEN_WIDTH);
  fmRadio.tft.setRotation(1);
  fmRadio.tft.fillScreen(ST77XX_BLACK);
  fmRadio.tft.invertDisplay(false);
  fmRadio.ts.begin();

  fmRadio.tft.fillScreen(ST77XX_BLACK);
  fmRadio.drawInitialScreen();
  fmRadio.updateModeDisplay();
  fmRadio.updateSelectedSourceDisplay();
  // Serial.println("Exit standby mode");
  forceFullTimeRedraw = true;  // Force full redraw on next time update

  // Set volume to fixed startup value (ieșire din standby = fără mute pe UI, aliniat cu TDA)
  fmRadio.currentVolume = 10;
  fmRadio.isMuted = false;
  setEncoderCount(fmRadio.currentVolume);
  encoderLastEncVal = fmRadio.currentVolume;
  fmRadio.updateVolumeDisplay();

  // Re-apply saved audio settings to TDA7439 after wake
  fmRadio.loadEqualizer();
  if (tda7439Present) {
    applyTDA7439SettingsForCurrentSource();
  } else {
    Serial.println("[STBY] TDA7439 not on I2C yet — UI active, audio rail is on");
    setTDA7439InputForSource(fmRadio.sursa);
  }

  // Reset encoder to current value so no jump occurs
  if (fmRadio.isInVolumeMode)
    setEncoderCount(fmRadio.currentVolume);
  else
    setEncoderCount(fmRadio.currentFrequency * 10);
}

//------------------------------------
// Time Display Function
//------------------------------------

void showTime() {
  if (FMRadioController::instance->utilMode) return;

  DateTime now;
  if (inStandby) {
    uint32_t elapsedSec = (millis() - standbyStartMs) / 1000;
    now = standbyStartTime + TimeSpan(elapsedSec);
    showtimestandBy();
    return;
  }

  // On Raspberry and PC (foobar) sources, do not draw time/date.
  // These sources use the mid-screen area for transport/UI and time can leave artifacts.
  if (FMRadioController::instance->sursa == 3 || FMRadioController::instance->sursa == 4 || FMRadioController::instance->sursa == 5) {
    return;
  }

  now = rtc.now();

  // Without a DS3231 on the bus, rtc.now() returns garbage (e.g. 165:165:85) that used to
  // overflow these buffers. Show placeholders instead and keep exactly 8 chars for the time.
  const bool rtcValid = cachedRtcOk && now.isValid() && now.hour() < 24 && now.minute() < 60 && now.second() < 60;
  char timeStr[12];
  char dateStr[16];
  if (rtcValid) {
    snprintf(timeStr, sizeof(timeStr), "%02d:%02d:%02d", now.hour(), now.minute(), now.second());
    snprintf(dateStr, sizeof(dateStr), "%s %02d/%02d",
             FMRadioController::instance->days[now.dayOfTheWeek() % 7],
             now.day(), now.month());
  } else {
    strcpy(timeStr, "--:--:--");
    strcpy(dateStr, "-- --/--");
  }

  static char prevTimeStr[9] = "";
  static char prevDateStr[16] = "";

  const int tx = 8, ty = 75, cw = 17, ch = 24;  // time layout
  const int dx = 180, dy = 75;                  // date position

  // On forced refresh, clear the entire time/date strip first
  // to avoid leftovers after source/layout transitions.
  if (forceFullTimeRedraw) {
    FMRadioController::instance->tft.fillRect(0, ty, SCREEN_WIDTH, ch, ST77XX_BLACK);
  }

  bool redrawDate = forceFullTimeRedraw || FMRadioController::instance->wasSetup || strcmp(prevDateStr, dateStr) != 0;

  // Update time digits only if changed (clear width +3px on last char to avoid white spill from font)
  for (int i = 0; i < 8; i++) {
    if (forceFullTimeRedraw || FMRadioController::instance->wasSetup || prevTimeStr[i] != timeStr[i]) {
      int x = tx + i * cw;
      int clearW = (i == 7) ? cw + 3 : cw;  // extra pixels right of last digit to remove white artifacts
      FMRadioController::instance->tft.fillRect(x, ty, clearW, ch, ST77XX_BLACK);
      FMRadioController::instance->tft.setCursor(x, ty);
      FMRadioController::instance->tft.setTextColor(ST77XX_YELLOW);
      FMRadioController::instance->tft.setTextSize(3);
      FMRadioController::instance->tft.print(timeStr[i]);
    }
  }

  // Update the date string if needed
  if (redrawDate) {
    FMRadioController::instance->tft.fillRect(dx, dy, 140, ch, ST77XX_BLACK);
    FMRadioController::instance->tft.setCursor(dx, dy);

    // Extract day abbreviation (first 2 chars of dateStr)
    char dayPart[4] = { 0 };
    strncpy(dayPart, dateStr, 2);
    dayPart[2] = '\0';

    FMRadioController::instance->tft.setTextColor(ST77XX_WHITE);
    FMRadioController::instance->tft.print(dayPart);  // e.g., "Vi"
    FMRadioController::instance->tft.setTextColor(ST77XX_YELLOW);
    FMRadioController::instance->tft.print(&dateStr[2]);  // e.g., " 25/04"

    strcpy(prevDateStr, dateStr);
  }


  strcpy(prevTimeStr, timeStr);
  FMRadioController::instance->wasSetup = false;
  forceFullTimeRedraw = false;
}



static void drawStandbyI2cBanner(bool forceRedraw) {
  static uint8_t prevMask = 0xFF;
  uint8_t mask = 0;
  if (!cachedTdaOk) mask |= 1;
  if (!cachedMcpOk) mask |= 2;
  if (!cachedRtcOk) mask |= 4;
  if (!cachedSi47Ok) mask |= 8;
  if (touchMissing) mask |= 16;
  if (!forceRedraw && mask == prevMask) {
    return;
  }
  prevMask = mask;
  fmRadio.tft.fillRect(0, STBY_I2C_MSG_Y, SCREEN_WIDTH, STBY_I2C_MSG_H, ST77XX_BLACK);
  if (mask == 0) {
    return;
  }
  fmRadio.tft.setTextSize(1);
  fmRadio.tft.setTextColor(ST77XX_RED);
  fmRadio.tft.setCursor(5, STBY_I2C_MSG_Y + 2);
  fmRadio.tft.print("Lipsa periferice:");
  fmRadio.tft.setCursor(5, STBY_I2C_MSG_Y + 13);
  if (!cachedTdaOk) fmRadio.tft.print("TDA7439 ");
  if (!cachedMcpOk) fmRadio.tft.print("MCP ");
  if (!cachedRtcOk) fmRadio.tft.print("RTC ");
  if (!cachedSi47Ok) fmRadio.tft.print("SI4703 ");
  if (touchMissing) fmRadio.tft.print("TOUCH ");
}

void showtimestandBy() {
  if (!inStandby) return;

  uint32_t elapsedSec = (millis() - standbyStartMs) / 1000;
  DateTime now = standbyStartTime + TimeSpan(elapsedSec);

  static const char* monthsShort[] = {"Ian", "Feb", "Mar", "Apr", "Mai", "Iun", "Iul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  char timeStr[8];  // "HH:MM" + NUL; extra room silences -Wformat-overflow, only [0..4] are drawn
  snprintf(timeStr, sizeof(timeStr), "%02d%c%02d", now.hour() % 24, (elapsedSec % 2 == 0) ? ':' : ' ', now.minute() % 60);
  const char* dayStr = fmRadio.daysFull[now.dayOfTheWeek()];
  char dateStr[12];
  sprintf(dateStr, "%d %s", now.day(), monthsShort[now.month() - 1]);

  static char prevTimeStr[6] = "";
  static char prevDayStr[12] = "";
  static char prevDateStr[12] = "";

  const int timeY = 52;
  const int dayDateY = 143;
  const int dayDateLineHeight = 24;
  const int timeZoneH = dayDateY - timeY;
  const int timeSlotW = 52, timeSlotH = 56;
  const int timeX0 = (SCREEN_WIDTH - 5 * timeSlotW) / 2 - 5;

  int16_t x1, y1;
  uint16_t w, h;

  bool anyTimeSlotChanged = false;
  for (int i = 0; i < 5; i++) {
    if (prevTimeStr[i] != timeStr[i]) anyTimeSlotChanged = true;
  }
  bool dayDateChanged = (strcmp(prevDayStr, dayStr) != 0 || strcmp(prevDateStr, dateStr) != 0);
  bool needFullStandbyRedraw = forceFullTimeRedraw || standbyFullRedrawPending;
  const bool standbyDidFullRedraw = needFullStandbyRedraw;
  bool needRedrawClock = needFullStandbyRedraw || anyTimeSlotChanged || dayDateChanged;

  static char prevStandbyIp[24] = "";
  static int prevStandbyRssi = 0;
  const int barY = 202, barH = 38;
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "-";
  int rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -999;
  char rssiBuf[16];
  if (WiFi.status() == WL_CONNECTED) {
    snprintf(rssiBuf, sizeof(rssiBuf), "%d dBm", rssi);
  } else {
    strcpy(rssiBuf, "N/A");
  }
  bool rssiChanged = (rssi == -999 && prevStandbyRssi != -999) || (rssi != -999 && abs(rssi - prevStandbyRssi) >= 2);
  bool needRedrawFullBar = needFullStandbyRedraw;
  if (needFullStandbyRedraw) prevStandbyIp[0] = '\0';

  if (needFullStandbyRedraw) {
    fmRadio.tft.fillScreen(ST77XX_BLACK);
    fmRadio.tft.fillRect(0, timeY, SCREEN_WIDTH, timeZoneH, ST77XX_BLACK);
    fmRadio.tft.setTextSize(8);
    fmRadio.tft.setTextColor(CUSTOM_CYAN);
    for (int i = 0; i < 5; i++) {
      int slotX = timeX0 + i * timeSlotW;
      fmRadio.tft.setCursor(slotX, timeY);
      fmRadio.tft.print(timeStr[i]);
    }
    fmRadio.tft.setTextSize(3);
    fmRadio.tft.setTextColor(ST77XX_WHITE);
    fmRadio.tft.setCursor(5, dayDateY);
    fmRadio.tft.print(dayStr);
    fmRadio.tft.setTextColor(ST77XX_BLUE);
    fmRadio.tft.getTextBounds(dateStr, 0, 0, &x1, &y1, &w, &h);
    fmRadio.tft.setCursor(SCREEN_WIDTH - w - 5, dayDateY);
    fmRadio.tft.print(dateStr);
    strcpy(prevTimeStr, timeStr);
    strcpy(prevDayStr, dayStr);
    strcpy(prevDateStr, dateStr);
  } else {
    if (anyTimeSlotChanged) {
      fmRadio.tft.setTextSize(8);
      fmRadio.tft.setTextColor(CUSTOM_CYAN);
      for (int i = 0; i < 5; i++) {
        if (prevTimeStr[i] != timeStr[i]) {
          int slotX = timeX0 + i * timeSlotW;
          fmRadio.tft.fillRect(slotX, timeY, timeSlotW, timeSlotH, ST77XX_BLACK);
          fmRadio.tft.setCursor(slotX, timeY);
          fmRadio.tft.print(timeStr[i]);
        }
      }
      fmRadio.tft.setTextSize(3);
      strcpy(prevTimeStr, timeStr);
    }
    if (dayDateChanged) {
      fmRadio.tft.fillRect(0, dayDateY, SCREEN_WIDTH, dayDateLineHeight, ST77XX_BLACK);
      fmRadio.tft.setTextSize(3);
      fmRadio.tft.setTextColor(ST77XX_WHITE);
      fmRadio.tft.setCursor(5, dayDateY);
      fmRadio.tft.print(dayStr);
      fmRadio.tft.setTextColor(ST77XX_BLUE);
      fmRadio.tft.getTextBounds(dateStr, 0, 0, &x1, &y1, &w, &h);
      fmRadio.tft.setCursor(SCREEN_WIDTH - w - 5, dayDateY);
      fmRadio.tft.print(dateStr);
      strcpy(prevDayStr, dayStr);
      strcpy(prevDateStr, dateStr);
    }
  }

  if (needFullStandbyRedraw) {
    forceFullTimeRedraw = false;
    standbyFullRedrawPending = false;
  }

  if (needRedrawFullBar) {
    if (prevStandbyIp[0] == '\0') {
      strncpy(prevStandbyIp, ipStr.c_str(), sizeof(prevStandbyIp) - 1);
      prevStandbyIp[sizeof(prevStandbyIp) - 1] = '\0';
    }
    fmRadio.tft.fillRect(0, barY, SCREEN_WIDTH, barH, ST77XX_BLACK);
    fmRadio.tft.setTextSize(2);
    fmRadio.tft.setTextColor(CUSTOM_LIGHTGREY);
    fmRadio.tft.setCursor(5, barY + 4);
    fmRadio.tft.print(prevStandbyIp);
    fmRadio.tft.getTextBounds(rssiBuf, 0, 0, &x1, &y1, &w, &h);
    fmRadio.tft.setCursor(SCREEN_WIDTH - w - 5, barY + 4);
    fmRadio.tft.print(rssiBuf);
    prevStandbyRssi = rssi;
  } else if (rssiChanged) {
    const int rssiZoneW = 90;
    fmRadio.tft.fillRect(SCREEN_WIDTH - rssiZoneW, barY, rssiZoneW, barH, ST77XX_BLACK);
    fmRadio.tft.setTextSize(2);
    fmRadio.tft.setTextColor(CUSTOM_LIGHTGREY);
    fmRadio.tft.getTextBounds(rssiBuf, 0, 0, &x1, &y1, &w, &h);
    fmRadio.tft.setCursor(SCREEN_WIDTH - w - 5, barY + 4);
    fmRadio.tft.print(rssiBuf);
    prevStandbyRssi = rssi;
  }

  // RPI / Moode: în play → punct verde care alternează la ~1 s; altfel stare statică
  {
    const int rpiBandY = 0;
    const int rpiBandH = 40;
    const int dotCx = 16;
    const int dotCy = 18;
    const int dotR = 7;
    bool playing = rpiConnected && rpiPlayingFromState(rpiStateBuf);
    unsigned long tsec = millis() / 1000UL;
    bool flashBright = ((tsec % 2UL) == 0UL);

    static unsigned long lastStandbyRpiDrawSec = 0xFFFFFFFFUL;
    static bool lastStandbyRpiConn = false;
    static bool lastStandbyRpiPlay = false;

    bool conn = rpiConnected;
    bool needRpiBand = standbyDidFullRedraw
        || (conn != lastStandbyRpiConn)
        || (playing != lastStandbyRpiPlay)
        || (playing && (tsec != lastStandbyRpiDrawSec));

    if (needRpiBand) {
      if (playing) {
        lastStandbyRpiDrawSec = tsec;
      } else {
        lastStandbyRpiDrawSec = 0xFFFFFFFFUL;
      }
      lastStandbyRpiConn = conn;
      lastStandbyRpiPlay = playing;

      fmRadio.tft.fillRect(0, rpiBandY, SCREEN_WIDTH, rpiBandH, ST77XX_BLACK);
      uint16_t dotCol;
      if (!conn) {
        dotCol = CUSTOM_GREY;
      } else if (playing) {
        dotCol = flashBright ? ST77XX_GREEN : CUSTOM_DARKGREEN;  // ~1 s alternanță
      } else {
        dotCol = ST77XX_CYAN;
      }
      fmRadio.tft.fillCircle(dotCx, dotCy, dotR, dotCol);
      fmRadio.tft.setTextSize(2);
      fmRadio.tft.setTextColor(ST77XX_WHITE);
      fmRadio.tft.setCursor(32, 8);
      fmRadio.tft.print("RPI");
      fmRadio.tft.setTextSize(1);
      fmRadio.tft.setTextColor(CUSTOM_LIGHTGREY);
      fmRadio.tft.setCursor(92, 14);
      if (!conn) {
        fmRadio.tft.print("Moode: --");
      } else if (playing) {
        fmRadio.tft.setTextColor(flashBright ? ST77XX_GREEN : CUSTOM_GREY);
        fmRadio.tft.print("Moode: PLAY");
      } else {
        fmRadio.tft.print("Moode: ");
        fmRadio.tft.print(rpiStateBuf);
      }
    }
  }

  drawStandbyI2cBanner(needFullStandbyRedraw || standbyDidFullRedraw || dayDateChanged || anyTimeSlotChanged);
}

//------------------------------------
// Touch Handling Function
//------------------------------------
// --- Touch failsafe -------------------------------------------------------------
// With no XPT2046 on the bus (or a broken cable) MISO floats and the library reports a
// permanent "touch" with saturated values (z = 4095, x/y = 0 or 8191). Without this
// filter that produced phantom presses on Util / PCA every ~700 ms.
static bool touchPointPlausible(const TS_Point &p) {
  // Real panel readings stay well inside the 12-bit range; z of a finger press stays < ~3000.
  return p.x > 50 && p.x < 4050 && p.y > 50 && p.y < 4050 && p.z < 4000;
}

// Feed one touch sample. Returns true only when the point may be used for hit tests.
// Updates `touchMissing` (shown in the standby "Lipsa:" banner).
static bool touchHealthSample(bool touchedNow, const TS_Point &p) {
  if (!touchedNow || touchPointPlausible(p)) {
    touchImplausibleSinceMs = 0;
    if (touchMissing) {
      touchMissing = false;
      Serial.println("[TOUCH] controller OK");
    }
    return touchedNow;
  }
  const unsigned long now = millis();
  if (touchImplausibleSinceMs == 0) {
    touchImplausibleSinceMs = now | 1;  // never 0 while active
  } else if (!touchMissing && now - touchImplausibleSinceMs >= TOUCH_MISSING_AFTER_MS) {
    touchMissing = true;
    Serial.println("[TOUCH] implausible readings — controller missing? touch input ignored");
  }
  return false;
}

// Standby has no checkTouch(); probe periodically so the banner reflects touch health.
static void probeTouchHealth() {
  TS_Point p;
  const bool t = FMRadioController::instance->ts.touched();
  if (t) p = FMRadioController::instance->ts.getPoint();
  touchHealthSample(t, p);
}

void checkTouch() {
  static bool rpiTouchLatched = false;
  static bool seekTouchLatched = false;  // one seek per touch (blocking seek must not auto-repeat while held)
  TS_Point p;
  const bool touchedNow = FMRadioController::instance->ts.touched();
  if (touchedNow) p = FMRadioController::instance->ts.getPoint();
  if (!touchHealthSample(touchedNow, p)) {
    if (!touchedNow) {
      rpiTouchLatched = false;
      seekTouchLatched = false;
    }
    return;  // not touched, or implausible reading (missing/broken controller)
  }
  {
    int mappedX, mappedY;
    FMRadioController::instance->mapTouch(p.x, p.y, mappedX, mappedY);
    // Hit-test coordinate (0,0 = top-left).
    const int ux = mappedX;

  // Touch debug: print raw + mapped coordinates (throttled).
  // Enable by setting TOUCH_DEBUG to 1 (and DEBUG_SERIAL_LOGS to 1).
#ifndef TOUCH_DEBUG
#define TOUCH_DEBUG 0
#endif
#if TOUCH_DEBUG && DEBUG_SERIAL_LOGS
    static unsigned long lastTouchDbgMs = 0;
    if (millis() - lastTouchDbgMs > 120) {
      lastTouchDbgMs = millis();
      Serial.print("[TOUCH] raw=(");
      Serial.print(p.x);
      Serial.print(",");
      Serial.print(p.y);
      Serial.print(") z=");
      Serial.print(p.z);
      Serial.print(" mapped=(");
      Serial.print(mappedX);
      Serial.print(",");
      Serial.print(mappedY);
      Serial.print(") sursa=");
      Serial.println(FMRadioController::instance->sursa);
    }
#endif

    if (p.z > 10) {
      if (FMRadioController::instance->utilMode) lastUtilActivity = millis();
      // Util-mode buttons are drawn at the bottom:
      // - RTC: bottom-left (0,200..60x40)
      // - Back: bottom-right (SETUP_BUTTON_*)
      if (FMRadioController::instance->utilMode) {
        // RTC button (bottom-left)
        if (mappedX >= 0 && mappedX <= 60 && mappedY >= 200 && mappedY <= (SCREEN_HEIGHT - 1)) {
          FMRadioController::instance->rtcUpdateSuccess = syncRTCWithNTPRetries();
          FMRadioController::instance->rtcUpdateMsgMillis = millis();
          FMRadioController::instance->drawUtilButton();
          drawsetScreen();
          return;
        }
        // Back button (bottom-right)
        if (mappedX >= SETUP_BUTTON_X_MIN && mappedX <= (SETUP_BUTTON_X_MIN + SETUP_BUTTON_WIDTH - 1) &&
            mappedY >= SETUP_BUTTON_Y_MIN && mappedY <= (SETUP_BUTTON_Y_MIN + SETUP_BUTTON_HEIGHT - 1)) {
          static unsigned long lastUtil = 0;
          if (millis() - lastUtil < 700) return;  // debounce = 700 ms ca in toggleUtilMode
          lastUtil = millis();
          FMRadioController::instance->utilMode = false;
          FMRadioController::instance->toggleUtilMode();
          return;
        }
      } else {
        // Main screen: Util button (bottom-right)
        if (mappedX >= SETUP_BUTTON_X_MIN && mappedX <= (SETUP_BUTTON_X_MIN + SETUP_BUTTON_WIDTH - 1) &&
            mappedY >= SETUP_BUTTON_Y_MIN && mappedY <= (SETUP_BUTTON_Y_MIN + SETUP_BUTTON_HEIGHT - 1)) {
          static unsigned long lastUtil = 0;
          if (millis() - lastUtil < 700) return;  // debounce = 700 ms ca in toggleUtilMode
          lastUtil = millis();
          FMRadioController::instance->utilMode = true;
          FMRadioController::instance->toggleUtilMode();
          return;
        }
      }
      // In util (setup) mode, change sursa from the top source bar only (same 5×64px buttons as main screen).
      // Bottom of the screen is reserved for RTC / IP / Back and must not overlap the EQ "-" buttons.
      if (FMRadioController::instance->utilMode && mappedY >= 0 && mappedY <= 60) {
        int newSursa = 0;
        // Treat PCD as a real source here too (5 segments, same order as top bar).
        const int idx = constrain(ux / 64, 0, 4);
        static const int kSourceByIndex[5] = { 4, 5, 3, 2, 1 };
        newSursa = kSourceByIndex[idx];
        if (newSursa != 0 && newSursa != FMRadioController::instance->sursa) {
          // Save current settings before switching.
          FMRadioController::instance->saveSettings();
          // Update sursa.
          FMRadioController::instance->sursa = newSursa;
          // Keep MCP source logic from overwriting the touch-selected source.
          FMRadioController::instance->sursaVeche = FMRadioController::instance->sursa;
          FMRadioController::instance->lastSourceChangeMs = millis();
          // Load and apply EQ/gain/input/volume for the new source
          FMRadioController::instance->loadEqualizer();
          applyTDA7439SettingsForCurrentSource();
          // Instead of redrawing the full screen, update only the EQ values.
          FMRadioController::instance->updateUtilSursaChange();
          FMRadioController::instance->updateSelectedSourceDisplay();
          // drawsetScreen();
          FMRadioController::instance->saveSettings();
          lastUtilActivity = millis();
        }
        return;  // top bar touch handled; never fall through to EQ +/- hit tests
      }
      // Meter column (PCD): tap toggles VU <-> spectrum before any other hit test.
      if (vuHandleTouch(mappedX, mappedY)) return;

      // Process non-util touches.
      if (!FMRadioController::instance->utilMode) {
        // Top source bar: 5 buttons (PCA, PCD, RPI, BT, TUN) across 320px => 64px each.
        if (mappedY >= 0 && mappedY <= 60) {
          int newSursa = 0;
          const int idx = constrain(ux / 64, 0, 4);
          // Display order: PCA, PCD, RPI, BT, TUN
          static const int kSourceByIndex[5] = { 4, 5, 3, 2, 1 };
          newSursa = kSourceByIndex[idx];
          if (newSursa != 0 && newSursa != FMRadioController::instance->sursa) {
            FMRadioController::instance->sursa = newSursa;
            FMRadioController::instance->sursaVeche = FMRadioController::instance->sursa;
            FMRadioController::instance->lastSourceChangeMs = millis();
            // PCA shows "PC analogic" overlay; PCD shows Foobar metadata.
            if (newSursa == 4) pcAnalogUi = true;
            else if (newSursa == 5) pcAnalogUi = false;
            FMRadioController::instance->loadEqualizer();
            applyTDA7439SettingsForCurrentSource();
            FMRadioController::instance->updateSelectedSourceDisplay();
            FMRadioController::instance->updateMainContent();
            FMRadioController::instance->updateVolumeDisplay();
            FMRadioController::instance->saveSettings();
          }
          return;
        }
        // Transport row (Prev / Play-Pause / Next) — same mappedX system as top source bar (ux).
        const bool rpiButtonBand =
          (mappedY >= (TRANSPORT_ROW_Y - 5)) &&
          (mappedY <= (TRANSPORT_ROW_Y + TRANSPORT_ROW_H + 5));
        if ((FMRadioController::instance->sursa == 3 || FMRadioController::instance->sursa == 5) && rpiButtonBand) {
          int tbtn = -1;
          if (mappedX >= TRANSPORT_BTN0_X && mappedX < TRANSPORT_BTN0_X_MAX) {
            tbtn = 0; // left = PREV
          } else if (mappedX >= TRANSPORT_BTN1_X && mappedX < TRANSPORT_BTN1_X_MAX) {
            tbtn = 1; // center = PLAY/PAUSE
          } else if (mappedX >= TRANSPORT_BTN2_X && mappedX < TRANSPORT_BTN2_X_MAX) {
            tbtn = 2; // right = NEXT
          }

          if (tbtn >= 0) {
            if (!rpiTouchLatched) {
              rpiTouchLatched = true;
              if (FMRadioController::instance->sursa == 3) {
                if (tbtn == 0) sendRpiCommand("PREV");
                else if (tbtn == 1) sendRpiCommand("PLAYPAUSE");
                else sendRpiCommand("NEXT");
              } else {
                if (tbtn == 0) sendPcCommand("PREV");
                else if (tbtn == 1) sendPcCommand("PLAYPAUSE");
                else sendPcCommand("NEXT");
              }
            }
          } else {
            rpiTouchLatched = false;
          }
          return;
        }
        // Seek UP / DN (TUN only; seekUp/seekDown return early on other sources).
        // Latched: one seek per touch — holding the finger must not trigger repeated blocking seeks.
        // NOTE: source selection is done ONLY from the top source bar (no hidden bottom hit zone).
        const bool inSeekUp = mappedX >= SEEK_UP_X_MIN && mappedX <= SEEK_UP_X_MAX && mappedY >= SEEK_UP_Y_MIN && mappedY <= SEEK_UP_Y_MAX;
        const bool inSeekDn = mappedX >= SEEK_DN_X_MIN && mappedX <= SEEK_DN_X_MAX && mappedY >= SEEK_DN_Y_MIN && mappedY <= SEEK_DN_Y_MAX;
        if (inSeekUp || inSeekDn) {
          if (!seekTouchLatched) {
            seekTouchLatched = true;
            if (inSeekUp) FMRadioController::instance->seekUp();
            else FMRadioController::instance->seekDown();
            FMRadioController::instance->updateMainContent();
            FMRadioController::instance->saveSettings();
          }
        }
      }
    }

    auto &tft = fmRadio.tft;
    if (FMRadioController::instance->utilMode) {
      // Debounce: un singur pas la fiecare 350 ms ca nu merge direct la min/max
      static unsigned long lastEqTouchMs = 0;
      const unsigned long EQ_TOUCH_COOLDOWN_MS = 350;
      auto adjustSetting = [&](int &setting, int delta, int minVal, int maxVal, int cursorX, int cursorY) {
        if (millis() - lastEqTouchMs < EQ_TOUCH_COOLDOWN_MS) return;
        lastEqTouchMs = millis();
        if ((delta > 0 && setting >= maxVal) || (delta < 0 && setting <= minVal)) {
          tft.setCursor(cursorX, cursorY);
          tft.fillRect(cursorX, cursorY, 60, 20, ST77XX_BLACK);
          tft.setTextColor(ST77XX_RED);
          char buf[5];
          sprintf(buf, "%3d", setting);
          tft.print(buf);
          return;
        }
        setting += delta;
        tft.setCursor(cursorX, cursorY);
        tft.fillRect(cursorX, cursorY, 60, 20, ST77XX_BLACK);
        if (setting == maxVal || setting == minVal)
          tft.setTextColor(ST77XX_RED);
        else
          tft.setTextColor(ST77XX_WHITE);
        char buf[5];
        sprintf(buf, "%3d", setting);
        tft.print(buf);
        // Actualizare TDA7439 la fiecare parametru
        if (&setting == &Bass) tda7439.setSnd(Bass, 1);
        else if (&setting == &Middle) tda7439.setSnd(Middle, 2);
        else if (&setting == &Treble) tda7439.setSnd(Treble, 3);
        else if (&setting == &Gain) tda7439.inputGain((Gain + 45) / 3);
        lastUtilActivity = millis();
      };

      // UTIL EQ +/-: same column order and Y bands as drawsetScreen() (Bass..Gain left→right).
      if (mappedX >= 0 && mappedX <= 79) {
        if (mappedY >= UTIL_EQ_PLUS_Y_MIN && mappedY <= UTIL_EQ_PLUS_Y_MAX)
          adjustSetting(Bass, 1, -7, 7, 14, 134);
        else if (mappedY >= UTIL_EQ_MINUS_Y_MIN && mappedY <= UTIL_EQ_MINUS_Y_MAX)
          adjustSetting(Bass, -1, -7, 7, 14, 134);
      } else if (mappedX >= 80 && mappedX <= 159) {
        if (mappedY >= UTIL_EQ_PLUS_Y_MIN && mappedY <= UTIL_EQ_PLUS_Y_MAX)
          adjustSetting(Middle, 1, -7, 7, 94, 134);
        else if (mappedY >= UTIL_EQ_MINUS_Y_MIN && mappedY <= UTIL_EQ_MINUS_Y_MAX)
          adjustSetting(Middle, -1, -7, 7, 94, 134);
      } else if (mappedX >= 160 && mappedX <= 239) {
        if (mappedY >= UTIL_EQ_PLUS_Y_MIN && mappedY <= UTIL_EQ_PLUS_Y_MAX)
          adjustSetting(Treble, 1, -7, 7, 174, 134);
        else if (mappedY >= UTIL_EQ_MINUS_Y_MIN && mappedY <= UTIL_EQ_MINUS_Y_MAX)
          adjustSetting(Treble, -1, -7, 7, 174, 134);
      } else if (mappedX >= 240 && mappedX <= (SCREEN_WIDTH - 1)) {
        if (mappedY >= UTIL_EQ_PLUS_Y_MIN && mappedY <= UTIL_EQ_PLUS_Y_MAX)
          adjustSetting(Gain, 1, -45, 0, 259, 134);
        else if (mappedY >= UTIL_EQ_MINUS_Y_MIN && mappedY <= UTIL_EQ_MINUS_Y_MAX)
          adjustSetting(Gain, -1, -45, 0, 259, 134);
      }
    }
  }
}

//------------------------------------
// Utility Screen Draw
//------------------------------------
void drawsetScreen() {
  fmRadio.drawsetScreen();
  showTime();  // redraw time/date on top
}


// --------------------------------------------------------------------------------------------------
// TIME
// --------------------------------------------------------------------------------------------------

// WiFi credentials (replace with your actual credentials)
const char *ssid = "Turris-Slow";
const char *password = "quickprint";
const unsigned long NTP_SYNC_INTERVAL_MS = 3600000UL; // 1 hour
const uint8_t NTP_SYNC_MAX_RETRIES = 3;
const unsigned long NTP_RETRY_DELAY_MS = 1000UL;
static unsigned long nextNtpSyncDueMs = 0; // first cycle at boot, then hourly

#if defined(ARDUINO_ARCH_ESP32)
static TaskHandle_t ntpSyncTaskHandle = nullptr;
static volatile bool ntpSyncInProgress = false;
static volatile bool ntpSyncRequested = false;

static void ntpSyncTask(void *param) {
  (void)param;
  for (;;) {
    // Wait until loop() schedules a sync
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    ntpSyncInProgress = true;
    ntpSyncRequested = false;
    // Serial.println("[NTP] Background sync task running...");
    syncRTCWithNTPRetries();
    ntpSyncInProgress = false;
  }
}
#endif

//------------------------------------
// WiFi + NTP Sync Function
//------------------------------------
void connectToWiFi() {
#if !ENABLE_WIFI
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);
  Serial.println("[WiFi] OFF — ENABLE_WIFI=0 (test RF; WebUI/OTA/PC bridge HTTP indisponibile)");
  return;
#endif
  // Start WiFi in Station mode
  WiFi.mode(WIFI_STA);
  // Reduce latency caused by WiFi modem sleep
  WiFi.setSleep(false);
  WiFi.setHostname("flo-amp");
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);

  Serial.print("Connecting to WiFi");
  Serial.print("SSID: ");
  Serial.println(ssid);

  // Wait up to 15 seconds (tighter poll so Web UI / setup can continue sooner when AP is quick).
  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
    Serial.print(".");
    delay(120);
    yield();
  }

  // Check result
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ Connected!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    Serial.print("Signal Strength (RSSI): ");
    Serial.println(WiFi.RSSI());
  } else {
    Serial.println("\n❌ Failed to connect.");
    Serial.println("Please check:");
    Serial.println("1. WiFi credentials are correct");
    Serial.println("2. ESP32 is in range of the WiFi network");
    Serial.println("3. WiFi network is 2.4GHz (ESP32 doesn't support 5GHz)");
  }
}

// Dupa multe ore / standby, AP-ul poate deconecta clientul; fara reconectare ramane fara IP si Web UI + mDNS nu raspund.
void maintainWiFiConnection() {
#if !ENABLE_WIFI
  return;
#endif
  static wl_status_t prevWifi = WL_IDLE_STATUS;
  static unsigned long lastReconnectMs = 0;
  static unsigned long wifiDownSinceMs = 0;  // 0 = link is up (network watchdog, see below)
  const wl_status_t st = WiFi.status();

  if (st == WL_CONNECTED) {
    wifiDownSinceMs = 0;
    if (prevWifi != WL_CONNECTED && prevWifi != WL_IDLE_STATUS && prevWifi != WL_NO_SHIELD) {
#if defined(ARDUINO_ARCH_ESP32)
      MDNS.end();
      delay(30);
      if (MDNS.begin("flo-amp")) {
        MDNS.addService("http", "tcp", 80);
        Serial.println("mDNS OK (dupa reconectare): http://flo-amp.local");
      } else {
        Serial.println("mDNS esuat dupa reconectare — foloseste IP-ul");
      }
#endif
      Serial.print("Web UI:  http://");
      Serial.println(WiFi.localIP());
    }
    prevWifi = st;
    return;
  }

  if (prevWifi == WL_CONNECTED) {
    Serial.println("[WiFi] legatura pierduta — se incearca reconectarea periodica");
  }
  prevWifi = st;

  const unsigned long now = millis();

  // Network watchdog: reconnecting can stay stuck forever (e.g. after the router rebooted while
  // the ESP kept a half-dead association). The loop watchdog never fires here — loop() is fine,
  // only the link is gone — so reboot after WIFI_DOWN_REBOOT_MS, and only from standby, where a
  // reset interrupts nothing the user is listening to.
  if (wifiDownSinceMs == 0) wifiDownSinceMs = now | 1;  // never 0 while down
  if (standbyState && (now - wifiDownSinceMs) >= WIFI_DOWN_REBOOT_MS) {
    Serial.printf("[WiFi] fara retea de %lu s in standby -> restart\n", (now - wifiDownSinceMs) / 1000UL);
    Serial.flush();
    delay(50);
    ESP.restart();
  }

  if (now - lastReconnectMs < 20000UL) return;
  lastReconnectMs = now;

  WiFi.disconnect(false);
  delay(50);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setHostname("flo-amp");
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  Serial.println("[WiFi] WiFi.begin() (mentenanta)");
}


bool syncRTCWithNTP() {
  // Romania timezone with automatic DST (EET/EEST)
  configTzTime("EET-2EEST,M3.5.0/3,M10.5.0/4", "pool.ntp.org", "time.nist.gov");

  // Serial.print("Waiting for NTP time sync");
  const unsigned long ntpTimeoutMs = 12000;  // max 12 s ca setup-ul sa continue si web/mDNS sa porneasca
  unsigned long startMs = millis();
  time_t nowSecs = time(nullptr);
  while (nowSecs < 8 * 3600 * 2 && (millis() - startMs) < ntpTimeoutMs) {
    delay(500);
    // Serial.print(".");
    nowSecs = time(nullptr);
  }
  if ((millis() - startMs) >= ntpTimeoutMs) {
    // Serial.println(" timeout (continuing without NTP).");
    return false;
  }
  // Serial.println(" done.");

  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    // Serial.println("Failed to obtain time");
    return false;
  }

  // getLocalTime() returns local time according to TZ rules above.
  rtc.adjust(DateTime(
    timeinfo.tm_year + 1900,
    timeinfo.tm_mon + 1,
    timeinfo.tm_mday,
    timeinfo.tm_hour,
    timeinfo.tm_min,
    timeinfo.tm_sec));

  // Serial.println("RTC updated with NTP time.");
  return true;
}

bool syncRTCWithNTPRetries() {
  if (WiFi.status() != WL_CONNECTED) {
    // Serial.println("[NTP] WiFi not connected, skipping sync cycle.");
    return false;
  }

  for (uint8_t attempt = 1; attempt <= NTP_SYNC_MAX_RETRIES; attempt++) {
    // Serial.print("[NTP] Sync attempt ");
    // Serial.print(attempt);
    // Serial.print("/");
    // Serial.println(NTP_SYNC_MAX_RETRIES);

    if (syncRTCWithNTP()) {
      // Serial.println("[NTP] Sync successful.");
      return true;
    }

    if (attempt < NTP_SYNC_MAX_RETRIES) {
      delay(NTP_RETRY_DELAY_MS);
    }
  }

  // Serial.println("[NTP] 3 failed attempts. Keeping RTC time until next scheduled sync.");
  return false;
}

static bool serial2TryWriteBytes(const uint8_t *data, size_t len) {
  if (!len) return true;
  if (Serial2.availableForWrite() < (int)len) return false;
  return Serial2.write(data, len) == len;
}

static bool rpiUartEnabled = false;
bool rpiBridgeArmed = false;

static bool serial2TryPrint(const char *s) {
  if (!rpiUartEnabled) return false;
  if (!s) return true;
  size_t len = strlen(s);
  return serial2TryWriteBytes((const uint8_t *)s, len);
}

static inline bool isRpiUartMonitorActive() {
  // Keep Moode STAT alive for the RPI-button play dot on every source (not only when RPI is selected).
  return !standbyState;
}

static inline bool isRpiContextActive() {
  // Command bridge + full RPI metadata UI only on the RPI source.
  return isRpiUartMonitorActive() && (fmRadio.sursa == 3) && (!pcdMode);
}

void initRpiSerial() {
#if defined(ARDUINO_ARCH_ESP32)
  Serial2.setTxBufferSize(2048);
  Serial2.setRxBufferSize(2048);
#endif
  Serial2.begin(RPI_SERIAL_BAUD, SERIAL_8N1, RPI_SERIAL_RX_PIN, RPI_SERIAL_TX_PIN);
  rpiRxLen = 0;
  // Drop stale RX (noise, partial lines from mux/UART glitches) so the first parsed line is a clean STAT|.
  {
    int flushCap = 0;
    while (Serial2.available() && flushCap++ < 4096) {
      (void)Serial2.read();
    }
  }
  // Treat "no STAT yet" as quiet since boot — avoids `(millis()-0) >= 1800` looking like infinite RX silence.
  lastRpiRxMs = millis();
  Serial.printf("[RPI] Serial bridge initialized RX=%d TX=%d @%d\n", RPI_SERIAL_RX_PIN, RPI_SERIAL_TX_PIN, RPI_SERIAL_BAUD);
}

static void setRpiUartEnabled(bool enabled) {
  if (enabled == rpiUartEnabled) return;
  rpiUartEnabled = enabled;
  if (enabled) {
    initRpiSerial();
  } else {
    // Fully stop UART interrupts when RPi is irrelevant (prevents boot-noise flooding WiFi/WebUI).
    Serial2.end();
    pinMode(RPI_SERIAL_RX_PIN, INPUT_PULLUP);
    rpiRxLen = 0;
    rpiForceGetAtMs = 0;
    rpiWebCmdNextTryMs = 0;
    rpiWebCmdPending = false;
    rpiConnected = false;
  }
}

bool sendRpiCommand(const char *cmd) {
  unsigned long now = millis();
  if (!cmd) return true;
  if (!rpiUartEnabled) return false;
  // Guard against accidental command floods (especially PLAYPAUSE).
  if (streqLower(cmd, "PLAYPAUSE") && (now - lastRpiCmdTxMs) < 450UL) return true;
  if (lastRpiCmdTxBuf[0] && streqLower(cmd, lastRpiCmdTxBuf) && (now - lastRpiCmdTxMs) < 200UL) return true;

  char line[80];
  int n = snprintf(line, sizeof(line), "CMD|%s\n", cmd);
  if (n <= 0 || n >= (int)sizeof(line)) return true;
  if (Serial2.availableForWrite() < n) return false;

  strncpy(lastRpiCmdTxBuf, cmd, sizeof(lastRpiCmdTxBuf) - 1);
  lastRpiCmdTxBuf[sizeof(lastRpiCmdTxBuf) - 1] = '\0';
  lastRpiCmdTxMs = now;
  Serial2.write((const uint8_t *)line, (size_t)n);

  // Moode/MPD metadata can lag slightly after transport commands.
  // Schedule a short follow-up GET so the UI gets fresh title/artist after PREV/NEXT/PLAYPAUSE.
  if (streqLower(cmd, "PREV") || streqLower(cmd, "NEXT") || streqLower(cmd, "PLAYPAUSE")) {
    rpiForceGetAtMs = now + 220UL;
  }
  return true;
}

bool sendPcCommand(const char *cmd) {
  if (!cmd || !cmd[0]) return false;
  if (WiFi.status() != WL_CONNECTED) return false;
  if (!PC_BRIDGE_HOST || !PC_BRIDGE_HOST[0]) return false;

  HTTPClient http;
  String url;
  url.reserve(96);
  url = "http://";
  url += PC_BRIDGE_HOST;
  url += ":";
  url += String(PC_BRIDGE_PORT);
  url += "/cmd?c=";
  url += cmd;

  http.setTimeout(PC_BRIDGE_TIMEOUT_MS);
  if (!http.begin(url)) return false;
  int code = http.GET();
  http.end();
  bool ok = (code >= 200 && code < 300);
  // After transport commands, foobar/beefweb may report new metadata with a short delay.
  // Schedule a couple of fast /state polls so UI doesn't lag one track behind.
  if (ok) {
    if (streqLower(cmd, "NEXT") || streqLower(cmd, "PREV") || streqLower(cmd, "PLAYPAUSE") || streqLower(cmd, "PLAY") || streqLower(cmd, "PAUSE")) {
      unsigned long now = millis();
      pcForcePollAtMs1 = now + 150UL;
      pcForcePollAtMs2 = now + 650UL;
    }
  }
  return ok;
}

void setPcAnalogUi(bool enabled, bool persistPrefs) {
  if (standbyState || fmRadio.utilMode || fmRadio.sursa != 4) return;

  pcAnalogUi = enabled;

  if (pcAnalogUi) {
    // Clear the "now playing" region and show a simple analog path label.
    fmRadio.tft.fillRect(0, 60, SCREEN_WIDTH, 89, ST77XX_BLACK);
    fmRadio.tft.setTextSize(3);
    fmRadio.tft.setTextColor(ST77XX_WHITE);
    const char *msg = "PC analogic";
    int16_t x1, y1;
    uint16_t w, h;
    fmRadio.tft.getTextBounds(msg, 0, 0, &x1, &y1, &w, &h);
    const int cx = (SCREEN_WIDTH - (int)w) / 2;
    const int cy = 60 + (89 - (int)h) / 2;
    fmRadio.tft.setCursor(cx, cy);
    fmRadio.tft.print(msg);
  } else {
    updatePcNowPlayingUi(true);
  }

  if (persistPrefs) {
    fmRadio.saveSettings();
  }
}

static inline const char *skipSpaces(const char *p) {
  while (*p == ' ' || *p == '\t') p++;
  return p;
}

static void normalizePlayerState(char *st, size_t stSize) {
  (void)stSize;
  if (!st || !st[0]) return;
  // Normalize common variants so UI logic is consistent across bridges.
  if (streqLower(st, "paused")) strcpy(st, "pause");
  else if (streqLower(st, "stopped")) strcpy(st, "stop");
  else if (streqLower(st, "playing")) strcpy(st, "play");
}

static void copyTrim(char *dst, size_t dstSize, const char *start, const char *end) {
  if (dstSize == 0) return;
  start = skipSpaces(start);
  while (end > start && (end[-1] == ' ' || end[-1] == '\t')) end--;
  size_t n = (size_t)(end - start);
  if (n >= dstSize) n = dstSize - 1;
  memcpy(dst, start, n);
  dst[n] = '\0';
}

// Source badge (RPI / PCD screens): a light rounded box with the player name in dark text,
// replacing the old two small status/file rows. Box color = player state.
#define BADGE_X          0
#define BADGE_Y          (META_STATUS_Y - 2)   // 65: right under the source bar underline
#define BADGE_H          28
#define BADGE_PAD_X      10
#define BADGE_BG_PLAY    0x96F2                // light green  (150,220,150)
#define BADGE_BG_PAUSE   0xEEB1                // light yellow (235,215,140)
#define BADGE_BG_IDLE    0x8410                // grey         (130,130,130): stopped / offline
#define BADGE_TEXT       0x10E5                // dark slate   (20,30,40)

void drawSourceBadge(const char *name, const char *state, bool online, int maxW, bool force) {
  static char lastName[24] = "";
  static uint16_t lastBg = 0;
  static int lastMaxW = -1;

  char label[24];
  const int maxChars = (maxW - 2 * BADGE_PAD_X) / 12;  // size-2 font: 12 px/char
  fmtShorten((name && *name) ? name : "-", maxChars > 0 ? (size_t)maxChars : 1, label, sizeof(label));

  uint16_t bg = BADGE_BG_IDLE;
  if (online && rpiPlayingFromState(state)) bg = BADGE_BG_PLAY;
  else if (online && (streqLower(state, "pause") || streqLower(state, "paused"))) bg = BADGE_BG_PAUSE;

  if (!force && bg == lastBg && maxW == lastMaxW && strcmp(label, lastName) == 0) return;  // no flicker
  strncpy(lastName, label, sizeof(lastName) - 1);
  lastName[sizeof(lastName) - 1] = '\0';
  lastBg = bg;
  lastMaxW = maxW;

  const int w = (int)strlen(label) * 12 + 2 * BADGE_PAD_X;
  fmRadio.tft.fillRect(0, BADGE_Y, maxW, BADGE_H + 4, ST77XX_BLACK);  // clear old badge / old text rows
  fmRadio.tft.fillRoundRect(BADGE_X, BADGE_Y, w, BADGE_H, 6, bg);
  fmRadio.tft.setTextSize(2);
  fmRadio.tft.setTextColor(BADGE_TEXT);
  fmRadio.tft.setCursor(BADGE_X + BADGE_PAD_X, BADGE_Y + (BADGE_H - 16) / 2);
  fmRadio.tft.print(label);
}

// Player name for the PCD badge: the bridge sends "foobar: <format/file>" for foobar and the app
// name ("Edge", "Spotify", ...) for other Windows media apps. Take the part before ':'.
static void pcPlayerName(char *out, size_t cap) {
  if (!pcBridgeOk) {
    strncpy(out, "PC offline", cap - 1);
    out[cap - 1] = '\0';
    return;
  }
  const char *e = pcExtraBuf;
  const char *colon = strchr(e, ':');
  size_t n = colon ? (size_t)(colon - e) : strlen(e);
  while (n > 0 && e[n - 1] == ' ') n--;
  if (n == 0 || (n == 1 && e[0] == '-') || streqLower(pcStateBuf, "offline")) {
    strncpy(out, "PC", cap - 1);
    out[cap - 1] = '\0';
    return;
  }
  if (n >= cap) n = cap - 1;
  memcpy(out, e, n);
  out[n] = '\0';
}

void updatePcNowPlayingUi(bool forceRedraw) {
  if (standbyState || fmRadio.utilMode) return;
  if (!(fmRadio.sursa == 4 || fmRadio.sursa == 5)) return;
  if (fmRadio.sursa == 4 && pcAnalogUi) return;

  // Text rows end at VU_TEXT_W on PCD: the right column belongs to the VU meter.
  const int textW = (fmRadio.sursa == 5) ? VU_TEXT_W : SCREEN_WIDTH;

  // Source badge: player name, colored by state.
  {
    char player[24];
    pcPlayerName(player, sizeof(player));
    drawSourceBadge(player, pcStateBuf, pcBridgeOk, textW, forceRedraw);
  }

  // Title ticker reads pcTitleBuf directly on PCD (no longer mirrored into rpiTitleBuf,
  // which Moode UART traffic could overwrite while on PCD).
  updateRpiTitleTicker(forceRedraw);

  // Artist line (same band as RPi). On PCD it scrolls when longer than the space left of the VU.
  if (fmRadio.sursa == 5) {
    updatePcArtistTicker(forceRedraw);
    return;
  }
  fmRadio.tft.fillRect(0, 123, textW, 20, ST77XX_BLACK);
  fmRadio.tft.setTextSize(2);
  fmRadio.tft.setTextColor(ST77XX_WHITE);
  fmRadio.tft.setCursor(0, 125);
  {
    char artistDisp[40];
    fmtShorten(pcArtistBuf, textW / 12, artistDisp, sizeof(artistDisp));  // size-2 font: 12 px/char
    fmRadio.tft.print(artistDisp);
  }
}


// PCD artist line: never wider than VU_TEXT_W (keeps clear of the VU column); scrolls if long.
static TextTicker pcArtistTicker;
void updatePcArtistTicker(bool forceRedraw) {
  if (standbyState || fmRadio.utilMode || fmRadio.sursa != 5) return;
  char view[40];
  if (!pcArtistTicker.step(pcArtistBuf, VU_TEXT_W / 12, forceRedraw, view, sizeof(view))) return;
  fmRadio.tft.fillRect(0, 123, VU_TEXT_W, 20, ST77XX_BLACK);
  fmRadio.tft.setTextSize(2);
  fmRadio.tft.setTextColor(ST77XX_WHITE);
  fmRadio.tft.setCursor(0, 125);
  fmRadio.tft.print(view);
}

//------------------------------------
// VU meter (PCD screen, right column)
//------------------------------------
// The PC bridge sends b"VU2" + barL + barR + peakL + peakR at ~30 Hz, each 0..255 = bar height
// (scaling is done on the PC, see bridge_core/vu_sender.py). Purely decorative: tuned to look good.
// Drawing is incremental: only segments whose state changed are repainted, at most every
// VU_FRAME_MS, so the meter never blocks the UI or floods SPI.
static WiFiUDP vuUdp;
static bool vuUdpStarted = false;
static uint8_t vuLevelIn[2] = { 0, 0 };           // VU: level per channel (0..255)
static uint8_t vuPeakIn[2] = { 0, 0 };            // VU: peak per channel
static uint8_t vuSpecIn[VU_MAX_CELLS] = { 0 };    // spectrum: band levels (L row, then R row)
static int vuSpecBands = 0;                       // bands the PC sends (0 = none yet)
static int vuSpecRows = 1;                        // 1 = mono spectrum, 2 = stereo (L row + R row)
static unsigned long vuLastPacketMs = 0, vuLastSpecMs = 0;
static int vuCells = 2;                           // bars currently drawn (VU: 2; spectrum: rows x bands)
static int vuRows = 1;                            // 1 = VU (full height), 2 = stereo spectrum (L over R)
static int vuLit[VU_MAX_CELLS] = { 0 };           // segments lit per cell
static int vuPeak[VU_MAX_CELLS] = { 0 };
static float vuLevelF[VU_MAX_CELLS] = { 0 };      // bar length in segments (float, smooth gravity)
static float vuFallV[VU_MAX_CELLS] = { 0 };
static float vuPeakF[VU_MAX_CELLS] = { 0 };
static float vuPeakV[VU_MAX_CELLS] = { 0 };
static unsigned long vuPeakSinceMs[VU_MAX_CELLS] = { 0 };
static unsigned long vuLastPhysMs = 0;
static int vuDrawnLit[VU_MAX_CELLS];              // what is on screen (-1 = repaint needed)
static int vuDrawnPeak[VU_MAX_CELLS];
static bool vuWasActive = false;
static unsigned long vuLastFrameMs = 0;
static uint32_t vuPacketCount = 0;
bool vuSpectrumMode = false;                      // chosen by tapping the meter; VU is the default

// The socket stays open for good. Closing it outside the PCD screen (an earlier attempt at
// sparing lwIP) left it shut: repeated stop()/begin() stopped re-binding and the meter went dead.
// Packets are cheap to drop here, and lwIP queues at most a handful of them anyway.
void vuBegin() {
  vuInvalidate();
  vuUdpStarted = (vuUdp.begin(VU_UDP_PORT) == 1);
  Serial.printf("[VU] UDP %u %s\n", VU_UDP_PORT, vuUdpStarted ? "listening" : "FAILED");
}

// Force a full repaint (after the PCD screen was cleared or the mode changed).
void vuInvalidate() {
  for (int i = 0; i < VU_MAX_CELLS; i++) { vuDrawnLit[i] = -1; vuDrawnPeak[i] = -1; }
}

#define VU_AREA_W (VU_X1 - VU_X0 + 1)
#define VU_AREA_H (VU_Y1 - VU_Y0 + 1)

// Bars always rise from the bottom of their row; cells are laid out left to right
// (VU: left/right channel. Spectrum: bass on the left, treble on the right, L row over R row).
static inline int vuBandsPerRow() { return vuCells / vuRows; }
static inline int vuRowH() { return VU_AREA_H / vuRows; }
static inline int vuSegCount() { return (vuRowH() - (vuRows > 1 ? VU_ROW_GAP : 0)) / VU_SEG_PITCH; }
static inline int vuCellGap() { return vuBandsPerRow() <= 2 ? VU_COL_GAP : VU_BAND_GAP; }
static inline int vuCellW() {
  const int n = vuBandsPerRow();
  return (VU_AREA_W - (n - 1) * vuCellGap()) / n;
}

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// Segment i (1 = start .. segCount = end): gradient green -> yellow (65%) -> orange -> red.
static uint16_t vuSegColor(int i, bool lit) {
  const float t = (float)(i - 1) / (float)(vuSegCount() - 1);
  uint8_t r, g;
  if (t < 0.65f) {
    r = (uint8_t)(255.0f * (t / 0.65f));
    g = 255;
  } else {
    r = 255;
    g = (uint8_t)(255.0f * (1.0f - (t - 0.65f) / 0.35f));
  }
  if (!lit) {
    r >>= VU_UNLIT_SHIFT;
    g >>= VU_UNLIT_SHIFT;
  }
  return rgb565(r, g, 0);
}

// Draw segment `i` of cell `c`. state: 0 = off, 1 = lit, 2 = peak marker (white line).
static void vuDrawSeg(int c, int i, int state) {
  const int n = vuBandsPerRow();
  const int row = c / n, band = c % n;
  const int w = vuCellW();
  const int x = VU_X0 + band * (w + vuCellGap());
  const int baseY = VU_Y0 + (row + 1) * vuRowH() - 1;  // bottom of this row
  const int y = baseY - i * VU_SEG_PITCH + 1;
  const int h = VU_SEG_PITCH - 1;
  if (state == 2) {
    fmRadio.tft.fillRect(x, y, w, VU_PEAK_LINE_H, VU_PEAK_COLOR);
    fmRadio.tft.fillRect(x, y + VU_PEAK_LINE_H, w, h - VU_PEAK_LINE_H, vuSegColor(i, false));
  } else {
    fmRadio.tft.fillRect(x, y, w, h, vuSegColor(i, state == 1));
  }
}

static bool vuScreenActive() {
  return !standbyState && !fmRadio.utilMode && fmRadio.sursa == 5;
}

static void vuClearArea() {
  fmRadio.tft.fillRect(VU_X0, VU_Y0, VU_AREA_W, VU_AREA_H, ST77XX_BLACK);
}

static void vuResetMotion() {
  for (int i = 0; i < VU_MAX_CELLS; i++) {
    vuLevelF[i] = vuPeakF[i] = vuFallV[i] = vuPeakV[i] = 0.0f;
    vuLit[i] = vuPeak[i] = 0;
  }
}

// A tap inside the meter column switches VU <-> spectrum (PCD screen only).
bool vuHandleTouch(int x, int y) {
  if (!vuScreenActive()) return false;
  if (x < VU_X0 || x > VU_X1 || y < VU_Y0 || y > VU_Y1) return false;
  static unsigned long lastToggleMs = 0;
  const unsigned long now = millis();
  if (now - lastToggleMs < 600) return true;  // debounce; the touch is still "ours"
  lastToggleMs = now;
  vuSpectrumMode = !vuSpectrumMode;
  Serial.printf("[VU] mod: %s\n", vuSpectrumMode ? "spectru" : "VU");
  vuClearArea();
  vuResetMotion();
  vuInvalidate();
  return true;
}

void vuTick() {
  {
    static unsigned long lastCallMs = 0;
    const unsigned long t = millis();
    if (lastCallMs != 0 && t - lastCallMs > vuDiagMaxGapMs) vuDiagMaxGapMs = t - lastCallMs;
    lastCallMs = t;
  }

  const bool active = vuScreenActive();

  // 1) Drain all pending packets; keep only the newest levels.
  if (vuUdpStarted) {
    while (vuUdp.parsePacket() > 0) {
      uint8_t buf[8 + VU_MAX_CELLS];  // must hold "VS2" + n + 2 rows of bands
      const int n = vuUdp.read(buf, sizeof(buf));
      if (n >= 5 && buf[0] == 'V' && buf[1] == 'S' && (buf[2] == '1' || buf[2] == '2')) {
        // "VS1" + nbands + levels (mono) / "VS2" + nbands + L levels + R levels (stereo).
        const int rows = (buf[2] == '2') ? 2 : 1;
        int nb = buf[3];
        if (nb > VU_MAX_BANDS) nb = VU_MAX_BANDS;
        if (nb * rows > n - 4) nb = (n - 4) / rows;
        if (nb > 0) {
          for (int i = 0; i < nb * rows; i++) vuSpecIn[i] = buf[4 + i];
          vuSpecBands = nb;
          vuSpecRows = rows;
          vuLastSpecMs = millis();
          vuPacketCount++;
          vuDiagPackets++;
        }
      } else if (n >= 5 && buf[0] == 'V' && buf[1] == 'U' && (buf[2] == '1' || buf[2] == '2')) {
        // VU1: L R (one level for bar and peak). VU2: avgL avgR peakL peakR.
        vuLevelIn[0] = buf[3];
        vuLevelIn[1] = buf[4];
        const bool v2 = (buf[2] == '2' && n >= 7);
        vuPeakIn[0] = v2 ? buf[5] : buf[3];
        vuPeakIn[1] = v2 ? buf[6] : buf[4];
        vuLastPacketMs = millis();
        vuPacketCount++;
        vuDiagPackets++;
      }
    }
  }

  if (!active) {
    vuWasActive = false;
    return;  // other screens own that area; nothing to draw
  }
  if (!vuWasActive) {
    vuWasActive = true;
    vuInvalidate();
  }

  const unsigned long now = millis();
  if (now - vuLastFrameMs < VU_FRAME_MS && vuDrawnLit[0] >= 0) return;
  vuLastFrameMs = now;

  // Spectrum needs packets from the PC; fall back to the VU bars when none arrive.
  const bool specOk = vuSpectrumMode && vuSpecBands > 0 && (now - vuLastSpecMs) <= VU_TIMEOUT_MS;
  const int rows = specOk ? vuSpecRows : 1;
  const int cells = specOk ? (vuSpecBands * vuSpecRows) : 2;
  if (cells != vuCells || rows != vuRows) {   // VU (2 bars) <-> spectrum (bands, 1 or 2 rows)
    vuCells = cells;
    vuRows = rows;
    vuClearArea();
    vuResetMotion();
    vuInvalidate();
  }
  const int segs = vuSegCount();
  const bool stale = specOk ? false : ((now - vuLastPacketMs) > VU_TIMEOUT_MS);

  float dt = (vuLastPhysMs == 0) ? 0.0f : (now - vuLastPhysMs) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;  // after a long UI block, don't teleport
  vuLastPhysMs = now;

  for (int c = 0; c < vuCells; c++) {
    // 2) Bar: instant attack, falls with "gravity" (slow start, accelerating).
    const uint8_t in = specOk ? vuSpecIn[c] : vuLevelIn[c];
    const float target = stale ? 0.0f : in * (float)segs / 255.0f;
    if (target >= vuLevelF[c]) {
      vuLevelF[c] = target;
      vuFallV[c] = VU_FALL_V0;
    } else {
      vuFallV[c] += VU_FALL_ACCEL * dt;
      vuLevelF[c] -= vuFallV[c] * dt;
      if (vuLevelF[c] < target) vuLevelF[c] = target;
    }
    vuLit[c] = (int)(vuLevelF[c] + 0.5f);

    // 3) Peak marker: jumps ahead, holds, then falls back; never behind the bar.
    const float peakIn = specOk ? vuLevelF[c] : (stale ? 0.0f : vuPeakIn[c] * (float)segs / 255.0f);
    const float peakTarget = max(vuLevelF[c], peakIn);
    if (peakTarget >= vuPeakF[c]) {
      vuPeakF[c] = peakTarget;
      vuPeakV[c] = 0.0f;
      vuPeakSinceMs[c] = now;
    } else if (now - vuPeakSinceMs[c] >= VU_PEAK_HOLD_MS) {
      vuPeakV[c] += VU_PEAK_ACCEL * dt;
      vuPeakF[c] -= vuPeakV[c] * dt;
      if (vuPeakF[c] < vuLevelF[c]) vuPeakF[c] = vuLevelF[c];
    }
    vuPeak[c] = (int)(vuPeakF[c] + 0.5f);
    if (vuPeak[c] > segs) vuPeak[c] = segs;

    // 4) Repaint only what changed.
    auto segState = [&](int i) { return i <= vuLit[c] ? 1 : ((i == vuPeak[c] && vuPeak[c] > vuLit[c]) ? 2 : 0); };
    if (vuDrawnLit[c] < 0) {
      for (int i = 1; i <= segs; i++) vuDrawSeg(c, i, segState(i));
    } else {
      const int lo = min(vuDrawnLit[c], vuLit[c]) + 1;
      const int hi = max(vuDrawnLit[c], vuLit[c]);
      for (int i = lo; i <= hi; i++) vuDrawSeg(c, i, segState(i));
      const int oldPeak = vuDrawnPeak[c];
      if (oldPeak != vuPeak[c]) {
        if (oldPeak >= 1 && (oldPeak < lo || oldPeak > hi)) vuDrawSeg(c, oldPeak, segState(oldPeak));
        if (vuPeak[c] >= 1 && (vuPeak[c] < lo || vuPeak[c] > hi)) vuDrawSeg(c, vuPeak[c], segState(vuPeak[c]));
      }
    }
    vuDrawnLit[c] = vuLit[c];
    vuDrawnPeak[c] = vuPeak[c];
  }
}
void processPcStatLine(const char *line) {
  if (!line) return;
  if (strncmp(line, "STAT|", 5) != 0) return;

  const char *p = line + 5;
  const char *s1 = strchr(p, '|');
  if (!s1) return;
  const char *s2 = strchr(s1 + 1, '|');
  if (!s2) return;
  const char *s3 = strchr(s2 + 1, '|');
  if (!s3) return;

  char newState[16], newTitle[96], newArtist[96], newExtra[96];
  copyTrim(newState, sizeof(newState), p, s1);
  copyTrim(newTitle, sizeof(newTitle), s1 + 1, s2);
  copyTrim(newArtist, sizeof(newArtist), s2 + 1, s3);
  copyTrim(newExtra, sizeof(newExtra), s3 + 1, s3 + 1 + strlen(s3 + 1));

  if (newTitle[0] == '\0') strcpy(newTitle, "-");
  if (newArtist[0] == '\0') strcpy(newArtist, "-");
  if (newExtra[0] == '\0') strcpy(newExtra, "-");
  if (newState[0] == '\0') strcpy(newState, "unknown");
  normalizePlayerState(newState, sizeof(newState));

  bool stateChanged = (strcmp(newState, pcStateBuf) != 0);
  bool changed = stateChanged || (strcmp(newTitle, pcTitleBuf) != 0) || (strcmp(newArtist, pcArtistBuf) != 0) ||
                 (strcmp(newExtra, pcExtraBuf) != 0);

  strncpy(pcStateBuf, newState, sizeof(pcStateBuf) - 1);
  pcStateBuf[sizeof(pcStateBuf) - 1] = '\0';
  strncpy(pcTitleBuf, newTitle, sizeof(pcTitleBuf) - 1);
  pcTitleBuf[sizeof(pcTitleBuf) - 1] = '\0';
  strncpy(pcArtistBuf, newArtist, sizeof(pcArtistBuf) - 1);
  pcArtistBuf[sizeof(pcArtistBuf) - 1] = '\0';
  strncpy(pcExtraBuf, newExtra, sizeof(pcExtraBuf) - 1);
  pcExtraBuf[sizeof(pcExtraBuf) - 1] = '\0';

  // NOTE: "offline" here refers to Beefweb/player state, not ESP->PC bridge connectivity.
  // Bridge connectivity is tracked via lastPcHttpCode in pollPcBridge().
  lastPcRxMs = millis();

  if (!standbyState && !fmRadio.utilMode && stateChanged) {
    updatePcPlayIndicator(true);
  }

  if (changed && !standbyState && !fmRadio.utilMode && fmRadio.sursa == 5) {
    updatePcNowPlayingUi(true);
    updateRpiTransportPlayIcon(true);
  } else if (changed && !standbyState && !fmRadio.utilMode && fmRadio.sursa == 4 && !pcAnalogUi) {
    updatePcNowPlayingUi(true);
  }
}

void pollPcBridge() {
  // Poll foobar /state on every source (green PCD dot + metadata when on PCA/PCD).
  // Do NOT skip while utilMode: same rationale as pcBridgeTask() — otherwise /state never
  // updates, WebUI sticks on Offline, and transport metadata goes stale until UTIL exits.
  if (standbyState) return;
  if (WiFi.status() != WL_CONNECTED) return;
  if (!PC_BRIDGE_HOST || !PC_BRIDGE_HOST[0]) return;

#if defined(ARDUINO_ARCH_ESP32)
  // When ENABLE_PC_BRIDGE_POLLING is 1, pcBridgeTask() owns /state polling (non-blocking).
  // When it is 0, fall through and poll from loop() so WebUI/metadata still update (at cost of occasional HTTP blocking).
  if (ENABLE_PC_BRIDGE_POLLING) return;
#endif

  unsigned long now = millis();
  // When the PC bridge is offline/unreachable, frequent blocking HTTP GETs can starve WiFi/WebUI/audio.
  // Use a simple backoff to reduce load while offline; keep faster polls when online.
  static uint8_t pcFailStreak = 0;
  static unsigned long pcNextPollDueMs = 0;
  const unsigned long onlinePollMinMs = 900UL;
  const unsigned long offlinePollMinMs = 6000UL;
  if ((long)(now - pcNextPollDueMs) < 0) return;

  bool forced = false;
  if (pcForcePollAtMs1 && (long)(now - pcForcePollAtMs1) >= 0) {
    forced = true;
    pcForcePollAtMs1 = 0;
  } else if (pcForcePollAtMs2 && (long)(now - pcForcePollAtMs2) >= 0) {
    forced = true;
    pcForcePollAtMs2 = 0;
  }
  // Rate-limit: allow forced polls, otherwise use different cadence based on last known bridge status.
  const unsigned long minPoll = pcBridgeOk ? onlinePollMinMs : offlinePollMinMs;
  if (!forced && (now - lastPcPollMs < minPoll)) return;
  lastPcPollMs = now;

  HTTPClient http;
  String url;
  url.reserve(96);
  url = "http://";
  url += PC_BRIDGE_HOST;
  url += ":";
  url += String(PC_BRIDGE_PORT);
  url += "/state";

  http.setTimeout(PC_BRIDGE_TIMEOUT_MS);
  if (!http.begin(url)) {
    pcBridgeOk = false;
    lastPcHttpCode = 0;
    if (pcFailStreak < 20) pcFailStreak++;
    // Backoff grows up to ~60s while offline.
    pcNextPollDueMs = now + min(60000UL, (unsigned long)offlinePollMinMs * (unsigned long)pcFailStreak);
    // Serial spam disabled (PC bridge polling diagnostics).
    return;
  }

  uint32_t t0 = millis();
  int code = http.GET();
  uint32_t dt = millis() - t0;
  lastPcHttpCode = code;
  if (code < 200 || code >= 300) {
    http.end();
    pcBridgeOk = false;
    if (pcFailStreak < 20) pcFailStreak++;
    pcNextPollDueMs = now + min(60000UL, (unsigned long)offlinePollMinMs * (unsigned long)pcFailStreak);
    // Serial spam disabled (PC bridge polling diagnostics).
    return;
  }

  String body = http.getString();
  http.end();

  body.trim();
  pcBridgeOk = true;
  pcFailStreak = 0;
  pcNextPollDueMs = now + onlinePollMinMs;
  // Serial spam disabled (PC bridge polling diagnostics).
  processPcStatLine(body.c_str());
}

void processRpiLine(const char *line) {
  if (!line) return;
  line = skipSpaces(line);
  if (strncmp(line, "STAT|", 5) != 0) return;
  // On PCA/PCD screens, foobar reuses rpiTitleBuf etc. — still parse STAT for Moode play state/dot.
  const bool blockRpiMetadataBuffers = !standbyState && (fmRadio.sursa == 4 || fmRadio.sursa == 5);
  // #region agent log: H2 STAT redraw spikes
  profStatCount++;
  // #endregion
  // #region agent log: H5 measure full STAT handling + heap jitter
  uint32_t statT0 = micros();
  #if defined(ARDUINO_ARCH_ESP32)
  profHeapNow = ESP.getFreeHeap();
  uint32_t mh = ESP.getMinFreeHeap();
  if (mh < profHeapMin) profHeapMin = mh;
  #endif
  // #endregion
  const char *p = line + 5;
  const char *s1 = strchr(p, '|'); if (!s1) return;
  const char *s2 = strchr(s1 + 1, '|'); if (!s2) return;
  const char *s3 = strchr(s2 + 1, '|'); if (!s3) return;

  char newStateBuf[16], newTitleBuf[96], newArtistBuf[96], newFileBuf[96];
  copyTrim(newStateBuf, sizeof(newStateBuf), p, s1);
  copyTrim(newTitleBuf, sizeof(newTitleBuf), s1 + 1, s2);
  copyTrim(newArtistBuf, sizeof(newArtistBuf), s2 + 1, s3);
  copyTrim(newFileBuf, sizeof(newFileBuf), s3 + 1, s3 + 1 + strlen(s3 + 1));

  if (newTitleBuf[0] == '\0') strcpy(newTitleBuf, "-");
  if (newArtistBuf[0] == '\0') strcpy(newArtistBuf, "-");
  if (newFileBuf[0] == '\0') strcpy(newFileBuf, "-");
  if (newStateBuf[0] == '\0') strcpy(newStateBuf, "unknown");
  normalizePlayerState(newStateBuf, sizeof(newStateBuf));

  bool stateChanged = (strcmp(newStateBuf, rpiStateBuf) != 0);
  bool titleChanged = (strcmp(newTitleBuf, rpiTitleBuf) != 0);
  bool artistChanged = (strcmp(newArtistBuf, rpiArtistBuf) != 0);
  bool fileChanged = (strcmp(newFileBuf, rpiFileBuf) != 0);
  bool majorChanged = stateChanged || titleChanged || artistChanged;
  const bool wasRpiConnected = rpiConnected;
  strncpy(rpiStateBuf, newStateBuf, sizeof(rpiStateBuf) - 1);
  rpiStateBuf[sizeof(rpiStateBuf) - 1] = '\0';
  if (!blockRpiMetadataBuffers) {
    strncpy(rpiTitleBuf, newTitleBuf, sizeof(rpiTitleBuf) - 1);
    rpiTitleBuf[sizeof(rpiTitleBuf) - 1] = '\0';
    strncpy(rpiArtistBuf, newArtistBuf, sizeof(rpiArtistBuf) - 1);
    rpiArtistBuf[sizeof(rpiArtistBuf) - 1] = '\0';
    strncpy(rpiFileBuf, newFileBuf, sizeof(rpiFileBuf) - 1);
    rpiFileBuf[sizeof(rpiFileBuf) - 1] = '\0';
  }
  rpiConnected = true;
  lastRpiRxMs = millis();

  if (!standbyState && !fmRadio.utilMode && stateChanged) {
    updateRpiPlayIndicator(true);
  }

  // Live UI refresh on RPi screen (throttled) so Prev/Next updates metadata quickly.
  static unsigned long lastUiUpdateMs = 0;
  if (!blockRpiMetadataBuffers && !standbyState && !fmRadio.utilMode && (fmRadio.sursa == 3 && !pcdMode) &&
      (!wasRpiConnected || majorChanged || fileChanged)) {
    unsigned long now = millis();
    if (!wasRpiConnected || (now - lastUiUpdateMs >= 280UL)) {
      fmRadio.updateMainContent();
      updateRpiTransportPlayIcon(true);
      updateRpiPlayIndicator(true);
      lastUiUpdateMs = now;
    }
  }
  // #region agent log: H5 measure full STAT handling + heap jitter
  uint32_t statDt = micros() - statT0;
  if (statDt > profStatUsMax) profStatUsMax = statDt;
  // #endregion
}

void pollRpiSerial() {
  if (!rpiUartEnabled) return;
  // UART is only enabled when isRpiContextActive() (see tickSourceTransitionsAndBridgeIo); no split-path drain needed.
  // #region agent log: H3 measure pollRpiSerial spikes
  uint32_t t0 = micros();
  // #endregion
  // Drain enough per tick to stay ahead of bridge keepalives (avoid RX overflow / split STAT lines).
  for (int iter = 0; iter < 320 && Serial2.available(); iter++) {
    if ((iter & 31) == 31) yield();
    char c = (char)Serial2.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (rpiRxLen > 0) {
        rpiRxLine[rpiRxLen] = '\0';
        processRpiLine(rpiRxLine);
        rpiRxLen = 0;
      }
      continue;
    }
    if (rpiRxLen < (sizeof(rpiRxLine) - 1)) rpiRxLine[rpiRxLen++] = c;
  }

  unsigned long now = millis();
  if (rpiForceGetAtMs && (long)(now - rpiForceGetAtMs) >= 0) {
    if (serial2TryPrint("GET\n")) {
      lastRpiPollMs = now;
      rpiForceGetAtMs = 0;
    } else {
      rpiForceGetAtMs = now + 150UL;
    }
  }
  // If link is online keep quick refresh; if offline back off retries to reduce UART churn.
  const unsigned long onlinePollMs = 3000UL;
  const unsigned long offlinePollMs = 30000UL;
  const unsigned long pollIntervalMs = rpiConnected ? onlinePollMs : offlinePollMs;
  const unsigned long minSilenceMs = rpiConnected ? 1800UL : 8000UL;
  // Bridge already pushes STAT periodically; request GET only when updates look stale.
  if ((now - lastRpiPollMs >= pollIntervalMs) && (now - lastRpiRxMs >= minSilenceMs)) {
    if (serial2TryPrint("GET\n")) {
      lastRpiPollMs = now;
    }
  }
  if (rpiConnected && (now - lastRpiRxMs >= 5000UL)) {
    rpiConnected = false;
    if (!standbyState && !fmRadio.utilMode) {
      updateRpiPlayIndicator(true);
      if (fmRadio.sursa == 3) {
        fmRadio.updateMainContent();
      }
    }
  }
  // #region agent log: H3 measure pollRpiSerial spikes
  uint32_t dt = micros() - t0;
  if (dt > profPollUsMax) profPollUsMax = dt;
  // #endregion
}

//------------------------------------
// MCP23017 init: try 0x20..0x27 (A2,A1,A0), all 16 pins INPUT with pull-up
//------------------------------------
void initMcp() {
  mcpOk = false;
  mcpI2cAddr = 0;
  if (mcp.begin_I2C(MCP23017_ADDR)) {
    mcpI2cAddr = MCP23017_ADDR;
    mcpOk = true;
  } else {
    for (uint8_t addr = 0x20; addr <= 0x27; addr++) {
      if (addr == MCP23017_ADDR) continue;
      if (mcp.begin_I2C(addr)) {
        mcpI2cAddr = addr;
        mcpOk = true;
        break;
      }
      delay(5);
    }
  }
  if (!mcpOk) {
    Serial.println("MCP23017 not found on I2C (tried 0x20..0x27). Check SDA/SCL and A0,A1,A2.");
    return;
  }
  for (uint8_t i = 0; i < 16; i++) {
    mcp.pinMode(i, INPUT_PULLUP);
  }
  cachedPortA = (uint8_t)mcp.readGPIOAB() & 0xFF;
  cachedPortB = (uint8_t)(mcp.readGPIOAB() >> 8);
  mcpLastEncA = (cachedPortB >> 6) & 1;
  mcpLastEncB = (cachedPortB >> 7) & 1;
  Serial.print("MCP23017 OK @ 0x");
  Serial.println(mcpI2cAddr, HEX);
}

// --------------------------------------------------------------------------------------------------
// End of TIME
//------------------------------------
// Setup & Loop
//------------------------------------
void setup() {
  // IMPORTANT: Keep the DAC visible to Raspberry at boot.
  // If the I2S mux is left on Amanero during Pi boot, the ES9038 HAT may fail to probe
  // (no ALSA card => Moode "Output device" disappears) and won't recover until reboot.
  if (PC_DIGITAL_STATUS_PIN >= 0) {
    pinMode(PC_DIGITAL_STATUS_PIN, OUTPUT);
    // Default to Raspberry (non-PCD) until we load settings and apply the real source.
    const bool wantAmanero = false;
    const bool level = PC_DIGITAL_STATUS_AMANERO_LEVEL_HIGH ? wantAmanero : !wantAmanero;
    digitalWrite(PC_DIGITAL_STATUS_PIN, level ? HIGH : LOW);
  }

  Serial.begin(115200);
#if defined(ARDUINO_ARCH_ESP32)
  {
    // Why did we (re)boot? TASK_WDT => loop watchdog fired (something hung); BROWNOUT => power.
    const esp_reset_reason_t rr = esp_reset_reason();
    const char *rrName = "OTHER";
    switch (rr) {
      case ESP_RST_POWERON:  rrName = "POWERON"; break;
      case ESP_RST_SW:       rrName = "SOFTWARE"; break;
      case ESP_RST_PANIC:    rrName = "PANIC"; break;
      case ESP_RST_INT_WDT:  rrName = "INT_WDT"; break;
      case ESP_RST_TASK_WDT: rrName = "TASK_WDT"; break;
      case ESP_RST_WDT:      rrName = "WDT"; break;
      case ESP_RST_BROWNOUT: rrName = "BROWNOUT"; break;
      case ESP_RST_EXT:      rrName = "EXTERNAL"; break;
      default: break;
    }
    Serial.printf("\n[BOOT] Reset reason: %s (%d)\n", rrName, (int)rr);
  }
#endif
  delay(250);
  // Reset diagnostics (helps explain repeated "Starting setup..." loops)
#if defined(ARDUINO_ARCH_ESP32)
  Serial.print("[BOOT] resetReason: ");
  Serial.println((int)esp_reset_reason());
  Serial.print("[BOOT] heap=");
  Serial.println(ESP.getFreeHeap());
#endif
  // Boot-time TDA volume log (10s cadence for 5 minutes).
#if BOOT_TDA_VOLUME_LOG
  bootTdaLogActive = true;
  bootTdaLogNextMs = millis() + 10000UL;
  bootTdaLogUntilMs = millis() + 300000UL;
#endif
  // RPi UART is enabled only when source=RPI/standby; keep it off during boot to avoid RX noise flooding.
  setRpiUartEnabled(false);
  rpiBridgeArmed = false;
  lastSourceSeen = fmRadio.sursa;

  Serial.println("Starting setup...");

  // GPIO33: audio PSU enable — always HIGH from boot
  pinMode(POWER_INDICATOR_PIN, OUTPUT);
  digitalWrite(POWER_INDICATOR_PIN, HIGH);
  pinMode(RADIO_LED_PIN, OUTPUT);
  digitalWrite(RADIO_LED_PIN, LOW);    // Will be set in loop when FM is active

  if (PC_AUDIO_SEL_PIN >= 0) {
    pinMode(PC_AUDIO_SEL_PIN, OUTPUT);
    // Default to PCA (XMOS) on boot.
    const bool level = PC_AUDIO_SEL_ACTIVE_HIGH ? false : true;
    digitalWrite(PC_AUDIO_SEL_PIN, level ? HIGH : LOW);
  }
  // PC_DIGITAL_STATUS_PIN was already initialized at the top of setup() to keep DAC probe stable.

  // I2C: short per-transaction timeout so an empty/stuck bus cannot block boot for minutes.
  Serial.println("Initializing I2C...");
  initI2CBus();
  delay(95);

  scanI2CBus();

  tda7439Present = false;
  Serial.println("Initializing TDA7439...");
  Wire.beginTransmission(0x44);
  byte error = Wire.endTransmission();
  if (error != 0) {
    Serial.print("[TDA7439] Not present (I2C error ");
    Serial.print(error);
    Serial.println(") — continuing without TDA.");
  } else {
    tda7439Present = true;
    Serial.println("TDA7439 responding on I2C");
  }

  Wire.beginTransmission(SI4703_ADDR);
  error = Wire.endTransmission();
  if (error != 0) {
    Serial.println("[SI4703] Not on I2C yet (normal until radio reset) — will probe later.");
  }

  Serial.println("SPI.begin()");
  SPI.begin();
  Serial.println("rtc.begin()");
  if (!rtc.begin()) {
    Serial.println("[RTC] DS3231 not found — continuing without hardware clock.");
  } else {
    Serial.println("[RTC] DS3231 OK");
  }
  Serial.println("ts.begin()");
  fmRadio.ts.begin();

  initMcp();
  setEncoderCount(fmRadio.currentVolume);
  encoderLastEncVal = fmRadio.currentVolume;
  Serial.println("MCP23017 and encoder count initialized");

  Serial.println("fmRadio.loadSettings()");
  fmRadio.loadSettings();

  // TFT init is deferred until after WiFi (ESP32 SPI/display often needs re-init after radio bring-up).
  fmRadio.initButtons();
  Serial.println("[BOOT] Buttons OK — TFT init after WiFi");

  connectToWiFi();

#if defined(ARDUINO_ARCH_ESP32) && ENABLE_WIFI
  // Run scheduled (hourly) NTP sync in the background to avoid UI freezes.
  // Manual sync from the touchscreen button intentionally remains blocking.
  if (ntpSyncTaskHandle == nullptr) {
    // Pin NTP sync away from the web server task (which runs on core 0) to reduce chances
    // of WiFi/SNTP work starving HTTP handling during early boot.
    xTaskCreatePinnedToCore(ntpSyncTask, "ntpSyncTask", 4096, nullptr, 1, &ntpSyncTaskHandle, 1);
  }
  // PC bridge polling task (keeps blocking HTTP out of loop()).
  if (ENABLE_PC_BRIDGE_POLLING && pcBridgeTaskHandle == nullptr) {
    // Pin PC bridge polling to the same core as the web/WiFi work (core 0) to avoid
    // intermittent/permanent connect failures seen when running WiFiClient from core 1.
    xTaskCreatePinnedToCore(pcBridgeTask, "pcBridgeTask", 4096, nullptr, 1, &pcBridgeTaskHandle, 0);
  }
#endif

  // First scheduled cycle: delay after boot to avoid WiFi/SNTP churn while Web UI is starting up.
  // (User reported a ~10–15s post-boot freeze window.)
#if ENABLE_WIFI
  nextNtpSyncDueMs = millis() + 180000UL; // 3 minutes
#endif

#if ENABLE_WIFI
  // --- OTA SETUP ---
  ArduinoOTA.setHostname("flo-amp");
  ArduinoOTA.setPassword("quickprint");
  ArduinoOTA.onStart([]() {
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH)
      type = "sketch";
    else
      type = "filesystem";
    Serial.println("Start updating " + type);
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("\nEnd");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR) Serial.println("End Failed");
  });
  ArduinoOTA.begin();
  Serial.println("OTA Ready");
#endif

  Serial.print("[BUILD] ENABLE_WIFI=");
  Serial.println((int)ENABLE_WIFI);
  Serial.print("[BUILD] PC_ONLY_FOOBAR=");
  Serial.println((int)PC_ONLY_FOOBAR);

  if (fmRadio.sursa == 3) {
    rpiBridgeArmed = true;
    Serial.println("[RPI] Bridge armed from saved source=RPI");
  }

  // FM optional — never block boot; skip if not on I2C (no hw reset on empty bus).
  si4703Powered = false;
  if (detectSI4703()) {
    Serial.println("[SI4703] on bus — hardware reset + init");
    if (resetSI4703Hardware() && fmRadio.initRadio()) {
      fmRadio.radio.setFrequency(fmRadio.currentFrequency * 100);
      fmRadio.radio.setVolume(10);
      fmRadio.radio.attachReceiveRDS(FMRadioController::RDS_process);
      Serial.println("[SI4703] FM ready");
    } else {
      si4703Powered = false;
      Serial.println("[SI4703] init failed — FM off");
    }
  } else {
    Serial.println("[SI4703] not on I2C — FM off");
  }

  if (tda7439Present) {
    applyTDA7439SettingsForCurrentSource();
    delay(50);
    applyTDA7439SettingsForCurrentSource();
    postBootAudioApplyPending = true;
    postBootAudioApplyAt = millis() + 400;
    if (si4703Powered) {
      fmRadio.radio.setVolume(fmRadio.currentVolume);
    }
    tda7439.setVolume(fmRadio.currentVolume);
    noteTdaWrite("boot", -1, fmRadio.currentVolume);
  } else {
    postBootAudioApplyPending = false;
    setTDA7439InputForSource(fmRadio.sursa);
  }

  // --- Web server setup ---
#if ENABLE_WEBUI && ENABLE_WIFI
  server.on("/", handleRoot);
  // v2 API
  server.on("/api/v2/state", HTTP_GET, handleApiV2State);
  server.on("/api/v2/ping", HTTP_GET, handleApiV2Ping);
  server.on("/api/v2/power", HTTP_POST, handleApiV2Power);
  server.on("/api/v2/mute", HTTP_POST, handleApiV2Mute);
  server.on("/api/v2/volume", HTTP_POST, handleApiV2Volume);
  server.on("/api/v2/source", HTTP_POST, handleApiV2Source);
  server.on("/api/v2/eq", HTTP_POST, handleApiV2Eq);
  server.on("/api/v2/pc/test", HTTP_GET, handleApiV2PcTest);
  server.on("/api/v2/tuner/seek", HTTP_POST, handleApiV2TunerSeek);
  server.on("/api/v2/rpi/cmd", HTTP_POST, handleApiV2RpiCmd);
  server.on("/api/v2/pc/cmd", HTTP_POST, handleApiV2PcCmd);
  // Back-compat for Standby page and older bookmarks
  server.on("/systemInfo", HTTP_GET, handleSystemInfo);
  // v2 WebUI still uses a few legacy read/write endpoints for tuner presets.
  server.on("/presets", HTTP_GET, handlePresets);
  server.on("/preset", handlePreset);
  server.on("/freq", handleFreq);
  /*
   * === WEBUI_V1_BEGIN ===
   * Legacy endpoints (kept for reference; disabled):
   *   server.on(\"/power\", HTTP_POST, handlePower);
   *   server.on(\"/mute\", handleMute);
   *   server.on(\"/volume\", handleVolume);
   *   server.on(\"/source\", handleSource);
   *   server.on(\"/freq\", handleFreq);
   *   server.on(\"/eq\", handleEQ);
   *   server.on(\"/seek\", HTTP_POST, handleSeek);
   *   server.on(\"/rpi\", HTTP_POST, handleRpi);
   *   server.on(\"/pc\", HTTP_POST, handlePc);
   *   server.on(\"/status\", HTTP_GET, handleStatus);
   *   server.on(\"/systemInfo\", HTTP_GET, handleSystemInfo);
   *   server.on(\"/presets\", handlePresets);
   *   server.on(\"/preset\", handlePreset);
   * === WEBUI_V1_END ===
   */
  {
    // Needed so page handlers can answer 304 Not Modified (see webSendProgmemPage).
    static const char *kWebHeaders[] = { "If-None-Match" };
    server.collectHeaders(kWebHeaders, 1);
  }
  server.begin();
  server.enableNoDelay();
  vuBegin();  // VU meter levels from the PC bridge (UDP)
#elif ENABLE_WEBUI && !ENABLE_WIFI
  Serial.println("[WebUI] skipped — ENABLE_WIFI=0");
#endif
#if defined(ARDUINO_ARCH_ESP32) && ENABLE_WEBUI && ENABLE_WIFI
  // Start accepting TCP immediately; do not wait for mDNS / I2C cache below (was adding 0.2–1.2s dead air).
  if (webServerTaskHandle == nullptr) {
    xTaskCreatePinnedToCore(webServerTask, "webServerTask", 16384, nullptr, 2, &webServerTaskHandle, 0);
  }
#endif
  cachedTdaOk = tda7439Present;
  Wire.beginTransmission(0x68);
  cachedRtcOk = (Wire.endTransmission() == 0);
  cachedMcpOk = (mcpI2cAddr != 0) || mcpOk;
  Wire.beginTransmission(SI4703_ADDR);
  cachedSi47Ok = (Wire.endTransmission() == 0);
  lastSystemInfoCacheMs = millis();

  // mDNS pentru http://flo-amp.local (daca nu merge, foloseste IP-ul afisat mai jos)
  if (WiFi.status() == WL_CONNECTED) {
    delay(80);
    if (!MDNS.begin("flo-amp")) {
      delay(400);
      if (!MDNS.begin("flo-amp")) {
        Serial.println("mDNS esuat - deschide Web UI cu IP-ul de mai jos");
      } else {
        MDNS.addService("http", "tcp", 80);
        Serial.println("mDNS OK: http://flo-amp.local");
      }
    } else {
      MDNS.addService("http", "tcp", 80);
      Serial.println("mDNS OK: http://flo-amp.local");
    }
    Serial.println("----------------------------------------");
    Serial.print("Web UI:  http://");
    Serial.println(WiFi.localIP());
    Serial.println("----------------------------------------");
  }

  // Set up IR receiver on pin 12
  IrReceiver.begin(12, ENABLE_LED_FEEDBACK); // Use pin 12 for IR

  // Ensure standby button pin is set up
  pinMode(STANDBY_CTRL_PIN, INPUT_PULLUP);

 // Removed debug direct volume write that overwrote saved state

  if (tda7439Present) {
    tda7439.spkAtt(0);
    testTDA7439Comms();
  }

  bootEnterStandbyAtEnd();
  Serial.println("[BOOT] Setup complete — GPIO33=HIGH always; standby = TDA mute + UI.");

#if defined(ARDUINO_ARCH_ESP32)
  // Failsafe: if loop() ever hangs (e.g. a peripheral that never answers), reboot instead
  // of freezing forever. 60 s covers the longest legitimate block (RTC/NTP button: up to ~38 s).
  esp_task_wdt_init(LOOP_WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);  // NULL = current task (Arduino loopTask)
  Serial.printf("[BOOT] Loop watchdog armed: %d s\n", LOOP_WDT_TIMEOUT_S);
#endif
}

static void tickSourceTransitionsAndBridgeIo() {
  const int prevSource = lastSourceSeen;
#if PC_ONLY_FOOBAR
  setRpiUartEnabled(false);
  rpiBridgeArmed = false;
  const bool rpiContextActive = false;
#else
  const bool rpiContextActive = isRpiContextActive();
  setRpiUartEnabled(isRpiUartMonitorActive());
#endif

  // Entering RPi source: force an immediate state read (unless in PCD mode).
#if !PC_ONLY_FOOBAR
  if (!standbyState && fmRadio.sursa == 3 && !pcdMode && prevSource != 3) {
    unsigned long t = millis();
    if (serial2TryPrint("GET\n")) {
      lastRpiPollMs = t;
    } else {
      rpiForceGetAtMs = t + 120UL;
    }
  }
#endif

  // Entering PCA/PCD mode: pause Moode so foobar can take over.
  if (!standbyState && (fmRadio.sursa == 4 || fmRadio.sursa == 5) && (prevSource != 4 && prevSource != 5)) {
    // Keep non-RPi sources independent: only attempt PAUSE when bridge is already alive.
#if !PC_ONLY_FOOBAR
    if (rpiConnected) sendRpiCommand("PAUSE");
#endif
  }

  // Leaving PCA/PCD mode: rpiTitleBuf may have been reused as a scratch buffer for the title ticker.
  if (!standbyState && (prevSource == 4 || prevSource == 5) && (fmRadio.sursa != 4 && fmRadio.sursa != 5)) {
    strcpy(rpiTitleBuf, "-");
    pcAnalogUi = false;
  }

  lastSourceSeen = fmRadio.sursa;

  if (rpiContextActive) {
    unsigned long nowm = millis();
    if (rpiWebCmdNextTryMs != 0UL && (long)(nowm - rpiWebCmdNextTryMs) >= 0) {
      rpiWebCmdNextTryMs = 0;
    }
    if (rpiWebCmdNextTryMs == 0UL) {
      char rpiCmdLocal[sizeof(rpiWebCmdBuf)];
      bool haveRpiWeb =
#if defined(ARDUINO_ARCH_ESP32)
          popPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal, sizeof(rpiCmdLocal), &rpiWebCmdMux);
#else
          popPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal, sizeof(rpiCmdLocal));
#endif
      if (haveRpiWeb && !sendRpiCommand(rpiCmdLocal)) {
        rpiWebCmdNextTryMs = nowm + 55UL;
#if defined(ARDUINO_ARCH_ESP32)
        setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal, &rpiWebCmdMux);
#else
        setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal);
#endif
      }
    }
  } else {
    // Outside standby/RPi context, keep UART command retries disabled.
    rpiWebCmdNextTryMs = 0;
    rpiForceGetAtMs = 0;
  }

#if !PC_ONLY_FOOBAR
  pollRpiSerial();
#endif
  // PC bridge: either a background task feeds STAT lines, or we poll from the main loop here.
#if defined(ARDUINO_ARCH_ESP32)
  if (ENABLE_PC_BRIDGE_POLLING) {
    char line[220];
    if (pcPopPendingStatLine(line, sizeof(line))) {
      processPcStatLine(line);
    }
  } else {
    pollPcBridge();
  }
#else
  pollPcBridge();
#endif

  {
    const unsigned long now = millis();
    if ((long)(now - webStatusWifiRssiAtMs) >= 0) {
      webStatusWifiRssiAtMs = now + 1000UL;
      webStatusWifiRssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -127;
    }
  }

  {
    char cmdLocal[sizeof(pcWebCmdBuf)];
    bool havePcCmd =
#if defined(ARDUINO_ARCH_ESP32)
        popPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmdLocal, sizeof(cmdLocal), &pcWebCmdMux);
#else
        popPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmdLocal, sizeof(cmdLocal));
#endif
    if (havePcCmd) sendPcCommand(cmdLocal);
  }

#if !PC_ONLY_FOOBAR
  updateRpiTitleTicker(false);
  updatePcArtistTicker(false);
  updateRpiTransportPlayIcon(false);
  updateRpiPlayIndicator(false);
#endif
  updatePcPlayIndicator(false);
  // Coalesce frequent UI-originated preference writes.
  fmRadio.flushSettingsIfDue(false);
}

static void tickPeriodicSchedulers() {
  // #region agent log: H1/H2/H3 periodic freeze profiler summary (~2s cadence)
  if (profWindowStartMs == 0) profWindowStartMs = millis();
  unsigned long nowMs = millis();
  if (!standbyState && fmRadio.sursa == 3 && (nowMs - profWindowStartMs) >= 2000UL) {
    uint32_t p0 = micros();
    if (Serial.availableForWrite() >= 256) {
      profProfSent++;
      static uint32_t profNdjsonSeq = 0;
      profNdjsonSeq++;
      if (Serial.availableForWrite() >= 512) {
        uint32_t tsMs = (uint32_t)millis();
#if defined(ARDUINO_ARCH_ESP32)
        uint32_t heapNow = ESP.getFreeHeap();
#else
        uint32_t heapNow = 0;
#endif
        (void)tsMs;
        (void)heapNow;
      }
    } else {
      profProfSkipped++;
    }
    uint32_t pdt = micros() - p0;
    if (pdt > profPrintUsMax) profPrintUsMax = pdt;
    if (Serial.availableForWrite() >= 64) {
      (void)pdt;
    }
    profWindowStartMs = nowMs;
    profDrawUsMax = 0;
    profMainContentUsMax = 0;
    profLoopUsMax = 0;
    profPollUsMax = 0;
    profSysInfoRuns = 0;
    profNvsWrites = 0;
    profFmUpdateUsMax = 0;
    profTouchUsMax = 0;
    profShowTimeUsMax = 0;
    profStatMiniUsMax = 0;
    profStatUsMax = 0;
    profTickerUsMax = 0;
    profTickerDraws = 0;
    profPrintUsMax = 0;
    profProfSent = 0;
    profProfSkipped = 0;
    profApplyTdaUsMax = 0;
    profStatCount = 0;
  }
  // #endregion

  // Actualizare cache system info la 5 s (I2C doar in main loop, nu in handler web)
  if (millis() - lastSystemInfoCacheMs >= 5000) {
    profSysInfoRuns++;
    lastSystemInfoCacheMs = millis();
    Wire.beginTransmission(0x44);
    cachedTdaOk = (Wire.endTransmission() == 0);
    Wire.beginTransmission(0x68);
    cachedRtcOk = (Wire.endTransmission() == 0);
    cachedMcpOk = (mcpI2cAddr != 0) || mcpOk;
    Wire.beginTransmission(SI4703_ADDR);
    cachedSi47Ok = (Wire.endTransmission() == 0);
  }

  // Re-sync RTC from NTP every hour starting from boot.
#if ENABLE_WIFI
  if ((long)(millis() - nextNtpSyncDueMs) >= 0) {
#if defined(ARDUINO_ARCH_ESP32)
    if (!ntpSyncInProgress && !ntpSyncRequested && ntpSyncTaskHandle != nullptr) {
      ntpSyncRequested = true;
      xTaskNotifyGive(ntpSyncTaskHandle);
    }
#else
    syncRTCWithNTPRetries();
#endif
    nextNtpSyncDueMs += NTP_SYNC_INTERVAL_MS;
    if ((long)(millis() - nextNtpSyncDueMs) >= 0) {
      nextNtpSyncDueMs = millis() + NTP_SYNC_INTERVAL_MS;
    }
  }
#endif
}

static void tickDeferredAppliesAndActions() {
  if (postBootAudioApplyPending && millis() >= postBootAudioApplyAt && !standbyState) {
    applyTDA7439SettingsForCurrentSource();
    postBootAudioApplyPending = false;
  }

  if (audioApplyPending && millis() >= audioApplyAt && !standbyState) {
    // NVS read belongs in main loop, not in the HTTP handler (was stretching /api/v2/source timeline).
    fmRadio.loadEqualizer();
    applyTDA7439SettingsForCurrentSource();
    fmRadio.saveSettings();
    audioApplyPending = false;
  }

  if (powerOnPending) {
    powerOnPending = false;
    tryExitStandby();
  } else if (powerOffPending) {
    powerOffPending = false;
    enterStandby();
  }

  if (bootUiReadyMs != 0 && (millis() - bootUiReadyMs) >= 3000UL) {
    if (buttonPressed(STANDBY_CTRL_PIN, lastStandbyState, lastStandbyPressTime)) {
      if (standbyState) {
        tryExitStandby();
      } else {
        enterStandby();
      }
    }
  }

  digitalWrite(RADIO_LED_PIN, (!standbyState && fmRadio.sursa == 1) ? HIGH : LOW);

  if (freqApplyPending && !standbyState && fmRadio.sursa == 1) {
    if (!si4703Powered) {
      freqApplyPending = false;
    } else {
      float f = pendingFreq;
      fmRadio.currentFrequency = f;
      fmRadio.radio.setFrequency(f * 100);
      if (!fmRadio.isInVolumeMode) {
        setEncoderCount(f * 10);
      } else {
        setEncoderCount(fmRadio.currentVolume);
      }
      fmRadio.oldFrequency = f;
      fmRadio.lastFrequencyChangeTime = millis();
      fmRadio.updateMainContent();
      fmRadio.saveSettings();
      delay(1);
      float actualFreq = fmRadio.radio.getFrequency() / 100.0;
      if (abs(actualFreq - f) > 0.1) {
        fmRadio.radio.setFrequency(f * 100);
        delay(1);
      }
      freqApplyPending = false;
    }
  }

  if (volumeApplyPending && !standbyState) {
    int v = pendingVolume;
    const int applied = fmRadio.isMuted ? 0 : v;
    tda7439.setVolume(applied);
    noteTdaWrite("vol", -1, applied);
    setEncoderCount(v);
    encoderLastEncVal = v;
    fmRadio.updateVolumeDisplay();
    fmRadio.saveSettings();
    volumeApplyPending = false;
  }

  if (eqApplyPending && !standbyState && tda7439Present) {
    int tdaGain = (Gain + 45) / 3; // 0..15
    tda7439.inputGain(tdaGain);
    delay(1);
    tda7439.setSnd(Bass, 1);
    delay(1);
    tda7439.setSnd(Middle, 2);
    delay(1);
    tda7439.setSnd(Treble, 3);
    delay(1);
    setTDA7439Balance((int8_t)Balance);
    delay(1);
    // EQ from Web UI uses debounced saveSettings(); force NVS write now so Gain/EQ survive reboot.
    fmRadio.saveSettings();
    fmRadio.flushSettingsIfDue(true);
    eqApplyPending = false;
  }

  if (pendingSeekDir != 0 && !standbyState && fmRadio.sursa == 1) {
    if (pendingSeekDir > 0) fmRadio.seekUp();
    else fmRadio.seekDown();
    pendingSeekDir = 0;
  }

  if (uiRefreshPending) {
    if (fmRadio.utilMode) {
      drawUtilSourceUnderline(fmRadio.sursa);
      fmRadio.updateUtilSursaChange();
    } else {
      fmRadio.updateSelectedSourceDisplay();
      fmRadio.updateMainContent();
      fmRadio.updateVolumeDisplay();
    }
    uiRefreshPending = false;
  }

  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'r') {
      delay(500);
      ESP.restart();
    } else if (c == 't') {
      testTDA7439Comms();
    }
  }
}

void loop() {
#if defined(ARDUINO_ARCH_ESP32)
  esp_task_wdt_reset();  // feed the loop watchdog (armed at the end of setup())
#endif
  // #region agent log: H3 measure full loop spikes
  uint32_t loopT0 = micros();
  // #endregion
  mainLoopCounter++;

#if defined(ARDUINO_ARCH_ESP32)
  // Update UI state snapshot for background tasks.
  pcUiSource = fmRadio.sursa;
  pcUiUtilMode = fmRadio.utilMode;
#endif
  // HTTP/OTA handled in a separate task (ESP32)
#if !defined(ARDUINO_ARCH_ESP32)
  #if ENABLE_WEBUI
  ArduinoOTA.handle();
  server.handleClient();
  #endif
#endif

  maintainWiFiConnection();

  tickBootTdaVolumeLog(fmRadio.currentVolume, fmRadio.isMuted);

  tickSourceTransitionsAndBridgeIo();
  tickPeriodicSchedulers();
  tickDeferredAppliesAndActions();

#if 0
    const int prevSource = lastSourceSeen;

  // Entering RPi source: force an immediate state read (unless in PCD mode).
  if (!standbyState && fmRadio.sursa == 3 && !pcdMode && prevSource != 3) {
    // Use plain GET (not CMD|GET) to bypass TX flood guards and get immediate metadata.
    unsigned long t = millis();
    if (serial2TryPrint("GET\n")) {
      lastRpiPollMs = t;
    } else {
      rpiForceGetAtMs = t + 120UL;
    }
  }

  // Entering PCA/PCD mode: pause Moode so foobar can take over.
  if (!standbyState && (fmRadio.sursa == 4 || fmRadio.sursa == 5) && (prevSource != 4 && prevSource != 5)) {
    sendRpiCommand("PAUSE");
  }

  // Leaving PCA/PCD mode: rpiTitleBuf may have been reused as a scratch buffer for the title ticker.
  if (!standbyState && (prevSource == 4 || prevSource == 5) && (fmRadio.sursa != 4 && fmRadio.sursa != 5)) {
    strcpy(rpiTitleBuf, "-");
    pcAnalogUi = false;
  }

  lastSourceSeen = fmRadio.sursa;

  {
    unsigned long nowm = millis();
    if (rpiWebCmdNextTryMs != 0UL && (long)(nowm - rpiWebCmdNextTryMs) < 0) {
      // UART TX was full; backoff before retrying same command (prevents 100% CPU spin).
    } else {
      rpiWebCmdNextTryMs = 0;
      char rpiCmdLocal[sizeof(rpiWebCmdBuf)];
      bool haveRpiWeb =
#if defined(ARDUINO_ARCH_ESP32)
          popPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal, sizeof(rpiCmdLocal), &rpiWebCmdMux);
#else
          popPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal, sizeof(rpiCmdLocal));
#endif
      if (haveRpiWeb) {
        if (!sendRpiCommand(rpiCmdLocal)) {
          rpiWebCmdNextTryMs = nowm + 55UL;
#if defined(ARDUINO_ARCH_ESP32)
          setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal, &rpiWebCmdMux);
#else
          setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), rpiCmdLocal);
#endif
        }
      }
    }
  }

  pollRpiSerial();
  pollPcBridge();
  {
    char cmdLocal[sizeof(pcWebCmdBuf)];
    bool havePcCmd =
#if defined(ARDUINO_ARCH_ESP32)
        popPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmdLocal, sizeof(cmdLocal), &pcWebCmdMux);
#else
        popPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmdLocal, sizeof(cmdLocal));
#endif
    if (havePcCmd) sendPcCommand(cmdLocal);
  }
  updateRpiTitleTicker(false);
  updatePcArtistTicker(false);
  updateRpiTransportPlayIcon(false);
  updateRpiPlayIndicator(false);
  updatePcPlayIndicator(false);

  // Coalesce frequent UI-originated preference writes.
  fmRadio.flushSettingsIfDue(false);

  // #region agent log: H1/H2/H3 periodic freeze profiler summary (~2s cadence)
  if (profWindowStartMs == 0) profWindowStartMs = millis();
  unsigned long nowMs = millis();
  if (!standbyState && fmRadio.sursa == 3 && (nowMs - profWindowStartMs) >= 2000UL) {
    // #region agent log: H8 measure Serial.printf blocking
    uint32_t p0 = micros();
    // #endregion
    if (Serial.availableForWrite() >= 256) {
      profProfSent++;
      // Serial.printf("[PROF] win=%lums stat=%lu drawUsMax=%lu mainUsMax=%lu\n",
      //               (unsigned long)(nowMs - profWindowStartMs),
      //               (unsigned long)profStatCount,
      //               (unsigned long)profDrawUsMax,
      //               (unsigned long)profMainContentUsMax);
      // Serial.printf("[PROF2] loopUsMax=%lu pollUsMax=%lu sysInfo=%u nvsWrites=%u\n",
      //               (unsigned long)profLoopUsMax,
      //               (unsigned long)profPollUsMax,
      //               (unsigned)profSysInfoRuns,
      //               (unsigned)profNvsWrites);
      // Serial.printf("[PROF3] fmUpdUsMax=%lu touchUsMax=%lu timeUsMax=%lu statMiniUsMax=%lu\n",
      //               (unsigned long)profFmUpdateUsMax,
      //               (unsigned long)profTouchUsMax,
      //               (unsigned long)profShowTimeUsMax,
      //               (unsigned long)profStatMiniUsMax);
      // Serial.printf("[PROF4] statUsMax=%lu tickerUsMax=%lu tickerDraws=%u heapNow=%lu heapMin=%lu\n",
      //               (unsigned long)profStatUsMax,
      //               (unsigned long)profTickerUsMax,
      //               (unsigned)profTickerDraws,
      //               (unsigned long)profHeapNow,
      //               (unsigned long)profHeapMin);
      // #region agent log: NDJSON perf snapshot for host log capture (session dfc17c)
      static uint32_t profNdjsonSeq = 0;
      profNdjsonSeq++;
      if (Serial.availableForWrite() >= 512) {
        uint32_t tsMs = (uint32_t)millis();
#if defined(ARDUINO_ARCH_ESP32)
        uint32_t heapNow = ESP.getFreeHeap();
#else
        uint32_t heapNow = 0;
#endif
        (void)tsMs;
        (void)heapNow;
        // Serial.printf(
        //     "NDJSON {\"sessionId\":\"dfc17c\",\"id\":\"esp_prof_%lu\",\"timestamp\":%lu,\"location\":\"loop.prof_window\","
        //     "\"message\":\"esp32_prof_snapshot\",\"data\":{\"hypothesisId\":\"H_MULTI\",\"seq\":%lu,\"winMs\":%lu,"
        //     "\"stat\":%lu,\"drawUsMax\":%lu,\"mainUsMax\":%lu,\"loopUsMax\":%lu,\"pollUsMax\":%lu,"
        //     "\"statUsMax\":%lu,\"tickerUsMax\":%lu,\"tickerDraws\":%u,\"applyTdaUsMax\":%lu,\"heapNow\":%lu,\"heapMin\":%lu},"
        //     "\"runId\":\"pre-fix\"}\n",
        //     (unsigned long)profNdjsonSeq,
        //     (unsigned long)tsMs,
        //     (unsigned long)profNdjsonSeq,
        //     (unsigned long)(nowMs - profWindowStartMs),
        //     (unsigned long)profStatCount,
        //     (unsigned long)profDrawUsMax,
        //     (unsigned long)profMainContentUsMax,
        //     (unsigned long)profLoopUsMax,
        //     (unsigned long)profPollUsMax,
        //     (unsigned long)profStatUsMax,
        //     (unsigned long)profTickerUsMax,
        //     (unsigned)profTickerDraws,
        //     (unsigned long)profApplyTdaUsMax,
        //     (unsigned long)heapNow,
        //     (unsigned long)profHeapMin);
      }
      // #endregion
    } else {
      profProfSkipped++;
    }
    // #region agent log: H8 measure Serial.printf blocking
    uint32_t pdt = micros() - p0;
    if (pdt > profPrintUsMax) profPrintUsMax = pdt;
    if (Serial.availableForWrite() >= 64) {
      // Serial.printf("[PROF5] printUs=%lu profSent=%u profSkip=%u applyTdaUsMax=%lu\n",
      //               (unsigned long)pdt,
      //               (unsigned)profProfSent,
      //               (unsigned)profProfSkipped,
      //               (unsigned long)profApplyTdaUsMax);
      (void)pdt;
    }
    // #endregion
    profWindowStartMs = nowMs;
    profDrawUsMax = 0;
    profMainContentUsMax = 0;
    profLoopUsMax = 0;
    profPollUsMax = 0;
    profSysInfoRuns = 0;
    profNvsWrites = 0;
    profFmUpdateUsMax = 0;
    profTouchUsMax = 0;
    profShowTimeUsMax = 0;
    profStatMiniUsMax = 0;
    profStatUsMax = 0;
    profTickerUsMax = 0;
    profTickerDraws = 0;
    profPrintUsMax = 0;
    profProfSent = 0;
    profProfSkipped = 0;
    profApplyTdaUsMax = 0;
    profStatCount = 0;
  }
  // #endregion

  // Actualizare cache system info la 5 s (I2C doar in main loop, nu in handler web)
  if (millis() - lastSystemInfoCacheMs >= 5000) {
    // #region agent log: H3 system info cache periodic work
    profSysInfoRuns++;
    // #endregion
    lastSystemInfoCacheMs = millis();
    Wire.beginTransmission(0x44);
    cachedTdaOk = (Wire.endTransmission() == 0);
    Wire.beginTransmission(0x68);
    cachedRtcOk = (Wire.endTransmission() == 0);
    cachedMcpOk = (mcpI2cAddr != 0) || mcpOk;
    Wire.beginTransmission(SI4703_ADDR);
    cachedSi47Ok = (Wire.endTransmission() == 0);
  }

  // Re-sync RTC from NTP every hour starting from boot.
  // Each cycle: up to 3 tries; if all fail, keep RTC until next scheduled cycle.
  if ((long)(millis() - nextNtpSyncDueMs) >= 0) {
    // Serial.println("[NTP] Scheduled hourly sync cycle...");
#if defined(ARDUINO_ARCH_ESP32)
    // Schedule background sync; skip if one is already running.
    if (!ntpSyncInProgress && !ntpSyncRequested && ntpSyncTaskHandle != nullptr) {
      ntpSyncRequested = true;
      xTaskNotifyGive(ntpSyncTaskHandle);
    } else {
      // Serial.println("[NTP] Background sync already in progress/requested; skipping.");
    }
#else
    syncRTCWithNTPRetries();
#endif
    nextNtpSyncDueMs += NTP_SYNC_INTERVAL_MS;
    // If we were delayed a lot, avoid running many catch-up cycles back-to-back.
    if ((long)(millis() - nextNtpSyncDueMs) >= 0) {
      nextNtpSyncDueMs = millis() + NTP_SYNC_INTERVAL_MS;
    }
  }

  // One-time delayed post-boot audio reapply to ensure gain latches
  if (postBootAudioApplyPending && millis() >= postBootAudioApplyAt && !standbyState) {
    // Serial.println("[TDA7439] Post-boot reapply settings");
    applyTDA7439SettingsForCurrentSource();
    postBootAudioApplyPending = false;
  }
  
  // Short-deferred apply triggered by HTTP handlers (e.g., source change)
  if (audioApplyPending && millis() >= audioApplyAt && !standbyState) {
    // Serial.println("[TDA7439] Deferred apply settings");
    applyTDA7439SettingsForCurrentSource();
    audioApplyPending = false;
  }

  // Handle power transitions requested by HTTP
  if (powerOnPending) {
    powerOnPending = false;
    tryExitStandby();
  } else if (powerOffPending) {
    powerOffPending = false;
    enterStandby();
  }

  // GPIO32: standby button (toggle on press) — grace period after boot avoids false trigger.
  if (bootUiReadyMs != 0 && (millis() - bootUiReadyMs) >= 3000UL) {
    if (buttonPressed(STANDBY_CTRL_PIN, lastStandbyState, lastStandbyPressTime)) {
      if (standbyState) {
        tryExitStandby();
      } else {
        enterStandby();
      }
    }
  }

  // GPIO17: radio LED ON when FM source selected and not standby (works even if SI4703 not detected)
  digitalWrite(RADIO_LED_PIN, (!standbyState && fmRadio.sursa == 1) ? HIGH : LOW);

  // Apply pending frequency change (deferred from HTTP handler)
  if (freqApplyPending && !standbyState && fmRadio.sursa == 1) {
    if (!si4703Powered) {
      // Radio hardware not present; ignore pending frequency safely
      freqApplyPending = false;
    } else {
    float f = pendingFreq;
    fmRadio.currentFrequency = f;
    fmRadio.radio.setFrequency(f * 100);
    if (!fmRadio.isInVolumeMode) {
      setEncoderCount(f * 10);
    } else {
      setEncoderCount(fmRadio.currentVolume);
    }
    fmRadio.oldFrequency = f;
    fmRadio.lastFrequencyChangeTime = millis();
    fmRadio.updateMainContent();
    fmRadio.saveSettings();
    // Verify and retune if needed
    delay(1);
    float actualFreq = fmRadio.radio.getFrequency() / 100.0;
    if (abs(actualFreq - f) > 0.1) {
      fmRadio.radio.setFrequency(f * 100);
      delay(1);
    }
    freqApplyPending = false;
    }
  }

  // Apply pending volume change (deferred from HTTP handler)
  if (volumeApplyPending && !standbyState && tda7439Present) {
    int v = pendingVolume;
    tda7439.setVolume(v);
    setEncoderCount(v);
    encoderLastEncVal = v;
    fmRadio.updateVolumeDisplay();
    fmRadio.saveSettings();
    volumeApplyPending = false;
  }

  // Apply pending EQ change (deferred from HTTP handler)
  if (eqApplyPending && !standbyState && tda7439Present) {
    int tdaGain = (Gain + 45) / 3; // 0..15
    tda7439.inputGain(tdaGain);
    delay(1);
    tda7439.setSnd(Bass, 1);
    delay(1);
    tda7439.setSnd(Middle, 2);
    delay(1);
    tda7439.setSnd(Treble, 3);
    delay(1);
    setTDA7439Balance((int8_t)Balance);
    delay(1);
    fmRadio.saveSettings();
    fmRadio.flushSettingsIfDue(true);
    eqApplyPending = false;
  }

  // Handle pending seek
  if (pendingSeekDir != 0 && !standbyState && fmRadio.sursa == 1) {
    if (pendingSeekDir > 0) fmRadio.seekUp();
    else fmRadio.seekDown();
    pendingSeekDir = 0;
  }

  // Refresh UI requested by handlers without drawing from HTTP task
  if (uiRefreshPending) {
    if (fmRadio.utilMode) {
      drawUtilSourceUnderline(fmRadio.sursa);
      fmRadio.updateUtilSursaChange();
    } else {
      fmRadio.updateSelectedSourceDisplay();
      fmRadio.updateMainContent();
      fmRadio.updateVolumeDisplay();
    }
    uiRefreshPending = false;
  }

  // Check for reset command from serial monitor
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'r') {
      // Serial.println("[SYSTEM] Reset command received. Restarting ESP32...");
      delay(500); // Give time for the message to be sent
      ESP.restart();
    } else if (c == 't') {
      // Serial.println("[SYSTEM] Running TDA7439 communication test...");
      testTDA7439Comms();
    }
  }
#endif

  if (IrReceiver.decode()) {
    uint8_t irCode = IrReceiver.decodedIRData.command;
    // Serial.print("IR code: 0x");
    // Serial.println(irCode, HEX);
    // Serial.println(irCode, HEX); // Only IR code in HEX

    // IR code 0x1B (27 decimal) for power on/off
    if (irCode == 0x1B) {
      if (standbyState) {
        tryExitStandby();
      } else {
        enterStandby();
      }
      delay(200); // Debounce
    }

    // IR code 0x1A (26 decimal) for util mode toggle
    if (irCode == 0x1A && !standbyState) {
      fmRadio.utilMode = !fmRadio.utilMode;
      fmRadio.toggleUtilMode();
      delay(200);
    }

    // --- Mute ---
    if (irCode == 0x04 && !standbyState) { // 4 = mute toggle
      fmRadio.toggleMute();
      delay(200);
    }

    // --- Volume and EQ up/down ---
    if (irCode == 0x05) { // 5 = volume up or EQ up
      if (!standbyState) {
        if (fmRadio.utilMode) {
          // In util mode: selected EQ up
          if (fmRadio.eqIndex == 0) { // Bass
            Bass = constrain(Bass + 1, -7, 7);
            tda7439.setSnd(Bass, 1);
          } else if (fmRadio.eqIndex == 1) { // Middle
            Middle = constrain(Middle + 1, -7, 7);
            tda7439.setSnd(Middle, 2);
          } else if (fmRadio.eqIndex == 2) { // Treble
            Treble = constrain(Treble + 1, -7, 7);
            tda7439.setSnd(Treble, 3);
          } else if (fmRadio.eqIndex == 3) { // Gain
            Gain = constrain(Gain + 1, -45, 0);
            tda7439.inputGain((Gain + 45) / 3);
          }
          fmRadio.updateCurrentEqValueDisplay();
          fmRadio.saveSettings();
          fmRadio.flushSettingsIfDue(true);
          // fmRadio.drawsetScreen(); // <-- ensures value color is correct
        } else {
          // Normal mode: volume up
          int32_t nextVolume = min((int32_t)(fmRadio.currentVolume + 1), (int32_t)MAX_VOLUME);
          
          // Check TDA7439 before changing volume
          Wire.beginTransmission(0x44);
          byte error = Wire.endTransmission();
          if (error == 0) {
            fmRadio.currentVolume = nextVolume;
            tda7439.setVolume(fmRadio.currentVolume);
            noteTdaWrite("ir", -1, fmRadio.currentVolume);
            // Serial.print("[TDA7439] Volume increased to: ");
            // Serial.println(fmRadio.currentVolume);
            setEncoderCount(fmRadio.currentVolume);
            encoderLastEncVal = fmRadio.currentVolume;
            fmRadio.updateVolumeDisplay();
            fmRadio.saveSettings();
          } else {
            // Serial.print("[TDA7439] NACK Error during IR volume up! Error code: ");
            // Serial.println(error);
          }
          
          setEncoderCount(fmRadio.currentVolume);
          encoderLastEncVal = fmRadio.currentVolume;
          fmRadio.updateVolumeDisplay();
          fmRadio.saveSettings();
        }
      }
      delay(100);
    }
    if (irCode == 0x00) { // 0 = volume down or EQ down
      if (!standbyState) {
        if (fmRadio.utilMode) {
          // In util mode: selected EQ down
          if (fmRadio.eqIndex == 0) { // Bass
            Bass = constrain(Bass - 1, -7, 7);
            tda7439.setSnd(Bass, 1);
          } else if (fmRadio.eqIndex == 1) { // Middle
            Middle = constrain(Middle - 1, -7, 7);
            tda7439.setSnd(Middle, 2);
          } else if (fmRadio.eqIndex == 2) { // Treble
            Treble = constrain(Treble - 1, -7, 7);
            tda7439.setSnd(Treble, 3);
          } else if (fmRadio.eqIndex == 3) { // Gain
            Gain = constrain(Gain - 1, -45, 0);
            tda7439.inputGain((Gain + 45) / 3);
          }
          fmRadio.updateCurrentEqValueDisplay();
          fmRadio.saveSettings();
          fmRadio.flushSettingsIfDue(true);
          fmRadio.drawsetScreen(); // <-- ensures value color is correct
        } else {
          // Normal mode: volume down
          int32_t nextVolume = max((int32_t)(fmRadio.currentVolume - 1), (int32_t)MIN_VOLUME);
          
          // Check TDA7439 before changing volume
          Wire.beginTransmission(0x44);
          byte error = Wire.endTransmission();
          if (error == 0) {
            fmRadio.currentVolume = nextVolume;
            tda7439.setVolume(fmRadio.currentVolume);
            noteTdaWrite("ir", -1, fmRadio.currentVolume);
            // Serial.print("[TDA7439] Volume decreased to: ");
            // Serial.println(fmRadio.currentVolume);
            setEncoderCount(fmRadio.currentVolume);
            encoderLastEncVal = fmRadio.currentVolume;
            fmRadio.updateVolumeDisplay();
            fmRadio.saveSettings();
          } else {
            // Serial.print("[TDA7439] NACK Error during IR volume down! Error code: ");
            // Serial.println(error);
          }
          
          setEncoderCount(fmRadio.currentVolume);
          encoderLastEncVal = fmRadio.currentVolume;
          fmRadio.updateVolumeDisplay();
          fmRadio.saveSettings();
        }
      }
      delay(100);
    }

    // --- Source/EQ select left/right or Seek up/down ---
    if (irCode == 0x08) { // 8
      if (!standbyState) {
        if (fmRadio.utilMode) {
          // In util mode: previous EQ parameter
          fmRadio.eqIndex = (fmRadio.eqIndex + 3) % 4; // wrap around 0-3
          fmRadio.drawsetScreen(); // redraw all labels/values
          delay(200);
          IrReceiver.resume();
          return; // <--- Prevent further processing!
        }
        if (fmRadio.sursa == 1) {
          // Radio: seek down
          // Serial.println("[IR] Seek down command received");
          fmRadio.seekDown();
        } else {
          // Other sources: NEXT source (reversed)
          fmRadio.sursa++;
          if (fmRadio.sursa > 5) fmRadio.sursa = 1;
          fmRadio.loadEqualizer();
          fmRadio.updateSelectedSourceDisplay();
          fmRadio.updateMainContent();
          fmRadio.saveSettings();
          setTDA7439InputForSource(fmRadio.sursa);
          tda7439.setVolume(fmRadio.currentVolume);
        }
      }
      delay(200);
    }
    if (irCode == 0x01) { // 1
      if (!standbyState) {
        if (fmRadio.utilMode) {
          // In util mode: next EQ parameter
          fmRadio.eqIndex = (fmRadio.eqIndex + 1) % 4;
          fmRadio.drawsetScreen(); // redraw all labels/values
          delay(200);
          IrReceiver.resume();
          return; // <--- Prevent further processing!
        }
        if (fmRadio.sursa == 1) {
          // Radio: seek up
          // Serial.println("[IR] Seek up command received");
          fmRadio.seekUp();
        } else {
          // Other sources: PREVIOUS source (reversed)
          fmRadio.sursa--;
          if (fmRadio.sursa < 1) fmRadio.sursa = 5;
          fmRadio.loadEqualizer();
          fmRadio.updateSelectedSourceDisplay();
          fmRadio.updateMainContent();
          fmRadio.saveSettings();
          setTDA7439InputForSource(fmRadio.sursa);
          tda7439.setVolume(fmRadio.currentVolume);
        }
      }
      delay(200);
    }

    // IR code 0x1F (31 decimal) for switching sources
    if (irCode == 0x1F && !standbyState) {
      if (fmRadio.utilMode) {
        // In util mode: cycle through all sources
        fmRadio.sursa++;
        if (fmRadio.sursa > 5) fmRadio.sursa = 1;
        fmRadio.loadEqualizer();
        drawUtilSourceUnderline(fmRadio.sursa); // Only update the red underline
        fmRadio.updateUtilSursaChange();        // Update EQ values for new source
        fmRadio.saveSettings();
        lastUtilActivity = millis(); // Reset util timer
        delay(5);
        IrReceiver.resume();
        return; // Prevent normal mode code from running
      }
      // Normal mode: previous source (legacy, now reversed)
      fmRadio.sursa--;
      if (fmRadio.sursa < 1) fmRadio.sursa = 5;
      fmRadio.loadEqualizer();
      fmRadio.updateSelectedSourceDisplay();
      fmRadio.updateMainContent();
      fmRadio.saveSettings();
      delay(5); // Debounce
      setTDA7439InputForSource(fmRadio.sursa);
      tda7439.setVolume(fmRadio.currentVolume);
    }

    IrReceiver.resume();
  }

  // In standby: ceas + scan I2C + buton MODE (doar daca toate chip-urile sunt pe bus)
  if (standbyState) {
    fmRadio.handleButtons();  // MODE (PB5) -> tryExitStandby()
    static unsigned long lastStandbyUpdate = 0;
    static unsigned long lastStandbyI2cScan = 0;
    unsigned long nowMs = millis();
    if (nowMs - lastStandbyI2cScan >= 2000UL) {
      refreshI2cPresence();
      probeTouchHealth();
      vuTick();  // standby: just drains queued VU packets (draws nothing)
      lastStandbyI2cScan = nowMs;
    }
    if (nowMs - lastStandbyUpdate >= 500) {
      showtimestandBy();
      lastStandbyUpdate = nowMs;
    }
    delay(10);
    return;
  }

  // Normal mode
  // #region agent log: H3 measure non-RPi loop work
  { uint32_t t0 = micros(); fmRadio.update(); uint32_t dt = micros() - t0; if (dt > profFmUpdateUsMax) profFmUpdateUsMax = dt; }
  { uint32_t t0 = micros(); checkTouch();    uint32_t dt = micros() - t0; if (dt > profTouchUsMax)    profTouchUsMax = dt; }
  vuTick();  // VU meter (draws only on the PCD screen; always drains UDP packets)
  { uint32_t t0 = micros(); showTime();      uint32_t dt = micros() - t0; if (dt > profShowTimeUsMax)  profShowTimeUsMax = dt; }
  // #endregion

  // If utilMode and rtcUpdateSuccess, redraw util button to update/hide message
  if (fmRadio.utilMode && fmRadio.rtcUpdateSuccess && millis() - fmRadio.rtcUpdateMsgMillis > 2000) {
    fmRadio.rtcUpdateSuccess = false;
    fmRadio.drawUtilButton();
    drawsetScreen();
  }

  // #region agent log: H3 measure full loop spikes
  uint32_t loopDt = micros() - loopT0;
  if (loopDt > profLoopUsMax) profLoopUsMax = loopDt;
  // #endregion

  // NOTE: Serial heartbeat/spike logs were useful for diagnosis but can make WebUI sluggish.
  // They are now disabled by default (use DEBUG_SERIAL_LOGS=1 if needed again).
}

// Add this handler function near the top-level functions (after your includes and before setup/loop):
void handleRoot() {
  if (standbyState) {
    webHeadersNoCacheClose(server);
    server.sendHeader("Expires", "0");
    static const char ROOT_STANDBY_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang='en'>
<head>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <title>FloAmp - Standby</title>
  <style>
    body { font-family: Arial, sans-serif; background: #222; color: #eee; margin: 0; padding: 0; }
    .container { max-width: 420px; margin: 0 auto; padding: 24px 16px; text-align: center; }
    h1 { font-size: 2em; margin-bottom: 8px; letter-spacing: 2px; }
    .power-btn { background: #27ae60; color: #fff; font-size: 1.8em; padding: 24px 0; border: none; border-radius: 16px; width: 100%; margin: 24px 0; box-shadow: 0 4px 24px #0008; transition: background 0.2s; }
    .power-btn:active { background: #219150; }
    .info { text-align: left; background: #333; border-radius: 12px; padding: 16px; margin: 16px 0; font-size: 0.95em; }
    .info h2 { margin: 0 0 12px 0; font-size: 1.1em; color: #f1c40f; }
    .info-row { display: flex; justify-content: space-between; margin: 6px 0; }
    .info-label { color: #aaa; }
    .i2c-ok { color: #2ecc71; }
    .i2c-fail { color: #e74c3c; }
    .wifi-strong { color: #2ecc71; }
    .wifi-weak { color: #e67e22; }
    .wifi-none { color: #e74c3c; }
    #systemInfo { min-height: 120px; }
  </style>
</head>
<body>
  <div class='container'>
    <h1>FloAmp</h1>
    <p style='color:#888; margin:0;'>Standby</p>
    <div id='systemInfo' class='info'>
      <h2>System info</h2>
      <div id='infoContent'>Loading...</div>
    </div>
    <button id='powerBtn' class='power-btn'>Power ON</button>
  </div>
  <script>
    function wifiStrength(rssi) {
      if (rssi <= -127) return { text: 'Disconnected', cls: 'wifi-none' };
      if (rssi >= -50) return { text: rssi + ' dBm (Excellent)', cls: 'wifi-strong' };
      if (rssi >= -60) return { text: rssi + ' dBm (Good)', cls: 'wifi-strong' };
      if (rssi >= -70) return { text: rssi + ' dBm (Fair)', cls: 'wifi-weak' };
      return { text: rssi + ' dBm (Weak)', cls: 'wifi-weak' };
    }
    function formatUptime(sec) {
      var h = Math.floor(sec / 3600), m = Math.floor((sec % 3600) / 60), s = sec % 60;
      if (h > 0) return h + 'h ' + m + 'm';
      if (m > 0) return m + 'm ' + s + 's';
      return s + 's';
    }
    function renderInfo(d) {
      var w = wifiStrength(d.wifiRssi);
      var i2c = d.i2c || {};
      var html = '';
      html += "<div class='info-row'><span class='info-label'>IP</span><span>" + (d.ip || '-') + "</span></div>";
      html += "<div class='info-row'><span class='info-label'>Wi-Fi</span><span class='" + w.cls + "'>" + (d.wifiSsid ? d.wifiSsid + " | " : "") + w.text + "</span></div>";
      html += "<div class='info-row'><span class='info-label'>Uptime</span><span>" + formatUptime(d.uptimeSec || 0) + "</span></div>";
      html += "<div class='info-row'><span class='info-label'>Free heap</span><span>" + (d.freeHeap != null ? (d.freeHeap + " B") : "-") + "</span></div>";
      html += "<div class='info-row' style='margin-top:10px;'><span class='info-label'>I2C</span><span></span></div>";
      html += "<div class='info-row'><span class='info-label'>TDA7439</span><span class='" + (i2c.TDA7439 ? 'i2c-ok' : 'i2c-fail') + "'>" + (i2c.TDA7439 ? "OK" : "-") + "</span></div>";
      html += "<div class='info-row'><span class='info-label'>RTC (DS3231)</span><span class='" + (i2c.RTC_DS3231 ? 'i2c-ok' : 'i2c-fail') + "'>" + (i2c.RTC_DS3231 ? "OK" : "-") + "</span></div>";
      html += "<div class='info-row'><span class='info-label'>MCP23017</span><span class='" + (i2c.MCP23017 ? 'i2c-ok' : 'i2c-fail') + "'>" + (i2c.MCP23017 ? ("OK" + (i2c.mcpAddr && i2c.mcpAddr !== "-" ? " " + i2c.mcpAddr : "")) : "-") + "</span></div>";
      html += "<div class='info-row'><span class='info-label'>SI4703</span><span class='" + (i2c.SI4703 ? 'i2c-ok' : 'i2c-fail') + "'>" + (i2c.SI4703 ? "OK" : "-") + "</span></div>";
      return html;
    }
    function fetchWithTimeout(url, options, timeoutMs) {
      var ms = (timeoutMs !== undefined && timeoutMs !== null) ? timeoutMs : 15000;
      var controller = new AbortController();
      var tid = setTimeout(function() { controller.abort(); }, ms);
      var opts = options ? Object.assign({}, options) : {};
      opts.signal = controller.signal;
      return fetch(url, opts).finally(function() { clearTimeout(tid); });
    }
    function refreshInfo() {
      fetchWithTimeout('/systemInfo', { cache: 'no-store', credentials: 'same-origin' }, 15000)
        .then(function(r) { return r.json(); })
        .then(function(d) {
          document.getElementById('infoContent').innerHTML = renderInfo(d);
        })
        .catch(function() {
          document.getElementById('infoContent').innerHTML = "<span class='i2c-fail'>Failed to load system info.</span>";
        });
    }
    refreshInfo();
    setInterval(refreshInfo, 8000);
    document.getElementById('powerBtn').onclick = function() {
      fetchWithTimeout('/api/v2/power?state=on', { method: 'POST', cache: 'no-store', credentials: 'same-origin' }, 20000)
        .then(function() { location.reload(); })
        .catch(function(err) { alert('Error powering on: ' + err); });
    };
  </script>
</body>
</html>
)rawliteral";
    webSendProgmemPage(server, "text/html", ROOT_STANDBY_HTML, "standby");
    return;
  }
  webHeadersNoCacheClose(server);
  server.sendHeader("Expires", "0");
  static const char ROOT_MAIN_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang='en'>
<head>
  <meta name='viewport' content='width=device-width, initial-scale=1'>
  <title>FloAmp</title>
  <style>
    body { font-family: Arial, sans-serif; background: #222; color: #eee; margin: 0; padding: 0; }
    .container { max-width: 420px; margin: 0 auto; padding: 16px; }
    h1 { text-align: center; margin-bottom: 8px; }
    .status { text-align: center; margin-bottom: 16px; font-size: 1.1em; }
    .row { display: flex; align-items: center; margin: 12px 0; }
    .row label { flex: 1; }
    .row input[type=range] { flex: 2; }
    .row select, .row input[type=number] { flex: 2; font-size: 1em; }
    .btn, button { width: 100%; padding: 16px; font-size: 1.2em; border: none; border-radius: 8px; margin: 8px 0; transition: background 0.2s; }
    .power-on { background: #27ae60; color: #fff; }
    .power-off { background: #c0392b; color: #fff; }
    .mute-on { background: #e67e22; color: #fff; }
    .mute-off { background: #2980b9; color: #fff; }
    .seek-btn { width: 48%; margin: 1%; font-size: 1em; padding: 10px; }
    /* Transport buttons (RPi + PCD) */
    .transport-prevnext { background: #4fc3f7; color: #00263a; }
    .transport-play { color: #fff; }
    .transport-play.playing { background: #27ae60; }
    .transport-play.paused { background: #c0392b; }
    /* Icon-only transport buttons (SVG so no missing glyph boxes) */
    .transport-icon { display: inline-flex; align-items: center; justify-content: center; }
    .transport-svg { width: 2.025em; height: 2.025em; fill: currentColor; display: block; }
    .seek-btn:disabled { opacity: 0.45; filter: grayscale(35%); cursor: not-allowed; }
    .offline-tag { color: #e74c3c; font-weight: 700; }
    .eq-label { width: 60px; display: inline-block; }
    /* Fancy volume slider */
    .volume-row { flex-direction: column; align-items: stretch; margin: 18px 0; }
    .volume-label { text-align: center; font-size: 1.2em; margin-bottom: 6px; }
    .volume-slider {
      -webkit-appearance: none;
      width: 100%;
      height: 32px;
      background: linear-gradient(90deg, #27ae60 0%, #f1c40f 50%, #c0392b 100%);
      outline: none;
      border-radius: 16px;
      margin-bottom: 6px;
      box-shadow: 0 2px 8px #0008;
    }
    .volume-slider::-webkit-slider-thumb {
      -webkit-appearance: none;
      appearance: none;
      width: 36px;
      height: 36px;
      border-radius: 50%;
      background: #fff;
      border: 3px solid #27ae60;
      box-shadow: 0 2px 8px #0008;
      cursor: pointer;
      transition: border 0.2s;
    }
    .volume-slider:active::-webkit-slider-thumb {
      border: 3px solid #c0392b;
    }
    .volume-slider::-moz-range-thumb {
      width: 36px;
      height: 36px;
      border-radius: 50%;
      background: #fff;
      border: 3px solid #27ae60;
      box-shadow: 0 2px 8px #0008;
      cursor: pointer;
      transition: border 0.2s;
    }
    .volume-slider:active::-moz-range-thumb {
      border: 3px solid #c0392b;
    }
    .volume-value {
      text-align: center;
      font-size: 1.5em;
      font-weight: bold;
      color: #f1c40f;
      margin-bottom: 8px;
    }
    /* Source buttons */
    .source-row { display: flex; justify-content: space-between; margin: 18px 0; }
    .source-btn {
      flex: 1;
      margin: 0 4px;
      padding: 18px 0;
      font-size: 1.1em;
      border: none;
      border-radius: 10px;
      color: #fff;
      background: #444;
      transition: background 0.2s, box-shadow 0.2s;
      box-shadow: 0 2px 8px #0006;
      cursor: pointer;
    }
    .source-btn.selected { box-shadow: 0 0 0 3px #f1c40f; background: #27ae60; color: #fff; }
    .source-btn.tun { background: #2980b9; }
    .source-btn.tun.selected { background: #2980b9; }
    .source-btn.bt { background: #8e44ad; }
    .source-btn.bt.selected { background: #8e44ad; }
    .source-btn.rpi { background: #e67e22; }
    .source-btn.rpi.selected { background: #e67e22; }
    .source-btn.pc { background: #c0392b; }
    .source-btn.pc.selected { background: #c0392b; }
    @media (max-width: 500px) {
      .container { padding: 4px; }
      .btn, button { padding: 12px; font-size: 1em; }
      .row label { font-size: 0.95em; }
      .source-btn { font-size: 0.95em; padding: 12px 0; }
      .volume-slider { height: 24px; }
      .volume-slider::-webkit-slider-thumb, .volume-slider::-moz-range-thumb { width: 28px; height: 28px; }
    }
  </style>
</head>
<body>
  <div class='container'>
    <h1>FloAmp</h1>
    <div class='status' id='status'></div>
    <button id='powerBtn' class='btn'>Power</button>
    <button id='muteBtn' class='btn'>Mute</button>
    <div class='source-row'>
      <button class='source-btn pc' id='src4'>PCA</button>
      <button class='source-btn pc' id='src5'>PCD</button>
      <button class='source-btn rpi' id='src3'>Rpi</button>
      <button class='source-btn bt' id='src2'>BT</button>
      <button class='source-btn tun' id='src1'>TUN</button>
    </div>
    <div class='row' id='freqRow' style='display:none;'>
      <label for='freq'>FM Freq (MHz)</label>
      <input type='number' min='87.5' max='108.0' step='0.1' id='freq'>
    </div>
    <div class='row' id='rdsRow' style='display:none;'>
      <label>RDS</label>
      <div id='rdsVal' style='white-space: nowrap; overflow: hidden; text-overflow: ellipsis; color: #f1c40f; font-size: 1.2em; font-weight: 600;'>-</div>
    </div>
    <div class='row' id='presetRow' style='display:none; flex-wrap: wrap; justify-content: space-between;'></div>
    <div class='row' id='seekRow' style='display:none;'>
      <button class='seek-btn' onclick='seek("down")'>&lt;&lt; Seek Down</button>
      <button class='seek-btn' onclick='seek("up")'>Seek Up &gt;&gt;</button>
    </div>
    <div class='row' id='rpiMetaRow' style='display:none; flex-direction:column; align-items:flex-start; gap:4px;'>
      <div><b>RPi:</b> <span id='rpiStateVal'>-</span> | <span id='rpiOnlineVal'>offline</span></div>
      <div><b>Title:</b> <span id='rpiTitleVal'>-</span></div>
      <div><b>Artist:</b> <span id='rpiArtistVal'>-</span></div>
      <div><b>File:</b> <span id='rpiFileVal'>-</span></div>
    </div>
    <div class='row' id='pcMetaRow' style='display:none; flex-direction:column; align-items:flex-start; gap:4px;'>
      <div><b>Foobar:</b> <span id='pcStateVal'>-</span> | <span id='pcOnlineVal'>offline</span></div>
      <div><b>Title:</b> <span id='pcTitleVal'>-</span></div>
      <div><b>Artist:</b> <span id='pcArtistVal'>-</span></div>
      <div><b>File:</b> <span id='pcExtraVal'>-</span></div>
    </div>
    <div class='row' id='pcCtrlRow' style='display:none; gap:8px;'>
      <button class='seek-btn transport-prevnext' id='pcPrevBtn' aria-label='Previous' title='Previous'><span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M7 6h2v12H7V6zm3.5 6 9 6V6l-9 6z'/></svg></span></button>
      <button class='seek-btn transport-play paused' id='pcPlayBtn' aria-label='Play/Pause' title='Play/Pause'><span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M8 5v14l11-7L8 5z'/></svg></span></button>
      <button class='seek-btn transport-prevnext' id='pcNextBtn' aria-label='Next' title='Next'><span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M15 6h2v12h-2V6zM4.5 18l9-6-9-6v12z'/></svg></span></button>
    </div>
    <div class='row' id='rpiCtrlRow' style='display:none; gap:8px;'>
      <button class='seek-btn transport-prevnext' id='rpiPrevBtn' aria-label='Previous' title='Previous'><span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M7 6h2v12H7V6zm3.5 6 9 6V6l-9 6z'/></svg></span></button>
      <button class='seek-btn transport-play paused' id='rpiPlayBtn' aria-label='Play/Pause' title='Play/Pause'><span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M8 5v14l11-7L8 5z'/></svg></span></button>
      <button class='seek-btn transport-prevnext' id='rpiNextBtn' aria-label='Next' title='Next'><span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M15 6h2v12h-2V6zM4.5 18l9-6-9-6v12z'/></svg></span></button>
    </div>
    <div class='volume-row'>
      <div class='volume-label'>Volume</div>
      <input type='range' min='0' max='48' id='volume' class='volume-slider'>
      <div class='volume-value' id='volumeVal'></div>
    </div>
    <div style='margin:16px 0 8px 0; text-align:center;'>
      <b>Equalizer</b>
    </div>
    <div class='row'><span class='eq-label'>Bass</span><input type='range' min='-7' max='7' id='bass'><span id='bassVal'></span></div>
    <div class='row'><span class='eq-label'>Middle</span><input type='range' min='-7' max='7' id='middle'><span id='middleVal'></span></div>
    <div class='row'><span class='eq-label'>Treble</span><input type='range' min='-7' max='7' id='treble'><span id='trebleVal'></span></div>
    <div class='row'><span class='eq-label'>Gain</span><input type='range' min='-45' max='0' id='gain'><span id='gainVal'></span></div>
    <div class='row'><span class='eq-label'>Balance</span><input type='range' min='-15' max='15' id='balance'><span id='balanceVal'></span></div>
    <div class='row' id='rssiRow' style='display:none;'>
      <label>Signal</label>
      <div style='display:flex; gap:12px; align-items:center;'>
        <div id='rssiVal'>-</div>
        <div id='wifiVal' style='opacity:0.8; font-size:0.95em;'>WiFi: - dBm</div>
      </div>
    </div>
  </div>
  <script>
    var state = {};
    var presetPressTimer = null;
    var isLongPress = false;

    /** Două cozi: GET (/status, /presets) nu stau în spatele POST-urilor /rpi — evită UI înghețat la transport. */
    var readTail = Promise.resolve();
    var cmdTail = Promise.resolve();
    function readThen(task) {
      var p = readTail.then(function() { return task(); }, function() { return task(); });
      readTail = p.catch(function() {});
      return p;
    }
    function cmdThen(task) {
      var p = cmdTail.then(function() { return task(); }, function() { return task(); });
      cmdTail = p.catch(function() {});
      return p;
    }

    function delay(ms) {
      return new Promise(function(resolve) { setTimeout(resolve, ms); });
    }

    function fetchWithTimeout(url, options, timeoutMs) {
      var ms = (timeoutMs !== undefined && timeoutMs !== null) ? timeoutMs : 10000;
      var controller = new AbortController();
      var tid = setTimeout(function() { controller.abort(); }, ms);
      var opts = options ? Object.assign({}, options) : {};
      opts.signal = controller.signal;
      return fetch(url, opts).finally(function() { clearTimeout(tid); });
    }

    /** GET JSON fără coadă readThen — folosit rar (ex. preseturi imediat după TUN) ca să nu stea după zeci de /state blocate. */
    function httpGetJsonBare(url, timeoutMs) {
      var u = url + (url.indexOf('?') >= 0 ? '&' : '?') + 't=' + Date.now();
      var to = (timeoutMs !== undefined && timeoutMs !== null) ? timeoutMs : 9000;
      return fetchWithTimeout(u, {
        cache: 'no-store',
        credentials: 'same-origin',
        headers: { 'Accept': 'application/json' }
      }, to).then(function(r) {
        if (!r.ok) throw new Error('HTTP ' + r.status);
        return r.json();
      });
    }

    function httpGetJson(url) {
      return readThen(function() {
        return httpGetJsonBare(url, 9000);
      });
    }

    function normalizeV2(s) {
      // Convert v2 API shape into the legacy `state` fields the UI code expects.
      if (!s || typeof s !== 'object') return {};
      var out = {};
      out.power = (s.power ? 'on' : 'off');
      out.mute = (s.mute ? 'on' : 'off');
      out.volume = (typeof s.volume === 'number') ? s.volume : 0;
      out.source = (typeof s.source === 'number') ? s.source : 1;
      out.wifi = (typeof s.wifiRssi === 'number') ? s.wifiRssi : -127;

      var t = s.tuner || {};
      out.freq = (typeof t.freq === 'number') ? t.freq : 0;
      out.rssi = (typeof t.rssi === 'number') ? t.rssi : -1;
      out.rds = (typeof t.rds === 'string') ? t.rds : '';

      var r = s.rpi || {};
      out.rpiOnline = !!r.online;
      out.rpiState = r.state || '';
      out.rpiTitle = r.title || '';
      out.rpiArtist = r.artist || '';
      out.rpiFile = r.file || '';

      var p = s.pc || {};
      out.pcOnline = !!p.online;
      out.pcHttpCode = (typeof p.httpCode === 'number') ? p.httpCode : 0;
      out.pcState = p.state || '';
      out.pcTitle = p.title || '';
      out.pcArtist = p.artist || '';
      out.pcExtra = p.extra || '';

      var eq = s.eq || {};
      out.bass = (typeof eq.bass === 'number') ? eq.bass : 0;
      out.middle = (typeof eq.middle === 'number') ? eq.middle : 0;
      out.treble = (typeof eq.treble === 'number') ? eq.treble : 0;
      out.gain = (typeof eq.gain === 'number') ? eq.gain : 0;
      out.balance = (typeof eq.balance === 'number') ? eq.balance : 0;
      return out;
    }

    var stateRefreshBusy = false;
    var stateRefreshAgain = false;

    function refreshState() {
      if (stateRefreshBusy) {
        stateRefreshAgain = true;
        return Promise.resolve();
      }
      stateRefreshBusy = true;
      return httpGetJson('/api/v2/state')
        .then(function(s) {
          state = normalizeV2(s);
          updateUI();
          if (state.source === 1 && !presetsLoaded) return fetchPresets(false);
        })
        .catch(function(err) { console.error('refreshState:', err); })
        .finally(function() {
          stateRefreshBusy = false;
          if (stateRefreshAgain) {
            stateRefreshAgain = false;
            refreshState();
          }
        });
    }

    function applyStatusSnapshot(s) {
      if (!s || typeof s !== 'object') return;
      var snap = normalizeV2(s);
      state = Object.assign({}, state, snap);
      if (state.source === 1 && !presetsLoaded) fetchPresets(true);
      updateUI();
    }

    /** După POST: dacă endpoint-ul întoarce JSON status, îl aplicăm imediat. */
    function kickSync(resp) {
      if (resp && typeof resp === 'object') {
        applyStatusSnapshot(resp);
        return Promise.resolve(resp);
      }
      return refreshState();
    }

    function postCmd(url) {
      return cmdThen(function() {
        return fetchWithTimeout(url, { method: 'POST', cache: 'no-store', credentials: 'same-origin' }, 7000)
          .then(function(r) {
            if (!r.ok) throw new Error('HTTP ' + r.status);
            var ct = (r.headers.get('content-type') || '').toLowerCase();
            if (ct.indexOf('application/json') >= 0) return r.json();
            return r.text();
          });
      });
    }

    /** După schimbare sursă / power: un singur refresh întârziat (fără dublu GET). */
    function kickSyncSlow() {
      return delay(400).then(function() { return refreshState(); });
    }

    var transportRefreshTimer = null;
    function isFullStatusPayload(obj) {
      return obj && typeof obj === 'object' && ('power' in obj || 'volume' in obj || 'source' in obj);
    }
    function kickSyncTransport(resp) {
      if (isFullStatusPayload(resp)) applyStatusSnapshot(resp);
      if (transportRefreshTimer) clearTimeout(transportRefreshTimer);
      transportRefreshTimer = setTimeout(function() {
        transportRefreshTimer = null;
        refreshState();
      }, 750);
      return Promise.resolve();
    }

    var eqSyncTimer = null;
    var eqPostInFlight = false;
    var volumePending = false;

    function buildEqQuery() {
      const b = document.getElementById('bass').value;
      const m = document.getElementById('middle').value;
      const t = document.getElementById('treble').value;
      const g = document.getElementById('gain').value;
      const bal = document.getElementById('balance').value;
      return 'bass=' + encodeURIComponent(b) + '&middle=' + encodeURIComponent(m) + '&treble=' + encodeURIComponent(t)
        + '&gain=' + encodeURIComponent(g) + '&balance=' + encodeURIComponent(bal);
    }

    function scheduleEqSync() {
      clearTimeout(eqSyncTimer);
      eqSyncTimer = setTimeout(function() {
        eqSyncTimer = null;
        eqPostInFlight = true;
        postCmd('/api/v2/eq?' + buildEqQuery())
          .then(function() { return kickSync(); })
          .catch(function(err) { console.error('Error setting EQ:', err); })
          .finally(function() { eqPostInFlight = false; });
      }, 200);
    }
    function onEqSliderInput(valElId) {
      return function(e) {
        document.getElementById(valElId).textContent = e.target.value;
        scheduleEqSync();
      };
    }
    let presets = [];
    let presetsLoaded = false;
    let lastRenderedFreq = null;
    let lastPresetClick = 0;
    let lastPresetId = -1;
    
    // Add preset handling functions
    function storePreset(id, name) {
      console.log('Storing preset', id, 'with frequency', state.freq);
      const params = new URLSearchParams({
        id: id + 1,
        freq: state.freq,
        name: name || `Preset ${id + 1}`
      });
      
      postCmd('/preset?' + params.toString())
        .then(function() {
          console.log('Preset stored successfully');
          return fetchPresets(true);
        })
        .then(function() { return kickSync(); })
        .catch(err => console.error('Error storing preset:', err));
    }

    function recallPreset(id, preset) {
      console.log('Recalling preset', id, 'with frequency', preset.freq);
      if (preset.freq > 0) {
        // Update the UI immediately to show the change
        document.getElementById('freq').value = preset.freq;
        state.freq = preset.freq; // Update local state
        
        // Make the API call with retry logic
        let retryCount = 0;
        const maxRetries = 3;
        
        function attemptRecall() {
          postCmd('/freq?value=' + preset.freq)
            .then(function() {
              console.log('Preset recalled successfully');
              return kickSync();
            })
            .catch(err => {
              console.error('Error recalling preset:', err);
              if (retryCount < maxRetries) {
                retryCount++;
                console.log(`Retrying preset recall (attempt ${retryCount})...`);
                setTimeout(attemptRecall, 1000); // Wait 1 second before retrying
              } else {
                console.error('Failed to recall preset after', maxRetries, 'attempts');
                // Show error to user
                const statusDiv = document.getElementById('status');
                statusDiv.textContent = 'Error: Could not set frequency. Please try again.';
                statusDiv.style.color = '#ff4444';
                setTimeout(() => {
                  statusDiv.textContent = '';
                  refreshState();
                }, 3000);
              }
            });
        }
        
        attemptRecall();
      }
    }

    function handlePresetClick(id, preset, event) {
      event.preventDefault(); // Prevent default behavior
      const now = Date.now();
      
      // Handle touch events
      if (event.type === 'touchstart') {
        isLongPress = false;
        presetPressTimer = setTimeout(() => {
          isLongPress = true;
          console.log('Long press detected - storing preset');
          storePreset(id);
        }, 500); // 500ms for long press
        return;
      }
      
      // Handle touch end
      if (event.type === 'touchend') {
        clearTimeout(presetPressTimer);
        if (!isLongPress) {
          // Normal tap
          if (preset.freq > 0) {
            recallPreset(id, preset);
          }
        }
        return;
      }
      
      // Check for right click
      if (event.type === 'contextmenu') {
        console.log('Right click detected - storing preset');
        storePreset(id);
        return;
      }
      
      // Check for double click
      if (id === lastPresetId && now - lastPresetClick < 500) {
        console.log('Double click detected - renaming preset');
        const newName = prompt('Preset name:', preset.name || `Preset ${id + 1}`);
        if (newName !== null) {
          storePreset(id, newName);
        }
        return;
      }
      
      // Single click - recall preset
      console.log('Single click detected - recalling preset');
      if (preset.freq > 0) {
        recallPreset(id, preset);
      }
      
      lastPresetClick = now;
      lastPresetId = id;
    }

    function renderPresets() {
      const row = document.getElementById('presetRow');
      row.innerHTML = '';
      presets.forEach((p, i) => {
        const btn = document.createElement('button');
        btn.className = 'btn';
        btn.style.flex = '1 0 30%';
        btn.style.margin = '4px';
        btn.style.minWidth = '70px';
        btn.style.padding = '8px 4px';
        btn.style.display = 'flex';
        btn.style.flexDirection = 'column';
        btn.style.alignItems = 'center';
        btn.style.justifyContent = 'center';
        btn.style.gap = '4px';
        
        // Create name span
        const nameSpan = document.createElement('span');
        nameSpan.textContent = p.name || `Preset ${i+1}`;
        nameSpan.style.fontSize = '14px';
        nameSpan.style.fontWeight = 'bold';
        
        // Create frequency span
        const freqSpan = document.createElement('span');
        freqSpan.style.fontSize = '12px';
        freqSpan.style.opacity = '0.8';
        
        // Set button color and frequency text based on state
        if (p.freq > 0) {
          if (Math.abs(p.freq - state.freq) < 0.1) {
            btn.style.background = '#f1c40f';
            btn.style.color = '#000';
            freqSpan.textContent = `${p.freq.toFixed(1)} MHz`;
            freqSpan.style.fontWeight = 'bold';
          } else {
            btn.style.background = '#27ae60';
            btn.style.color = '#fff';
            freqSpan.textContent = `${p.freq.toFixed(1)} MHz`;
          }
        } else {
          btn.style.background = '#444';
          btn.style.color = '#fff';
          freqSpan.textContent = 'Empty';
          freqSpan.style.fontStyle = 'italic';
        }
        
        // Add hover effect
        btn.style.transition = 'all 0.2s ease';
        btn.onmouseover = function() {
          this.style.transform = 'scale(1.05)';
          this.style.boxShadow = '0 0 10px rgba(0,0,0,0.3)';
        };
        btn.onmouseout = function() {
          this.style.transform = 'scale(1)';
          this.style.boxShadow = 'none';
        };
        
        // Add event listeners
        btn.addEventListener('click', (e) => handlePresetClick(i, p, e));
        btn.addEventListener('contextmenu', (e) => handlePresetClick(i, p, e));
        btn.addEventListener('touchstart', (e) => handlePresetClick(i, p, e));
        btn.addEventListener('touchend', (e) => handlePresetClick(i, p, e));
        
        // Add spans to button
        btn.appendChild(nameSpan);
        btn.appendChild(freqSpan);
        
        row.appendChild(btn);
      });
    }

    function fetchPresets(urgent) {
      var run = function() {
        return httpGetJsonBare('/presets', 8000)
          .then(function(arr) {
            presets = arr;
            presetsLoaded = true;
            renderPresets();
          })
          .catch(function(err) { console.error('Error fetching presets:', err); });
      };
      if (urgent) return run();
      return readThen(run);
    }

    function updateUI() {
      // Update power button
      const powerBtn = document.getElementById('powerBtn');
      powerBtn.className = 'btn ' + (state.power === 'on' ? 'power-on' : 'power-off');
      powerBtn.textContent = state.power === 'on' ? 'Power OFF' : 'Power ON';

      // Update mute button
      const muteBtn = document.getElementById('muteBtn');
      muteBtn.className = 'btn ' + (state.mute === 'on' ? 'mute-on' : 'mute-off');
      muteBtn.textContent = state.mute === 'on' ? 'Unmute' : 'Mute';

      // Update volume (nu suprascrie în timpul tragerii / până vine răspunsul de la POST)
      const volumeSlider = document.getElementById('volume');
      const volumeVal = document.getElementById('volumeVal');
      if (!volumePending && document.activeElement !== volumeSlider) {
        volumeSlider.value = state.volume;
        volumeVal.textContent = state.volume;
      }

      // Update source buttons
      document.querySelectorAll('.source-btn').forEach(btn => {
        btn.classList.remove('selected');
      });
      const selectedSource = document.getElementById('src' + state.source);
      if (selectedSource) selectedSource.classList.add('selected');

      // Show/hide frequency controls based on source
      const freqRow = document.getElementById('freqRow');
      const rssiRow = document.getElementById('rssiRow');
      const rdsRow = document.getElementById('rdsRow');
      const seekRow = document.getElementById('seekRow');
      const presetRow = document.getElementById('presetRow');
      const rpiMetaRow = document.getElementById('rpiMetaRow');
      const rpiCtrlRow = document.getElementById('rpiCtrlRow');
      const pcMetaRow = document.getElementById('pcMetaRow');
      const pcCtrlRow = document.getElementById('pcCtrlRow');
      const rpiTransportBtns = [
        document.getElementById('rpiPrevBtn'),
        document.getElementById('rpiPlayBtn'),
        document.getElementById('rpiNextBtn')
      ];
      const pcTransportBtns = [
        document.getElementById('pcPrevBtn'),
        document.getElementById('pcPlayBtn'),
        document.getElementById('pcNextBtn')
      ];
      function setTransportEnabled(btns, enabled) {
        btns.forEach(function(b) { if (b) b.disabled = !enabled; });
      }
      function normalizePlaybackState(rawState) {
        const s = (rawState || '').toLowerCase();
        if (s === 'playing') return 'play';
        if (s === 'paused') return 'pause';
        if (s === 'stopped') return 'stop';
        return s;
      }
      function applyTransportPanel(cfg) {
        function svgPlay() {
          return "<span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M8 5v14l11-7L8 5z'/></svg></span>";
        }
        function svgPause() {
          return "<span class='transport-icon'><svg class='transport-svg' viewBox='0 0 24 24' aria-hidden='true'><path d='M6 5h4v14H6V5zm8 0h4v14h-4V5z'/></svg></span>";
        }
        if (!cfg.online) {
          cfg.onlineEl.textContent = 'Offline';
          cfg.onlineEl.className = 'offline-tag';
          cfg.onlineEl.style.display = 'inline';
          cfg.stateEl.textContent = 'Offline';
          cfg.titleEl.textContent = 'Offline';
          cfg.artistEl.textContent = 'Offline';
          cfg.extraEl.textContent = 'Offline';
          cfg.playBtn.innerHTML = svgPlay();
          cfg.playBtn.classList.remove('playing');
          cfg.playBtn.classList.add('paused');
          setTransportEnabled(cfg.btns, false);
          return;
        }
        cfg.onlineEl.textContent = '';
        cfg.onlineEl.className = '';
        cfg.onlineEl.style.display = 'none';
        cfg.stateEl.textContent = cfg.stateValue || '-';
        cfg.titleEl.textContent = cfg.titleValue || '-';
        cfg.artistEl.textContent = cfg.artistValue || '-';
        cfg.extraEl.textContent = cfg.extraValue || '-';
        const norm = normalizePlaybackState(cfg.stateValue);
        const isPlaying = (norm === 'play');
        cfg.playBtn.innerHTML = isPlaying ? svgPause() : svgPlay();
        cfg.playBtn.classList.toggle('playing', isPlaying);
        cfg.playBtn.classList.toggle('paused', !isPlaying);
        setTransportEnabled(cfg.btns, true);
      }
      if (state.source === 1) { // TUN
        freqRow.style.display = 'flex';
        rssiRow.style.display = 'flex';
        rdsRow.style.display = 'flex';
        seekRow.style.display = 'flex';
        presetRow.style.display = 'flex';
        rpiMetaRow.style.display = 'none';
        rpiCtrlRow.style.display = 'none';
        pcMetaRow.style.display = 'none';
        pcCtrlRow.style.display = 'none';
        setTransportEnabled(rpiTransportBtns, false);
        setTransportEnabled(pcTransportBtns, false);
        
        // Only update frequency input if it's not focused
        const freqInput = document.getElementById('freq');
        if (document.activeElement !== freqInput) {
          freqInput.value = state.freq;
        }
        // Update RSSI value (simple numeric; could be turned into bars)
        const rssiEl = document.getElementById('rssiVal');
        if (typeof state.rssi === 'number' && state.rssi >= 0) {
          rssiEl.textContent = 'FM: ' + state.rssi.toString();
          rssiEl.style.opacity = '1';
          // Color code FM RSSI (SI4703 scale 0..127). Tune thresholds as needed.
          let fmColor = '#e74c3c'; // red (bad)
          if (state.rssi >= 25) fmColor = '#27ae60'; // green (good)
          else if (state.rssi >= 12) fmColor = '#f1c40f'; // yellow (medium)
          rssiEl.style.color = fmColor;
        } else {
          rssiEl.textContent = 'FM: -';
          rssiEl.style.opacity = '0.6';
          rssiEl.style.color = '#bbb';
        }
        // Update WiFi RSSI (dBm)
        const wifiEl = document.getElementById('wifiVal');
        if (typeof state.wifi === 'number' && state.wifi > -127) {
          wifiEl.textContent = 'WiFi: ' + state.wifi.toString() + ' dBm';
          wifiEl.style.opacity = '1';
          // Color code WiFi RSSI (dBm). Typical: >= -60 good, -75..-60 medium, < -75 bad.
          let wifiColor = '#e74c3c'; // red
          if (state.wifi >= -60) wifiColor = '#27ae60'; // green
          else if (state.wifi >= -75) wifiColor = '#f1c40f'; // yellow
          wifiEl.style.color = wifiColor;
        } else {
          wifiEl.textContent = 'WiFi: - dBm';
          wifiEl.style.opacity = '0.6';
          wifiEl.style.color = '#bbb';
        }
        // Update RDS text below frequency
        const rdsEl = document.getElementById('rdsVal');
        if (state.rds && state.rds.length > 0 && state.rds.trim() !== '') {
          rdsEl.textContent = state.rds;
          rdsEl.style.opacity = '1';
        } else {
          rdsEl.textContent = '-';
          rdsEl.style.opacity = '0.6';
        }
      } else {
        freqRow.style.display = 'none';
        // Show WiFi signal on all sources
        rssiRow.style.display = 'flex';
        rdsRow.style.display = 'none';
        seekRow.style.display = 'none';
        presetRow.style.display = 'none';
        // FM not applicable for non-TUN
        const rssiEl = document.getElementById('rssiVal');
        rssiEl.textContent = 'FM: -';
        rssiEl.style.opacity = '0.6';
        rssiEl.style.color = '#bbb';
        if (state.source === 3) { // RPi
          rpiMetaRow.style.display = 'flex';
          rpiCtrlRow.style.display = 'flex';
          pcMetaRow.style.display = 'none';
          pcCtrlRow.style.display = 'none';
        applyTransportPanel({
          online: !!state.rpiOnline,
          onlineEl: document.getElementById('rpiOnlineVal'),
          stateEl: document.getElementById('rpiStateVal'),
          titleEl: document.getElementById('rpiTitleVal'),
          artistEl: document.getElementById('rpiArtistVal'),
          extraEl: document.getElementById('rpiFileVal'),
          stateValue: state.rpiState,
          titleValue: state.rpiTitle,
          artistValue: state.rpiArtist,
          extraValue: state.rpiFile,
          playBtn: document.getElementById('rpiPlayBtn'),
          btns: rpiTransportBtns
        });
          setTransportEnabled(pcTransportBtns, false);
        } else if (state.source === 5) { // PCD (foobar on RPi input)
          rpiMetaRow.style.display = 'none';
          rpiCtrlRow.style.display = 'none';
          pcMetaRow.style.display = 'flex';
          pcCtrlRow.style.display = 'flex';
        applyTransportPanel({
          online: !!state.pcOnline,
          onlineEl: document.getElementById('pcOnlineVal'),
          stateEl: document.getElementById('pcStateVal'),
          titleEl: document.getElementById('pcTitleVal'),
          artistEl: document.getElementById('pcArtistVal'),
          extraEl: document.getElementById('pcExtraVal'),
          stateValue: state.pcState,
          titleValue: state.pcTitle,
          artistValue: state.pcArtist,
          extraValue: state.pcExtra,
          playBtn: document.getElementById('pcPlayBtn'),
          btns: pcTransportBtns
        });
          setTransportEnabled(rpiTransportBtns, false);
        } else {
          rpiMetaRow.style.display = 'none';
          rpiCtrlRow.style.display = 'none';
          pcMetaRow.style.display = 'none';
          pcCtrlRow.style.display = 'none';
          setTransportEnabled(rpiTransportBtns, false);
          setTransportEnabled(pcTransportBtns, false);
        }
        // Update WiFi RSSI (dBm)
        const wifiEl = document.getElementById('wifiVal');
        if (typeof state.wifi === 'number' && state.wifi > -127) {
          wifiEl.textContent = 'WiFi: ' + state.wifi.toString() + ' dBm';
          wifiEl.style.opacity = '1';
          // Color code WiFi RSSI (dBm). Typical: >= -60 good, -75..-60 medium, < -75 bad.
          let wifiColor = '#e74c3c'; // red
          if (state.wifi >= -60) wifiColor = '#27ae60'; // green
          else if (state.wifi >= -75) wifiColor = '#f1c40f'; // yellow
          wifiEl.style.color = wifiColor;
        } else {
          wifiEl.textContent = 'WiFi: - dBm';
          wifiEl.style.opacity = '0.6';
          wifiEl.style.color = '#bbb';
        }
      }

      // Update EQ — nu suprascrie cât e debounce sau POST în curs sau slider focalizat (evită „arată una, e alta”)
      const eqIds = ['bass', 'middle', 'treble', 'gain', 'balance'];
      const eqKeys = ['bass', 'middle', 'treble', 'gain', 'balance'];
      let eqUiLocked = (eqSyncTimer !== null) || eqPostInFlight;
      if (!eqUiLocked) {
        for (var ei = 0; ei < eqIds.length; ei++) {
          if (document.activeElement === document.getElementById(eqIds[ei])) {
            eqUiLocked = true;
            break;
          }
        }
      }
      if (!eqUiLocked) {
        for (var ej = 0; ej < eqIds.length; ej++) {
          var el = document.getElementById(eqIds[ej]);
          el.value = state[eqKeys[ej]];
          document.getElementById(eqIds[ej] + 'Val').textContent = state[eqKeys[ej]];
        }
      }
      
      // Update presets only when frequency actually changed
      if (state.source === 1 && state.freq !== lastRenderedFreq) {
        lastRenderedFreq = state.freq;
        renderPresets();
      }
    }

    // Event handlers
    document.getElementById('powerBtn').onclick = function() {
      var goingToStandby = (state.power === 'on');
      postCmd('/api/v2/power?state=' + (goingToStandby ? 'off' : 'on'))
        .then(function(resp) {
          kickSync(resp);
          if (goingToStandby) {
            setTimeout(function() { location.reload(); }, 300);
          } else {
            return kickSyncSlow();
          }
        })
        .catch(function(err) { console.error('Error toggling power:', err); });
    };

    document.getElementById('muteBtn').onclick = function() {
      postCmd('/api/v2/mute?state=' + (state.mute === 'on' ? 'off' : 'on'))
        .then(function(resp) { return kickSync(resp); })
        .catch(function(err) { console.error('Error toggling mute:', err); });
    };

    var volumeInputTimeout;
    document.getElementById('volume').addEventListener('input', function(e) {
      volumePending = true;
      document.getElementById('volumeVal').textContent = e.target.value;
      clearTimeout(volumeInputTimeout);
      var value = e.target.value;
      volumeInputTimeout = setTimeout(function() {
        postCmd('/api/v2/volume?value=' + value)
          .then(function(resp) { return kickSync(resp); })
          .then(function() { volumePending = false; })
          .catch(function(err) {
            volumePending = false;
            console.error('Error setting volume:', err);
          });
      }, 150);
    });

    document.querySelectorAll('.source-btn').forEach(function(btn) {
      btn.onclick = function(e) {
        var source = parseInt(e.target.id.replace('src', ''), 10);
        postCmd('/api/v2/source?value=' + source)
          .then(function(j) {
            if (j && typeof j === 'object') applyStatusSnapshot(j);
            return kickSyncSlow();
          })
          .catch(function(err) { console.error('Error setting source:', err); });
      };
    });

    document.getElementById('freq').onchange = function(e) {
      postCmd('/freq?value=' + e.target.value)
        .then(function() { return kickSync(); })
        .catch(function(err) { console.error('Error setting frequency:', err); });
    };

    window.seek = function(dir) {
      postCmd('/api/v2/tuner/seek?dir=' + dir)
        .then(function() { return kickSync(); })
        .catch(function(err) { console.error('Error seeking:', err); });
    };

    window.rpiCmd = function(cmd) {
      if (!state.rpiOnline) return Promise.resolve();
      postCmd('/api/v2/rpi/cmd?cmd=' + encodeURIComponent(cmd))
        .then(function(resp) { return kickSyncTransport(resp); })
        .catch(function(err) { console.error('Error sending RPI command:', err); });
    };

    window.pcCmd = function(cmd) {
      if (!state.pcOnline) return Promise.resolve();
      postCmd('/api/v2/pc/cmd?cmd=' + encodeURIComponent(cmd))
        .then(function(resp) { return kickSyncTransport(resp); })
        .catch(function(err) { console.error('Error sending PC command:', err); });
    };

    // EQ handlers (debounced + un singur POST pentru toate canalele)
    document.getElementById('bass').oninput = onEqSliderInput('bassVal');
    document.getElementById('middle').oninput = onEqSliderInput('middleVal');
    document.getElementById('treble').oninput = onEqSliderInput('trebleVal');
    document.getElementById('gain').oninput = onEqSliderInput('gainVal');
    document.getElementById('balance').oninput = onEqSliderInput('balanceVal');

    document.getElementById('rpiPrevBtn').onclick = function() { rpiCmd('PREV'); };
    document.getElementById('rpiPlayBtn').onclick = function() { rpiCmd('PLAYPAUSE'); };
    document.getElementById('rpiNextBtn').onclick = function() { rpiCmd('NEXT'); };

    document.getElementById('pcPrevBtn').onclick = function() { pcCmd('PREV'); };
    document.getElementById('pcPlayBtn').onclick = function() { pcCmd('PLAYPAUSE'); };
    document.getElementById('pcNextBtn').onclick = function() { pcCmd('NEXT'); };

    setTimeout(function() {
      refreshState();
      // 3 s (was 20 s): changes made on the device (touch, IR, track change) show up promptly.
      setInterval(function() { if (!document.hidden) refreshState(); }, 3000);
    }, 500);
    document.addEventListener('visibilitychange', function() {
      if (!document.hidden) refreshState();
    });

    var freqInputTimeout;
    document.getElementById('freq').addEventListener('input', function(e) {
      clearTimeout(freqInputTimeout);
      freqInputTimeout = setTimeout(function() {
        var value = parseFloat(e.target.value);
        if (!isNaN(value) && value >= 87.5 && value <= 108.0) {
          postCmd('/freq?value=' + value)
            .then(function() { return kickSync(); })
            .catch(function(err) { console.error('Error setting frequency:', err); });
        }
      }, 500);
    });

    document.getElementById('freq').addEventListener('blur', function(e) {
      var value = parseFloat(e.target.value);
      if (!isNaN(value) && value >= 87.5 && value <= 108.0) {
        postCmd('/freq?value=' + value)
          .then(function() { return kickSync(); })
          .catch(function(err) { console.error('Error setting frequency:', err); });
      }
    });
  </script>
</body>
</html>
)rawliteral";
  webSendProgmemPage(server, "text/html", ROOT_MAIN_HTML, "main");
}

// Add these web handlers near the top-level functions (after your includes and before setup/loop):
void handlePower() {
  if (server.hasArg("state")) {
    String state = server.arg("state");
    if (state == "on") {
      // Respond immediately, perform heavy work in main loop
      if (standbyState) {
        powerOnPending = true;
      }
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else if (state == "off") {
      // Respond immediately, perform work in main loop
      if (!standbyState) {
        standbyState = true;
        powerOffPending = true;
      }      
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else {
      server.send(400, "text/plain", "Invalid state");
    }
  } else {
    server.send(400, "text/plain", "Missing state argument");
  }
}

void handlePowerState() {
  server.send(200, "text/plain", standbyState ? "off" : "on");
}

// --------------------------------------------------------------------------------------------------
// Web API v2 (non-blocking, per-source)
// --------------------------------------------------------------------------------------------------

static void handleApiV2Ping() {
  webHeadersNoCacheClose(server);
  server.send(200, "text/plain", "ok");
}

static void handleApiV2State() {
  if (webStatusBusy) {
    webSendText(server, 503, "busy");
    return;
  }
  webStatusBusy = true;
  webSendStateV2(server);
  webStatusBusy = false;
}

static void handleApiV2Power() {
  if (server.method() != HTTP_POST || !server.hasArg("state")) {
    webSendBadRequest(server, "Missing state");
    return;
  }
  String state = server.arg("state");
  if (state == "on") {
    if (standbyState) {
      powerOnPending = true;
    }
    webSendStateV2(server);
    return;
  }
  if (state == "off") {
    if (!standbyState) {
      standbyState = true;
      powerOffPending = true;
    }
    webSendStateV2(server);
    return;
  }
  webSendBadRequest(server, "Invalid state");
}

static void handleApiV2Mute() {
  if (webRejectIfStandby(server)) return;
  if (server.method() != HTTP_POST || !server.hasArg("state")) {
    webSendBadRequest(server, "Missing state");
    return;
  }
  String state = server.arg("state");
  if (state == "on") {
    if (!fmRadio.isMuted) fmRadio.toggleMute();
  } else if (state == "off") {
    if (fmRadio.isMuted) fmRadio.toggleMute();
  } else {
    webSendBadRequest(server, "Invalid state");
    return;
  }
  webSendStateV2(server);
}

static void handleApiV2Volume() {
  if (webRejectIfStandby(server)) return;
  if (server.method() != HTTP_POST || !server.hasArg("value")) {
    webSendBadRequest(server, "Missing value");
    return;
  }
  int v = server.arg("value").toInt();
  v = constrain(v, MIN_VOLUME, MAX_VOLUME);
  if (fmRadio.currentVolume != v) {
    fmRadio.currentVolume = v;
    pendingVolume = v;
    volumeApplyPending = true;
  }
  webSendStateV2(server);
}

static void handleApiV2Source() {
  if (webRejectIfStandby(server)) return;
  if (server.method() != HTTP_POST || !server.hasArg("value")) {
    webSendBadRequest(server, "Missing value");
    return;
  }
  int s = server.arg("value").toInt();
  if (s < 1 || s > 5) {
    webSendBadRequest(server, "Invalid source");
    return;
  }
  fmRadio.sursa = s;
  fmRadio.sursaVeche = fmRadio.sursa;
  fmRadio.lastSourceChangeMs = millis();
  pcdMode = false;
  if (s == 4) pcAnalogUi = true;
  else pcAnalogUi = false;
  if (s == 3) {
    rpiBridgeArmed = true;
    rpiForceGetAtMs = millis() + 80UL;
  }
  // Load per-source EQ/gain from NVS before save — otherwise old source values overwrite the new slot.
  fmRadio.loadEqualizer();
  audioApplyPending = true;
  audioApplyAt = millis();
  uiRefreshPending = true;
  fmRadio.saveSettings();
  webSendStateV2(server);
}

static void handleApiV2Eq() {
  if (webRejectIfStandby(server)) return;
  bool changed = false;
  if (server.hasArg("bass")) {
    int bass = constrain(server.arg("bass").toInt(), -7, 7);
    if (Bass != bass) { Bass = bass; changed = true; }
  }
  if (server.hasArg("middle")) {
    int middle = constrain(server.arg("middle").toInt(), -7, 7);
    if (Middle != middle) { Middle = middle; changed = true; }
  }
  if (server.hasArg("treble")) {
    int treble = constrain(server.arg("treble").toInt(), -7, 7);
    if (Treble != treble) { Treble = treble; changed = true; }
  }
  if (server.hasArg("gain")) {
    int gain = constrain(server.arg("gain").toInt(), -45, 0);
    if (Gain != gain) { Gain = gain; changed = true; }
  }
  if (server.hasArg("balance")) {
    int balance = constrain(server.arg("balance").toInt(), -15, 15);
    if (Balance != balance) { Balance = balance; changed = true; }
  }
  if (changed) {
    eqApplyPending = true;
    fmRadio.saveSettings();
  }
  webSendStateV2(server);
}

// PC bridge connectivity self-test (runs on ESP32).
static void handleApiV2PcTest() {
  webHeadersNoCacheClose(server);
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");

  WebChunkedWriter w(server);
  w.write("{");

  w.write("\"esp\":{");
  w.write("\"ip\":"); w.writeJsonEscaped(WiFi.localIP().toString().c_str()); w.write(",");
  w.write("\"gw\":"); w.writeJsonEscaped(WiFi.gatewayIP().toString().c_str()); w.write(",");
  w.write("\"mask\":"); w.writeJsonEscaped(WiFi.subnetMask().toString().c_str());
  w.write("},");

  w.write("\"target\":{");
  w.write("\"host\":"); w.writeJsonEscaped(PC_BRIDGE_HOST); w.write(",");
  w.write("\"port\":"); w.writeInt((long)PC_BRIDGE_PORT);
  w.write("},");

  int code = -1;
  uint32_t dt = 0;
  bool ok = false;
  if (WiFi.status() == WL_CONNECTED) {
    WiFiClient c;
    const uint32_t t0 = millis();
    IPAddress ip;
    const bool isIp = ip.fromString(PC_BRIDGE_HOST);
    bool connected = false;
    while ((millis() - t0) <= PC_BRIDGE_TIMEOUT_MS) {
      if (isIp) connected = c.connect(ip, PC_BRIDGE_PORT);
      else connected = c.connect(PC_BRIDGE_HOST, PC_BRIDGE_PORT);
      if (connected) break;
      delay(10);
    }
    dt = millis() - t0;
    if (connected) {
      ok = true;
      code = 200;
      c.stop();
    } else {
      ok = false;
      code = -11;
    }
  } else {
    ok = false;
    code = -1;
  }

  w.write("\"result\":{");
  w.write("\"ok\":"); w.write(ok ? "true" : "false"); w.write(",");
  w.write("\"code\":"); w.writeInt((long)code); w.write(",");
  w.write("\"dtMs\":"); w.writeInt((long)dt);
  w.write("}");

  w.write("}");
  w.flush();
  webEndStream(server);
}

static void handleApiV2TunerSeek() {
  if (webRejectIfStandby(server)) return;
  if (server.method() != HTTP_POST || !server.hasArg("dir")) {
    webSendBadRequest(server, "Missing dir");
    return;
  }
  if (fmRadio.sursa != 1) {
    webSendConflict(server, "Source is not TUN");
    return;
  }
  String dir = server.arg("dir");
  if (dir == "up") pendingSeekDir = 1;
  else if (dir == "down") pendingSeekDir = -1;
  else { webSendBadRequest(server, "Invalid dir"); return; }
  webSendStateV2(server);
}

static void handleApiV2RpiCmd() {
  if (webRejectIfStandby(server)) return;
#if PC_ONLY_FOOBAR
  webSendConflict(server, "RPi bridge disabled (PC-only mode)");
  return;
#endif
  if (server.method() != HTTP_POST || !server.hasArg("cmd")) {
    webSendBadRequest(server, "Missing cmd");
    return;
  }
  if (fmRadio.sursa != 3) {
    webSendConflict(server, "RPi controls only on RPI");
    return;
  }
  rpiBridgeArmed = true;
  String cmd = server.arg("cmd");
  cmd.toUpperCase();
  if (cmd == "PREV" || cmd == "NEXT" || cmd == "PLAYPAUSE" || cmd == "GET") {
#if defined(ARDUINO_ARCH_ESP32)
    setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), cmd.c_str(), &rpiWebCmdMux);
#else
    setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), cmd.c_str());
#endif
    rpiWebCmdNextTryMs = 0;
    webSendStateV2(server);
    return;
  }
  webSendBadRequest(server, "Invalid cmd");
}

static void handleApiV2PcCmd() {
  if (webRejectIfStandby(server)) return;
  if (server.method() != HTTP_POST || !server.hasArg("cmd")) {
    webSendBadRequest(server, "Missing cmd");
    return;
  }
  if (fmRadio.sursa != 5) {
    webSendConflict(server, "PC controls only on PCD");
    return;
  }
  String cmd = server.arg("cmd");
  cmd.toUpperCase();
  if (cmd == "PREV" || cmd == "NEXT" || cmd == "PLAYPAUSE" || cmd == "PLAY" || cmd == "PAUSE" || cmd == "STOP") {
#if defined(ARDUINO_ARCH_ESP32)
    setPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmd.c_str(), &pcWebCmdMux);
#else
    setPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmd.c_str());
#endif
    webSendStateV2(server);
    return;
  }
  webSendBadRequest(server, "Invalid cmd");
}

// --- Web Control Endpoints ---
// Mute
void handleMute() {
  if (webRejectIfStandby(server)) return;
  if (server.method() == HTTP_POST && server.hasArg("state")) {
    String state = server.arg("state");
    if (state == "on") {
      if (!fmRadio.isMuted) fmRadio.toggleMute();
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else if (state == "off") {
      if (fmRadio.isMuted) fmRadio.toggleMute();
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else {
      server.send(400, "text/plain", "Invalid state");
    }
  } else if (server.method() == HTTP_GET) {
    server.send(200, "text/plain", fmRadio.isMuted ? "on" : "off");
  } else {
    server.send(400, "text/plain", "Missing state argument");
  }
}

// Volume
void handleVolume() {
  if (webRejectIfStandby(server)) return;
  if (server.method() == HTTP_POST && server.hasArg("value")) {
    int v = server.arg("value").toInt();
    v = constrain(v, MIN_VOLUME, MAX_VOLUME);
    
    if (fmRadio.currentVolume != v) {
      fmRadio.currentVolume = v;
      pendingVolume = v;
      volumeApplyPending = true;
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else {
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    }
    return;
  } else if (server.method() == HTTP_GET) {
    server.send(200, "text/plain", String(fmRadio.currentVolume));
  } else {
    server.send(400, "text/plain", "Missing value argument");
  }
}

// Source
void handleSource() {
  if (webRejectIfStandby(server)) return;
  if (server.method() == HTTP_POST && server.hasArg("value")) {
    int s = server.arg("value").toInt();
    // Mapping:
    // 1=TUN, 2=Bluetooth, 3=Raspberry PI, 4=PCA (PC input), 5=PCD (RPi input + foobar controls)
    // Serial.print("[WEB SRC] Received source value: ");
    // Serial.println(s);
    if (s >= 1 && s <= 5) {
      if (s == 5) {
        fmRadio.sursa = 5;
        pcdMode = false;
        pcAnalogUi = false;
      } else if (s == 3) {
        fmRadio.sursa = 3;
        pcdMode = false;
        rpiBridgeArmed = true;
      } else {
        fmRadio.sursa = s;
        pcdMode = false;
        if (s == 4) pcAnalogUi = true;
      }
      // Keep MCP "physical source" logic from immediately overwriting a WebUI change.
      // `readSensors()` compares `newSource` with `sursaVeche`; if `sursaVeche` is stale (e.g. 4 while WebUI set 3),
      // it will treat it as a "physical change" even with no buttons pressed and will force `pcdMode=false`.
      fmRadio.sursaVeche = fmRadio.sursa;
      fmRadio.lastSourceChangeMs = millis();
      if (s == 3) {
        rpiForceGetAtMs = millis() + 80UL;
      }
      fmRadio.loadEqualizer();
      audioApplyPending = true;
      audioApplyAt = millis();
      uiRefreshPending = true;
      fmRadio.saveSettings();
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
      return;
    } else {
      server.send(400, "text/plain", "Invalid source");
    }
  } else if (server.method() == HTTP_GET) {
    server.send(200, "text/plain", String(fmRadio.sursa));
  } else {
    server.send(400, "text/plain", "Missing value argument");
  }
}

// Frequency
void handleFreq() {
  if (webRejectIfStandby(server)) return;
  if (server.method() == HTTP_POST && server.hasArg("value")) {
    float f = server.arg("value").toFloat();

    if (fmRadio.sursa != 1) {
      server.send(400, "text/plain", "Source is not TUN");
      return;
    }

    if (f >= MIN_FREQ / 100.0 && f <= MAX_FREQ / 100.0) {
      fmRadio.currentFrequency = f;
      pendingFreq = f;
      freqApplyPending = true;
      lastWebFreqChange = millis();
      // Same shape as /api/v2/* — lighter than sendStatusJson (smaller body, less sendContent work).
      webSendStateV2(server);
    } else {
      server.send(400, "text/plain", "Invalid frequency");
    }
  } else if (server.method() == HTTP_GET) {
    server.send(200, "text/plain", String(fmRadio.currentFrequency, 2));
  } else {
    server.send(400, "text/plain", "Missing value argument");
  }
}

// EQ
void handleEQ() {
  if (webRejectIfStandby(server)) return;
  bool changed = false;
  if (server.hasArg("bass")) {
    int bass = server.arg("bass").toInt();
    bass = constrain(bass, -7, 7);
    if (Bass != bass) { Bass = bass; changed = true; }
  }
  if (server.hasArg("middle")) {
    int middle = server.arg("middle").toInt();
    middle = constrain(middle, -7, 7);
    if (Middle != middle) { Middle = middle; changed = true; }
  }
  if (server.hasArg("treble")) {
    int treble = server.arg("treble").toInt();
    treble = constrain(treble, -7, 7);
    if (Treble != treble) { Treble = treble; changed = true; }
  }
  if (server.hasArg("gain")) {
    int gain = server.arg("gain").toInt();
    gain = constrain(gain, -45, 0);
    if (Gain != gain) { Gain = gain; changed = true; }
  }
  if (server.hasArg("balance")) {
    int balance = server.arg("balance").toInt();
    balance = constrain(balance, -15, 15);
    if (Balance != balance) { Balance = balance; changed = true; }
  }
  if (changed) {
    eqApplyPending = true;
  }
  webBeginJsonStream(server);
  sendStatusJson(server);
  webEndStream(server);
}

// Seek
void handleSeek() {
  if (webRejectIfStandby(server)) return;
  if (server.method() == HTTP_POST && server.hasArg("dir")) {
    String dir = server.arg("dir");
    if (dir == "up") {
      pendingSeekDir = 1;
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else if (dir == "down") {
      pendingSeekDir = -1;
      webBeginJsonStream(server);
      sendStatusJson(server);
      webEndStream(server);
    } else {
      server.send(400, "text/plain", "Invalid dir");
    }
  } else {
    server.send(400, "text/plain", "Missing dir argument");
  }
}

// Raspberry PI serial commands
void handleRpi() {
  if (webRejectIfStandby(server)) return;
  if (!(fmRadio.sursa == 3 && !pcdMode)) {
    webSendConflict(server, "RPi controls are only available in RPI source");
    return;
  }
  // A direct command implies user intent: arm bridge even if it was kept off after boot.
  rpiBridgeArmed = true;
  if (server.method() != HTTP_POST || !server.hasArg("cmd")) {
    webSendBadRequest(server, "Missing cmd argument");
    return;
  }

  String cmd = server.arg("cmd");
  cmd.toUpperCase();
  if (cmd == "PREV" || cmd == "NEXT" || cmd == "PLAYPAUSE" || cmd == "GET") {
#if defined(ARDUINO_ARCH_ESP32)
    setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), cmd.c_str(), &rpiWebCmdMux);
#else
    setPendingCommand(rpiWebCmdPending, rpiWebCmdBuf, sizeof(rpiWebCmdBuf), cmd.c_str());
#endif
    rpiWebCmdNextTryMs = 0;
    webSendJsonOk(server);
    return;
  }

  webSendBadRequest(server, "Invalid cmd");
}

// PC (foobar) LAN commands
void handlePc() {
  if (webRejectIfStandby(server)) return;
  if (!(fmRadio.sursa == 4 || fmRadio.sursa == 5)) {
    webSendConflict(server, "PC controls are only available in PCA/PCD");
    return;
  }
  if (server.method() != HTTP_POST || !server.hasArg("cmd")) {
    webSendBadRequest(server, "Missing cmd argument");
    return;
  }
  String cmd = server.arg("cmd");
  cmd.toUpperCase();
  if (cmd == "PREV" || cmd == "NEXT" || cmd == "PLAYPAUSE" || cmd == "PLAY" || cmd == "PAUSE" || cmd == "STOP") {
#if defined(ARDUINO_ARCH_ESP32)
    setPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmd.c_str(), &pcWebCmdMux);
#else
    setPendingCommand(pcWebCmdPending, pcWebCmdBuf, sizeof(pcWebCmdBuf), cmd.c_str());
#endif
    webSendJsonOk(server);
    return;
  }
  webSendBadRequest(server, "Invalid cmd");
}

// Status (all info)
void handleStatus() {
  // Prevent overlapping /status requests from wedging lwIP/WebServer.
  if (webStatusBusy) {
    webSendText(server, 503, "busy");
    return;
  }
  webStatusBusy = true;
  // Always clear the busy flag even if client disconnects mid-stream.
  webBeginJsonStream(server);
  sendStatusJson(server);
  webEndStream(server);
  webStatusBusy = false;
}

// System info pentru standby UI - foloseste doar cache (fara I2C in handler ca sa nu blocheze web UI)
void handleSystemInfo() {
  if (webSystemInfoBusy) {
    webSendText(server, 503, "busy");
    return;
  }
  webSystemInfoBusy = true;
  int wifiRssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : -127;
  String wifiSsid = (WiFi.status() == WL_CONNECTED) ? WiFi.SSID() : "";
  String ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "-";
  unsigned long uptimeSec = millis() / 1000;
  uint32_t freeHeap = ESP.getFreeHeap();

  webBeginJsonStream(server);

  server.sendContent("{");
  server.sendContent("\"ip\":"); sendJsonEscapedContent(server, ip.c_str()); server.sendContent(",");
  server.sendContent("\"wifiRssi\":"); sendContentInt(server, (long)wifiRssi); server.sendContent(",");
  server.sendContent("\"wifiSsid\":"); sendJsonEscapedContent(server, wifiSsid.c_str()); server.sendContent(",");
  server.sendContent("\"i2c\":{");
  server.sendContent("\"TDA7439\":"); server.sendContent(cachedTdaOk ? "true" : "false"); server.sendContent(",");
  server.sendContent("\"RTC_DS3231\":"); server.sendContent(cachedRtcOk ? "true" : "false"); server.sendContent(",");
  server.sendContent("\"MCP23017\":"); server.sendContent(cachedMcpOk ? "true" : "false"); server.sendContent(",");
  server.sendContent("\"mcpAddr\":");
  if (cachedMcpOk && mcpI2cAddr != 0) {
    char buf[8];
    snprintf(buf, sizeof(buf), "0x%02X", (unsigned)mcpI2cAddr);
    sendJsonEscapedContent(server, buf);
  } else {
    server.sendContent("\"-\"");
  }
  server.sendContent(",");
  server.sendContent("\"SI4703\":"); server.sendContent(cachedSi47Ok ? "true" : "false");
  server.sendContent("},");
  server.sendContent("\"freeHeap\":"); sendContentInt(server, (long)freeHeap); server.sendContent(",");
  server.sendContent("\"uptimeSec\":"); sendContentInt(server, (long)uptimeSec);
  server.sendContent("}");
  webEndStream(server);
  webSystemInfoBusy = false;
}

// Draw a red underline under the selected source button in util mode
// Util mode: redraw the top source bar + selection underline after a source change
// coming from Web UI / IR. Uses the same 5-button layout as the main screen and touch
// (the old 4×80px "PC/RPI/BT/TUN" bar here did not match the touch hit zones).
void drawUtilSourceUnderline(int sursa) {
  (void)sursa;  // fmRadio.sursa is the source of truth
  fmRadio.drawSourceBar();
  fmRadio.updateSelectedSourceDisplay();
}

// --- Radio Preset Endpoints ---
// GET /presets: returns all 10 presets as JSON
// POST /preset?id=1&freq=99.5&name=RockFM: sets preset 1 to 99.5 MHz and name 'RockFM'
// GET /preset?id=1: returns {"freq":..., "name":...} for preset 1
void handlePresets() {
  if (webRejectIfStandby(server)) return;
  if (webPresetsBusy) {
    webSendText(server, 503, "busy");
    return;
  }
  webPresetsBusy = true;
  preferences.begin("settings", true);
  webBeginJsonStream(server);
  server.sendContent("[");
  for (int i = 1; i <= 10; ++i) {
    if (i > 1) server.sendContent(",");
    char keyFreq[24], keyName[24];
    snprintf(keyFreq, sizeof(keyFreq), "preset%d_freq", i);
    snprintf(keyName, sizeof(keyName), "preset%d_name", i);

    // Back-compat: MEM1..MEM6 were historically stored as p0f..p5f (float MHz).
    // Prefer the new `preset*_freq` if present; otherwise fall back to `p*f`.
    float freq = preferences.getFloat(keyFreq, 0.0f);
    if (freq <= 0.0f && i >= 1 && i <= 6) {
      const int idx = i - 1;
      String legacyKey = "p" + String(idx) + "f";
      freq = preferences.getFloat(legacyKey.c_str(), 0.0f);
    }

    String name = preferences.getString(keyName, "");
    if (name.length() == 0 && i >= 1 && i <= 6) {
      name = "MEM" + String(i);
    }
    server.sendContent("{\"freq\":");
    sendContentFloat2(server, (double)freq);
    server.sendContent(",\"name\":");
    sendJsonEscapedContent(server, name.c_str());
    server.sendContent("}");
  }
  preferences.end();
  server.sendContent("]");
  webEndStream(server);
  webPresetsBusy = false;
}

void handlePreset() {
  if (webRejectIfStandby(server)) return;
  if (server.method() == HTTP_POST && server.hasArg("id") && server.hasArg("freq") && server.hasArg("name")) {
    int id = server.arg("id").toInt();
    float freq = server.arg("freq").toFloat();
    String name = server.arg("name");
    if (id < 1 || id > 10) {
      server.send(400, "text/plain", "Invalid preset id");
      return;
    }
    String keyFreq = "preset" + String(id) + "_freq";
    String keyName = "preset" + String(id) + "_name";
    preferences.begin("settings", false);
    preferences.putFloat(keyFreq.c_str(), freq);
    preferences.putString(keyName.c_str(), name);

    // Back-compat: mirror preset1..6 into legacy MEM storage (p0f..p5f) used by MCP buttons.
    if (id >= 1 && id <= 6) {
      const int idx = id - 1;
      String legacyKey = "p" + String(idx) + "f";
      preferences.putFloat(legacyKey.c_str(), freq);
      // Keep runtime behavior consistent without requiring reboot:
      // update the in-RAM preset array used by MCP short-press recall.
      fmRadio.sensor1MemFreq[idx] = freq;
    }
    preferences.end();
    server.send(200, "text/plain", "OK");
  } else if (server.method() == HTTP_GET && server.hasArg("id")) {
    int id = server.arg("id").toInt();
    if (id < 1 || id > 10) {
      server.send(400, "text/plain", "Invalid preset id");
      return;
    }
    String keyFreq = "preset" + String(id) + "_freq";
    String keyName = "preset" + String(id) + "_name";
    preferences.begin("settings", true);
    float freq = preferences.getFloat(keyFreq.c_str(), 0.0);
    if (freq <= 0.0f && id >= 1 && id <= 6) {
      const int idx = id - 1;
      String legacyKey = "p" + String(idx) + "f";
      freq = preferences.getFloat(legacyKey.c_str(), 0.0f);
    }
    String name = preferences.getString(keyName.c_str(), "");
    if (name.length() == 0 && id >= 1 && id <= 6) {
      name = "MEM" + String(id);
    }
    preferences.end();
    String json = "{\"freq\":" + String(freq, 2) + ",\"name\":\"" + name + "\"}";
    server.send(200, "application/json", json);
  } else {
    server.send(400, "text/plain", "Missing or invalid arguments");
  }
}

bool detectSI4703() {
  Wire.beginTransmission(SI4703_ADDR);
  return (Wire.endTransmission() == 0);
}

void initI2CBus() {
  Wire.begin(RADIO_SDAPIN, RADIO_SCLPIN);
#if defined(ARDUINO_ARCH_ESP32)
  Wire.setTimeOut(25);
#endif
  Wire.setClock(100000);
}

// Attempt to recover a stuck I2C bus by toggling SCL when SDA is held LOW.
void i2cBusRecover() {
  // Release I2C first
  #if defined(ARDUINO_ARCH_ESP32)
    Wire.end();
  #endif
  pinMode(RADIO_SDAPIN, INPUT_PULLUP);
  pinMode(RADIO_SCLPIN, INPUT_PULLUP);
  // If SDA is stuck LOW, toggle SCL up to 9 times
  if (digitalRead(RADIO_SDAPIN) == LOW) {
    pinMode(RADIO_SCLPIN, OUTPUT);
    for (int i = 0; i < 9; i++) {
      digitalWrite(RADIO_SCLPIN, HIGH);
      delayMicroseconds(5);
      digitalWrite(RADIO_SCLPIN, LOW);
      delayMicroseconds(5);
    }
  }
  // Re-init I2C
  initI2CBus();
  delay(2);
}

// Hardware reset sequence that forces the SI4703 into 2‑wire (I2C) mode.
bool resetSI4703Hardware() {
  Serial.println("[SI4703] Hardware reset sequence...");
  // Hold RST low
  pinMode(RESET_PIN, OUTPUT);
  digitalWrite(RESET_PIN, LOW);
  delay(5);
  // Force 2-wire mode selection
  pinMode(RADIO_SDAPIN, OUTPUT);
  digitalWrite(RADIO_SDAPIN, HIGH); // SDIO high
  pinMode(RADIO_SCLPIN, OUTPUT);
  digitalWrite(RADIO_SCLPIN, LOW);  // SCLK low
  // Release reset
  digitalWrite(RESET_PIN, HIGH);
  delay(25); // allow internal startup
  // Release I2C pins
  pinMode(RADIO_SDAPIN, INPUT_PULLUP);
  pinMode(RADIO_SCLPIN, INPUT_PULLUP);
  delay(2);
  // Small settle, then probe
  delay(10);
  bool ok = detectSI4703();
  Serial.println(ok ? "[SI4703] Reset OK, device detected" : "[SI4703] Reset done, device NOT detected");
  return ok;
}

// Full re-init that recovers the I2C bus, hardware‑resets the SI4703 and reconfigures the radio object.
bool reinitSI4703() {
  // Serial.println("[SI4703] Reinitializing after power cycle...");
  i2cBusRecover();
  // Perform hardware reset to guarantee 2-wire mode after rail power-up
  resetSI4703Hardware();
  // Verify presence
  si4703Powered = detectSI4703();
  if (!si4703Powered) {
    return false;
  }
  si4703Powered = fmRadio.initRadio();
  if (!si4703Powered) {
    return false;
  }
  fmRadio.radio.setFrequency(fmRadio.currentFrequency * 100);
  fmRadio.radio.setVolume(fmRadio.currentVolume);
  fmRadio.radio.attachReceiveRDS(FMRadioController::RDS_process);
  // Serial.println("[SI4703] Reinit complete.");
  return true;
}

static void bootEnterStandbyAtEnd() {
  refreshI2cPresence();
  if (!cachedSi47Ok) {
    resetSI4703Hardware();
    delay(40);
    refreshI2cPresence();
  }

  // Re-init SPI + TFT after WiFi/OTA/tasks — otherwise standby screen stays blank.
  SPI.begin();
  fmRadio.initDisplay();
  fmRadio.ts.begin();
  fmRadio.utilMode = false;
  bootUiReadyMs = millis();
  forceFullTimeRedraw = true;
  standbyFullRedrawPending = true;

  enterStandby(true);
  showtimestandBy();
  Serial.println("[BOOT] Standby screen painted");

  Serial.print("[BOOT] Standby — I2C complete=");
  Serial.println(i2cAllDevicesPresent ? "yes" : "no");
  if (!i2cAllDevicesPresent) {
    Serial.print("[BOOT] Missing: ");
    if (!cachedTdaOk) Serial.print("TDA7439 ");
    if (!cachedMcpOk) Serial.print("MCP ");
    if (!cachedRtcOk) Serial.print("RTC ");
    if (!cachedSi47Ok) Serial.print("SI4703 ");
    Serial.println();
  }

#if !PC_ONLY_FOOBAR
  setRpiUartEnabled(true);
  if (rpiUartEnabled) {
    rpiForceGetAtMs = millis() + 120UL;
  }
#endif
}

// I2C scanner — quick probe at boot (full 1..126 scan can take many seconds on an empty bus).
void scanI2CBus() {
  static const uint8_t kAddrs[] = {
    0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, // MCP23017
    0x44,                                           // TDA7439
    0x68,                                           // DS3231 RTC
    SI4703_ADDR                                     // SI4703
  };
  Serial.println("[I2C SCAN] Probing known addresses...");
  byte count = 0;
  for (size_t i = 0; i < sizeof(kAddrs); i++) {
    const uint8_t address = kAddrs[i];
    Wire.beginTransmission(address);
    const byte error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("[I2C SCAN] 0x");
      if (address < 16) Serial.print('0');
      Serial.print(address, HEX);
      if (address == 0x44) Serial.print(" TDA7439");
      else if (address == SI4703_ADDR) Serial.print(" SI4703");
      else if (address == 0x68) Serial.print(" RTC");
      else if (address >= 0x20 && address <= 0x27) Serial.print(" MCP23017");
      Serial.println();
      count++;
    }
  }
  if (count == 0) {
    Serial.println("[I2C SCAN] No known devices — boot continues.");
  } else {
    Serial.print("[I2C SCAN] Found ");
    Serial.println(count);
  }
}

// Simple communication test for TDA7439. Prints results to Serial Monitor.
void testTDA7439Comms() {
  Serial.println("\n[TDA7439 TEST] Starting...");
  // Probe multiple times to check basic address ACK
  for (int i = 0; i < 5; ++i) {
    Wire.beginTransmission(TDA7439_ADDRESS);
    byte err = Wire.endTransmission();
    Serial.print("[TDA7439 TEST] Probe ");
    Serial.print(i + 1);
    Serial.print(": ");
    if (err == 0) {
      Serial.println("ACK (OK)");
    } else {
      Serial.print("Error ");
      Serial.println(err);
    }
    delay(20);
  }

  // Attempt a simple write (register + value) to verify data-byte ACK.
  // Note: This does not rely on readback (chip is typically write-only).
  Serial.println("[TDA7439 TEST] Writing reg 0x01 with value 0x10 (test)...");
  Wire.beginTransmission(TDA7439_ADDRESS);
  Wire.write(0x01); // Commonly volume register in many TDA7439 libs
  Wire.write(0x10); // Mid value for testing
  byte werr = Wire.endTransmission();
  if (werr == 0) {
    Serial.println("[TDA7439 TEST] Data write ACK (OK)");
  } else {
    Serial.print("[TDA7439 TEST] Data write error: ");
    Serial.println(werr);
  }

  Serial.println("[TDA7439 TEST] Finished.\n");
}

// Helper to set TDA7439 input based on sursa
void setTDA7439InputForSource(int sursa) {
  int tdaInput = 1;
  switch (sursa) {
    case 4:
      // PCA (PC) = IN1
      tdaInput = 1;
      break;
    case 5:
      // PCD (Foobar) = IN3 (legacy PC analog path on TDA7439)
      tdaInput = 3;
      break;
    case 2: tdaInput = 2; break; // BT -> IN2
    case 1: tdaInput = 4; break; // TUN (unchanged)
    case 3:
      // RPi = IN3
      tdaInput = 3;
      break;
    default: tdaInput = 1; break;
  }
  // PCD (5) => mux „Amanero/PC dig”; RPI (3), PCA (4), rest => mux „Raspberry” (vezi PC_DIGITAL_STATUS_AMANERO_LEVEL_HIGH).
  const bool wantAmaneroI2s = (sursa == 5);
  // Optional external mux/relay for PC routing (XMOS vs analog).
  if (PC_AUDIO_SEL_PIN >= 0) {
    const bool wantAnalog = (sursa == 5); // PCD = analog path
    const bool level = PC_AUDIO_SEL_ACTIVE_HIGH ? wantAnalog : !wantAnalog;
    digitalWrite(PC_AUDIO_SEL_PIN, level ? HIGH : LOW);
  }
  bool i2sPinLevelHigh = false;
  bool i2sMuxActive = false;
  if (PC_DIGITAL_STATUS_PIN >= 0) {
    i2sMuxActive = true;
    i2sPinLevelHigh = PC_DIGITAL_STATUS_AMANERO_LEVEL_HIGH ? wantAmaneroI2s : !wantAmaneroI2s;
    digitalWrite(PC_DIGITAL_STATUS_PIN, i2sPinLevelHigh ? HIGH : LOW);
  }
  if (!tda7439Present) {
    if (Serial.availableForWrite() >= 80) {
      Serial.printf("[TDA+I2S] sursa=%d mux only (TDA absent)\n", sursa);
    }
    return;
  }
  tda7439.setInput(tdaInput);
  noteTdaWrite("input", tdaInput, -1);

  if (Serial.availableForWrite() >= 120) {
    Serial.printf("[TDA+I2S] sursa=%d  TDA7439 intrare=IN%d", sursa, tdaInput);
    if (i2sMuxActive) {
      // Un singur mesaj coerent: nivelul pinului SI legatura cu mux (evita confuzia „HIGH=Amanero” repetat la fiecare linie).
      Serial.printf("  I2S GPIO%d=%s", PC_DIGITAL_STATUS_PIN, i2sPinLevelHigh ? "HIGH" : "LOW");
      if (PC_DIGITAL_STATUS_AMANERO_LEVEL_HIGH) {
        Serial.printf(" => mux: %s (regula: pin HIGH=Amanero, pin LOW=Raspberry)",
                      wantAmaneroI2s ? "Amanero/PC digital" : "Raspberry Pi");
      } else {
        Serial.printf(" => mux: %s (regula: pin LOW=Amanero, pin HIGH=Raspberry)",
                      wantAmaneroI2s ? "Amanero/PC digital" : "Raspberry Pi");
      }
    } else {
      Serial.print("  I2S mux: dezactivat (PC_DIGITAL_STATUS_PIN=-1)");
    }
    if (PC_AUDIO_SEL_PIN >= 0) {
      const bool wantAnalog = (sursa == 5);
      const bool alev = PC_AUDIO_SEL_ACTIVE_HIGH ? wantAnalog : !wantAnalog;
      Serial.printf("  PC_AUDIO_SEL GPIO%d=%s", PC_AUDIO_SEL_PIN, alev ? "HIGH" : "LOW");
    }
    Serial.println();
  }
}

// Apply all persisted audio settings to TDA7439 for current source
void applyTDA7439SettingsForCurrentSource() {
  // #region agent log: H9 measure TDA7439 apply cost (includes deliberate delays)
  uint32_t applyT0 = micros();
  // #endregion
  setTDA7439InputForSource(fmRadio.sursa);
  if (!tda7439Present) {
    return;
  }
  delay(2);
  // Apply gain first, then tone, then volume
  int tdaGain = (Gain + 45) / 3; // 0..15
  tda7439.inputGain(tdaGain);
  // if (Serial.availableForWrite() >= 96) {
  //   Serial.print("[TDA7439] Applying input gain: ");
  //   Serial.println(tdaGain);
  // }
  delay(2);
  tda7439.setSnd(Bass, 1);
  delay(2);
  tda7439.setSnd(Middle, 2);
  delay(2);
  tda7439.setSnd(Treble, 3);
  delay(2);
  // Respect UI mute state: re-apply should not accidentally "unmute" audio.
  {
    const int v = fmRadio.isMuted ? 0 : (int)fmRadio.currentVolume;
    tda7439.setVolume(v);
    noteTdaWrite("apply", -1, v);
  }
  delay(2);
  tda7439.spkAtt(0);
  delay(2);
  setTDA7439Balance((int8_t)Balance);
  // if (Serial.availableForWrite() >= 96) {
  //   Serial.println("[TDA7439] Applied saved input/volume/EQ/gain/balance");
  // }
  // #region agent log: H9 measure TDA7439 apply cost (includes deliberate delays)
  uint32_t applyDt = micros() - applyT0;
  if (applyDt > profApplyTdaUsMax) profApplyTdaUsMax = applyDt;
  // #endregion
}


// --- TDA7439 control functions added ---

void setTDA7439Volume(uint8_t volum) {
  if (volum > 31) volum = 31;
  tda7439Send(0x01, volum); // 0x01 = volum master
}


void setTDA7439Bass(int8_t bass) {
  if (bass < -7) bass = -7;
  if (bass > 7)  bass = 7;
  uint8_t val = (bass < 0) ? (abs(bass) | 0x08) : bass;
  tda7439Send(0x02, val & 0x0F); // 0x02 = bass
}


void setTDA7439Treble(int8_t treble) {
  if (treble < -7) treble = -7;
  if (treble > 7)  treble = 7;
  uint8_t val = (treble < 0) ? (abs(treble) | 0x08) : treble;
  tda7439Send(0x03, val & 0x0F); // 0x03 = treblein continuare
}


void setTDA7439Gain(uint8_t gain) {
  if (gain > 3) gain = 3;
  tda7439Send(0x04, gain & 0x03); // 0x04 = gain
}


void setTDA7439Balance(int8_t bal) {
  if (bal < -15) bal = -15;
  if (bal > 15)  bal = 15;
  // TDA7439 has separate speaker attenuators:
  // 0x06 = right, 0x07 = left (0..78 dB attenuation).
  // Positive balance -> attenuate LEFT (sound shifts to right).
  uint8_t rightAtt = 0;
  uint8_t leftAtt = 0;
  if (bal > 0) {
    leftAtt = (uint8_t)bal;
  } else if (bal < 0) {
    rightAtt = (uint8_t)(-bal);
  }
  tda7439Send(0x06, rightAtt);
  tda7439Send(0x07, leftAtt);
}


void tda7439Send(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(TDA7439_ADDRESS);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
  delay(2);
}
