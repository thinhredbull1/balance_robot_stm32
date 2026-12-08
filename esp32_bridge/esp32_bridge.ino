/*
 * ESP32 <-> STM32 balance robot serial bridge (Arduino framework)
 *
 * Wiring (both 3.3 V logic, common GND required):
 *   ESP32 GPIO16 (RX2)  <-  STM32 PA2 (USART2 TX)
 *   ESP32 GPIO17 (TX2)  ->  STM32 PA3 (USART2 RX)
 *   ESP32 GND           --  STM32 GND
 *
 * Serial  (USB, to PC)   : 115200, type commands here, see STM32 data here
 * Serial2 (to STM32)     : 115200 8N1
 *
 * Commands you type (end with Enter) are forwarded to the STM32 as-is:
 *   ap=8 ai=0 ad=0.3   angle PID        pp= pi= pd=   position PID
 *   trim=  tp=  dz=  en=0/1  tel=0/1    ?  (list params)
 *
 * Everything the STM32 sends is printed to USB Serial.
 * Set PLOTTER_MODE 1 to convert the "D,..." telemetry lines into
 * "name:value" pairs for the Arduino Serial Plotter.
 *
 * Local commands (handled by the ESP32, not forwarded):
 *   !raw  / !plot   switch output mode      !stat   print link statistics
 */

/*
 * ---- Blynk control (Blynk IoT, template datastreams as Virtual Pins) ----
 *   V0  Button (push)   forward         -> "f"  (resent every 100 ms while held)
 *   V1  Button (push)   backward        -> "b"
 *   V2  Button (push)   turn left       -> "l"
 *   V3  Button (push)   turn right      -> "r"
 *   V4  Slider  (int)   position target -> "tp=<value>"  (encoder counts, e.g. -5000..5000)
 *   V5  Button (push)   reset position  -> "rp"  (position 0, target 0; also moves V4 to 0)
 *   V6  Switch          enable balance  -> "en=0/1"
 *   V7  Slider          drive speed     -> "spd=<value>"
 *   V10 Label/Gauge     angle (deg)     <- STM32 telemetry
 *   V11 Label/Gauge     position        <- STM32 telemetry
 * Fill in the three BLYNK_* defines and WiFi credentials below.
 * Install the "Blynk" library (Library Manager).
 */
#define BLYNK_TEMPLATE_ID "TMPL6-4wOjChI"
#define BLYNK_TEMPLATE_NAME "Esp32BalanceRobot"
#define BLYNK_AUTH_TOKEN "qEDNcmn6Q8rkHccjAwmKKGMOi-YNiBMi"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

static const char WIFI_SSID[] = "Ngoi nha vui ve";
static const char WIFI_PASS[] = "06011997";

#define PIN_STM_RX  16        // ESP32 RX2  <- STM32 TX (PA2)
#define PIN_STM_TX   17        // ESP32 TX2  -> STM32 RX (PA3)
#define BAUD_STM     115200
#define BAUD_PC      115200

#define LINE_MAX     160

static bool plotterMode = false;

static char stmLine[LINE_MAX];  static size_t stmLen = 0;   // from STM32
static char pcLine[LINE_MAX];   static size_t pcLen  = 0;   // from PC

static uint32_t stmLines = 0, pcLines = 0, stmOverflow = 0;
static uint32_t lastRxMs = 0;

// "D,ms,angle,angle_sp,pos,pos_target,motor,overruns,step_us_max,dropped"
static void printTelemetryPlot(char *line)
{
  static const char *names[] = {"ms", "angle", "angle_sp", "pos", "pos_target",
                                "motor", "overruns", "step_us_max", "dropped"};
  char *save = nullptr;
  char *tok = strtok_r(line + 2, ",", &save);   // skip "D,"
  size_t i = 0;
  while (tok && i < sizeof(names) / sizeof(names[0]))
  {
    if (i > 0)                                   // skip timestamp, keep plot readable
    {
      Serial.print(names[i]); Serial.print(':'); Serial.print(tok);
      Serial.print(' ');
    }
    tok = strtok_r(nullptr, ",", &save);
    i++;
  }
  Serial.println();
}

// Debug messages on/off: change the default here, or type !debug 0 / !debug 1 at runtime.
#define DEBUG_DEFAULT 1
static bool debugEnabled = DEBUG_DEFAULT;

// ---------------- Blynk -> STM32 ----------------
static void stmSend(const char *cmd)
{
  Serial2.print(cmd);
  Serial2.print('\n');
}

// Held-button state: 0=fwd 1=back 2=left 3=right
static bool held[4] = {false, false, false, false};
static const char *holdCmd[4] = {"f", "b", "l", "r"};
static uint32_t lastHoldSend = 0;

static void setHeld(int i, bool on)
{
  bool wasAny = held[0] || held[1] || held[2] || held[3];
  held[i] = on;
  bool any = held[0] || held[1] || held[2] || held[3];
  if (on) { stmSend(holdCmd[i]); lastHoldSend = millis(); }
  else if (wasAny && !any) stmSend("s");           // all released -> stop & hold position
}

// Resend active directions so the STM32 watchdog (500 ms) keeps driving.
static void refreshHeld()
{
  if (millis() - lastHoldSend < 100) return;
  lastHoldSend = millis();
  for (int i = 0; i < 4; i++) if (held[i]) stmSend(holdCmd[i]);
}

// Prints one line per Blynk widget event (press/release/slider change), not the 100 ms resends.
static void logBtn(const char *name, int pin, int value)
{
  if (debugEnabled) Serial.printf("[BLYNK] V%d %s = %d  (t=%lu ms)\n", pin, name, value, (unsigned long)millis());
}

BLYNK_WRITE(V0) { logBtn("FORWARD",  0, param.asInt()); setHeld(0, param.asInt() != 0); }
BLYNK_WRITE(V1) { logBtn("BACKWARD", 1, param.asInt()); setHeld(1, param.asInt() != 0); }
BLYNK_WRITE(V2) { logBtn("LEFT",     2, param.asInt()); setHeld(2, param.asInt() != 0); }
BLYNK_WRITE(V3) { logBtn("RIGHT",    3, param.asInt()); setHeld(3, param.asInt() != 0); }
BLYNK_WRITE(V4) { logBtn("POSITION", 4, param.asInt()); char b[32]; snprintf(b, sizeof b, "tp=%d", param.asInt()); stmSend(b); }
BLYNK_WRITE(V5)
{
  logBtn("RESET_POS", 5, param.asInt());
  if (param.asInt()) { stmSend("rp"); Blynk.virtualWrite(V4, 0); }
}
BLYNK_WRITE(V6) { logBtn("ENABLE", 6, param.asInt()); stmSend(param.asInt() ? "en=1" : "en=0"); }
BLYNK_WRITE(V7) { logBtn("SPEED",  7, param.asInt()); char b[32]; snprintf(b, sizeof b, "spd=%d", param.asInt()); stmSend(b); }

BLYNK_CONNECTED()
{
  if (debugEnabled) Serial.println("[BLYNK] connected to server");
  Blynk.syncVirtual(V6, V7);
}
BLYNK_DISCONNECTED() { if (debugEnabled) Serial.println("[BLYNK] disconnected"); }

// ---------------- Debug status ----------------
#define GMT_OFFSET_SEC  (7 * 3600)       // time zone: UTC+7, change if needed
#define STATUS_PERIOD_MS 5000

static const char *wifiStatusName(wl_status_t s)
{
  switch (s)
  {
    case WL_CONNECTED:       return "CONNECTED";
    case WL_NO_SSID_AVAIL:   return "SSID_NOT_FOUND";
    case WL_CONNECT_FAILED:  return "CONNECT_FAILED(wrong password?)";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_DISCONNECTED:    return "DISCONNECTED";
    case WL_IDLE_STATUS:     return "IDLE";
    default:                 return "UNKNOWN";
  }
}

static void onWiFiEvent(arduino_event_id_t event, arduino_event_info_t info)
{
  if (!debugEnabled) return;
  switch (event)
  {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
      Serial.printf("[WIFI] associated with '%s' (ch %u)\n",
                    (const char *)info.wifi_sta_connected.ssid, info.wifi_sta_connected.channel);
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      Serial.printf("[WIFI] got IP %s  gw %s  RSSI %d dBm\n",
                    WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(), WiFi.RSSI());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      Serial.printf("[WIFI] disconnected, reason %u -> retrying\n", info.wifi_sta_disconnected.reason);
      break;
    default: break;
  }
}

static void printStatus()
{
  char tbuf[32] = "not synced";
  struct tm t;
  if (getLocalTime(&t, 0)) strftime(tbuf, sizeof tbuf, "%Y-%m-%d %H:%M:%S", &t);

  uint32_t up = millis() / 1000;
  Serial.printf("[STATUS] time=%s up=%lus | wifi=%s ip=%s rssi=%d | blynk=%s | "
                "stm lines=%lu last rx %lums ago | heap=%u\n",
                tbuf, (unsigned long)up, wifiStatusName(WiFi.status()),
                WiFi.localIP().toString().c_str(), WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0,
                Blynk.connected() ? "ONLINE" : "offline",
                (unsigned long)stmLines, (unsigned long)(millis() - lastRxMs), ESP.getFreeHeap());
}

// Telemetry "D,ms,angle,angle_sp,pos,..." -> Blynk (max 5 Hz)
static void pushTelemetryToBlynk(const char *line)
{
  static uint32_t last = 0;
  if (!Blynk.connected() || millis() - last < 200) return;
  float angle, spv; long pos; unsigned long ms;
  int n = sscanf(line, "D,%lu,%f,%f,%ld", &ms, &angle, &spv, &pos);
  if (n == 4)
  {
    last = millis();
    Blynk.virtualWrite(V10, angle);
    Blynk.virtualWrite(V11, pos);
    if (debugEnabled) Serial.printf("[BLYNK] TX V10=%.2f V11=%ld\n", angle, pos);
  }
  else if (debugEnabled) Serial.printf("[BLYNK] parse failed (n=%d): %s\n", n, line);
}

static void handleStmLine(char *line)
{
  stmLines++;
  lastRxMs = millis();
  if (line[0] == 'D' && line[1] == ',') pushTelemetryToBlynk(line);
  if (plotterMode && line[0] == 'D' && line[1] == ',')
    printTelemetryPlot(line);
  else
    Serial.println(line);
}

static void handlePcLine(char *line)
{
  // local commands
  if (line[0] == '!')
  {
    if (!strcmp(line, "!raw"))       { plotterMode = false; Serial.println("[ESP32] raw mode"); }
    else if (!strcmp(line, "!plot")) { plotterMode = true;  Serial.println("[ESP32] plotter mode"); }
    else if (!strncmp(line, "!debug", 6))
    {
      debugEnabled = (line[6] == 0) ? !debugEnabled : (atoi(line + 6) != 0);   // "!debug" toggles
      Serial.printf("[ESP32] debug %s\n", debugEnabled ? "ON" : "OFF");
    }
    else if (!strcmp(line, "!stat"))
    {
      printStatus();
      Serial.printf("[ESP32] stm lines=%lu overflow=%lu pc lines=%lu last rx %lu ms ago\n",
                    (unsigned long)stmLines, (unsigned long)stmOverflow,
                    (unsigned long)pcLines, (unsigned long)(millis() - lastRxMs));
    }
    else Serial.println("[ESP32] unknown local command");
    return;
  }

  pcLines++;
  Serial2.print(line);
  Serial2.print('\n');                           // STM32 parser ends on \n or \r
  Serial.printf("[ESP32] -> STM32: %s\n", line);
}

// Non-blocking line assembler. Returns true when a full line is ready in buf.
static bool feedLine(char c, char *buf, size_t &len, uint32_t *overflow)
{
  if (c == '\n' || c == '\r')
  {
    if (len == 0) return false;                  // ignore empty lines / CRLF second char
    buf[len] = 0;
    len = 0;
    return true;
  }
  if (len < LINE_MAX - 1) buf[len++] = c;
  else { len = 0; if (overflow) (*overflow)++; } // too long -> drop line
  return false;
}

void setup()
{
  Serial.begin(BAUD_PC);
  Serial2.setRxBufferSize(1024);                 // before begin(): absorb bursts
  Serial2.begin(BAUD_STM, SERIAL_8N1, PIN_STM_RX, PIN_STM_TX);
  delay(200);
  Serial.println("[ESP32] bridge ready. Type '?' to list STM32 params, '!stat' for link info.");
  Serial2.print("?\n");                          // ask STM32 for its parameters at boot
  Blynk.config(BLYNK_AUTH_TOKEN);                // non-blocking setup
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  if (debugEnabled) Serial.printf("[WIFI] connecting to '%s' ...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  configTime(GMT_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");   // NTP, starts once online
}

void loop()
{
  if (WiFi.status() == WL_CONNECTED) Blynk.run();   // Blynk.connect retries internally
  else for (int i = 0; i < 4; i++) held[i] = false; // lost Wi-Fi: STM32 watchdog stops the robot
  refreshHeld();

  static uint32_t lastStatus = 0;
  if (debugEnabled && millis() - lastStatus >= STATUS_PERIOD_MS) { lastStatus = millis(); printStatus(); }

  while (Serial2.available())
  {
    
    if (feedLine((char)Serial2.read(), stmLine, stmLen, &stmOverflow))
      handleStmLine(stmLine);
  }

  while (Serial.available())
  {
    if (feedLine((char)Serial.read(), pcLine, pcLen, nullptr))
      handlePcLine(pcLine);
  }

}
