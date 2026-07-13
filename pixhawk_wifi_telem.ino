/*
 * ============================================================
 *  ESP32 WiFi Telemetry Bridge for Pixhawk 2.4.8
 *  — with SSD1306 OLED status display —
 *
 *  WIRING — Pixhawk TELEM1 (DF13 6-pin):
 *    Pin 1 (+5V)  →  ESP32 VIN
 *    Pin 2 (TX)   →  ESP32 GPIO16  (RX2)
 *    Pin 3 (RX)   →  ESP32 GPIO17  (TX2)
 *    Pin 6 (GND)  →  ESP32 GND
 *
 *  WIRING — OLED (I2C, SSD1306 128×64):
 *    VCC  →  ESP32 3.3V
 *    GND  →  ESP32 GND
 *    SDA  →  ESP32 GPIO21
 *    SCL  →  ESP32 GPIO22
 *
 *  LIBRARIES (install via Sketch → Include Library → Manage Libraries):
 *    • Adafruit SSD1306
 *    • Adafruit GFX Library
 *
 *  PIXHAWK PARAMETERS:
 *    SERIAL1_BAUD     = 57   (57600 baud)
 *    SERIAL1_PROTOCOL = 2    (MAVLink2)
 *    BRD_SER1_RTSCTS  = 0    (disable flow control)
 *
 *  MISSION PLANNER / QGC:
 *    Connect laptop to WiFi "Pixhawk_Telem" → UDP → port 14550
 * ============================================================
 */

#include <WiFi.h>
#include <WiFiUDP.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ─── USER CONFIG ──────────────────────────────────────────────
const char*    AP_SSID   = "Pixhawk_Telem";
const char*    AP_PASS   = "drone1234";
const uint16_t GCS_PORT  = 14550;
const uint32_t UART_BAUD = 57600;
// ──────────────────────────────────────────────────────────────

// UART2 pins
#define PIN_RX2  16
#define PIN_TX2  17
#define LED_PIN  2

// OLED — 128×64 SSD1306 over I2C
#define OLED_W    128
#define OLED_H    64           // Change to 32 if you have a 128×32 display
#define OLED_ADDR 0x3C         // Try 0x3D if screen stays blank
#define PIN_SDA   21
#define PIN_SCL   22

#define BUF_SIZE  512

// ─── GLOBALS ──────────────────────────────────────────────────
WiFiUDP            udp;
Adafruit_SSD1306   oled(OLED_W, OLED_H, &Wire, -1);

IPAddress  gcsIP;
bool       gcsKnown  = false;
uint8_t    buf[BUF_SIZE];
uint32_t   txPkts    = 0;      // GCS → Pixhawk
uint32_t   rxPkts    = 0;      // Pixhawk → GCS
uint32_t   lastOLED  = 0;
uint32_t   startMs   = 0;

// ─── OLED HELPERS ─────────────────────────────────────────────
void drawDivider(uint8_t y) {
  oled.drawFastHLine(0, y, OLED_W, SSD1306_WHITE);
}

String fmtUptime(uint32_t ms) {
  uint32_t s = ms / 1000;
  uint8_t h  = s / 3600;
  uint8_t m  = (s % 3600) / 60;
  uint8_t sc = s % 60;
  char buf[10];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d", h, m, sc);
  return String(buf);
}

void updateOLED() {
  oled.clearDisplay();

  // ── Row 0: title bar ──────────────────────────────────────
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(2, 0);
  oled.print("PIXHAWK  TELEM  BRIDGE");
  drawDivider(9);

  // ── Row 1: WiFi AP ────────────────────────────────────────
  oled.setCursor(0, 12);
  oled.print("AP: ");
  oled.print(AP_SSID);

  // ── Row 2: IP address ─────────────────────────────────────
  oled.setCursor(0, 21);
  oled.print("IP: ");
  oled.print(WiFi.softAPIP().toString());

  drawDivider(30);

  // ── Row 3: GCS status ─────────────────────────────────────
  oled.setCursor(0, 33);
  oled.print("GCS: ");
  if (gcsKnown) {
    oled.print(gcsIP.toString());
  } else {
    oled.print("Waiting...");
  }

  // ── Row 4: packet counters ────────────────────────────────
  oled.setCursor(0, 43);
  oled.printf("TX:%lu  RX:%lu", txPkts, rxPkts);

  // ── Row 5: uptime ─────────────────────────────────────────
  oled.setCursor(0, 54);
  oled.print("Up: ");
  oled.print(fmtUptime(millis() - startMs));

  oled.display();
}

void bootScreen() {
  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(8, 10);
  oled.print("ESP32");
  oled.setCursor(2, 30);
  oled.print("TELEM v1");
  oled.setTextSize(1);
  oled.setCursor(10, 52);
  oled.print("Booting...");
  oled.display();
}

// ─── SETUP ────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // ── OLED init ──────────────────────────────────────────────
  Wire.begin(PIN_SDA, PIN_SCL);
  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[WARN] OLED not found — check wiring and OLED_ADDR");
    // Code continues without OLED
  } else {
    oled.setTextWrap(false);
    bootScreen();
  }

  // ── UART2 for Pixhawk ──────────────────────────────────────
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_RX2, PIN_TX2);
  Serial2.setRxBufferSize(1024);

  // ── WiFi AP ────────────────────────────────────────────────
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  // ── UDP ────────────────────────────────────────────────────
  udp.begin(GCS_PORT);

  startMs = millis();

  Serial.println();
  Serial.printf("[OK] AP: %s  IP: %s  Port: %d\n",
    AP_SSID, WiFi.softAPIP().toString().c_str(), GCS_PORT);

  // 3 blinks = ready
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH); delay(150);
    digitalWrite(LED_PIN, LOW);  delay(150);
  }

  updateOLED();
}

// ─── LOOP ─────────────────────────────────────────────────────
void loop() {

  // ── GCS → Pixhawk ─────────────────────────────────────────
  int pkt = udp.parsePacket();
  if (pkt > 0) {
    int n = udp.read(buf, sizeof(buf));
    if (n > 0) {
      if (!gcsKnown) {
        gcsIP    = udp.remoteIP();
        gcsKnown = true;
        digitalWrite(LED_PIN, HIGH);
        Serial.printf("[OK] GCS: %s\n", gcsIP.toString().c_str());
      }
      Serial2.write(buf, n);
      txPkts++;
    }
  }

  // ── Pixhawk → GCS (broadcast until GCS found) ─────────────
  if (Serial2.available()) {
    int n = 0;
    while (Serial2.available() && n < (int)sizeof(buf))
      buf[n++] = (uint8_t)Serial2.read();
    if (n > 0) {
      // Broadcast to subnet if GCS not yet known — lets Mission Planner auto-discover
      IPAddress dest = gcsKnown ? gcsIP : IPAddress(192, 168, 4, 255);
      udp.beginPacket(dest, GCS_PORT);
      udp.write(buf, n);
      udp.endPacket();
      if (gcsKnown) rxPkts++;
    }
  }

  // ── Refresh OLED every 500 ms ─────────────────────────────
  if (millis() - lastOLED >= 500) {
    lastOLED = millis();
    updateOLED();
  }
}

/*
 * TROUBLESHOOTING
 * ───────────────
 * OLED blank after wiring:
 *   → Change OLED_ADDR from 0x3C to 0x3D (some modules differ).
 *   → Check SDA on GPIO21, SCL on GPIO22; confirm 3.3V on VCC.
 *   → Run an I2C scanner sketch to confirm address.
 *
 * 128×32 display:
 *   → Change #define OLED_H 64  →  #define OLED_H 32
 *   → Also remove the bottom two rows in updateOLED().
 *
 * No GCS connection (OLED shows "Waiting..."):
 *   → Verify SERIAL1_BAUD = 57 and SERIAL1_PROTOCOL = 2 in Pixhawk.
 *   → Confirm TX and RX wires are not swapped.
 *   → Set BRD_SER1_RTSCTS = 0 and reboot Pixhawk.
 */
