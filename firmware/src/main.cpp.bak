#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <U8g2lib.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#define MPU6050_ADDR 0x68
#define SERVO_PIN 18
#define SERVO_CH 0

struct WiFiCred { const char* ssid; const char* pass; };
const WiFiCred wifiList[] = {
  {"OnePlus Nord CE 2 Lite 5G", "VISHAL@85"},
  {"V15H41", "VISHAL@85"},
};
const int wifiCount = sizeof(wifiList) / sizeof(wifiList[0]);

WebSocketsServer ws(81);
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R2, U8X8_PIN_NONE);

int16_t ax, ay, az, gx, gy, gz;
float pitch = 0, roll = 0, yaw = 0;
unsigned long lastTime = 0;

int displayScore = 0;
int displayCombo = 1;
int displayMissed = 0;
bool showHitFace = false;
unsigned long hitFaceStart = 0;
bool showLevelClear = false;
unsigned long levelClearStart = 0;
int currentLevel = 1;
bool rawMode = false;

bool recoilActive = false;
unsigned long recoilStart = 0;

static const unsigned char hit_face[] PROGMEM = {
  0x00, 0xFC, 0x3F, 0x00, 0x00, 0x03, 0xC0, 0x00,
  0xC0, 0x00, 0x00, 0x03, 0x20, 0x00, 0x00, 0x04,
  0x10, 0x00, 0x00, 0x08, 0x08, 0x00, 0x00, 0x10,
  0x04, 0x00, 0x00, 0x20, 0x04, 0x00, 0x00, 0x20,
  0x02, 0x00, 0x00, 0x40, 0x02, 0x08, 0x10, 0x40,
  0x01, 0x14, 0x28, 0x80, 0x01, 0x22, 0x44, 0x80,
  0x01, 0x14, 0x28, 0x80, 0x01, 0x08, 0x10, 0x80,
  0x01, 0x00, 0x00, 0x80, 0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80, 0x01, 0x00, 0x00, 0x80,
  0x01, 0xFE, 0x7F, 0x80, 0x01, 0x02, 0x40, 0x80,
  0x01, 0x02, 0x40, 0x80, 0x01, 0xFE, 0x7F, 0x80,
  0x01, 0x00, 0x00, 0x80, 0x02, 0x00, 0x00, 0x40,
  0x02, 0x00, 0x00, 0x40, 0x04, 0x00, 0x00, 0x20,
  0x04, 0x00, 0x00, 0x20, 0x08, 0x00, 0x00, 0x10,
  0x10, 0x00, 0x00, 0x08, 0x20, 0x00, 0x00, 0x04,
  0xC0, 0x00, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x00,
};

static const unsigned char dead_face[] PROGMEM = {
  0x00, 0xFC, 0x3F, 0x00, 0x00, 0x03, 0xC0, 0x00,
  0xC0, 0x00, 0x00, 0x03, 0x20, 0x00, 0x00, 0x04,
  0x10, 0x00, 0x00, 0x08, 0x08, 0x00, 0x00, 0x10,
  0x04, 0x00, 0x00, 0x20, 0x04, 0x00, 0x00, 0x20,
  0x02, 0x22, 0x44, 0x40, 0x02, 0x14, 0x28, 0x40,
  0x01, 0x08, 0x10, 0x80, 0x01, 0x14, 0x28, 0x80,
  0x01, 0x22, 0x44, 0x80, 0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80, 0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80, 0x01, 0x00, 0x00, 0x80,
  0x01, 0x80, 0x01, 0x80, 0x01, 0x40, 0x02, 0x80,
  0x01, 0xA0, 0x05, 0x80, 0x01, 0x40, 0x02, 0x80,
  0x01, 0x80, 0x01, 0x80, 0x02, 0xC0, 0x03, 0x40,
  0x02, 0x60, 0x06, 0x40, 0x04, 0x20, 0x04, 0x20,
  0x04, 0xC0, 0x03, 0x20, 0x08, 0x00, 0x00, 0x10,
  0x10, 0x00, 0x00, 0x08, 0x20, 0x00, 0x00, 0x04,
  0xC0, 0x00, 0x00, 0x03, 0x00, 0xFF, 0xFF, 0x00,
};

// Fast atan2 approximation in degrees (~0.3° max error)
float fastAtan2Deg(float y, float x) {
  float ax = fabsf(x), ay = fabsf(y);
  float mn = min(ax, ay);
  float mx = max(ax, ay);
  if (mx == 0.0f) return 0.0f;
  float a = mn / mx;
  float r = a * (45.0f - a * (a - 1.0f) * 14.0f);
  if (ay > ax) r = 90.0f - r;
  if (x < 0.0f) r = 180.0f - r;
  if (y < 0.0f) r = -r;
  return r;
}

// Fast inverse sqrt (Quake III style) then invert for sqrt
float fastSqrt(float x) {
  if (x <= 0.0f) return 0.0f;
  float xhalf = 0.5f * x;
  int32_t i;
  memcpy(&i, &x, 4);
  i = 0x5f3759df - (i >> 1);
  float y;
  memcpy(&y, &i, 4);
  y *= (1.5f - xhalf * y * y);
  return x * y;
}

// Hardware PWM servo — non-blocking
void servoSetAngle(int angle) {
  int us = 500 + ((angle * 1900) >> 7) / ((180 + 127) >> 7);
  us = 500 + (int32_t)(angle) * 1900 / 180;
  uint32_t duty = (us * 65536L) / 20000;
  ledcWrite(SERVO_CH, duty);
}

void triggerRecoil() {
  recoilActive = true;
  recoilStart = millis();
}

void updateRecoil() {
  if (!recoilActive) return;
  unsigned long elapsed = millis() - recoilStart;
  if (elapsed < 60) servoSetAngle(110);
  else if (elapsed < 160) servoSetAngle(90);
  else { servoSetAngle(90); recoilActive = false; }
}

void drawHitFace() {
  oled.drawXBMP(48, 2, 32, 32, hit_face);
  oled.setFont(u8g2_font_helvB12_tr);
  oled.drawStr(36, 56, "OUCH!");
}

void drawDeadFace() {
  oled.drawXBMP(48, 0, 32, 32, dead_face);
  oled.setFont(u8g2_font_helvB10_tr);
  oled.drawStr(18, 52, "LEVEL CLEAR!");
}

void drawScoreScreen() {
  oled.setFont(u8g2_font_helvB08_tr);
  oled.drawStr(0, 10, "TILT SHOOTER");
  char lvlBuf[16];
  snprintf(lvlBuf, sizeof(lvlBuf), "LVL %d", currentLevel);
  oled.drawStr(90, 10, lvlBuf);
  oled.drawHLine(0, 13, 128);

  oled.setFont(u8g2_font_helvB18_tn);
  char scoreBuf[12];
  snprintf(scoreBuf, sizeof(scoreBuf), "%d", displayScore);
  int sw = oled.getStrWidth(scoreBuf);
  oled.drawStr(64 - sw / 2, 40, scoreBuf);

  oled.setFont(u8g2_font_helvR08_tr);
  oled.drawStr(4, 55, "COMBO");
  oled.drawStr(90, 55, "MISS");
  char comboBuf[16], missBuf[16];
  snprintf(comboBuf, sizeof(comboBuf), "x%d", displayCombo);
  snprintf(missBuf, sizeof(missBuf), "%d", displayMissed);
  oled.setFont(u8g2_font_helvB10_tr);
  oled.drawStr(4, 64, comboBuf);
  oled.drawStr(94, 64, missBuf);
}

void drawRawScreen() {
  oled.setFont(u8g2_font_helvB08_tr);
  oled.drawStr(0, 10, "MPU6050 RAW");
  oled.drawHLine(0, 13, 128);
  char buf[32];
  oled.setFont(u8g2_font_helvB10_tr);
  snprintf(buf, sizeof(buf), "X: %.1f", pitch);
  oled.drawStr(4, 30, buf);
  snprintf(buf, sizeof(buf), "Y: %.1f", roll);
  oled.drawStr(4, 46, buf);
  snprintf(buf, sizeof(buf), "Z: %.1f", yaw);
  oled.drawStr(4, 62, buf);
}

void updateDisplay() {
  oled.clearBuffer();
  if (rawMode) {
    drawRawScreen();
  } else if (showLevelClear && millis() - levelClearStart < 2000)
    drawDeadFace();
  else if (showHitFace && millis() - hitFaceStart < 400)
    drawHitFace();
  else {
    showHitFace = false;
    showLevelClear = false;
    drawScoreScreen();
  }
  oled.sendBuffer();
}

void wsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  if (type == WStype_CONNECTED)
    Serial.printf("Client %u connected\n", num);
  else if (type == WStype_DISCONNECTED)
    Serial.printf("Client %u disconnected\n", num);
  else if (type == WStype_TEXT) {
    if (length >= 7 && memcmp(payload, "rawmode", 7) == 0) { rawMode = true; return; }
    if (length >= 8 && memcmp(payload, "gamemode", 8) == 0) { rawMode = false; return; }
    if (length >= 5 && memcmp(payload, "shoot", 5) == 0)
      triggerRecoil();
    if (length > 2 && payload[0] == 's' && payload[1] == ':') {
      char buf[128];
      int copyLen = length < 127 ? length : 127;
      memcpy(buf, payload, copyLen);
      buf[copyLen] = 0;
      char* p = buf;
      while (*p) {
        if (p[0] == 's' && p[1] == ':') displayScore = atoi(p + 2);
        else if (p[0] == 'c' && p[1] == ':') displayCombo = atoi(p + 2);
        else if (p[0] == 'm' && p[1] == ':') displayMissed = atoi(p + 2);
        else if (p[0] == 'l' && p[1] == ':') currentLevel = atoi(p + 2);
        else if (p[0] == 'h' && p[1] == ':') {
          int v = atoi(p + 2);
          if (v == 1) { showHitFace = true; hitFaceStart = millis(); }
          if (v == 2) { showLevelClear = true; levelClearStart = millis(); }
        }
        char* next = strchr(p, ',');
        if (next) p = next + 1; else break;
      }
    }
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000);

  // Hardware PWM servo — no blocking delays
  ledcSetup(SERVO_CH, 50, 16);
  ledcAttachPin(SERVO_PIN, SERVO_CH);
  servoSetAngle(90);

  oled.begin();
  oled.clearBuffer();
  oled.setFont(u8g2_font_helvB10_tr);
  oled.drawStr(10, 30, "TILT SHOOTER");
  oled.setFont(u8g2_font_helvR08_tr);
  oled.drawStr(20, 50, "Connecting...");
  oled.sendBuffer();

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  delay(100);

  Wire.beginTransmission(MPU6050_ADDR);
  if (Wire.endTransmission() == 0)
    Serial.println("MPU6050 ready!");
  else
    Serial.println("MPU6050 NOT found!");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(200);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  bool wifiOk = false;
  for (int i = 0; i < wifiCount && !wifiOk; i++) {
    Serial.printf("Trying: %s\n", wifiList[i].ssid);
    oled.clearBuffer();
    oled.setFont(u8g2_font_helvR08_tr);
    oled.drawStr(10, 30, "Trying WiFi...");
    oled.drawStr(10, 50, wifiList[i].ssid);
    oled.sendBuffer();
    if (strlen(wifiList[i].pass) == 0)
      WiFi.begin(wifiList[i].ssid, NULL);
    else
      WiFi.begin(wifiList[i].ssid, wifiList[i].pass);
    for (int t = 0; t < 20; t++) {
      if (WiFi.status() == WL_CONNECTED) { wifiOk = true; break; }
      delay(500);
      Serial.print(".");
    }
    if (!wifiOk) { WiFi.disconnect(true); delay(500); Serial.println(" failed"); }
  }
  Serial.println();
  if (wifiOk) {
    Serial.print("Connected! IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("All WiFi failed! Restarting...");
    ESP.restart();
  }

  oled.clearBuffer();
  oled.setFont(u8g2_font_helvB10_tr);
  oled.drawStr(10, 30, "CONNECTED!");
  oled.setFont(u8g2_font_helvR08_tr);
  char ipBuf[32];
  snprintf(ipBuf, sizeof(ipBuf), "IP: %s", WiFi.localIP().toString().c_str());
  oled.drawStr(10, 50, ipBuf);
  oled.sendBuffer();
  delay(3000);

  ws.begin();
  ws.onEvent(wsEvent);
  Serial.println("WebSocket server on port 81");
  lastTime = micros();
}

unsigned long lastPrint = 0;
unsigned long lastDisplay = 0;
unsigned long lastSend = 0;

void loop() {
  ws.loop();
  updateRecoil();

  unsigned long now = millis();

  if (now - lastDisplay > 100) {
    lastDisplay = now;
    updateDisplay();
  }

  if (now - lastPrint > 5000) {
    lastPrint = now;
    Serial.print("IP: ");
    Serial.print(WiFi.localIP());
    Serial.print(" | Score: "); Serial.println(displayScore);
  }

  // Read MPU at full speed
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14, (uint8_t)true);

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temp
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();

  // Bit-shift divide: >>14 = /16384, multiply by scale factor for degrees
  // ax/16384 = accelX in g. We need atan2(accelX, sqrt(accelY^2+accelZ^2))
  // Keep as int, convert once
  float fax = (float)ax * 0.00006103515625f; // 1/16384
  float fay = (float)ay * 0.00006103515625f;
  float faz = (float)az * 0.00006103515625f;
  float gz_dps = (float)gz * 0.00763358778f;  // 1/131

  if (gz_dps > -2.0f && gz_dps < 2.0f) gz_dps = 0;

  unsigned long nowUs = micros();
  float dt = (float)(nowUs - lastTime) * 0.000001f;
  lastTime = nowUs;

  pitch = -fastAtan2Deg(fay, fastSqrt(fax * fax + faz * faz));
  roll = -fastAtan2Deg(fax, fastSqrt(fay * fay + faz * faz));
  yaw += gz_dps * dt;

  // Send at ~50Hz (every 20ms) — no blocking delay
  if (now - lastSend >= 20) {
    lastSend = now;
    char json[128];
    snprintf(json, sizeof(json),
      "{\"pitch\":%.2f,\"roll\":%.2f,\"yaw\":%.2f}", pitch, roll, yaw);
    ws.broadcastTXT(json);
  }
}
