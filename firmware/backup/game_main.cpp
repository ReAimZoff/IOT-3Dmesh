#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <U8g2lib.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#define MPU6050_ADDR 0x68
#define SERVO_PIN 18

const char* WIFI_SSID = "V15H41";
const char* WIFI_PASS = "VISHAL@85";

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

bool recoilActive = false;
unsigned long recoilStart = 0;

// 32x32 hit face bitmap (angry monster got shot)
static const unsigned char hit_face[] PROGMEM = {
  0x00, 0xFC, 0x3F, 0x00,
  0x00, 0x03, 0xC0, 0x00,
  0xC0, 0x00, 0x00, 0x03,
  0x20, 0x00, 0x00, 0x04,
  0x10, 0x00, 0x00, 0x08,
  0x08, 0x00, 0x00, 0x10,
  0x04, 0x00, 0x00, 0x20,
  0x04, 0x00, 0x00, 0x20,
  0x02, 0x00, 0x00, 0x40,
  0x02, 0x08, 0x10, 0x40,
  0x01, 0x14, 0x28, 0x80,
  0x01, 0x22, 0x44, 0x80,
  0x01, 0x14, 0x28, 0x80,
  0x01, 0x08, 0x10, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0xFE, 0x7F, 0x80,
  0x01, 0x02, 0x40, 0x80,
  0x01, 0x02, 0x40, 0x80,
  0x01, 0xFE, 0x7F, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x02, 0x00, 0x00, 0x40,
  0x02, 0x00, 0x00, 0x40,
  0x04, 0x00, 0x00, 0x20,
  0x04, 0x00, 0x00, 0x20,
  0x08, 0x00, 0x00, 0x10,
  0x10, 0x00, 0x00, 0x08,
  0x20, 0x00, 0x00, 0x04,
  0xC0, 0x00, 0x00, 0x03,
  0x00, 0xFF, 0xFF, 0x00,
};

// 32x32 dead face bitmap (X eyes, tongue out)
static const unsigned char dead_face[] PROGMEM = {
  0x00, 0xFC, 0x3F, 0x00,
  0x00, 0x03, 0xC0, 0x00,
  0xC0, 0x00, 0x00, 0x03,
  0x20, 0x00, 0x00, 0x04,
  0x10, 0x00, 0x00, 0x08,
  0x08, 0x00, 0x00, 0x10,
  0x04, 0x00, 0x00, 0x20,
  0x04, 0x00, 0x00, 0x20,
  0x02, 0x22, 0x44, 0x40,
  0x02, 0x14, 0x28, 0x40,
  0x01, 0x08, 0x10, 0x80,
  0x01, 0x14, 0x28, 0x80,
  0x01, 0x22, 0x44, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x00, 0x00, 0x80,
  0x01, 0x80, 0x01, 0x80,
  0x01, 0x40, 0x02, 0x80,
  0x01, 0xA0, 0x05, 0x80,
  0x01, 0x40, 0x02, 0x80,
  0x01, 0x80, 0x01, 0x80,
  0x02, 0xC0, 0x03, 0x40,
  0x02, 0x60, 0x06, 0x40,
  0x04, 0x20, 0x04, 0x20,
  0x04, 0xC0, 0x03, 0x20,
  0x08, 0x00, 0x00, 0x10,
  0x10, 0x00, 0x00, 0x08,
  0x20, 0x00, 0x00, 0x04,
  0xC0, 0x00, 0x00, 0x03,
  0x00, 0xFF, 0xFF, 0x00,
};

void servoWrite(int angle) {
  int us = map(angle, 0, 180, 500, 2400);
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(us);
  digitalWrite(SERVO_PIN, LOW);
}

void triggerRecoil() {
  recoilActive = true;
  recoilStart = millis();
}

void updateRecoil() {
  if (!recoilActive) return;
  unsigned long elapsed = millis() - recoilStart;
  if (elapsed < 60) servoWrite(110);
  else if (elapsed < 160) servoWrite(90);
  else recoilActive = false;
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

void updateDisplay() {
  oled.clearBuffer();
  if (showLevelClear && millis() - levelClearStart < 2000)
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
  pinMode(SERVO_PIN, OUTPUT);
  for (int i = 0; i < 25; i++) { servoWrite(90); delay(20); }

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

  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected! IP: ");
  Serial.println(WiFi.localIP());

  oled.clearBuffer();
  oled.setFont(u8g2_font_helvB10_tr);
  oled.drawStr(10, 30, "CONNECTED!");
  oled.setFont(u8g2_font_helvR08_tr);
  char ipBuf[32];
  snprintf(ipBuf, sizeof(ipBuf), "IP: %s", WiFi.localIP().toString().c_str());
  oled.drawStr(10, 50, ipBuf);
  oled.sendBuffer();

  ws.begin();
  ws.onEvent(wsEvent);
  Serial.println("WebSocket server on port 81");
  lastTime = millis();
}

unsigned long lastPrint = 0;
unsigned long lastDisplay = 0;

void loop() {
  ws.loop();
  updateRecoil();

  if (millis() - lastDisplay > 100) {
    lastDisplay = millis();
    updateDisplay();
  }

  if (millis() - lastPrint > 5000) {
    lastPrint = millis();
    Serial.print("IP: ");
    Serial.print(WiFi.localIP());
    Serial.print(" | Score: "); Serial.println(displayScore);
  }

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14, (uint8_t)true);

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  int16_t rawTemp = (Wire.read() << 8) | Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();

  float accelX = ax / 16384.0;
  float accelY = ay / 16384.0;
  float accelZ = az / 16384.0;
  float gyroZ = gz / 131.0;

  if (abs(gyroZ) < 2.0) gyroZ = 0;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  pitch = -atan2(accelX, sqrt(accelY * accelY + accelZ * accelZ)) * 180.0 / PI;
  roll = -atan2(accelY, sqrt(accelX * accelX + accelZ * accelZ)) * 180.0 / PI;
  yaw += gyroZ * dt;

  char json[128];
  snprintf(json, sizeof(json),
    "{\"pitch\":%.2f,\"roll\":%.2f,\"yaw\":%.2f}", pitch, roll, yaw);

  ws.broadcastTXT(json);
  delay(50);
}
