/*
  MCU #1 : สถานี (Sensor Node)  ESP32 DevKit
  อ่าน Ultrasonic, Load Cell (HX711), IR เข้า/ออก -> ส่ง ESP-NOW ให้รถ (MCU #2)
  ขยับ Servo ไม้กั้นตามคำสั่งจาก MCU #2 เท่านั้น (สถานีไม่ตัดสินใจเอง)
  Failsafe: ไม่ได้รับคำสั่งเกิน 500 ms -> ปิดไม้กั้น

  ไลบรารี: HX711 (Bogdan Necula), ESP32Servo
  Board  : ESP32 Dev Module (Arduino core 2.x หรือ 3.x ก็ได้)
  ก่อนใช้: ทำ Calibrate Load Cell ด้วย loadcell_calibration.ino แล้วกด s (Save)
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <ESP32Servo.h>
#include <HX711.h>
#include <string.h>

// ---------- ขาตาม PCB ----------
const int PIN_IR_IN   = 22;   // สลับ: เซนเซอร์ขาเข้าเสียบอยู่ที่ช่อง IR OUT บนบอร์ด (IO22)
const int PIN_IR_OUT  = 23;   // สลับ: เซนเซอร์ขาออกเสียบอยู่ที่ช่อง IR IN บนบอร์ด (IO23)
const int PIN_SERVO   = 21;
const int PIN_ECHO    = 19;   // ผ่านตัวแบ่งแรงดัน 1k/2k แล้ว
const int PIN_TRIG    = 18;
const int PIN_HX_SCK  = 17;
const int PIN_HX_DT   = 16;

// ---------- ค่าที่ปรับได้ ----------
const bool     IR_ACTIVE_LOW   = true;   // โมดูล IR ส่วนใหญ่ให้ LOW เมื่อเจอวัตถุ
const uint32_t IR_RELEASE_MS   = 400;    // ต้องว่างนานเท่านี้ถึงนับคันใหม่ (กันนับซ้ำ)
const int      SERVO_CLOSED    = 0;
const int      SERVO_OPEN      = 90;
const uint32_t SEND_MS         = 50;     // ส่งข้อมูลทุก 50 ms
const uint32_t CMD_TIMEOUT_MS  = 500;
const uint8_t  MAGIC           = 0xA5;

// ---------- แพ็กเก็ต ----------
struct __attribute__((packed)) StationPkt {
  uint8_t  magic, type;      // type = 1
  uint32_t seq;
  int16_t  dist_mm;          // -1 = ไม่มีเสียงสะท้อน
  float    weight_g;
  uint16_t irIn, irOut;      // ตัวนับสะสม (กันแพ็กเก็ตหาย)
  uint8_t  gateAngle;
};
struct __attribute__((packed)) CarCmd {
  uint8_t  magic, type;      // type = 2
  uint32_t seq;
  uint8_t  gateOpen;
};

uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool     gateOpenCmd = false;
volatile uint32_t lastCmdMs = 0;

HX711 scale; Preferences prefs; Servo gate;
long  offsetRaw = 0; float scaleFactor = 1.0f; bool hxOk = false;
float wBuf[5] = {0, 0, 0, 0, 0}; int wIdx = 0; float weightAvg = 0;
int16_t dBuf[3] = {-1, -1, -1}; int dIdx = 0; int16_t distMm = -1;
int gateAngle = SERVO_CLOSED; uint32_t seqNo = 0;

struct IrCounter { int pin; uint16_t count; bool latched; uint32_t lastActive; };
IrCounter irIn  = {PIN_IR_IN, 0, false, 0};
IrCounter irOut = {PIN_IR_OUT, 0, false, 0};

void updateIr(IrCounter &ir) {
  bool active = (digitalRead(ir.pin) == (IR_ACTIVE_LOW ? LOW : HIGH));
  uint32_t now = millis();
  if (active) {
    ir.lastActive = now;
    if (!ir.latched) { ir.count++; ir.latched = true; }
  } else if (ir.latched && now - ir.lastActive > IR_RELEASE_MS) {
    ir.latched = false;
  }
}

int16_t median3(int16_t a, int16_t b, int16_t c) {
  if (a > b) { int16_t t = a; a = b; b = t; }
  if (b > c) { int16_t t = b; b = c; c = t; }
  if (a > b) { int16_t t = a; a = b; b = t; }
  return b;
}

void readUltrasonic() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 15000UL);   // ~2.5 m
  int16_t mm = (us == 0) ? -1 : (int16_t)(us * 0.1715f);
  dBuf[dIdx] = mm; dIdx = (dIdx + 1) % 3;
  distMm = median3(dBuf[0], dBuf[1], dBuf[2]);
}

void sampleWeight() {
  if (!hxOk || !scale.is_ready()) return;
  long raw = scale.read();
  wBuf[wIdx] = (raw - offsetRaw) / scaleFactor; wIdx = (wIdx + 1) % 5;
  float s = 0; for (int i = 0; i < 5; i++) s += wBuf[i];
  weightAvg = s / 5.0f;
}

void sendPacket() {
  StationPkt p;
  p.magic = MAGIC; p.type = 1; p.seq = seqNo++;
  p.dist_mm = distMm; p.weight_g = weightAvg;
  p.irIn = irIn.count; p.irOut = irOut.count; p.gateAngle = (uint8_t)gateAngle;
  esp_now_send(BCAST, (uint8_t *)&p, sizeof(p));
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != (int)sizeof(CarCmd)) return;
  CarCmd c; memcpy(&c, data, sizeof(c));
  if (c.magic != MAGIC || c.type != 2) return;
  portENTER_CRITICAL(&mux);
  gateOpenCmd = (c.gateOpen != 0); lastCmdMs = millis();
  portEXIT_CRITICAL(&mux);
}

void updateGate() {
  bool open; uint32_t t;
  portENTER_CRITICAL(&mux); open = gateOpenCmd; t = lastCmdMs; portEXIT_CRITICAL(&mux);
  bool fresh = (t != 0) && (millis() - t < CMD_TIMEOUT_MS);
  int target = (fresh && open) ? SERVO_OPEN : SERVO_CLOSED;
  if (target != gateAngle) { gate.write(target); gateAngle = target; }
}

void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 't') {
      Serial.println("Tare...");
      if (hxOk) offsetRaw = scale.read_average(10);
      Serial.println("OK");
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_IR_IN, INPUT); pinMode(PIN_IR_OUT, INPUT);
  pinMode(PIN_TRIG, OUTPUT); pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  ESP32PWM::allocateTimer(0);
  gate.setPeriodHertz(50); gate.attach(PIN_SERVO, 500, 2400);
  gate.write(SERVO_CLOSED);

  scale.begin(PIN_HX_DT, PIN_HX_SCK);
  hxOk = scale.wait_ready_timeout(1500);
  prefs.begin("loadcell", true); scaleFactor = prefs.getFloat("scale", 0.0f); prefs.end();
  if (scaleFactor == 0.0f) { scaleFactor = 1.0f; Serial.println("# คำเตือน: ยังไม่ได้ Calibrate Load Cell (ใช้ loadcell_calibration.ino)"); }
  if (hxOk) { offsetRaw = scale.read_average(20); Serial.println("# Tare ตอนเปิดเครื่อง: อย่าวางของบนแท่น"); }
  else Serial.println("# ไม่พบ HX711 (ตรวจสาย)");

  WiFi.mode(WIFI_STA); WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("# ESP-NOW init ล้มเหลว"); return; }
  esp_now_peer_info_t peer; memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, BCAST, 6); peer.channel = 0; peer.encrypt = false;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);
  Serial.println("# สถานีพร้อม (ส่งข้อมูลแบบ broadcast ช่อง 1)");
}

void loop() {
  static uint32_t lastSend = 0, lastPrint = 0;
  uint32_t now = millis();
  updateIr(irIn); updateIr(irOut);
  sampleWeight();
  if (now - lastSend >= SEND_MS) { lastSend = now; readUltrasonic(); sendPacket(); }
  updateGate();
  handleSerial();
  if (now - lastPrint >= 1000) {
    lastPrint = now;
    Serial.printf("# dist=%d mm  w=%.1f g  in=%u out=%u  gate=%d  cmdAge=%lu ms\n",
                  distMm, weightAvg, irIn.count, irOut.count, gateAngle,
                  (unsigned long)(lastCmdMs ? now - lastCmdMs : 99999));
  }
}
