/*
  MCU #2 : รถ (Control Node)  ESP32 DevKit + L298N
  (แก้จากเวอร์ชัน TB6612FNG ให้ตรงกับสายที่ต่อจริง: 23->IN1, 22->IN2, 19->IN3, 18->IN4,
   จัมเปอร์ ENA/ENB เสียบไว้ ปรับความเร็วด้วย PWM ที่ขา IN แทน)
  - รับข้อมูลจากสถานีทาง ESP-NOW (ระยะ, น้ำหนัก, ตัวนับ IR)
  - ตัดสินใจทั้งหมด: ชะลอ / Override / หยุด / ตรวจน้ำหนัก / สั่งเปิดไม้กั้น
  - ขับมอเตอร์ซ้าย-ขวาด้วย PWM, ส่งคำสั่งไม้กั้นกลับไปสถานี
  - ส่ง CSV ออก Serial (USB) ให้ PC ทำ Dashboard / ตั้งค่า ถอดสาย PC แล้วรถทำงานต่อได้

  States: WAIT, NORMAL, WARNING, OVERRIDE, CHECKING, ENTRY_OK, DENIED, EMERGENCY, PARKED, HC_FAULT
  Safety: HC-SR04 ใช้ "ชะลอ" อย่างเดียว (ไม่สั่งหยุดเมื่อเห็นของใกล้)
          HC ไม่เห็นอะไร (dist=-1) ตอนรถอยู่ไกล = ทางโล่ง วิ่งได้ปกติ
          HC เสีย (HC_FAULT -> รถหยุด) ตัดสินเมื่อ HC ไม่ส่งค่าเกิน hc_fail_ms ในตอนที่ "ต้องเห็นรถแน่ๆ":
            1) เมื่อกี้ HC ยังเห็นรถใกล้กว่า hc_near cm แล้วค่าหายไป
            2) รถอยู่บนแท่นชั่ง / กำลังชั่ง / กำลังเข้าประตู (รถอยู่หน้า HC แน่นอน)
          ตัวหยุดรถที่แท่นชั่ง = Load cell อย่างเดียว
  ค่าตั้งเก็บใน Flash (Preferences) พิมพ์ HELP ใน Serial Monitor เพื่อดูคำสั่ง
*/
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <strings.h>

// ---------- ขา L298N (ตามสายที่ต่อบนรถ) ----------
// จัมเปอร์ ENA / ENB บน L298N ต้องเสียบไว้ (ไม่ต้องต่อสายเพิ่ม)
const int PIN_IN1 = 23, PIN_IN2 = 22;   // มอเตอร์ A (ใช้เป็นล้อซ้าย)
const int PIN_IN3 = 19, PIN_IN4 = 18;   // มอเตอร์ B (ใช้เป็นล้อขวา)
const int CH_IN1 = 0, CH_IN2 = 1, CH_IN3 = 2, CH_IN4 = 3;
const int PWM_FREQ = 1000, PWM_BITS = 10;   // L298N เป็นชิปรุ่นเก่า ใช้ 1 kHz แรงกว่า 5 kHz
const uint32_t PWM_MAX = (1u << PWM_BITS) - 1;
const uint8_t MAGIC = 0xA5;
const int PIN_LED = 2;   // ไฟ LED บนบอร์ด ESP32 (ใช้ดูสถานะโดยไม่ต้องต่อคอม)

// ---------- แพ็กเก็ต (ต้องตรงกับสถานี) ----------
struct __attribute__((packed)) StationPkt {
  uint8_t magic, type; uint32_t seq; int16_t dist_mm; float weight_g;
  uint16_t irIn, irOut; uint8_t gateAngle;
};
struct __attribute__((packed)) CarCmd { uint8_t magic, type; uint32_t seq; uint8_t gateOpen; };

uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
StationPkt rxPkt; volatile bool newPkt = false;
volatile uint32_t lastRxMs = 0; volatile bool everRx = false;

// ---------- ค่าตั้ง (แก้ผ่าน Serial: SET <ชื่อ> <ค่า> แล้ว SAVE) ----------
struct Param { const char *key; float val; float def; };
enum { P_CAP, P_WMIN, P_WMAX, P_WSTAB, P_DW1, P_DW2, P_DPLATE, P_DEMERG, P_CRUISE, P_MINPCT,
       P_OVR, P_ENTRY, P_TTC, P_FAIL, P_DELAY, P_AUTO, P_ENTRYS, P_TRIML, P_TRIMR, P_INVL, P_INVR, P_WDET, P_PLATEMS, P_GWAIT, P_CLOSEMS, P_HCFAIL, P_HCLATCH, P_HCNEAR, P_EXITMS, P_HCSTRICT, P_RUNS, P_AFTEREXIT, P_HCHOLD, P_IRSWAP, P_EXITGATE, P_COUNT };
Param P[P_COUNT] = {
  {"cap", 4, 4},            // ความจุที่จอด (คัน): ในลานครบเท่านี้ = เต็ม ไม่เปิดไม้กั้น
  {"w_min", 800, 800},      // น้ำหนักต่ำสุดที่นับเป็นรถ (g)
  {"w_max", 2500, 2500},    // น้ำหนักสูงสุด (g) รถจริงกดได้ 1100-2000
  {"w_stab", 30, 30},       // น้ำหนักนิ่งเมื่อแกว่งไม่เกิน (g) ช่วง 800-2500 กว้าง ไม่ต้องละเอียดมาก ตัดสินได้เร็วขึ้น
  {"d_warn1", 80, 80},      // เริ่มชะลอ (cm) เหลือครึ่งหนึ่ง
  {"d_warn2", 50, 50},      // ชะลอระดับ 2 (cm) ช้ามาก
  {"d_plate", 10, 10},      // ระยะแท่นชั่ง (cm) ใช้กำหนดโซน "คลาน" เท่านั้น ไม่ได้สั่งหยุด
  {"d_emerg", 5, 5},        // (ไม่ใช้แล้ว: HC ไม่สั่งหยุด) เก็บไว้ให้ตำแหน่งค่าเหมือนเดิม
  {"cruise", 100, 100},     // ความเร็วเดินหน้าปกติ (%) ตั้งเต็มไว้ ให้เห็นการชะลอชัดๆ
  {"min_pct", 50, 50},      // PWM ต่ำสุดที่มอเตอร์เริ่มหมุน (%) ต้องจูนด้วยคำสั่ง TEST (L298N กินไฟ ~2V จึงตั้งสูงไว้ก่อน)
  {"ovr_pct", 30, 30},      // ความเร็วตอน Override (%)
  {"entry_pct", 30, 30},    // ความเร็วตอนเข้าลาน (%)
  {"ttc_min", 1.0, 1.0},    // เวลาถึงสถานีที่ต่ำสุดที่ยอมรับ (วินาที)
  {"fail_ms", 500, 500},    // ไม่ได้ข้อมูลเกินนี้ = หยุด (ms)
  {"start_delay", 8, 8},    // รอกี่วินาทีหลังเปิดเครื่องก่อนออกวิ่ง
  {"auto_start", 1, 1},     // 1 = ออกวิ่งเองอัตโนมัติ
  {"entry_s", 2.5, 2.5},    // วิ่งต่อกี่วินาทีหลังผ่านประตู แล้วจอด
  {"trim_l", 0, 0},         // ปรับสมดุลล้อซ้าย (+/- %)
  {"trim_r", 0, 0},         // ปรับสมดุลล้อขวา (+/- %)
  {"inv_l", 1, 1},          // 1 = กลับทิศมอเตอร์ซ้าย (รถคันนี้ต้องวิ่ง "ถอยหลัง" = ตรงกับ car_test REVERSE true)
  {"inv_r", 1, 1},          // 1 = กลับทิศมอเตอร์ขวา
  {"w_detect", 30, 30},     // น้ำหนักเกินนี้ = ล้อรถขึ้นแท่นชั่งแล้ว (g)
  {"plate_ms", 0, 0},       // เจอน้ำหนักแล้ววิ่งต่ออีกกี่ ms ก่อนหยุด (0 = หยุดทันที)
  {"gate_wait", 1000, 1000}, // ไม้กั้นเปิดแล้ว รอกี่ ms ให้เปิดสุด 90 องศา ก่อนรถออกตัว
  {"close_ms", 3000, 3000},  // รถจอดแล้ว รอกี่ ms ก่อนปิดไม้กั้น (กันไม้กั้นฟาดท้ายรถ)
  {"hc_fail_ms", 1000, 1000}, // Safety: HC-SR04 ไม่ส่งค่าระยะนานเกินนี้ = HC เสีย -> รถหยุด (ms)
  {"hc_latch", 0, 0},         // 0 = HC กลับมาปกติ 1 วิ แล้ววิ่งต่อเอง | 1 = หยุดค้าง ต้องกด EN รถ
  {"hc_near", 80, 80},        // HC เห็นรถใกล้กว่านี้ (cm) แล้วค่าหาย = HC เสีย (ไกลกว่านี้ถือว่ารถแค่ออกนอกระยะ)
  {"exit_ms", 4000, 4000},    // IR OUT เจอรถออก -> เปิดไม้กั้นค้างไว้กี่ ms ให้รถออก (นับจากเจอครั้งล่าสุด)
  {"hc_strict", 0, 0},        // 1 = HC ไม่ส่งค่าเกิน hc_fail_ms ที่ไหนก็หยุด (ต้องมีแผ่นกั้นหลังจุดเริ่มให้ HC เห็นตลอด)
                              // 0 = HC ไม่สั่งหยุดตอนวิ่ง ตรวจ HC เฉพาะตอนรถหยุดชั่งบนแท่น (HC เสีย = ไม่เปิดไม้กั้น)
  {"run_s", 0, 0},            // จำกัดเวลาทำงานนับจากออกตัว (วินาที) 0 = ไม่จำกัด (ตอนนี้ปิดไว้ ใช้ after_exit_s แทน)
  {"after_exit_s", 20, 20},   // รถผ่านขาออก (IR OUT) แล้ววิ่งต่ออีกกี่วินาที แล้วหยุดถาวร (DONE) กด EN รถเริ่มใหม่ | 0 = ไม่หยุด วิ่งวนหลายรอบ
  {"hc_hold_ms", 3000, 3000}, // HC ค่าหลุด: ใช้ระยะล่าสุดชะลอต่อไปอีกกี่ ms (กันรถเร่งเต็มสปีดตอนอยู่ใกล้สถานี)
  {"ir_swap", 0, 0},          // 0 = ใช้ in/out ตามที่สถานีส่ง (โค้ดสถานีสลับขาให้ตรงกับเซนเซอร์จริงแล้ว) | 1 = สลับในรถแทน
  {"exit_gate", 1, 1}         // 1 = รถออก (IR OUT) เปิดไม้กั้นให้ออก ไม่ต้องชั่ง | 0 = ไม้กั้นเปิดเฉพาะหลังชั่งผ่าน
};
#define CFG(i) (P[i].val)
Preferences prefs;
bool runaway = false;   // โหมดทดสอบ: ให้โปรแกรมนำทางของรถ "ไม่ชะลอ" เพื่อโชว์ Override

// ประกาศชนิดข้อมูลไว้ก่อนฟังก์ชันแรก (Arduino IDE สร้าง prototype ให้อัตโนมัติ ต้องรู้จักชนิดก่อน)
enum State { S_WAIT, S_NORMAL, S_WARNING, S_OVERRIDE, S_CHECKING, S_ENTRY_OK, S_DENIED, S_EMERGENCY, S_PARKED, S_HC_FAULT, S_DONE, S_INSIDE };

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmBegin(int pin, int ch) { ledcAttach(pin, PWM_FREQ, PWM_BITS); }
  void pwmWrite(int pin, int ch, uint32_t duty) { ledcWrite(pin, duty); }
#else
  void pwmBegin(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); }
  void pwmWrite(int pin, int ch, uint32_t duty) { ledcWrite(ch, duty); }
#endif


void loadParams() { prefs.begin("car", true); for (int i = 0; i < P_COUNT; i++) P[i].val = prefs.getFloat(P[i].key, P[i].def); prefs.end(); }
void saveParams() { prefs.begin("car", false); for (int i = 0; i < P_COUNT; i++) prefs.putFloat(P[i].key, P[i].val); prefs.end(); }

// ---------- สถานะ ----------
const char *STATE_NAMES[] = {"WAIT", "NORMAL", "WARNING", "OVERRIDE", "CHECKING", "ENTRY_OK", "DENIED", "EMERGENCY", "PARKED", "HC_FAULT", "DONE", "INSIDE"};
State state = S_WAIT; const char *reason = "-"; uint32_t stateSince = 0;
void setState(State s, const char *r) {
  if (s != state) { state = s; stateSince = millis(); Serial.printf("# STATE %s (%s)\n", STATE_NAMES[s], r); }
  reason = r;
}

// ---------- ข้อมูลที่ประมวลผลแล้ว ----------
float distCm = 999, v = 0, weight = 0; bool distValid = false;
float wZero = 0; bool wZeroInit = false;   // ศูนย์น้ำหนักของรถเอง: จำค่าตอนรอออกตัว (แท่นว่าง) แก้ปัญหาสถานีตั้งศูนย์เพี้ยน
uint32_t lastPktMs = 0, lastValidMs = 0; uint8_t gateAngleRx = 0;
bool hcEver = false; uint32_t hcGoodSince = 0;   // Safety HC: เคยได้ค่าไหม / ได้ค่าติดต่อกันตั้งแต่เมื่อไร
float lastValidCm = 999;                         // ระยะล่าสุดที่ HC วัดได้จริง
uint32_t hcOkSince = 0;                          // HC ส่งค่ามาสม่ำเสมอ (ไม่ขาดเกิน hc_fail_ms) ตั้งแต่เมื่อไร
State resumeState = S_NORMAL;                    // หยุดเพราะ HC เสีย/สัญญาณหลุด แล้วจะกลับไปสถานะไหน
uint32_t runStart = 0; bool doneHoldGate = false; // จับเวลาทำงาน run_s / ตอนหมดเวลารถกำลังลอดไม้กั้นไหม
uint32_t lastSeq = 0; bool seqInit = false; bool stationRebooted = false;   // จับว่าสถานีไฟดับแล้วเปิดใหม่ (seq กลับไปเริ่ม 0)
const int WH = 8; float wHist[WH]; int wIdx = 0, wCount = 0;
bool ctrInit = false; uint16_t lastIn = 0, lastOut = 0; uint32_t irInTotal = 0;
int cars = 0; bool gateCmd = false; uint32_t cmdSeq = 0;
uint32_t totIn = 0, totOut = 0;   // นับแยก: รถเข้าทั้งหมด (นับหลังชั่งผ่าน) / รถออกทั้งหมด (IR OUT)
bool entryCounted = false;         // รถคันที่ชั่งผ่านรอบนี้ นับเข้าไปแล้วหรือยัง
uint32_t exitOpenUntil = 0;   // รถออก (IR OUT): เปิดไม้กั้นถึงเวลานี้
uint32_t exitAt = 0;          // รถคันนี้ผ่านขาออก (IR OUT) เมื่อไร -> นับ after_exit_s แล้วหยุด
const char *lastVerdict = ""; bool leftPlate = false;   // ผลชั่งล่าสุด / รถลงจากแท่นแล้ว
uint32_t onPlateSince = 0, offPlateSince = 0;
uint32_t startAt = 0, trigSince = 0, lastTrig = 0, emgOk = 0, lastEval = 0, passedAt = 0, entryBase = 0;
float curPct = 0, motorL = 0, motorR = 0, navPct = 0;

float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
bool wStable() {
  if (wCount < WH) return false;
  float mn = 1e9, mx = -1e9;
  for (int i = 0; i < WH; i++) { if (wHist[i] < mn) mn = wHist[i]; if (wHist[i] > mx) mx = wHist[i]; }
  return (mx - mn) < CFG(P_WSTAB);
}

// ---------- มอเตอร์ (L298N: PWM ที่ขา IN, ENA/ENB ค้าง HIGH ด้วยจัมเปอร์) ----------
// เดินหน้า: ขา a = PWM, ขา b = LOW | ถอย: ขา a = LOW, ขา b = PWM | เบรก: ทั้งสองขา HIGH
void driveRaw(int pa, int ca, int pb, int cb, float dutyPct, bool fwd) {
  uint32_t d = (uint32_t)(clampf(dutyPct, 0, 100) / 100.0f * PWM_MAX);
  if (fwd) { pwmWrite(pa, ca, d); pwmWrite(pb, cb, 0); }
  else     { pwmWrite(pa, ca, 0); pwmWrite(pb, cb, d); }
}
void brake(int pa, int ca, int pb, int cb) { pwmWrite(pa, ca, PWM_MAX); pwmWrite(pb, cb, PWM_MAX); }

void motorSet(int pa, int ca, int pb, int cb, float pct, bool invert) {
  float p = clampf(pct, -100, 100); bool fwd = p >= 0; if (invert) fwd = !fwd;
  float a = fabsf(p);
  if (a <= 0.5f) { brake(pa, ca, pb, cb); return; }          // หยุดแบบเบรก
  float eff = CFG(P_MINPCT) + (100.0f - CFG(P_MINPCT)) * (a / 100.0f);
  driveRaw(pa, ca, pb, cb, eff, fwd);
}
void applyMotors(float target) {
  if (target > curPct) curPct = fminf(target, curPct + 3.0f);   // เร่งนุ่ม ๆ
  else curPct = target;                                           // ลด/หยุดทันที
  motorL = (curPct > 0.5f) ? clampf(curPct + CFG(P_TRIML), 0, 100) : 0;
  motorR = (curPct > 0.5f) ? clampf(curPct + CFG(P_TRIMR), 0, 100) : 0;
  motorSet(PIN_IN1, CH_IN1, PIN_IN2, CH_IN2, motorL, CFG(P_INVL) > 0.5f);
  motorSet(PIN_IN3, CH_IN3, PIN_IN4, CH_IN4, motorR, CFG(P_INVR) > 0.5f);
}

// คำสั่ง TEST <duty%> : หมุนล้อทั้งสองไปข้างหน้า 2 วินาทีด้วย duty ตรง ๆ (ไว้หาค่า min_pct)
uint32_t testUntil = 0; float testDuty = 0;
void runTest() {
  driveRaw(PIN_IN1, CH_IN1, PIN_IN2, CH_IN2, testDuty, !(CFG(P_INVL) > 0.5f));
  driveRaw(PIN_IN3, CH_IN3, PIN_IN4, CH_IN4, testDuty, !(CFG(P_INVR) > 0.5f));
}

// ---------- รับข้อมูลจากสถานี ----------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len != (int)sizeof(StationPkt)) return;
  StationPkt p; memcpy(&p, data, sizeof(p));
  if (p.magic != MAGIC || p.type != 1) return;
  portENTER_CRITICAL(&mux);
  rxPkt = p; newPkt = true; lastRxMs = millis(); everRx = true;
  portEXIT_CRITICAL(&mux);
}

// จำจำนวนรถในลานไว้ใน Flash ของรถ: กด EN รถแล้วจำนวนไม่หาย (สถานีรีสตาร์ท = ลานว่าง เริ่ม 0)
void saveLot() {
  prefs.begin("lot", false);
  prefs.putInt("cars", cars); prefs.putUInt("in", lastIn); prefs.putUInt("out", lastOut);
  prefs.putUInt("tin", totIn); prefs.putUInt("tout", totOut);
  prefs.end();
}
int freeSlots() { int f = (int)CFG(P_CAP) - cars; return f > 0 ? f : 0; }
void countEntry() {                                   // นับรถเข้า 1 คัน: เฉพาะรถที่ชั่งผ่านแล้ววิ่งผ่านไม้กั้น
  if (entryCounted) return;
  entryCounted = true; cars++; totIn++; saveLot();
  Serial.printf("# [ขาเข้า] รถเข้า +1 (ชั่งผ่านแล้ว) -> ในลาน %d/%d คัน (ว่าง %d)%s\n", cars, (int)CFG(P_CAP), freeSlots(),
                cars >= (int)CFG(P_CAP) ? "  ** เต็มแล้ว **" : "");
}

void processPacket(const StationPkt &p) {
  uint32_t now = millis();
  // Safety: สถานีไฟดับ/สายไฟหลุดแล้วเปิดใหม่ -> เลขลำดับแพ็กเก็ตย้อนกลับ -> ให้รถหยุดค้าง ต้องกด EN รถ
  if (seqInit && p.seq < lastSeq) {
    stationRebooted = true; ctrInit = false;          // ตัวนับ IR ของสถานีเริ่ม 0 ใหม่ -> ตั้งฐานใหม่ ไม่นับผิด
    Serial.println("# EVENT STATION_RESET สถานีไฟดับแล้วเปิดใหม่");
  }
  lastSeq = p.seq; seqInit = true; float dt = (now - lastPktMs) / 1000.0f; lastPktMs = now;
  bool valid = p.dist_mm > 0; float dNew = valid ? p.dist_mm / 10.0f : 999.0f;
  // กันเสียงสะท้อนหลุดชั่วคราว: ถ้าเพิ่งเห็นรถอยู่ (ภายใน 400 ms) ให้ใช้ระยะเดิมไปก่อน ไม่เร่งกลับเต็มสปีด
  if (valid) { lastValidMs = now; lastValidCm = dNew; hcEver = true; if (!hcGoodSince) hcGoodSince = now; }
  else hcGoodSince = 0;
  // ค่าหลุดสั้นๆ: ใช้ระยะเดิมไปก่อน (ไม่เร่งกลับเต็มสปีด) ถ้าหลุดนานเกิน hc_fail_ms จะเข้า HC_FAULT หยุดรถ
  if (!valid && distValid && now - lastValidMs < (uint32_t)CFG(P_HCHOLD)) { valid = true; dNew = distCm; }
  if (valid && distValid && dt > 0.005f && dt < 0.5f) {
    float vi = (distCm - dNew) / dt;              // + = กำลังเข้าใกล้สถานี (cm/s)
    v = 0.7f * v + 0.3f * vi;
  } else if (!valid) v *= 0.5f;
  // Auto-zero: ตอนรถรอออกตัว (WAIT) แท่นชั่งว่าง -> จำค่าที่สถานีส่งมาเป็นศูนย์ แล้วใช้น้ำหนัก = ค่าจริง - ศูนย์
  // สถานีตั้งศูนย์เพี้ยน (เช่น w=-1139) ก็ยังจับรถขึ้นแท่นได้ถูก  ** กด EN รถตอนรถอยู่จุดเริ่ม ไม่ใช่บนแท่น **
  if (state == S_WAIT) {
    if (!wZeroInit) { wZero = p.weight_g; wZeroInit = true; }
    else wZero += 0.1f * (p.weight_g - wZero);
  }
  distCm = dNew; distValid = valid; weight = p.weight_g - wZero; gateAngleRx = p.gateAngle;
  wHist[wIdx] = weight; wIdx = (wIdx + 1) % WH; if (wCount < WH) wCount++;
  // นับรถในลาน: รถเข้า (IR IN) +1 / รถออก (IR OUT) -1 -> เหลือที่ว่างให้จอด
  // สลับ IN/OUT ได้ในโค้ด (ir_swap) ไม่ต้องสลับสาย ไม่ต้องแก้โค้ดสถานี
  bool sw = CFG(P_IRSWAP) > 0.5f;
  uint16_t cIn = sw ? p.irOut : p.irIn, cOut = sw ? p.irIn : p.irOut;
  if (!ctrInit) {                                    // แพ็กเก็ตแรก (เพิ่งกด EN รถ): เอาจำนวนจากตัวนับของสถานี
    prefs.begin("lot", true);
    int sc = prefs.getInt("cars", -1); uint32_t sIn = prefs.getUInt("in", 0), sOut = prefs.getUInt("out", 0);
    uint32_t sTin = prefs.getUInt("tin", 0), sTout = prefs.getUInt("tout", 0);
    prefs.end();
    if (sc >= 0 && cIn >= sIn && cOut >= sOut) {       // สถานียังเป็นรอบเดิม -> จำนวนเดิม (+ รถที่ออกระหว่างรถปิด)
      cars = sc - (int)(cOut - sOut); totIn = sTin; totOut = sTout + (cOut - sOut);
    } else {                                           // สถานีเพิ่งเปิดใหม่ -> ลานว่าง เริ่มนับ 0
      cars = 0; totIn = 0; totOut = 0;
    }
    if (cars < 0) cars = 0;
    lastIn = cIn; lastOut = cOut; ctrInit = true; saveLot();
    Serial.printf("# เริ่มต้น: ในลาน %d/%d คัน (ว่าง %d) | รับได้สูงสุด %d คัน\n", cars, (int)CFG(P_CAP), freeSlots(), (int)CFG(P_CAP));
    return;
  }
  uint16_t dIn = (uint16_t)(cIn - lastIn), dOut = (uint16_t)(cOut - lastOut);
  // ขาเข้า: นับ "รถเข้า" เฉพาะรถที่ชะลอ -> ชั่งผ่าน -> ผ่านไม้กั้น (นับใน countEntry) ไม่นับจาก IR ตรงๆ
  // ขาออก: แสดงเฉพาะเรื่องรถออก (ไม่แสดงค่ารถเข้า)
  if (dOut > 0) {
    totOut += dOut; cars -= dOut; if (cars < 0) cars = 0;   // รถออก = คืนที่จอด
    totIn = (totIn > dOut) ? totIn - dOut : 0;               // รถออกแล้ว -> ลดจำนวนรถเข้า (in) ลงด้วย
    Serial.printf("# [ขาออก] รถออก -1 -> ในลาน %d/%d คัน (ว่าง %d)\n", cars, (int)CFG(P_CAP), freeSlots());
  }
  if (dOut > 0) {
    if (CFG(P_EXITGATE) > 0.5f) {                     // (ปิดไว้) IR OUT เปิดไม้กั้นให้รถออก
      exitOpenUntil = now + (uint32_t)CFG(P_EXITMS);
      Serial.println("# [ขาออก] เปิดไม้กั้นให้รถออก");
    }
    if ((state == S_INSIDE || state == S_ENTRY_OK || (state == S_HC_FAULT && (resumeState == S_INSIDE || resumeState == S_ENTRY_OK)))
        && !exitAt) {                                   // รถ AGV คันนี้เข้ามาแล้ว และกำลังวิ่งผ่านขาออก
      exitAt = now; if (!passedAt) passedAt = now;
      if (CFG(P_AFTEREXIT) > 0) Serial.printf("# [ขาออก] รถ AGV ผ่านขาออก วิ่งต่ออีก %.0f วินาทีแล้วหยุด\n", CFG(P_AFTEREXIT));
    }
  }
  lastIn = cIn; lastOut = cOut;
  if (dOut > 0) saveLot();
  if (dIn > 0) irInTotal += dIn;                      // IR IN ใช้แค่ดูว่ามีรถผ่าน ไม่นับเป็นรถเข้า
}

// ---------- ตัดสินใจ ----------
float limitFromDist(float d) {
  float c = CFG(P_CRUISE);
  if (d > CFG(P_DW1)) return c;
  if (d > CFG(P_DW2)) return c * 0.5f;            // เข้าโซนเตือน 1: ลดครึ่งหนึ่ง
  if (d > CFG(P_DPLATE) + 8) return c * 0.25f;     // เข้าโซนเตือน 2: ช้ามาก
  return c * 0.15f;                                // ใกล้แท่น: คลาน
}
// ชั่งทุกครั้งที่รถมาถึงแท่น (แม้ลานเต็ม) แล้วแสดงผลใน Serial Monitor
void evaluateEntry() {
  int cap = (int)CFG(P_CAP);
  const char *r;
  if (weight < CFG(P_WMIN))      r = "LIGHT_NOT_VEHICLE";
  else if (weight > CFG(P_WMAX)) r = "OVERLOAD";
  else if (cars >= cap)          r = "FULL";
  else                           r = "WEIGHT_OK";
  if (state == S_CHECKING || strcmp(r, lastVerdict) != 0) {     // แสดงตอนชั่งครั้งแรก หรือผลเปลี่ยน
    Serial.printf("# [ขาเข้า] ชั่งน้ำหนัก %.0f g | ในลาน %d/%d คัน (ว่าง %d)\n", weight, cars, cap, freeSlots());
    if (r[0] == 'W')      Serial.println("# [ขาเข้า] ผล: ผ่าน -> เปิดไม้กั้น");
    else if (r[0] == 'F') Serial.printf("# [ขาเข้า] ผล: เต็มแล้ว %d/%d คัน (รับได้สูงสุด %d คัน) -> ไม้กั้นไม่เปิด\n", cars, cap, cap);
    else if (r[0] == 'L') Serial.printf("# [ขาเข้า] ผล: เบาเกิน (ต่ำกว่า %.0f g) -> ไม้กั้นไม่เปิด\n", CFG(P_WMIN));
    else                  Serial.printf("# [ขาเข้า] ผล: หนักเกิน (เกิน %.0f g) -> ไม้กั้นไม่เปิด\n", CFG(P_WMAX));
  }
  lastVerdict = r;
  if (r[0] == 'W') { setState(S_ENTRY_OK, r); entryBase = irInTotal; passedAt = 0; exitAt = 0; leftPlate = false; entryCounted = false; }
  else setState(S_DENIED, r);
}

void step() {
  uint32_t now = millis();
  bool link = everRx && (now - lastRxMs) < (uint32_t)CFG(P_FAIL);
  float d = distCm, target = 0; bool gate = false;

  // Safety: HC-SR04 ทำงานอยู่ไหม (ต้องเคยได้ค่า และค่าล่าสุดไม่เก่าเกิน hc_fail_ms)
  bool hcOk = hcEver && (now - lastValidMs) < (uint32_t)CFG(P_HCFAIL);          // HC ส่งค่าอยู่
  // ช่วงที่ HC "ต้องเห็นรถแน่ๆ": เมื่อกี้เห็นรถใกล้ / รถอยู่บนแท่นชั่ง / กำลังชั่ง / กำลังเข้าประตู
  // โหมดปกติ (hc_strict = 0): HC ไม่ทำให้รถหยุดตอนวิ่ง ตรวจ HC เฉพาะตอนรถหยุดชั่งบนแท่น
  //   ถ้า HC เสียตอนชั่ง -> ไม่เปิดไม้กั้น รถรอบนแท่น จน HC กลับมา
  bool mustSee = (CFG(P_HCSTRICT) > 0.5f) || state == S_CHECKING || state == S_DENIED;
  bool hcFault = !hcOk && mustSee;
  if (hcOk) { if (!hcOkSince) hcOkSince = now; } else hcOkSince = 0;   // ใช้ตัดสินว่า HC กลับมาแล้ว
  // สถานีไฟดับแล้วเปิดใหม่ -> หยุดถาวร (DONE) จนกด EN รถ (ศูนย์น้ำหนัก/จำนวนรถของสถานีเปลี่ยนไปแล้ว)
  if (stationRebooted) {
    stationRebooted = false;
    if (state != S_WAIT && state != S_DONE) {
      doneHoldGate = false; setState(S_DONE, "STATION_RESET");
      Serial.println("# รถหยุด: สถานีไฟดับ/รีสตาร์ท กด EN รถเพื่อเริ่มใหม่");
    }
  }
  // หมดเวลาทำงาน run_s -> หยุดถาวร (DONE) จนกด EN รถ
  if (runStart && CFG(P_RUNS) > 0 && state != S_WAIT && state != S_DONE && state != S_PARKED
      && now - runStart > (uint32_t)(CFG(P_RUNS) * 1000)) {
    doneHoldGate = (state == S_ENTRY_OK) || (state == S_HC_FAULT && resumeState == S_ENTRY_OK);
    setState(S_DONE, "TIME_UP"); Serial.println("# EVENT TIME_UP ครบเวลาทำงาน รถหยุด กด EN รถเพื่อเริ่มใหม่");
  }
  if (state != S_WAIT && state != S_EMERGENCY && state != S_PARKED && state != S_HC_FAULT && state != S_DONE) {
    if (!link)         { resumeState = state; setState(S_EMERGENCY, "LINK_LOST"); }
    else if (hcFault)  { resumeState = state; setState(S_HC_FAULT, "HC_NO_SIGNAL"); Serial.println("# EVENT HC_FAULT HC-SR04 ไม่ส่งค่า (ตอนชั่ง) -> ไม่เปิดไม้กั้น รอ HC กลับมา"); }
  }

  switch (state) {
    case S_WAIT:
      if (link && startAt && now >= startAt && (hcOk || CFG(P_HCSTRICT) < 0.5f)) {   // โหมดเข้ม: HC ต้องส่งค่าก่อนถึงออกตัว
        startAt = 0; Serial.printf("# ZERO น้ำหนักศูนย์ = %.1f g (ค่าจากสถานีตอนแท่นว่าง)\n", wZero);
        runStart = now; setState(S_NORMAL, "START");
      }
      break;

    case S_EMERGENCY:
      if (link) {                                      // สัญญาณกลับมา 1 วินาที -> ทำต่อจากเดิม
        if (!emgOk) emgOk = now;
        if (now - emgOk > 1000) { emgOk = 0; setState(resumeState, "RECOVER"); }
      } else emgOk = 0;
      break;

    case S_HC_FAULT:                                   // Safety: HC-SR04 เสีย -> หยุดรถ (target = 0)
      gate = (resumeState == S_ENTRY_OK);              // ถ้ากำลังลอดไม้กั้น ให้เปิดค้างไว้ ไม่ฟาดรถ
      // HC กลับมา = ส่งค่ามาเรื่อยๆ ไม่ขาดเกิน hc_fail_ms ต่อเนื่อง 1 วินาที (ระยะใกล้ HC อาจหลุดเป็นช่วงๆ ได้ ไม่นับว่าเสีย)
      if (CFG(P_HCLATCH) < 0.5f && link && hcOk && hcOkSince && now - hcOkSince > 1000)
        setState(resumeState, "HC_RECOVER");           // HC กลับมาปกติ 1 วินาที -> ทำต่อจากเดิม
      break;

    case S_NORMAL: case S_WARNING: case S_OVERRIDE: {
      float limit = limitFromDist(d);
      navPct = runaway ? CFG(P_CRUISE) : limit;        // ความเร็วที่ "โปรแกรมนำทางของรถ" ต้องการ
      float ttc = (v > 1.0f && distValid) ? d / v : 999.0f;
      bool trig = (navPct > limit + 5.0f) || (ttc < CFG(P_TTC) && d < CFG(P_DW1));
      if (trig) lastTrig = now;
      // หยุดที่แท่นชั่งด้วย Load cell อย่างเดียว (HC-SR04 แค่ชะลอ)
      if (weight >= CFG(P_WDET)) {
        if (!onPlateSince) onPlateSince = now;
        if (now - onPlateSince >= (uint32_t)CFG(P_PLATEMS)) { onPlateSince = 0; offPlateSince = 0; setState(S_CHECKING, "AT_PLATE_WEIGHT"); break; }
        limit = fminf(limit, CFG(P_CRUISE) * 0.3f);      // บนแท่นแล้ว คลานช้าสุด
      } else onPlateSince = 0;
      if (state == S_OVERRIDE) {
        if (!trig && now - lastTrig > 1000) setState(d > CFG(P_DW1) ? S_NORMAL : S_WARNING, "CLEAR");
      } else {
        if (trig) { if (!trigSince) trigSince = now; if (now - trigSince >= 500) setState(S_OVERRIDE, "NAV_NOT_SLOWING_OR_TTC"); }
        else trigSince = 0;
        if (state != S_OVERRIDE) setState(d > CFG(P_DW1) ? S_NORMAL : S_WARNING, "ZONE");
      }
      target = (state == S_OVERRIDE) ? fminf(navPct, CFG(P_OVR)) : fminf(navPct, limit);
      break;
    }

    case S_CHECKING:
      if (weight < CFG(P_WDET)) {                     // รถหลุดจากแท่น (น้ำหนักหายนาน 1 วินาที)
        if (!offPlateSince) offPlateSince = now;
        if (now - offPlateSince > 1000) { setState(S_NORMAL, "LEFT_PLATE"); break; }
      } else offPlateSince = 0;
      if (now - stateSince > 300 && wStable()) evaluateEntry();   // รอน้ำหนักนิ่งแล้วค่อยตัดสิน (เดิม 700 ms ลดให้ไม้กั้นเปิดเร็วขึ้น)
      break;

    case S_DENIED:
      if (weight < CFG(P_WDET)) {
        if (!offPlateSince) offPlateSince = now;
        if (now - offPlateSince > 1000) { setState(S_NORMAL, "LEFT_PLATE"); break; }
      } else offPlateSince = 0;
      // ตรวจซ้ำอัตโนมัติ (ยกเว้นกรณีหมดเวลา: ไม่เปิดไม้กั้นซ้ำวนไปเรื่อยๆ)
      if (strcmp(reason, "ENTRY_TIMEOUT") != 0 && now - lastEval > 300 && wStable()) { lastEval = now; evaluateEntry(); }
      break;

    case S_ENTRY_OK:
      // ผ่านไม้กั้น = รถลงจากแท่นชั่งหลังไม้กั้นเปิด (ไม่ใช้ IR IN เพราะเซนเซอร์อาจอยู่ก่อนแท่น)
      // สำรอง: ถ้า IR IN ไม่เห็นรถ แต่รถวิ่งลงจากแท่นชั่งแล้ว (น้ำหนักหาย) ก็ถือว่าผ่านประตูแล้ว
      if (!passedAt && now - stateSince > (uint32_t)CFG(P_GWAIT) && weight < CFG(P_WDET)) { passedAt = now; Serial.println("# EVENT CAR_LEFT_PLATE"); }
      gate = true;                                       // เปิดไม้กั้นค้างไว้ 90 องศา จนรถผ่าน
      target = (now - stateSince < (uint32_t)CFG(P_GWAIT)) ? 0 : CFG(P_ENTRY);   // รอไม้กั้นเปิดสุดก่อน แล้วค่อยวิ่ง
      if (passedAt) { countEntry(); setState(S_INSIDE, "PASSED_GATE"); }   // ผ่านประตู -> นับรถเข้า -> วิ่งยาวต่อ
      else if (!passedAt && now - stateSince > 8000) { setState(S_DENIED, "ENTRY_TIMEOUT"); target = 0; gate = false; }
      break;

    case S_INSIDE:                                     // ผ่านขาเข้าแล้ว: วิ่งยาวต่อ HC ยังชะลอ
      if (weight < CFG(P_WDET)) leftPlate = true;        // รถลงจากแท่นแล้ว
      // หลายรอบ: วิ่งวนกลับมาขึ้นแท่นอีกครั้ง -> หยุดชั่งใหม่ทุกรอบ (แม้ลานเต็ม)
      if (leftPlate && weight >= CFG(P_WDET) && now - passedAt > (uint32_t)CFG(P_CLOSEMS)) {
        onPlateSince = 0; offPlateSince = 0; setState(S_CHECKING, "AT_PLATE_WEIGHT"); break;
      }
      gate = (now - passedAt < (uint32_t)CFG(P_CLOSEMS));   // เปิดค้างอีก close_ms ให้ท้ายรถพ้นไม้กั้นก่อน
      target = limitFromDist(d);                         // ไกล = เต็มสปีด, ใกล้ HC = ชะลอ (เหมือนขาเข้า)
      if (now - passedAt < (uint32_t)CFG(P_CLOSEMS)) target = fminf(target, CFG(P_ENTRY));   // ยังลอดไม้กั้นอยู่ วิ่งช้า
      if (exitAt && CFG(P_AFTEREXIT) > 0 && now - exitAt > (uint32_t)(CFG(P_AFTEREXIT) * 1000)) {   // after_exit_s = 0 -> ไม่หยุด วิ่งวนได้ตลอด
        doneHoldGate = false; setState(S_DONE, "EXIT_DONE"); target = 0;
        Serial.println("# EVENT EXIT_DONE ครบเวลาหลังผ่านขาออก รถหยุด กด EN รถเพื่อเริ่มใหม่");
      }
      break;

    case S_PARKED:
      gate = (now - stateSince < (uint32_t)CFG(P_CLOSEMS));   // จอดแล้ว เปิดค้างต่ออีก close_ms แล้วค่อยปิด
      break;

    case S_DONE:                                       // ครบเวลา: รถหยุด (target = 0) ไม้กั้นปิด
      gate = doneHoldGate && (now - stateSince < (uint32_t)CFG(P_CLOSEMS));   // ถ้ากำลังลอดไม้กั้น รอ close_ms ก่อนปิด
      break;
  }
  if (exitOpenUntil && (int32_t)(now - exitOpenUntil) < 0) gate = true;   // ช่วงรถออก: เปิดไม้กั้น (ทุกสถานะ)
  else exitOpenUntil = 0;
  gateCmd = gate;
  applyMotors(target);

  // ไฟ LED บอกสถานะ (ดูได้โดยไม่ต้องต่อคอม)
  //  ดับ = วิ่งปกติเต็มสปีด | ติดค้าง = HC-SR04 เห็นรถ กำลังชะลอ
  //  กะพริบช้า = หยุดบนแท่น/รอ/จอดแล้ว | กะพริบเร็ว = หยุดฉุกเฉิน / Override
  bool led;
  if (state == S_NORMAL || state == S_INSIDE) led = false;
  else if (state == S_WARNING) led = true;
  else if (state == S_EMERGENCY || state == S_OVERRIDE || state == S_HC_FAULT) led = (now / 100) % 2;
  else if (state == S_WAIT && link && !hcOk && CFG(P_HCSTRICT) > 0.5f) led = (now / 100) % 2;   // รอ HC เห็นแผ่นกั้น = กะพริบเร็ว
  else led = (now / 500) % 2;
  digitalWrite(PIN_LED, led ? HIGH : LOW);
}

void sendCmd() {
  CarCmd c; c.magic = MAGIC; c.type = 2; c.seq = cmdSeq++; c.gateOpen = gateCmd ? 1 : 0;
  esp_now_send(BCAST, (uint8_t *)&c, sizeof(c));
}

void printTelemetry() {
  bool link = everRx && (millis() - lastRxMs) < (uint32_t)CFG(P_FAIL);
  Serial.printf("%lu,%.1f,%.1f,%.1f,%d,%d,%s,%s,%.0f,%.0f,%d,%d,%.0f\n", (unsigned long)millis(), distCm, v, weight,
                cars, (int)CFG(P_CAP) - cars, STATE_NAMES[state], reason, motorL, motorR, gateAngleRx, link ? 1 : 0, navPct);
}
void printHeader() { Serial.println("time_ms,dist_cm,speed_cms,weight_g,cars,slots,state,reason,motorL_pct,motorR_pct,gate_deg,link_ok,nav_pct"); }

void printHelp() {
  Serial.println("# คำสั่ง: GET | SET <ชื่อ> <ค่า> | SAVE | DEFAULTS | START | STOP | CARS <n> | RUNAWAY 0/1 | TEST <duty%> | HELP");
  Serial.println("# TEST 50 = หมุนล้อเดินหน้า 2 วินาทีที่ 50% (ใช้หา min_pct: ค่าต่ำสุดที่ล้อเริ่มหมุนทั้งสองข้าง)");
  Serial.println("# ตัวอย่าง: SET w_max 600  แล้ว SAVE   (ค่าที่ SET มีผลทันที แต่ต้อง SAVE ถึงจะจำหลังปิดเครื่อง)");
}
void cmdGet() { for (int i = 0; i < P_COUNT; i++) Serial.printf("# %s = %.2f (default %.2f)\n", P[i].key, P[i].val, P[i].def); Serial.printf("# runaway = %d, cars = %d\n", runaway, cars); }

void handleCommand(char *line) {
  char *cmd = strtok(line, " \t"); if (!cmd) return;
  char *a1 = strtok(NULL, " \t"), *a2 = strtok(NULL, " \t");
  if (!strcasecmp(cmd, "GET")) cmdGet();
  else if (!strcasecmp(cmd, "SET") && a1 && a2) {
    for (int i = 0; i < P_COUNT; i++) if (!strcasecmp(a1, P[i].key)) { P[i].val = atof(a2); Serial.printf("# OK %s = %.2f\n", P[i].key, P[i].val); return; }
    Serial.println("# ERR ไม่รู้จักชื่อค่า (พิมพ์ GET)");
  }
  else if (!strcasecmp(cmd, "SAVE")) { saveParams(); Serial.println("# OK saved"); }
  else if (!strcasecmp(cmd, "DEFAULTS")) { for (int i = 0; i < P_COUNT; i++) P[i].val = P[i].def; saveParams(); Serial.println("# OK defaults"); }
  else if (!strcasecmp(cmd, "START")) { startAt = 0; emgOk = 0; runStart = millis(); setState(S_NORMAL, "CMD_START"); }
  else if (!strcasecmp(cmd, "STOP")) { startAt = 0; setState(S_WAIT, "CMD_STOP"); }
  else if (!strcasecmp(cmd, "CARS") && a1) { cars = atoi(a1); if (cars < 0) cars = 0; saveLot(); Serial.printf("# OK ในลาน %d คัน (ว่าง %d)\n", cars, freeSlots()); }
  else if (!strcasecmp(cmd, "TEST") && a1) {
    startAt = 0; setState(S_WAIT, "CMD_TEST");
    testDuty = clampf(atof(a1), 0, 100); testUntil = millis() + 2000;
    Serial.printf("# TEST: duty %.0f%% เป็นเวลา 2 วินาที (ยกล้อให้ลอย)\n", testDuty);
  }
  else if (!strcasecmp(cmd, "RUNAWAY") && a1) { runaway = atoi(a1) != 0; Serial.printf("# OK runaway = %d (จำลองโปรแกรมนำทางผิดพลาด)\n", runaway); }
  else printHelp();
}
void handleSerial() {
  static char buf[64]; static int n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (n > 0) { buf[n] = 0; handleCommand(buf); n = 0; } }
    else if (n < (int)sizeof(buf) - 1) buf[n++] = ch;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  pwmBegin(PIN_IN1, CH_IN1); pwmBegin(PIN_IN2, CH_IN2);
  pwmBegin(PIN_IN3, CH_IN3); pwmBegin(PIN_IN4, CH_IN4);
  loadParams();
  applyMotors(0);

  WiFi.mode(WIFI_STA); WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("# ESP-NOW init ล้มเหลว"); return; }
  esp_now_peer_info_t peer; memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, BCAST, 6); peer.channel = 0; peer.encrypt = false;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);

  startAt = (CFG(P_AUTO) > 0.5f) ? millis() + (uint32_t)(CFG(P_DELAY) * 1000) : 0;
  Serial.println("# รถพร้อม: รอสัญญาณสถานีแล้วออกวิ่งเอง (หรือพิมพ์ START)");
  Serial.printf("# สถานีรับรถได้ %d คัน\n", (int)CFG(P_CAP));
  printHelp(); printHeader();
}

void loop() {
  static uint32_t lastStep = 0, lastCmd = 0, lastTel = 0;
  uint32_t now = millis();
  handleSerial();
  if (newPkt) {
    StationPkt p; portENTER_CRITICAL(&mux); p = rxPkt; newPkt = false; portEXIT_CRITICAL(&mux);
    processPacket(p);
  }
  if (now - lastStep >= 10) {
    lastStep = now;
    if (testUntil) {                                   // โหมด TEST
      if ((int32_t)(now - testUntil) < 0) runTest();
      else { testUntil = 0; curPct = 0; applyMotors(0); Serial.println("# TEST จบ"); }
    } else step();
  }
  if (now - lastCmd >= 50) { lastCmd = now; sendCmd(); }
  if (now - lastTel >= 200) { lastTel = now; printTelemetry(); }
}
