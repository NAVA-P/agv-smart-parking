/*
  Load Cell + HX711 : Tare / Calibrate / Verify / Save
  ใช้กับบอร์ดสถานี (MCU #1) ตามขาบน PCB: DT = GPIO16, SCK = GPIO17

  ไลบรารีที่ต้องติดตั้ง: "HX711" โดย Bogdan Necula (bogde)
  Serial Monitor: 115200 baud, เลือก "Newline"

  คำสั่ง (พิมพ์แล้วกด Enter)
    t        Tare  : ตั้งศูนย์ (ต้องไม่มีอะไรอยู่บนแท่นชั่ง)
    n        Noise : ดูความนิ่งของค่า (แท่นว่าง) ใช้ตั้งค่า w_stab ฝั่งรถ
    c 200    Calibrate : วางของที่รู้น้ำหนัก 200 กรัมบนแท่น แล้วพิมพ์ c 200
    r        Live  : แสดงน้ำหนักต่อเนื่อง (พิมพ์ r อีกครั้งเพื่อหยุด)
    s        Save  : บันทึก scale และ offset ลงหน่วยความจำ (NVS)
    l        Load  : โหลดค่าที่บันทึกไว้
    h        Help
  ลำดับที่แนะนำ: t -> c 200 -> r (เช็กค่า) -> s
*/
#include <HX711.h>
#include <Preferences.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const int PIN_HX_DT  = 16;
const int PIN_HX_SCK = 17;

HX711 scale;
Preferences prefs;
long  offsetRaw   = 0;      // ค่าดิบตอนแท่นว่าง
float scaleFactor = 1.0f;   // ค่าดิบต่อ 1 กรัม (อาจติดลบถ้าสาย E+/E- สลับ)
bool  haveTare = false, haveScale = false, live = false;
uint32_t lastLive = 0;

float rawToGrams(long raw) { return (raw - offsetRaw) / scaleFactor; }

void printHelp() {
  Serial.println("--- คำสั่ง ---");
  Serial.println("t = Tare (แท่นว่าง) | n = ดูสัญญาณรบกวน | c <กรัม> = Calibrate");
  Serial.println("r = Live on/off | s = Save | l = Load | h = Help");
}

void doTare() {
  Serial.println("Tare... อย่าแตะแท่นชั่ง");
  offsetRaw = scale.read_average(20);
  haveTare = true;
  Serial.print("offset = "); Serial.println(offsetRaw);
}

void doNoise() {
  const int N = 30;
  long mn = LONG_MAX, mx = LONG_MIN; double sum = 0, sum2 = 0;
  Serial.println("วัดสัญญาณรบกวน 30 ค่า (แท่นว่าง)...");
  for (int i = 0; i < N; i++) {
    long r = scale.read();
    if (r < mn) mn = r; if (r > mx) mx = r;
    sum += r; sum2 += (double)r * r;
  }
  double mean = sum / N, sd = sqrt(fmax(0.0, sum2 / N - mean * mean));
  Serial.print("raw min/max = "); Serial.print(mn); Serial.print(" / "); Serial.println(mx);
  Serial.print("ค่าเฉลี่ย = "); Serial.print(mean, 1); Serial.print("  SD = "); Serial.println(sd, 1);
  if (haveScale) {
    Serial.print("สัญญาณรบกวนประมาณ (peak-to-peak) = ");
    Serial.print(fabs((mx - mn) / scaleFactor), 2); Serial.println(" กรัม  -> ตั้ง w_stab ฝั่งรถให้มากกว่านี้ ~2 เท่า");
  } else Serial.println("ยังไม่ได้ Calibrate จึงยังบอกเป็นกรัมไม่ได้");
}

void doCal(float knownG) {
  if (!haveTare) { Serial.println("ต้อง Tare ก่อน (พิมพ์ t โดยแท่นว่าง)"); return; }
  if (knownG <= 0) { Serial.println("น้ำหนักต้องมากกว่า 0"); return; }
  Serial.println("อ่านค่าตอนมีน้ำหนักบนแท่น... วางให้นิ่งกลางแท่น");
  long raw = scale.read_average(20);
  long diff = raw - offsetRaw;
  Serial.print("raw = "); Serial.print(raw); Serial.print("  diff = "); Serial.println(diff);
  if (labs(diff) < 2000) {
    Serial.println("คำเตือน: ค่าเปลี่ยนน้อยมาก ตรวจสายโหลดเซลล์/HX711 และว่าวางของบนแท่นจริงหรือไม่");
  }
  scaleFactor = (float)diff / knownG;
  haveScale = true;
  Serial.print("scale = "); Serial.print(scaleFactor, 4); Serial.println(" (ค่าดิบต่อกรัม)");
  if (scaleFactor < 0) Serial.println("หมายเหตุ: scale ติดลบ แปลว่าสาย E+/E- หรือ A+/A- สลับ แต่ใช้งานได้ ไม่ต้องแก้");
  Serial.print("ตอนนี้อ่านได้ "); Serial.print(rawToGrams(raw), 1); Serial.println(" g");
}

void doSave() {
  if (!haveTare || !haveScale) { Serial.println("ยังไม่ครบ (ต้อง t และ c ก่อน)"); return; }
  prefs.begin("loadcell", false);
  prefs.putFloat("scale", scaleFactor);
  prefs.putLong("offset", offsetRaw);
  prefs.end();
  Serial.println("บันทึกแล้ว: scale + offset (โค้ดสถานีจะโหลด scale ไปใช้เอง)");
}

void doLoad() {
  prefs.begin("loadcell", true);
  float s = prefs.getFloat("scale", 0.0f);
  long  o = prefs.getLong("offset", 0);
  prefs.end();
  if (s == 0.0f) { Serial.println("ยังไม่มีค่าที่บันทึกไว้"); return; }
  scaleFactor = s; offsetRaw = o; haveScale = true; haveTare = true;
  Serial.print("โหลดแล้ว scale = "); Serial.print(scaleFactor, 4); Serial.print("  offset = "); Serial.println(offsetRaw);
}

void handleLine(char *line) {
  while (*line == ' ') line++;
  char cmd = line[0];
  if (cmd == 't') doTare();
  else if (cmd == 'n') doNoise();
  else if (cmd == 'c') doCal(atof(line + 1));
  else if (cmd == 'r') { live = !live; Serial.println(live ? "Live ON" : "Live OFF"); }
  else if (cmd == 's') doSave();
  else if (cmd == 'l') doLoad();
  else printHelp();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Load Cell setup ===");
  scale.begin(PIN_HX_DT, PIN_HX_SCK);
  if (!scale.wait_ready_timeout(2000)) {
    Serial.println("ไม่พบ HX711: ตรวจสาย VCC(3V3) GND DT(GPIO16) SCK(GPIO17) และสายโหลดเซลล์");
  } else Serial.println("พบ HX711");
  doLoad();
  printHelp();
}

void loop() {
  static char buf[32]; static int n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (n > 0) { buf[n] = 0; handleLine(buf); n = 0; } }
    else if (n < (int)sizeof(buf) - 1) buf[n++] = ch;
  }
  if (live && millis() - lastLive > 200 && scale.is_ready()) {
    lastLive = millis();
    long raw = scale.read();
    Serial.print("raw="); Serial.print(raw);
    Serial.print("  g="); Serial.println(rawToGrams(raw), 1);
  }
}
