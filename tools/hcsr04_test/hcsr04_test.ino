// =====================================================
//  hcsr04_test.ino - ทดสอบ HC-SR04 บนบอร์ดสถานี (ขาวดำ)
//  ขาตามบอร์ด:  TRIG = GPIO18,  ECHO = GPIO19 (ผ่าน R1 1k / R2 2k)
//  Serial Monitor: 115200
//
//  โค้ดจะลอง 2 แบบสลับกันไปเรื่อยๆ:
//   แบบ A = ต่อสายถูก (TRIG->18, ECHO->19)
//   แบบ B = กรณีเสียบสาย TRIG/ECHO สลับกัน
//  แบบไหนวัดได้ = สายต่อแบบนั้น
// =====================================================

const int PIN_TRIG = 18;
const int PIN_ECHO = 19;
const int PIN_LED  = 2;     // ไฟบนบอร์ด: ติด = วัดระยะได้

// ยิงคลื่น 1 ครั้งแล้ววัด  คืนค่าเป็น cm (-1 = ไม่มีเสียงสะท้อน)
float measure(int trigPin, int echoPin) {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long us = pulseIn(echoPin, HIGH, 30000UL);   // รอได้ถึง ~5 m
  if (us == 0) return -1;
  return us * 0.01715f;                                  // us -> cm
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  delay(1000);
  Serial.println("\n=== ทดสอบ HC-SR04 (TRIG=18, ECHO=19) ===");
  Serial.println("เอามือบังหน้าเซนเซอร์ห่าง 10-30 cm แล้วดูค่า");
}

void loop() {
  // ระดับขา ECHO ตอนพัก ปกติต้องเป็น LOW (0)
  pinMode(PIN_ECHO, INPUT);
  int idle = digitalRead(PIN_ECHO);

  float a = measure(PIN_TRIG, PIN_ECHO);   // แบบ A: สายถูก
  delay(60);
  float b = measure(PIN_ECHO, PIN_TRIG);   // แบบ B: สาย TRIG/ECHO สลับ
  pinMode(PIN_ECHO, INPUT);                // คืนขากลับ
  delay(60);

  Serial.print("ECHO ตอนพัก=");
  Serial.print(idle);
  Serial.print(" | แบบA(สายถูก): ");
  if (a < 0) Serial.print("ไม่มีสะท้อน"); else { Serial.print(a, 1); Serial.print(" cm"); }
  Serial.print(" | แบบB(สายสลับ): ");
  if (b < 0) Serial.print("ไม่มีสะท้อน"); else { Serial.print(b, 1); Serial.print(" cm"); }

  // สรุปให้อ่านง่าย
  if (a > 0)       Serial.println("  -> ✅ สายถูก เซนเซอร์ใช้ได้");
  else if (b > 0)  Serial.println("  -> ⚠️ สาย TRIG กับ ECHO สลับกัน! สลับสาย 2 เส้นนี้");
  else if (idle)   Serial.println("  -> ❌ ECHO ค้าง HIGH: เช็กไฟ 5V / GND ของเซนเซอร์");
  else             Serial.println("  -> ❌ ไม่มีสะท้อนทั้ง 2 แบบ: เช็กไฟ 5V, สาย, R1/R2 หรือหน้าเซนเซอร์โล่งเกิน");

  digitalWrite(PIN_LED, (a > 0 || b > 0) ? HIGH : LOW);
  delay(300);
}
