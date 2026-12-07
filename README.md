# AGV Safety Station + Smart Parking

ESP32 2 บอร์ด คุยกันไร้สายด้วย **ESP-NOW** — สถานีตรวจรับ/นับรถ AGV พร้อมระบบชะลอ ชั่งน้ำหนัก และไม้กั้นอัตโนมัติ
Two ESP32 boards over **ESP-NOW**: a safety/weigh station that checks and counts AGVs, with speed reduction, load-cell weighing and an automatic gate.

> EL335 Introduction to Sensors and Actuators — Bangkok University

## ภาพผลงาน / Prototype
![AGV car on the left and the safety station with parking lot on the right](docs/images/agv-prototype.jpg)

ซ้าย: รถ AGV (ESP32 + L298N) · ขวา: สถานีตรวจรับและลานจอด (ESP32 + HC-SR04, Load cell, IR, เซอร์โวไม้กั้น)

Left: AGV car (ESP32 + L298N) · Right: safety station and parking lot (ESP32 + HC-SR04, load cell, IR sensors, servo gate)

## ภาพรวม / Overview
| Node | หน้าที่ |
|---|---|
| **Station (MCU #1)** | อ่าน HC-SR04, Load cell (HX711), IR ขาเข้า/ขาออก → ส่งค่าให้รถทุก 50 ms, หมุนเซอร์โวไม้กั้นตามคำสั่งรถ, Failsafe ปิดไม้กั้นเมื่อไม่ได้คำสั่ง > 0.5 s |
| **Car (MCU #2)** | ตัดสินใจทั้งหมด (State machine), คุมมอเตอร์ L298N ด้วย PWM, สั่งไม้กั้น, นับรถในลาน, แสดงผล/CSV ทาง Serial |

## การทำงาน / Flow
1. รถออกวิ่ง → HC-SR04 **ชะลอ** ตามระยะ (>80 cm 100% · 50–80 cm 50% · 18–50 cm 25% · ใกล้แท่น 15%)
2. ล้อขึ้นแท่นชั่ง → **หยุด** → ชั่งน้ำหนัก
3. 800–2500 g และลานไม่เต็ม (สูงสุด 4 คัน) → **ไม้กั้นเปิด 90°** → รถเข้า +1
4. IR ขาออกเจอรถ → ไม้กั้นเปิด 4 s → รถออก −1
5. ผ่านขาออก 20 s → หยุด (กด EN รถเพื่อเริ่มใหม่)

## States (car)
`WAIT` · `NORMAL` · `WARNING` · `OVERRIDE` · `CHECKING` · `ENTRY_OK` · `DENIED` · `INSIDE` · `DONE` · `EMERGENCY` (link lost) · `HC_FAULT` (HC-SR04 fails while weighing → gate stays closed)

## Hardware & pins
**Station:** IR_IN 22 · IR_OUT 23 · SERVO 21 · HC-SR04 TRIG 18 / ECHO 19 (via 1k/2k divider) · HX711 SCK 17 / DT 16 · 5 V 2 A input
**Car:** L298N IN1 23 · IN2 22 (left) · IN3 19 · IN4 18 (right) · ENA/ENB jumpers on · status LED GPIO2

## Repository
```
firmware/station_mcu1   โค้ดสถานี (ESP32 #1)
firmware/car_mcu2       โค้ดรถ (ESP32 #2)
tools/loadcell_calibration   คาลิเบรตโหลดเซลล์ (ใช้ครั้งแรก)
tools/hcsr04_test            ทดสอบ HC-SR04
docs/                        PCB layout + assembly guide
docs/images/                 รูปผลงาน / prototype photos
```

## Build
- Board: **ESP32 Dev Module** · Serial 115200
- Libraries: **HX711 Arduino Library** (Bogdan Necula), **ESP32Servo**
- Station: upload **without** "Erase All Flash" (keeps load-cell calibration)
- Car: upload with "Erase All Flash" enabled once after parameter changes

## Authors
นวพล ทวิชอบเจริญ · ทัตเทพ ทนันชัย
