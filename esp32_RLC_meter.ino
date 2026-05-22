#include <Wire.h>
#include <AD9833.h>             // ไลบรารีสำหรับควบคุมโมดูลกำเนิดสัญญาณ (Rob Tillaart)
#include <Adafruit_GFX.h>       // ไลบรารีพื้นฐานสำหรับกราฟิกหน้าจอ
#include <Adafruit_SSD1306.h>   // ไลบรารีสำหรับจอ OLED SSD1306
#include <ESP32Encoder.h>       // ไลบรารีสำหรับอ่านค่า Rotary Encoder

// --- กำหนดขาเชื่อมต่อ (Pin Mapping) ---
#define FSYNC_PIN 5      // ขาเลือกอุปกรณ์ AD9833 (Chip Select)
#define MUX_A 12         // ขาควบคุม Address A ของ CD4051 (ตัวเลือกย่านวัด)
#define MUX_B 13         // ขาควบคุม Address B ของ CD4051
#define MUX_C 14         // ขาควบคุม Address C ของ CD4051
#define ADC_V_REF 34     // ขาอ่านแรงดันต้นทาง (ก่อนผ่านอุปกรณ์ที่วัด)
#define ADC_I_MEAS 35    // ขาอ่านแรงดันตกคร่อม R-Feedback (เพื่อหาค่ากระแส)
#define ENC_CLK 25       // ขาหมุน A ของ Encoder
#define ENC_DT 26        // ขาหมุน B ของ Encoder
#define ENC_SW 27        // ขากดปุ่มของ Encoder

// --- สร้างออบเจกต์อุปกรณ์ ---
AD9833 gen(FSYNC_PIN); 
Adafruit_SSD1306 display(128, 64, &Wire, -1);
ESP32Encoder encoder;

// --- ตัวแปรสำหรับระบบวัด ---
// ค่าความต้านทานที่ใช้ในวงจรขยาย (Feedback Resistors) ตามย่านวัด 0-3
float Rf_values[] = {100.0, 1000.0, 10000.0, 100000.0}; 
enum FreqMode { F_AUTO, F_100HZ, F_1KHZ, F_10KHZ, F_100KHZ };
FreqMode currentFreqMode = F_AUTO;
String modeNames[] = {"AUTO", "100Hz", "1kHz", "10kHz", "100kHz"};

int currentRange = 1;      // ย่านวัดปัจจุบัน (0=100Ω, 1=1kΩ, 2=10kΩ, 3=100kΩ)
unsigned long lastUpdate = 0;
unsigned long lastBtnPress = 0;
long lastEncPos = 0;

void setup() {
  Serial.begin(115200);
  
  // ตั้งค่าขา Output สำหรับควบคุม IC CD4051
  pinMode(MUX_A, OUTPUT);
  pinMode(MUX_B, OUTPUT);
  pinMode(MUX_C, OUTPUT);
  
  // ตั้งค่า Encoder และเปิดใช้งาน Pull-up ภายในของ ESP32
  encoder.attachHalfQuad(ENC_CLK, ENC_DT);
  pinMode(ENC_CLK, INPUT_PULLUP); 
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encoder.setCount(0);
  
  // เริ่มต้นการทำงานของระบบสัญญาณ (SPI)
  SPI.begin();                    
  gen.begin(); 
  gen.setWave(AD9833_SINE);       // กำหนดคลื่นเป็นแบบ Sine Wave (มาตรฐานเครื่องวัด LCR)
  gen.setFrequency(1000.0);       // เริ่มต้นที่ความถี่ 1kHz
  
  // เริ่มต้นหน้าจอ OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("จอ OLED เชื่อมต่อไม่สำเร็จ");
    for(;;);
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(20, 25);
  display.print("LCR METER READY"); // แสดงข้อความเริ่มต้น
  display.display();
  delay(1000);
}

void loop() {
  handleControls(); // ตรวจสอบการหมุนปุ่มเปลี่ยนความถี่

  float targetFreq = getFrequency(); // คำนวณความถี่ตามโหมดที่เลือก
  gen.setFrequency(targetFreq);      // สั่ง AD9833 ให้ปล่อยความถี่นั้นออกมา
  
  selectRange(currentRange);         // สั่ง MUX ให้เลือก R-Feedback ตามย่านวัด
  delay(30);                         // รอให้สัญญาณไฟฟ้าเสถียร
  
  // อ่านแรงดัน Peak จาก ADC
  float vMeas = readPeak(ADC_I_MEAS); // แรงดันที่สะท้อนกระแสในวงจร
  float vRef = readPeak(ADC_V_REF);   // แรงดันอ้างอิงต้นทาง
  
  // --- ระบบ Auto-Range (เปลี่ยนย่านวัดอัตโนมัติ) ---
  // ถ้าแรงดันต่ำเกินไป (วัดไม่ชัด) ให้เพิ่มย่านวัด
  if (vMeas < 0.3 && currentRange < 3) currentRange++;
  // ถ้าแรงดันสูงเกินไป (สัญญาณอิ่มตัว/Clip) ให้ลดย่านวัด
  else if (vMeas > 3.0 && currentRange > 0) currentRange--;

  // --- การคำนวณทางไฟฟ้า (LCR Physics) ---
  if (vMeas < 0.01) vMeas = 0.01; // ป้องกันการหารด้วยศูนย์
  // สูตร: Z = V_ref / I  โดยที่ I = V_meas / R_feedback
  float Z = (vRef / (vMeas / Rf_values[currentRange]));
  
  // สูตรหาค่าความจุ (Capacitance): C = 1 / (2 * pi * f * Z)
  float C = 1.0 / (2.0 * PI * targetFreq * Z);
  // สูตรหาค่าความเหนี่ยวนำ (Inductance): L = Z / (2 * pi * f)
  float L = Z / (2.0 * PI * targetFreq);

  // อัปเดตข้อมูลบนหน้าจอทุกๆ 0.5 วินาที
  if (millis() - lastUpdate > 500) {
    updateUI(Z, C, L, targetFreq);
    lastUpdate = millis();
  }
}

// ฟังก์ชันเลือกช่องสัญญาณของ CD4051 (Binary Select)
void selectRange(int range) {
  digitalWrite(MUX_A, bitRead(range, 0));
  digitalWrite(MUX_B, bitRead(range, 1));
  digitalWrite(MUX_C, bitRead(range, 2));
}

// ฟังก์ชันหาค่าจุดสูงสุดของลูกคลื่น (Peak Detection)
float readPeak(int pin) {
  uint32_t max_adc = 0;
  // วนลูปสุ่มอ่าน 400 ครั้งเพื่อหาจุดยอดของคลื่น Sine
  for(int i=0; i<400; i++) {
    uint32_t v = analogRead(pin);
    if(v > max_adc) max_adc = v;
  }
  return (max_adc * 3.3) / 4095.0; // แปลงค่า Digital เป็น Voltage (0-3.3V)
}

// คืนค่าความถี่ตามที่ผู้ใช้หมุนเลือก
float getFrequency() {
  if (currentFreqMode == F_AUTO) return 1000.0; 
  if (currentFreqMode == F_100HZ) return 100.0;
  if (currentFreqMode == F_1KHZ) return 1000.0;
  if (currentFreqMode == F_10KHZ) return 10000.0;
  return 100000.0; // 100kHz
}

// จัดการการหมุนปุ่ม (Encoder) และปุ่มกด
void handleControls() {
  long newPos = encoder.getCount() / 2; // หาร 2 เพื่อลดความไว
  if (newPos != lastEncPos) {
    int m = (int)currentFreqMode + (newPos > lastEncPos ? 1 : -1);
    if (m > 4) m = 1; // วนรอบโหมดความถี่
    if (m < 1) m = 4;
    currentFreqMode = (FreqMode)m;
    lastEncPos = newPos;
  }
  
  // ถ้ากดปุ่ม ให้สลับระหว่างโหมด Auto กับโหมดความถี่ล่าสุด
  if (digitalRead(ENC_SW) == LOW && millis() - lastBtnPress > 400) {
    currentFreqMode = (currentFreqMode == F_AUTO) ? F_1KHZ : F_AUTO;
    lastBtnPress = millis();
  }
}

// ฟังก์ชันวาดหน้าจอแสดงผล
void updateUI(float Z, float C, float L, float f) {
  display.clearDisplay();
  display.setTextColor(WHITE);
  
  // แสดงโหมดและความถี่ด้านบน
  display.setTextSize(1);
  display.setCursor(0,0);
  display.print(modeNames[currentFreqMode]);
  display.setCursor(80,0);
  display.print(f < 1000 ? String((int)f)+"Hz" : String(f/1000,0)+"kHz");
  display.drawLine(0, 10, 128, 10, WHITE);
  
  display.setTextSize(2);
  display.setCursor(0, 20);

  // ตัดสินใจว่าจะแสดงหน่วยอะไรตามลักษณะไฟฟ้าของอุปกรณ์ที่วัด
  if (Z > 500000) {
    display.print("OPEN"); // ถ้าความต้านทานสูงมาก แสดงว่าไม่ได้คีบอะไร
  } else {
    // ถ้าความถี่สูงและ Z ต่ำ ให้สันนิษฐานว่าเป็น ESR หรือขดลวด
    if (Z < 100 && f > 10000) {
       display.print(Z, 2); display.print(" Ohm");
       display.setTextSize(1); display.setCursor(0, 50); display.print("LOW Z / ESR");
    } else if (Z < 500 && f >= 1000) {
       display.print(L * 1e6, 1); display.print(" uH"); // แสดงหน่วยไมโครเฮนรี
    } else {
       // แสดงเป็นตัวเก็บประจุ
       if (C * 1e6 < 1.0) {
         display.print(C * 1e9, 1); display.print(" nF"); // หน่วยนาโนฟารัด
       } else {
         display.print(C * 1e6, 2); display.print(" uF"); // หน่วยไมโครฟารัด
       }
    }
  }

  // แสดงค่า Impedance (Z) รวมที่ด้านล่างสุด
  display.setTextSize(1);
  display.setCursor(0, 52);
  display.print("Z: "); 
  display.print(Z > 1000 ? String(Z/1000, 1)+"k" : String(Z, 1)); 
  display.print(" Ohm");
  
  display.display();
}