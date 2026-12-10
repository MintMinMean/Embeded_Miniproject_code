//#include <Arduino.h>
//#include <Wire.h>
//
//
//// ---------------- พารามิเตอร์ที่ปรับได้ ----------------
//const int LED_PIN = 8;              // ขา LED (ESP32-C3 Super Mini มักเป็น GPIO 8)
//const uint32_t TIMER_BASE_HZ = 80000000UL; // สัญญาณนาฬิกาต้นทางอ้างอิง (80 MHz)
//const uint32_t PRESCALER = 80;      // ตัวหารความถี่ (Prescaler) -> 80 MHz / 80 = 1 MHz (1 us/tick)
//const uint64_t ALARM_TICKS = 500000ULL; // จำนวนติ๊กก่อนเกิด Interrupt (500,000 us = 0.5 วินาที -> กระพริบทุก 1 วินาที)
//// ----------------------------------------------------
//
//hw_timer_t *timer = nullptr;
//volatile bool ledToggleFlag = false;
//
//// Interrupt Service Routine (ISR)
//void IRAM_ATTR onTimer() {
//  ledToggleFlag = true;
//}
//
//void setup() {
//  Serial.begin(115200);
//  pinMode(LED_PIN, OUTPUT);
//  digitalWrite(LED_PIN, LOW);
//
//  // คำนวณความถี่ของ Timer หลังผ่าน Prescaler
//  uint32_t timerTickHz = TIMER_BASE_HZ / PRESCALER;
//
//  // สร้างและเริ่ม Timer (Core 3.x: ส่งความถี่หลังหาร Prescaler เข้าไป)
//  timer = timerBegin(timerTickHz);
//  if (timer == nullptr) {
//    Serial.println("Timer init failed!");
//    while (true) {
//      delay(1000);
//    }
//  }
//
//  // ผูกฟังก์ชัน ISR เข้ากับ Timer
//  timerAttachInterrupt(timer, &onTimer);
//
//  // ตั้งค่า Alarm ให้เกิดซ้ำอัตโนมัติ (autoreload = true)
//  timerAlarm(timer, ALARM_TICKS, true, 0);
//
//  Serial.printf("Timer started | Prescaler: %lu | Tick rate: %lu Hz | Interval: %.3f s\n",
//                (unsigned long)PRESCALER,
//                (unsigned long)timerTickHz,
//                (double)ALARM_TICKS / (double)timerTickHz);
//}
//
//void loop() {
//  if (ledToggleFlag) {
//    ledToggleFlag = false;
//    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
////    Serial.printf(timer);
//  }
//  Serial.printf("Still working");
//  delay(500);
//}

////-----------------------------------------------------------------------Raw Imu read ------------------------------------------------
#include <Arduino.h>
#include <MPU9250_fixed.h>
#include <Wire.h>
#include <math.h>

// ขา I2C ของ ESP32-C3 SuperMini (ปรับเปลี่ยนได้ตามการต่อสาย)
#define SDA_PIN 8
#define SCL_PIN 9

// ที่อยู่ I2C ของ MPU-92/65 (ปกติเป็น 0x68 หรือ 0x69 หากต่อ AD0 ขึ้น VCC)
#define MPU_ADDR 0x68

// รีจิสเตอร์สำคัญของ MPU-9250
#define REG_WHO_AM_I   0x75
#define REG_PWR_MGMT_1 0x6B
#define REG_ACCEL_XOUT 0x3B

MPU9250 mpu;

struct statictics_update {
  uint32_t counting = 30;
  double mean , varieant;

  void reset() {
    uint32_t counting = 0;
    double mean , varieant = 0;
  }

  void push(double x){
//    counting++;
    double delta = x - mean;
    mean += delta / (double)counting;
    double delta2 = x - mean;
    varieant += delta * delta2;
  }

  double getMean() {
    return (counting > 0) ? mean : 0.0;
  }

  double getVariaent(bool sample = true)const {
    if (counting < 2) return 0.0;
    return sample ? (varieant / (double)(counting - 1)) : (varieant / (double)counting);
  }

  double getStdDev(bool sample = true) const {
    return sqrt(getVariaent(sample));
  }
};

struct ImuAxisStats {
  statictics_update x;
  statictics_update y;
  statictics_update z;

  void addSample(float sx, float sy, float sz) {
    x.push((double)sx);
    y.push((double)sy);
    z.push((double)sz);
  }

  void resetAll() {
    x.reset();
    y.reset();
    z.reset();
  }
};

  ImuAxisStats accelStats;
  ImuAxisStats gyroStats;
  

// ฟังก์ชันเขียน 1 ไบต์ลงรีจิสเตอร์
void writeRegister(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

// ฟังก์ชันอ่านข้อมูลหลายไบต์ต่อเนื่องจากรีจิสเตอร์เริ่มต้น
//void readRegisters(uint8_t startReg, uint8_t count, uint8_t* buffer) {
//  Wire.beginTransmission(MPU_ADDR);
//  Wire.write(startReg);
//  Wire.endTransmission(false); // ส่ง Repeated START เพื่อไม่ให้บัสหลุด
//
//  Wire.requestFrom(MPU_ADDR, count);
//  for (uint8_t i = 0; i < count && Wire.available(); i++) {
//    buffer[i] = Wire.read();
//  }
//}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }
  Wire.begin(SDA_PIN, SCL_PIN);

//------------------------------------------------------------------------------ Initial ค่า IMU ------------------------------------------------
  Serial.println("พร้อมอ่านค่าดิบ (Raw Data) จากเซ็นเซอร์แล้ว");

  if (!mpu.setup(0x68)) {
        while (1) {
            Serial.println("MPU connection failed. Check wiring or I2C address.");
            delay(5000);
        }
    }
  mpu.calibrateAccelGyro();
  mpu.calibrateMag();

  delay(1000);  
//  
//  for (int i = 0; i < data_sample; i++) {
//    // สมมติว่าอ่านค่าดิบ (int16_t) หรือค่าที่แปลงหน่วยแล้ว (float) จากเซ็นเซอร์
//    float ax = mpu.getYaw() / data_sample;
//    float ay = mpu.getPitch()/ data_sample;
//    float az = mpu.getRoll() / data_sample;
//
////    float gx = rawGyroX / 131.0f;
////    float gy = rawGyroY / 131.0f;
////    float gz = rawGyroZ / 131.0f;
//
//    accelStats.addSample(ax, ay, az);
////    gyroStats.addSample(gx, gy, gz);
//
//    delay(5); // เว้นระยะตามความถี่ที่ต้องการ เช่น ~200 Hz
//  
//    }
//
//    Serial.print("Mean is :");
//    Serial.print(accelStats.x.getMean());
}

    
//Serial.print("Mean is :");
//Serial.print("Mean is :");
void loop() {
//----------------------------------------------------------------------imu statistics-------------------------------------------------------
  double data_sample = 30.0;
  float ax = mpu.getYaw() / data_sample;
  float ay = mpu.getPitch()/ data_sample;
  float az = mpu.getRoll() / data_sample;

//    float gx = rawGyroX / 131.0f;
//    float gy = rawGyroY / 131.0f;
//    float gz = rawGyroZ / 131.0f;

  accelStats.addSample(ax, ay, az);

  //------------------------------------------------------------------------------IMU Raw read-------------------------------------------------
//  uint8_t rawBytes[14];
//
//  // อ่านข้อมูลดิบ 14 ไบต์: Accel(6) + Temp(2) + Gyro(6)
//  readRegisters(REG_ACCEL_XOUT, 14, rawBytes);
//
//  // รวม High Byte และ Low Byte เป็นเลขจำนวนเต็ม 16 บิต (แบบมีเครื่องหมาย +/-)
//  int16_t rawAccelX = (int16_t)((rawBytes[0] << 8) | rawBytes[1]);
//  int16_t rawAccelY = (int16_t)((rawBytes[2] << 8) | rawBytes[3]);
//  int16_t rawAccelZ = (int16_t)((rawBytes[4] << 8) | rawBytes[5]);
//
//  int16_t rawTemp   = (int16_t)((rawBytes[6] << 8) | rawBytes[7]);
//
//  int16_t rawGyroX  = (int16_t)((rawBytes[8] << 8) | rawBytes[9]);
//  int16_t rawGyroY  = (int16_t)((rawBytes[10] << 8) | rawBytes[11]);
//  int16_t rawGyroZ  = (int16_t)((rawBytes[12] << 8) | rawBytes[13]);

//  Serial.printf("Raw Accel -> X: %6d | Y: %6d | Z: %6d\n", rawAccelX, rawAccelY, rawAccelZ);
//  Serial.printf("Raw Gyro  -> X: %6d | Y: %6d | Z: %6d\n", rawGyroX, rawGyroY, rawGyroZ);
//  Serial.printf("Raw Temp  -> %6d\n", rawTemp);
//  Serial.println("--------------------------------------------------");
//  delay(100);

//-------------------------------------------------------------------------------IMU Hideki--------------------------------------------------
  if (mpu.update()) {
        static uint32_t prev_ms = millis();
        if (millis() > prev_ms + 25) { // Print every 25ms
            print_roll_pitch_yaw();
//            print_Quaternion();
//            print_Euler();
            prev_ms = millis();

//            double data_sample = 30.0;
            float ax = mpu.getYaw();
            float ay = mpu.getPitch();
            float az = mpu.getRoll();
          
          //    float gx = rawGyroX / 131.0f;
          //    float gy = rawGyroY / 131.0f;
          //    float gz = rawGyroZ / 131.0f;
          
            accelStats.addSample(ax, ay, az);
            Serial.print("Mean is :");
            Serial.println(accelStats.x.getMean());
        }
    }
}

void print_roll_pitch_yaw() {
  Serial.print("RPY => ");
    Serial.print("Yaw: ");
    Serial.print(mpu.getYaw(), 2);
    Serial.print(" | Pitch: ");
    Serial.print(mpu.getPitch(), 2);
    Serial.print(" | Roll: ");
    Serial.println(mpu.getRoll(), 2);
}

void print_Euler() {
  Serial.print("Euler => ");
    Serial.print("X: ");
    Serial.print(mpu.getEulerX(), 2);
    Serial.print(" | Y: ");
    Serial.print(mpu.getEulerY(), 2);
    Serial.print(" | Z: ");
    Serial.println(mpu.getEulerZ(), 2);
}

void print_Quaternion() {
  Serial.print("Quater => ");
  Serial.print("X: ");
  Serial.print(mpu.getQuaternionX(), 2);
  Serial.print(" | Y: ");
  Serial.print(mpu.getQuaternionY(), 2);
  Serial.print(" | Z: ");
  Serial.print(mpu.getQuaternionZ(), 2);
  Serial.print(" | W: ");
  Serial.println(mpu.getQuaternionW(), 2);
}

//------------------------------------------------------------------Clipboard
//float getEulerX() const;
//float getEulerY() const;
//float getEulerZ() const;
//
//float getQuaternionX() const;
//float getQuaternionY() const;
//float getQuaternionZ() const;
//float getQuaternionW() const;
