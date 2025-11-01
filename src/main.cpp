// =============================================================
//  Self Balancing Robot for ESP32
//  Menggunakan library PlatformIO:
//  - electroniccats/MPU6050
//  - br3ttb/PID
//  - cytrontechnologies/Cytron Motor Driver Library (opsional)
// =============================================================

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <PID_v1.h>
#include <Wire.h>
#include <Arduino.h>

// =============================================================
// Konfigurasi Pin Motor
// =============================================================
#define ENA  13
#define IN1  12
#define IN2  14
#define IN3  27
#define IN4  26
#define ENB  25

#define MIN_ABS_SPEED 30

// =============================================================
// Objek MPU6050
// =============================================================
MPU6050 mpu;

// Variabel DMP
bool dmpReady = false;
uint8_t mpuIntStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

// Orientasi
Quaternion q;
VectorFloat gravity;
float ypr[3];

// =============================================================
// PID Setup
// =============================================================
double originalSetpoint = 181.0;
double setpoint = originalSetpoint;
double movingAngleOffset = 0.1;
double input, output;

double Kp = 60;
double Ki = 270;
double Kd = 2.2;

PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// =============================================================
// Fungsi Motor
// =============================================================
void moveMotor(double motorSpeed, int minSpeed) {
  int leftSpeed = constrain(abs(motorSpeed), minSpeed, 255);
  int rightSpeed = constrain(abs(motorSpeed), minSpeed, 255);

  if (motorSpeed > 0) {
    // Maju
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    // Mundur
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}

// =============================================================
// Interrupt MPU6050
// =============================================================
volatile bool mpuInterrupt = false;
void IRAM_ATTR dmpDataReady() {
  mpuInterrupt = true;
}

// =============================================================
// Setup
// =============================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("\n=== Inisialisasi Self Balancing Robot ==="));

  // Inisialisasi motor
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Inisialisasi I2C dan MPU
  Wire.begin(21, 22);
  Wire.setClock(400000);
  mpu.initialize();

  Serial.println(F("Inisialisasi MPU6050..."));
  if (!mpu.testConnection()) {
    Serial.println(F("❌ MPU6050 tidak terdeteksi! Periksa kabel SDA/SCL."));
    while (1);
  }

  // Inisialisasi DMP
  uint8_t devStatus = mpu.dmpInitialize();

  // Offset default (ubah sesuai hasil kalibrasi)
  mpu.setXGyroOffset(0);
  mpu.setYGyroOffset(0);
  mpu.setZGyroOffset(0);
  mpu.setZAccelOffset(0);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    attachInterrupt(digitalPinToInterrupt(19), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
    Serial.println(F("✅ DMP siap digunakan!"));
  } else {
    Serial.print(F("❌ DMP gagal diinisialisasi (kode "));
    Serial.print(devStatus);
    Serial.println(F(")"));
  }
}

// =============================================================
// Loop Utama
// =============================================================
void loop() {
  if (!dmpReady) return;

  while (!mpuInterrupt && fifoCount < packetSize) {
    pid.Compute();
    moveMotor(output, MIN_ABS_SPEED);
  }

  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();
  fifoCount = mpu.getFIFOCount();

  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    Serial.println(F("⚠️ FIFO overflow!"));
  } 
  else if (mpuIntStatus & 0x02) {
    while (fifoCount < packetSize)
      fifoCount = mpu.getFIFOCount();

    mpu.getFIFOBytes(fifoBuffer, packetSize);
    fifoCount -= packetSize;

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    input = ypr[1] * 180 / M_PI + 180;

    // =========================================================
    // 🔍 Tampilkan data ke Serial Monitor
    // =========================================================
    Serial.print("Yaw: ");
    Serial.print(ypr[0] * 180 / M_PI, 2);
    Serial.print(" | Pitch: ");
    Serial.print(ypr[1] * 180 / M_PI, 2);
    Serial.print(" | Roll: ");
    Serial.print(ypr[2] * 180 / M_PI, 2);
    Serial.print(" | Input PID: ");
    Serial.print(input, 2);
    Serial.print(" | Output PID: ");
    Serial.println(output, 2);
  }
}
