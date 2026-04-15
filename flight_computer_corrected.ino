// ============================================================
//  Model Rocket Flight Computer — Corrected Version
//  Based on: "Reaching New Heights: A Model Rocket Adventure"
//  Author: Hridoy Ranjan Kalita
//  Corrections by: Claude (Anthropic)
// ============================================================
//
//  HARDWARE:
//    Arduino Nano / Uno (ATmega328)
//    BMP180  — pressure / altitude sensor (I2C)
//    MPU6050 — 6-axis IMU (I2C)
//    Servo   — parachute deployment trigger (pin 9)
//    microSD — data logger (SPI, CS pin 4)
//    LEDs    — Red (10), Yellow (9→reassigned), Blue (8)
//    Buzzer  — pin 3
//    Button  — pin 7 (LOW = pressed, INPUT_PULLUP)
//
//  WIRING NOTES:
//    BMP180  SDA→A4, SCL→A5 (shared I2C bus with MPU6050)
//    MPU6050 SDA→A4, SCL→A5, INT→pin 2
//    Servo signal→pin 9  (was also YELLOW_LED — reassigned to
//                         pin 6 below to avoid conflict)
//    microSD CS→pin 4, MOSI→11, MISO→12, SCK→13
//
// ============================================================

#include <SD.h>
#include <Wire.h>
#include <SFE_BMP180.h>
#include <Servo.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  #include "Wire.h"
#endif

// ---------- Pin definitions ---------------------------------
#define INTERRUPT_PIN  2   // MPU6050 interrupt (INT pin)
#define BUZZER_PIN     3   // Piezo buzzer
#define chipSelect     4   // microSD card CS
#define SERVO_PIN      9   // Parachute servo
// FIX: original used pin 9 for BOTH servo AND yellow LED.
//      Yellow LED moved to pin 6.
#define BLUE_LED_PIN   8
#define YELLOW_LED_PIN 6   // CHANGED from 9 → 6
#define RED_LED_PIN    10
#define BUTTON_PIN     7   // LOW = mode-switch pressed

// ---------- Sensor / actuator objects -----------------------
// FIX: original declared TWO SFE_BMP180 objects ("pressure"
//      and "BMP") but only called .begin() on "BMP" while all
//      altitude math used "pressure".  One object is enough.
SFE_BMP180 bmp;            // single, consistent name

Servo deployServo;

MPU6050 mpu;

// ---------- Global state ------------------------------------
double   baseline   = 0.0; // sea-level reference pressure (mb)
int      checkDowns = 0;   // FIX: renamed from Check_downs for clarity
// FIX: added deployment lock — once parachute fires, servo must
//      NOT be reset to 90° on the next loop iteration.
bool     deployed   = false;

// General variables
int      buttonState = 0;
int      MODE        = 0;  // 0=boot, 1=PAD_IDLE, 2=FLIGHT, 3=RECOVERY
int      t           = 0;  // timestamp counter
int      dataRate    = 10; // samples per second (10–200 recommended)

// MPU control / status
bool     dmpReady    = false;
uint8_t  mpuIntStatus;
uint8_t  devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t  fifoBuffer[64];

// Orientation / motion containers
Quaternion    q;
VectorInt16   aa;
VectorInt16   aaReal;
VectorInt16   aaWorld;
VectorFloat   gravity;
float         euler[3];
float         ypr[3];

File dataFile;

// ---------- MPU interrupt routine ---------------------------
volatile bool mpuInterrupt = false;
void dmpDataReady() { mpuInterrupt = true; }

// ============================================================
//  Helper: read absolute pressure (mb) from BMP180
//  Returns 0.0 on any sensor error.
// ============================================================
double getPressure()
{
  char   status;
  double T, P;

  status = bmp.startTemperature();
  if (status == 0) {
    Serial.println(F("BMP180: startTemperature failed"));
    return 0.0;
  }
  delay(status);

  status = bmp.getTemperature(T);
  if (status == 0) {
    Serial.println(F("BMP180: getTemperature failed"));
    return 0.0;
  }

  status = bmp.startPressure(3); // oversampling 0–3
  if (status == 0) {
    Serial.println(F("BMP180: startPressure failed"));
    return 0.0;
  }
  delay(status);

  status = bmp.getPressure(P, T);
  if (status == 0) {
    Serial.println(F("BMP180: getPressure failed"));
    return 0.0;
  }

  return P;
}

// ============================================================
//  setup()
// ============================================================
void setup()
{
  Serial.begin(9600);
  Serial.println(F("REBOOT"));

  // --- Pin modes ---
  pinMode(BUZZER_PIN,     OUTPUT);
  pinMode(BLUE_LED_PIN,   OUTPUT);
  pinMode(YELLOW_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN,    OUTPUT);
  pinMode(chipSelect,     OUTPUT);
  // FIX: use INPUT_PULLUP so the button reads HIGH normally and
  //      LOW when pressed — no external pull-up resistor needed.
  pinMode(BUTTON_PIN,     INPUT_PULLUP);
  pinMode(INTERRUPT_PIN,  INPUT);

  // All LEDs off at boot
  digitalWrite(YELLOW_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN,    LOW);
  digitalWrite(BLUE_LED_PIN,   LOW);
  tone(BUZZER_PIN, 500, 250);

  // --- microSD ---
  if (!SD.begin(chipSelect)) {
    Serial.println(F("SD: init failed"));
    // Non-fatal: continue without logging
  }
  // Clear old data file if present
  if (SD.exists("flight.txt")) {
    if (SD.remove("flight.txt")) {
      Serial.println(F("SD: old data cleared"));
    }
  }

  // --- BMP180 ---
  // FIX: was "BMP.begin()" in setup but "pressure.xxx()" elsewhere.
  //      Now consistently uses the single "bmp" object.
  if (!bmp.begin()) {
    Serial.println(F("BMP180: init failed — check wiring"));
    while (1); // halt; altimeter is required for parachute logic
  }
  Serial.println(F("BMP180: init OK"));

  // FIX: baseline MUST be captured here in setup().
  //      The original full-computer code forgot this line entirely.
  baseline = getPressure();
  Serial.print(F("Baseline pressure: "));
  Serial.print(baseline, 2);
  Serial.println(F(" mb"));

  // --- MPU6050 ---
  Wire.begin();
  Wire.setClock(400000);

  mpu.initialize();
  Serial.print(F("MPU6050: "));
  Serial.println(mpu.testConnection() ? F("connected") : F("FAILED"));

  devStatus = mpu.dmpInitialize();
  mpu.setXGyroOffset(0);
  mpu.setYGyroOffset(0);
  mpu.setZGyroOffset(0);
  mpu.setZAccelOffset(1688);

  if (devStatus == 0) {
    Serial.println(F("DMP: enabling"));
    mpu.setDMPEnabled(true);
    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN),
                    dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    Serial.println(F("DMP: ready"));
    dmpReady  = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
    Serial.print(F("DMP: init failed, code "));
    Serial.println(devStatus);
    // Non-fatal: continue without DMP orientation data
  }

  // --- Servo ---
  deployServo.attach(SERVO_PIN);
  // FIX: hold servo at the LOCKED position (0°) on the pad.
  //      Original wrote 90° here (neutral), which in many
  //      spring-latch designs would release the parachute
  //      immediately on the pad.  Adjust to match your mechanism.
  deployServo.write(0);
  delay(500);

  // Enter PAD IDLE mode
  MODE = 1;
}

// ============================================================
//  loop()
// ============================================================
void loop()
{
  // FIX: removed the "deployServo.write(90); delay(100);" that was
  //      at the top of the original loop().  Those two lines reset
  //      the servo every single iteration, making it physically
  //      impossible for the parachute to ever deploy.

  // --------------------------------------------------------
  //  MODE 1 — PAD IDLE
  //  Open data file, write CSV header, then advance to FLIGHT.
  // --------------------------------------------------------
  if (MODE == 1) {
    digitalWrite(RED_LED_PIN, HIGH);

    dataFile = SD.open("flight.txt", FILE_WRITE);
    if (dataFile) {
      dataFile.println(F("t,altitude_m,ax,ay,az,roll,pitch,yaw"));
      Serial.println(F("t,altitude_m,ax,ay,az,roll,pitch,yaw"));
      MODE = 2;
    } else {
      Serial.println(F("Error opening file — retrying in 5s"));
      delay(5000);
    }
  }

  // --------------------------------------------------------
  //  MODE 2 — ACTIVE FLIGHT
  //  Log data and watch for descent to deploy parachute.
  // --------------------------------------------------------
  if (MODE == 2) {
    digitalWrite(YELLOW_LED_PIN, HIGH);
    digitalWrite(RED_LED_PIN,    LOW);
    digitalWrite(BLUE_LED_PIN,   LOW);

    // --- Altitude from BMP180 ---
    double P1 = getPressure();
    double a1 = bmp.altitude(P1, baseline);

    delay(3000); // wait 3 s for second sample

    double P2 = getPressure();
    double a2 = bmp.altitude(P2, baseline);

    double diff = a2 - a1; // negative = descending

    // Only count if change is meaningful (> 1 m)
    if (fabs(diff) > 1.0) {
      if (diff < 0) {
        // FIX: original wrote "Check_downs =+ 1" which is the same
        //      as "Check_downs = +1" — it assigned 1 every time
        //      instead of incrementing.  Corrected to "+=".
        checkDowns += 1;
      } else {
        checkDowns = 0; // rising again — reset counter
      }
    }

    Serial.print(F("Alt: "));
    Serial.print(a1, 1);
    Serial.print(F(" m -> "));
    Serial.print(a2, 1);
    Serial.print(F(" m  diff="));
    Serial.print(diff, 1);
    Serial.print(F(" m  checkDowns="));
    Serial.println(checkDowns);

    // --- Parachute deployment ---
    // FIX: gate on "deployed" flag so the servo is only driven
    //      once and is never reset back to locked position.
    if (checkDowns >= 3 && !deployed) {
      deployServo.write(180); // release spring / latch
      deployed = true;
      digitalWrite(RED_LED_PIN,  LOW);
      digitalWrite(BLUE_LED_PIN, HIGH);
      tone(BUZZER_PIN, 1000, 1000);
      Serial.println(F("*** PARACHUTE DEPLOYED ***"));
    }

    // Write timestamp + altitude to SD
    dataFile.print(t);
    dataFile.print(F(","));
    dataFile.print(a1, 2);
    dataFile.print(F(","));

    // --- IMU data (if DMP is running) ---
    if (dmpReady) {
      // Wait for new packet
      while (!mpuInterrupt && fifoCount < packetSize) {
        if (mpuInterrupt && fifoCount < packetSize) {
          fifoCount = mpu.getFIFOCount();
        }
      }
      mpuInterrupt  = false;
      mpuIntStatus  = mpu.getIntStatus();
      fifoCount     = mpu.getFIFOCount();

      // Handle FIFO overflow
      if ((mpuIntStatus & _BV(MPU6050_INTERRUPT_FIFO_OFLOW_BIT))
           || fifoCount >= 1024) {
        mpu.resetFIFO();
        Serial.println(F("FIFO overflow — skipping IMU frame"));
      }
      else if (mpuIntStatus & _BV(MPU6050_INTERRUPT_DMP_INT_BIT)) {
        while (fifoCount < packetSize) {
          fifoCount = mpu.getFIFOCount();
        }
        mpu.getFIFOBytes(fifoBuffer, packetSize);
        fifoCount -= packetSize;

        // Real-world linear acceleration
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetAccel(&aa, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetLinearAccel(&aaReal, &aa, &gravity);

        // Euler angles → yaw/pitch/roll
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

        // Log to SD
        dataFile.print(aaReal.x); dataFile.print(F(","));
        dataFile.print(aaReal.y); dataFile.print(F(","));
        dataFile.print(aaReal.z); dataFile.print(F(","));
        dataFile.print(ypr[0] * 180 / M_PI); dataFile.print(F(","));
        dataFile.print(ypr[1] * 180 / M_PI); dataFile.print(F(","));
        dataFile.print(ypr[2] * 180 / M_PI);

        Serial.print(F("  acc="));
        Serial.print(aaReal.x); Serial.print(F(","));
        Serial.print(aaReal.y); Serial.print(F(","));
        Serial.println(aaReal.z);
      }
    } else {
      // No IMU — write placeholder zeros so CSV columns stay aligned
      dataFile.print(F("0,0,0,0,0,0"));
    }

    dataFile.println();

    // --- Mode switch (button LOW = pressed, because INPUT_PULLUP) ---
    buttonState = digitalRead(BUTTON_PIN);
    if (buttonState == LOW) {
      MODE = 3;
      tone(BUZZER_PIN, 1000, 250);
      delay(100);
    }
  }

  // --------------------------------------------------------
  //  MODE 3 — RECOVERY
  //  Close file, solid blue LED, done.
  // --------------------------------------------------------
  if (MODE == 3) {
    dataFile.close();
    digitalWrite(YELLOW_LED_PIN, LOW);
    digitalWrite(RED_LED_PIN,    LOW);
    digitalWrite(BLUE_LED_PIN,   HIGH);
    // Hold here — don't loop further
    while (1) {
      delay(1000);
    }
  }

  // --- Timing ---
  t++;
  if (t > 32765) t = 1; // prevent int overflow at 32767
  delay(1000 / dataRate);
}

// ============================================================
//  END OF FILE
// ============================================================
