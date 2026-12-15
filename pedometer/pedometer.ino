#include <Wire.h>
#include <math.h>

#define I2C_SDA       8
#define I2C_SCL       9
#define SC7U22_ADDR_1 0x18
#define SC7U22_ADDR_2 0x19

#define REG_WHO_AM_I  0x01
#define REG_ACC_XH    0x0C
#define REG_PWR_CTRL  0x7D
#define REG_SEG_SEL   0x7F

uint8_t sensorAddr = 0;

// --- 手腕计步可调参数 ---
const float ACC_PEAK_MIN     = 330.0f;
const float ACC_PEAK_MAX     = 5500.0f;
const float GYR_MIN_ACTIVE   = 450.0f;
const float GYR_MAX_SWING    = 6500.0f;

const unsigned long MIN_STEP_MS    = 380;
const unsigned long MAX_STEP_MS    = 1500;
const unsigned long RHYTHM_TOL_MS  = 280;
const uint8_t CONFIRM_STEPS        = 4;

float hpOut = 0.0f, prevAccMag = 4096.0f;
float lpOut = 0.0f;
float gyrEnv = 0.0f;
float prevSig = 0.0f, prevPrevSig = 0.0f;

uint8_t candidateSteps = 0;
bool isWalking = false;
uint32_t totalSteps = 0;
unsigned long lastPeakTime = 0;
unsigned long lastStepDt = 0;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(sensorAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(sensorAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(sensorAddr, len) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  uint8_t id = 0;
  sensorAddr = SC7U22_ADDR_1;
  if (!readRegs(REG_WHO_AM_I, &id, 1) || id != 0x6A) {
    sensorAddr = SC7U22_ADDR_2;
    if (!readRegs(REG_WHO_AM_I, &id, 1) || id != 0x6A) {
      sensorAddr = 0;
      return;
    }
  }

  writeReg(REG_SEG_SEL, 0x00);
  writeReg(REG_PWR_CTRL, 0x06);
  delay(50);
}

void loop() {
  if (sensorAddr == 0) return;

  uint8_t raw[12];
  if (readRegs(REG_ACC_XH, raw, 12)) {
    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t gx = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gy = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gz = (int16_t)((raw[10] << 8) | raw[11]);

    float accMag = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
    float gyrMag = sqrtf((float)gx * gx + (float)gy * gy + (float)gz * gz);

    hpOut = 0.86f * (hpOut + accMag - prevAccMag);
    prevAccMag = accMag;
    lpOut = 0.78f * lpOut + 0.22f * hpOut;
    gyrEnv = 0.85f * gyrEnv + 0.15f * gyrMag;

    unsigned long now = millis();

    if ((isWalking || candidateSteps > 0) && (now - lastPeakTime > MAX_STEP_MS)) {
      isWalking = false;
      candidateSteps = 0;
      lastStepDt = 0;
    }

    if (prevSig > prevPrevSig && prevSig >= lpOut) {
      bool accValid = (prevSig > ACC_PEAK_MIN && prevSig < ACC_PEAK_MAX);
      bool gyrValid = (gyrEnv > GYR_MIN_ACTIVE && gyrEnv < GYR_MAX_SWING);

      if (accValid && gyrValid) {
        unsigned long dt = now - lastPeakTime;

        if (dt >= MIN_STEP_MS && dt <= MAX_STEP_MS) {
          bool rhythmMatch = (lastStepDt == 0) || (labs((long)dt - (long)lastStepDt) <= (long)RHYTHM_TOL_MS);

          if (isWalking) {
            totalSteps++;
            lastStepDt = dt;
          } else if (rhythmMatch) {
            candidateSteps++;
            lastStepDt = dt;
            if (candidateSteps >= CONFIRM_STEPS) {
              isWalking = true;
              totalSteps += candidateSteps;
              candidateSteps = 0;
            }
          } else {
            candidateSteps = 1;
            lastStepDt = 0;
          }
          lastPeakTime = now;
        } else if (dt > MAX_STEP_MS) {
          isWalking = false;
          candidateSteps = 1;
          lastStepDt = 0;
          lastPeakTime = now;
        }
      }
    }

    prevPrevSig = prevSig;
    prevSig = lpOut;

    Serial.printf("%d,%d,%d,%d,%d,%d,%lu\n", ax, ay, az, gx, gy, gz, totalSteps);
  }

  delay(20);
}
