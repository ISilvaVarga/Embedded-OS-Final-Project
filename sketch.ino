#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP085.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <math.h>
#include <SPI.h>
#include <SD.h>

// Combined sensor demonstration. These are adjustable demonstration
// thresholds, not flight-control or aircraft safety limits.

// pin constants
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int GREEN_LED_PIN = 25;
constexpr int YELLOW_LED_PIN = 26;
constexpr int RED_LED_PIN = 27;
constexpr int NTC1_PIN = 34;
constexpr int NTC2_PIN = 35;
constexpr int PANIC_BUTTON_PIN = 13;
constexpr int BUZZER_PIN = 33;
constexpr int SD_CS_PIN = 5;

// warning and critical limits
constexpr float WARN_TILT_DEG = 20.0f;
constexpr float CRITICAL_TILT_DEG = 35.0f;
constexpr float WARN_GYRO_DPS = 60.0f;
constexpr float CRITICAL_GYRO_DPS = 120.0f;
constexpr float WARN_ENGINE_TEMP_C = 60.0f;
constexpr float CRITICAL_ENGINE_TEMP_C = 75.0f;
constexpr float WARN_ALTITUDE_M = 3000.0f; // ~700hPa, only warning for altitude
constexpr float WARN_DESCENT_MPS = 2000.0f;
constexpr float CRITICAL_DESCENT_MPS = 5000.0f;

// other constants for calculations & hardware
constexpr float MPS2_PER_G = 9.80665f;
constexpr float NTC_BETA = 3950.0f;
constexpr float SEA_LEVEL_PA = 101325.0f;
constexpr int BUZZER_FREQ_HZ = 600;  // crash alarm pitch
constexpr const char *LOG_PATH = "/blackbox.txt";
constexpr const char *CRASH_PATH = "/crash.csv";
constexpr bool PRINT_CRASH_TO_SERIAL = true;  // print crash.csv after saving

// ram buffer and printing constants
constexpr int BUFFER_SAMPLES = 1800;  // 6 min of history at 200 ms
constexpr unsigned long SAMPLE_PERIOD_MS = 200;  // 5 Hz for read, buffer, LEDs
constexpr unsigned long PRINT_PERIOD_MS = 2000;  // serial monitor summary every 2s

Adafruit_MPU6050 mpu;
Adafruit_BMP085 bmp;
float previousAltitudeM = NAN;
unsigned long previousBarometerMs = 0;
volatile bool latched = false;  // set once on CRITICAL; only a reset clears it
volatile bool dumpInProgress = false;  // writer sets this during the SD dump
bool sdReady = false;

enum Severity { NORMAL, WARNING, CRITICAL };
enum SensorId { SENSOR_IMU, SENSOR_BARO, SENSOR_NTC1, SENSOR_NTC2, SENSOR_COUNT };

void setLeds(Severity severity) {
  digitalWrite(GREEN_LED_PIN, severity == NORMAL ? HIGH : LOW);
  digitalWrite(YELLOW_LED_PIN, severity == WARNING ? HIGH : LOW);
  digitalWrite(RED_LED_PIN, severity == CRITICAL ? HIGH : LOW);
}

//severity from the IMU
Severity imuSeverityFor(float rollDeg, float pitchDeg, float gyroXDps, float gyroYDps) {
  const float maxTilt = fmaxf(fabsf(rollDeg), fabsf(pitchDeg));
  const float maxRate = fmaxf(fabsf(gyroXDps), fabsf(gyroYDps));

  if (maxTilt >= CRITICAL_TILT_DEG || maxRate >= CRITICAL_GYRO_DPS) return CRITICAL;
  if (maxTilt >= WARN_TILT_DEG || maxRate >= WARN_GYRO_DPS) return WARNING;
  return NORMAL;
}

// severity from the two engine temperatures
Severity engineSeverityFor(float engine1C, float engine2C) {
  if (isnan(engine1C) || isnan(engine2C)) return WARNING;

  const float hottest = fmaxf(engine1C, engine2C);
  if (hottest >= CRITICAL_ENGINE_TEMP_C) return CRITICAL;
  if (hottest >= WARN_ENGINE_TEMP_C) return WARNING;
  return NORMAL;
}

// Positive descent speed means altitude is decreasing.
Severity barometerSeverityFor(float altitudeM, float descentMps) {
  if (!isnan(descentMps) && descentMps >= CRITICAL_DESCENT_MPS) return CRITICAL;
  if (altitudeM >= WARN_ALTITUDE_M || (!isnan(descentMps) && descentMps >= WARN_DESCENT_MPS)) return WARNING;
  return NORMAL;
}

const char *severityName(Severity severity) {
  switch (severity) {
    case WARNING: return "WARNING";
    case CRITICAL: return "CRITICAL";
    default: return "NORMAL";
  }
}

//start the sd card
bool initSD() {
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("SD card init failed.");
    return false;
  }
  Serial.println("SD card ready.");
  return true;
}

// add a line to sd card
bool appendLine(const char *line) {
  if (!sdReady) return false;
  File f = SD.open(LOG_PATH, FILE_APPEND);
  if (!f) {
    Serial.println("SD: could not open log file.");
    return false;
  }
  f.println(line);
  f.close();
  return true;
}

// print an SD file to the serial monitor, since you can't open it in wokwi
void dumpLogToSerial(const char *path) {
  if (!sdReady) return;
  File f = SD.open(path, FILE_READ);
  if (!f) {
    Serial.printf("SD: could not open %s\n", path);
    return;
  }
  Serial.printf("----- %s -----\n", path);
  while (f.available()) Serial.write(f.read());
  Serial.println("------------------------");
  f.close();
}

// Sensor Failure Monitor

#define ENABLE_FAULT_HOOK 1  // 1 = Serial Monitor test commands active, 0 = off

constexpr unsigned long SENSOR_TIMEOUT_MS = 1000;
constexpr unsigned long MONITOR_TICK_MS = 50;
constexpr unsigned long BLINK_PERIOD_MS = 500;  // yellow: 250 ms on, 250 ms off
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t BMP_ADDR = 0x77;


const char *const SENSOR_NAMES[SENSOR_COUNT] = {"IMU", "BARO", "NTC1", "NTC2"};

bool sensorFailed[SENSOR_COUNT] = {};
bool forcedSilent[SENSOR_COUNT] = {};  // set by the test hook
unsigned long lastResponseMs[SENSOR_COUNT] = {};

// Demo: Goes through the green, yellow, and red states of each sensor. Includes priority override
// While the demo runs, the sensor inputs are replaced at the lowest level. Everything after is the normal code. 
// The real readings are passed through outside the demo
constexpr int32_t DEMO_PRESSURE_UP_PA_PER_SAMPLE = 2000;    // 20 hPa/sample is ~850-1300 m/s of descent, below the 2000 m/s warning
constexpr int32_t DEMO_PRESSURE_DOWN_PA_PER_SAMPLE = 3000;  // pressure falling is a climb, so it can move fast
 
bool demoRunning = false;
int demoAdc[2] = {-1, -1};         // fake ADC counts for NTC1 / NTC2, -1 = read the real pin
bool demoImuOn = false;
float demoTiltG = 0;               // fake accelX in g (accelZ stays 1 g), gives pitch
float demoGyroDps = 0;             // fake gyro X rate
int32_t demoPressurePa = -1;       // fake pressure, -1 = read the real sensor
int32_t demoPressureTargetPa = 101325;
bool demoPressureJump = false;     // true = reach the target in one sample
bool demoPressureRelease = false;  // true = ease back to the real reading, then stop faking
int32_t demoRealPressurePa = 0;    // last real reading
 
int readAdc(int pin) {
  if (pin == NTC1_PIN && demoAdc[0] >= 0) return demoAdc[0];
  if (pin == NTC2_PIN && demoAdc[1] >= 0) return demoAdc[1];
  return analogRead(pin);
}
 
// inverse of the conversion in readNtcC(): the ADC count that reads as this temperature
int adcForTempC(float c) {
  const float x = expf(NTC_BETA * (1.0f / (c + 273.15f) - 1.0f / 298.15f));
  return (int)(4095.0f * x / (1.0f + x) + 0.5f);
}
 
void demoOverrideImu(sensors_event_t &accel, sensors_event_t &gyro) {
  if (!demoImuOn) return;
  accel.acceleration.x = demoTiltG * MPS2_PER_G;
  accel.acceleration.y = 0;
  accel.acceleration.z = MPS2_PER_G;
  gyro.gyro.x = demoGyroDps * PI / 180.0f;
  gyro.gyro.y = 0;
}
 
// Pressure is eased toward its target so that only the "dive" step looks like a dive
// Fast pressure rise is a fast descent, would trip the descent alarm
int32_t demoPressure(int32_t realPa) {
  demoRealPressurePa = realPa;
  if (demoPressurePa < 0) return realPa;  // demo off: real sensor
  if (demoPressureRelease) demoPressureTargetPa = realPa;
  if (demoPressureJump) {
    demoPressurePa = demoPressureTargetPa;
    demoPressureJump = false;
  } else if (demoPressurePa < demoPressureTargetPa) {
    demoPressurePa += DEMO_PRESSURE_UP_PA_PER_SAMPLE;
    if (demoPressurePa > demoPressureTargetPa) demoPressurePa = demoPressureTargetPa;
  } else if (demoPressurePa > demoPressureTargetPa) {
    demoPressurePa -= DEMO_PRESSURE_DOWN_PA_PER_SAMPLE;
    if (demoPressurePa < demoPressureTargetPa) demoPressurePa = demoPressureTargetPa;
  }
  if (demoPressureRelease && demoPressurePa == realPa) {
    demoPressurePa = -1;
    demoPressureRelease = false;
    return realPa;
  }
  return demoPressurePa;
}

bool anySensorFailed() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorFailed[i]) return true;
  }
  return false;
}

bool i2cAcks(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool ntcResponds(int pin) {
  const int adc = readAdc(pin);
  return adc > 0 && adc < 4095;
}

bool sensorResponds(SensorId id) {
  if (forcedSilent[id]) return false;
  switch (id) {
    case SENSOR_IMU:  return i2cAcks(MPU_ADDR);
    case SENSOR_BARO: return i2cAcks(BMP_ADDR);
    case SENSOR_NTC1: return ntcResponds(NTC1_PIN);
    default:          return ntcResponds(NTC2_PIN);
  }
}

// Use a broad measurement range for demo.
void configureImu() {
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
}

// read NTC and return degrees celsius
float readNtcC(int pin) {
  const int adc = readAdc(pin);
  if (adc <= 0 || adc >= 4095) return NAN;
  return 1.0f / (logf(1.0f / (4095.0f / adc - 1.0f)) / NTC_BETA + 1.0f / 298.15f) - 273.15f;
}

// Restore settings.
bool reinitSensor(SensorId id) {
  if (id == SENSOR_IMU) {
    if (!mpu.begin(MPU_ADDR, &Wire)) return false;
    configureImu();
  } else if (id == SENSOR_BARO) {
    if (!bmp.begin(BMP085_ULTRAHIGHRES, &Wire)) return false;
  }
  return true;
}


void initSensorMonitor() {
  const unsigned long now = millis();
  for (int i = 0; i < SENSOR_COUNT; i++) lastResponseMs[i] = now;
}

// Declares and clears failures.
void updateSensorHealth() {
  const unsigned long now = millis();
  for (int i = 0; i < SENSOR_COUNT; i++) {
    const SensorId id = (SensorId)i;
    const bool answered = sensorResponds(id);
    if (sensorFailed[i]) {
      if (answered && reinitSensor(id)) {
        sensorFailed[i] = false;
        lastResponseMs[i] = now;
        Serial.printf("SENSOR %s: responding again, failure cleared @ %lu ms\n", SENSOR_NAMES[i], now);
      }
    } else if (answered) {
      lastResponseMs[i] = now;
    } else if (now - lastResponseMs[i] > SENSOR_TIMEOUT_MS) {
      sensorFailed[i] = true;
      Serial.printf("SENSOR FAILED %s: no response for %lu ms\n",
                    SENSOR_NAMES[i], now - lastResponseMs[i]);
    }
  }
}

void reportFailures() {
  if (!anySensorFailed()) return;
  Serial.print("SENSOR FAILED:");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorFailed[i]) {
      Serial.print(' ');
      Serial.print(SENSOR_NAMES[i]);
    }
  }
  Serial.println(" Check sensor.");
}

// Critical response from working sensor has priority over failed sensor.
void drawStatus(Severity severity) {
  if (latched) severity = CRITICAL; //a critical status sticks until reset
  if (severity == CRITICAL || !anySensorFailed()) {
    setLeds(severity);
    return;
  }
  digitalWrite(GREEN_LED_PIN, LOW);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(YELLOW_LED_PIN, (millis() % BLINK_PERIOD_MS) < (BLINK_PERIOD_MS / 2) ? HIGH : LOW);
}

#if ENABLE_FAULT_HOOK
// Demo: 'd' walks through every sensor's states one by one, 'x' stops it
// Per sensor: GREEN, YELLOW, RED (latches, buzzer, crash dump), then back to normal + unlatch.
// Last section shows a sensor disconnect being overriden by a "real" CRITICAL state
// While it runs the real Wokwi controls are ignored; crash.csv is still saved but not printed.
enum DemoAction { DEMO_NTC1, DEMO_NTC2, DEMO_TILT, DEMO_GYRO, DEMO_BARO_HPA, DEMO_BARO_JUMP_HPA,
                  DEMO_DISCONNECT, DEMO_RESET_UNLATCH };
struct DemoStep {
  const char *label;
  DemoAction action;
  float value;           // C, g, dps, hPa or sensor number, depending on the action
  unsigned long holdMs;  // how long to stay in this state
};
const DemoStep DEMO_STEPS[] = {
  {"NTC1 25 C: expect GREEN",                                   DEMO_NTC1, 25, 3000},
  {"NTC1 65 C (warn >= 60): expect steady YELLOW",              DEMO_NTC1, 65, 3000},
  {"NTC1 80 C (critical >= 75): expect RED, buzzer, latch",     DEMO_NTC1, 80, 4000},
  {"NTC1 back to normal + unlatch: expect GREEN",               DEMO_RESET_UNLATCH, 0, 3000},
  {"NTC2 25 C: expect GREEN",                                   DEMO_NTC2, 25, 3000},
  {"NTC2 65 C (warn >= 60): expect steady YELLOW",              DEMO_NTC2, 65, 3000},
  {"NTC2 80 C (critical >= 75): expect RED, buzzer, latch",     DEMO_NTC2, 80, 4000},
  {"NTC2 back to normal + unlatch: expect GREEN",               DEMO_RESET_UNLATCH, 0, 3000},
  {"IMU level: expect GREEN",                                   DEMO_TILT, 0, 3000},
  {"IMU tilt ~22 deg (warn >= 20): expect steady YELLOW",       DEMO_TILT, 0.40f, 3000},
  {"IMU tilt ~37 deg (critical >= 35): expect RED, latch",      DEMO_TILT, 0.75f, 4000},
  {"IMU back to level + unlatch: expect GREEN",                 DEMO_RESET_UNLATCH, 0, 3000},
  {"IMU gyro 80 dps (warn >= 60): expect steady YELLOW",        DEMO_GYRO, 80, 3000},
  {"IMU gyro 150 dps (critical >= 120): expect RED, latch",     DEMO_GYRO, 150, 4000},
  {"IMU back to still + unlatch: expect GREEN",                 DEMO_RESET_UNLATCH, 0, 3000},
  {"BARO 1013 hPa: expect GREEN",                               DEMO_BARO_HPA, 1013.25f, 3000},
  {"BARO 650 hPa, ~3590 m (warn >= 3000 m): expect YELLOW",     DEMO_BARO_HPA, 650, 5000},
  {"BARO 650 -> 1013 hPa in one sample = ~18000 m/s descent (critical >= 5000): expect RED, latch",
                                                                DEMO_BARO_JUMP_HPA, 1013.25f, 4000},
  {"BARO already back at 1013 hPa + unlatch: expect GREEN",     DEMO_RESET_UNLATCH, 0, 3000},
  {"FAILURE: NTC1 disconnected: expect BLINKING yellow after ~1 s",
                                                                DEMO_DISCONNECT, (float)SENSOR_NTC1, 3500},
  {"NTC1 still disconnected, NTC2 80 C: expect RED overrides the blinking, latch",
                                                                DEMO_NTC2, 80, 4500},
  {"CLEAN UP: NTC1 reconnected, NTC2 normal, unlatch: expect GREEN",
                                                                DEMO_RESET_UNLATCH, 0, 3000},
};
constexpr int DEMO_STEP_COUNT = sizeof(DEMO_STEPS) / sizeof(DEMO_STEPS[0]);
 
int demoIndex = -1;            // current step, -1 = not started
unsigned long demoStepMs = 0;  // when the current step's hold time began
bool demoStepActive = false;   // false = waiting for the SD dump to finish before unlatching
 
// every simulated input at its normal value, every sensor connected
void demoBaseline() {
  demoAdc[0] = adcForTempC(25.0f);
  demoAdc[1] = adcForTempC(25.0f);
  demoImuOn = true;
  demoTiltG = 0;
  demoGyroDps = 0;
  demoPressureTargetPa = 101325;
  for (int i = 0; i < SENSOR_COUNT; i++) forcedSilent[i] = false;
}
 
void demoStart() {
  if (demoRunning) {
    Serial.println("DEMO: already running (x = stop)");
    return;
  }
  if (dumpInProgress) {
    Serial.println("DEMO: SD dump in progress, try again");
    return;
  }
  if (latched) unlatchCritical();
  demoBaseline();
  demoPressurePa = demoRealPressurePa > 0 ? demoRealPressurePa : 101325;  // start at the real reading
  demoPressureJump = false;
  demoPressureRelease = false;
  demoIndex = -1;
  demoStepActive = false;
  demoRunning = true;
  Serial.printf("\nDEMO started: %d steps, about 85 s. Wokwi controls are ignored until it ends. x = stop.\n",
                DEMO_STEP_COUNT);
}
 
void demoStop(const char *why) {
  demoRunning = false;
  demoAdc[0] = -1;
  demoAdc[1] = -1;
  demoImuOn = false;
  for (int i = 0; i < SENSOR_COUNT; i++) forcedSilent[i] = false;
  demoPressureRelease = true;  // pressure eases back to the real reading, so no fake dive
  Serial.printf("DEMO %s. Inputs released, Wokwi controls are live again.\n", why);
  if (latched) Serial.println("DEMO: still latched, type u to clear");
}
 
// Called every ~50 ms from handleFaultCommands(), also while latched.
void demoTick() {
  if (!demoRunning) return;
  const unsigned long now = millis();
 
  if (demoIndex >= 0 && !demoStepActive) {  // unlatch step: wait for the SD dump to finish
    if (!dumpInProgress) {
      unlatchCritical();
      if (!latched) {
        demoStepActive = true;
        demoStepMs = now;
      }
    }
    return;
  }
  if (demoIndex >= 0 && now - demoStepMs < DEMO_STEPS[demoIndex].holdMs) return;  // still holding
 
  demoIndex++;
  if (demoIndex >= DEMO_STEP_COUNT) {
    demoStop("complete");
    return;
  }
  const DemoStep &s = DEMO_STEPS[demoIndex];
  Serial.printf("\nDEMO [%d/%d] %s\n", demoIndex + 1, DEMO_STEP_COUNT, s.label);
  demoStepActive = true;
  demoStepMs = now;
  switch (s.action) {
    case DEMO_NTC1:           demoAdc[0] = adcForTempC(s.value); break;
    case DEMO_NTC2:           demoAdc[1] = adcForTempC(s.value); break;
    case DEMO_TILT:           demoTiltG = s.value; break;
    case DEMO_GYRO:           demoGyroDps = s.value; break;
    case DEMO_BARO_HPA:       demoPressureTargetPa = (int32_t)(s.value * 100.0f); break;
    case DEMO_BARO_JUMP_HPA:  demoPressureTargetPa = (int32_t)(s.value * 100.0f); demoPressureJump = true; break;
    case DEMO_DISCONNECT:     forcedSilent[(int)s.value] = true; break;
    case DEMO_RESET_UNLATCH:
      demoBaseline();                       // normal values first, so it cannot re-latch
      if (latched) demoStepActive = false;  // the unlatch happens once the dump is done
      break;
  }
}
 
// TEST HOOK. In the Serial Monitor type one letter and press Enter.
//   i = IMU   b = barometer   1 = NTC1   2 = NTC2   (each one toggles: stop "responding")
//   r = restore all     u = unlatch CRITICAL
//   d = start the demo  x = stop the demo
void handleFaultCommands() {
  demoTick();
  while (Serial.available()) {
    const char c = tolower(Serial.read());
    int idx = -1;
    if (c == 'i') idx = SENSOR_IMU;
    else if (c == 'b') idx = SENSOR_BARO;
    else if (c == '1') idx = SENSOR_NTC1;
    else if (c == '2') idx = SENSOR_NTC2;

    if (idx >= 0) {
      forcedSilent[idx] = !forcedSilent[idx];
      Serial.printf("TEST HOOK: %s %s\n", SENSOR_NAMES[idx], forcedSilent[idx] ? "silenced" : "restored");
    } else if (c == 'r') {
      for (int i = 0; i < SENSOR_COUNT; i++) forcedSilent[i] = false;
      Serial.println("TEST HOOK: all sensors restored");
    } else if (c == 'u') {
      unlatchCritical();
    } else if (c == 'd') {
      demoStart();
    } else if (c == 'x') {
      if (demoRunning) demoStop("stopped");
    }
  }
}
#else
void handleFaultCommands() {}
#endif

// Replaces delay(): waits totalMs while the monitor and the status LED keep running.
void waitAndMonitor(unsigned long totalMs, Severity severity) {
  const unsigned long start = millis();
  while (millis() - start < totalMs) {
    handleFaultCommands();
    updateSensorHealth();
    drawStatus(severity);
    delay(MONITOR_TICK_MS);
  }
}

// one set of everything loop() calculates
struct Sample {
  uint32_t timeMs;
  float rollDeg, pitchDeg;
  float gyroXDps, gyroYDps;
  float engine1C, engine2C;
  float altitudeM, descentMps;
  uint8_t severity;
  uint8_t failedMask;  // bit set = sensor failed: bit0 IMU, bit1 BARO, bit2 NTC1, bit3 NTC2
};

Sample flightBuffer[BUFFER_SAMPLES];
int bufferHead = 0;   // slot the next sample goes into
int bufferCount = 0;  // how many slots hold real data (max BUFFER_SAMPLES)

portMUX_TYPE bufferLock = portMUX_INITIALIZER_UNLOCKED; //create lock with FreeRTOS

// store one sample, overwriting the oldest once the buffer is full
// does nothing once latched, so the pre-crash history is frozen
void recordSample(float rollDeg, float pitchDeg, float gyroXDps, float gyroYDps,
                  float engine1C, float engine2C, float altitudeM, float descentMps,
                  Severity severity) {
  Sample s; //create a sample with the given values
  s.timeMs = millis();
  s.rollDeg = rollDeg;
  s.pitchDeg = pitchDeg;
  s.gyroXDps = gyroXDps;
  s.gyroYDps = gyroYDps;
  s.engine1C = engine1C;
  s.engine2C = engine2C;
  s.altitudeM = altitudeM;
  s.descentMps = descentMps;
  s.severity = (uint8_t)severity;
  s.failedMask = 0; //used to see which sensors failed, set below
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorFailed[i]) s.failedMask |= (1 << i);
  }

  portENTER_CRITICAL(&bufferLock); //enter critical section using FreeRTOS - nothing can interrupt during sample store
  if (!latched) { //if running, record data to the current buffer place and move up one
    flightBuffer[bufferHead] = s;
    bufferHead = (bufferHead + 1) % BUFFER_SAMPLES;
    if (bufferCount < BUFFER_SAMPLES) bufferCount++;
  }
  portEXIT_CRITICAL(&bufferLock);
}

// critical mode latch + crash writer section
TaskHandle_t writerTask = nullptr; // set in setup() when the task is created
const char *volatile triggerReason = ""; // why CRITICAL latched
volatile uint32_t triggerMs = 0; // time it went critical (or specifically when it latched)

// latch CRITICAL from loop
void triggerCritical(const char *reason) {
  bool firstTrigger = false; //only the first call should wake the writer
  portENTER_CRITICAL(&bufferLock);
  if (!latched) {
    latched = true;
    triggerReason = reason;
    triggerMs = millis();
    firstTrigger = true;
  }
  portEXIT_CRITICAL(&bufferLock);
  if (firstTrigger && writerTask) xTaskNotifyGive(writerTask); //initiate the writer task
}

// panic button interrupt - works same as above
void IRAM_ATTR onPanicButton() {
  bool firstTrigger = false;
  portENTER_CRITICAL_ISR(&bufferLock);
  if (!latched) {
    latched = true;
    triggerReason = "PANIC BUTTON";
    triggerMs = millis();
    firstTrigger = true;
  }
  portEXIT_CRITICAL_ISR(&bufferLock);

  if (firstTrigger && writerTask) { //wake the writer; if it outranks the paused task, switch to it as soon as the ISR ends
    BaseType_t higherPriorityWoken = pdFALSE;
    vTaskNotifyGiveFromISR(writerTask, &higherPriorityWoken);
    if (higherPriorityWoken) portYIELD_FROM_ISR();
  }
}

// write frozen ram buffer to sd card as .csv, oldest sample first
// returns how long it took in microseconds
uint32_t writeCrashDump() {
  if (!sdReady) {
    Serial.println("SD not ready: crash data NOT saved");
    return 0;
  }
  const uint32_t startUs = micros(); //starting time

  // data cant change, but the lock makes sure any sample that is mid-storing upon call can finish
  portENTER_CRITICAL(&bufferLock);
  const int count = bufferCount;
  const int head = bufferHead;
  portEXIT_CRITICAL(&bufferLock);

  File f = SD.open(CRASH_PATH, FILE_WRITE);  // FILE_WRITE replaces any old crash.csv
  if (!f) {
    Serial.println("SD: could not open crash file");
    return 0;
  }

  //1st time prints- trigger reason, trigger time, samples, and failed bit reference
  f.printf("# CRASH: %s @ %lu ms, %d samples, failed bits: 1=IMU 2=BARO 4=NTC1 8=NTC2\n",
           triggerReason, (unsigned long)triggerMs, count);
  //1st time prints- header column for data below
  f.println("time_ms,roll_deg,pitch_deg,gyro_x_dps,gyro_y_dps,engine1_c,engine2_c,"
            "altitude_m,descent_mps,severity,failed");

  //save each reading from the ram buffer
  for (int i = 0; i < count; i++) {
    const Sample &s = flightBuffer[(head - count + i + BUFFER_SAMPLES) % BUFFER_SAMPLES];
    f.printf("%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%s,%u\n",
             (unsigned long)s.timeMs, s.rollDeg, s.pitchDeg, s.gyroXDps, s.gyroYDps,
             s.engine1C, s.engine2C, s.altitudeM, s.descentMps,
             severityName((Severity)s.severity), s.failedMask);
  }

  //push to sd card, close the file, and return time taken
  f.flush();
  f.close();
  return micros() - startUs;
}

// sleeps until CRITICAL latches, then handles the crash response.
void crashWriterTask(void *param) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  //sleep here until notified
    dumpInProgress = true;  // first: block 'u' until the dump is finished

    setLeds(CRITICAL);  //red immediately goes on
    tone(BUZZER_PIN, BUZZER_FREQ_HZ); //alarm buzzes

    const uint32_t writeUs = writeCrashDump();
    const unsigned long savedAtMs = millis();

    char line[96];
    snprintf(line, sizeof(line), "CRITICAL: %s @ %lu ms", triggerReason, (unsigned long)triggerMs);
    appendLine(line);  // note the crash in blackbox.txt

    dumpInProgress = false;

    Serial.printf("\n*** CRITICAL LATCHED: %s @ %lu ms | %d samples ***\n",
                  triggerReason, (unsigned long)triggerMs, bufferCount);
    Serial.printf("*** SD write: %.1f ms | trigger-to-saved: %lu ms ***\n",
                  writeUs / 1000.0f, savedAtMs - (unsigned long)triggerMs);

    if (PRINT_CRASH_TO_SERIAL && !demoRunning) dumpLogToSerial(CRASH_PATH);
  }
}

// debug command to unlatch, to avoid restarting on every critical
void unlatchCritical() {
  if (dumpInProgress) { // ignore command if dumping to SD card to avoid corruption
    Serial.println("TEST HOOK: SD dump in progress, try again");
    return;
  }
  portENTER_CRITICAL(&bufferLock);
  latched = false;
  triggerReason = "";
  bufferHead = 0;   // empty the buffer so the next crash holds only new data
  bufferCount = 0;
  portEXIT_CRITICAL(&bufferLock);
  noTone(BUZZER_PIN);  // clear buzzer
  Serial.println("TEST HOOK: latch cleared, buffer emptied, recording resumed");
}

void setup() {
  Serial.begin(115200);
  Serial.print("Test Begin");
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(YELLOW_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  setLeds(NORMAL);
  initSensorMonitor();

  Wire.begin(SDA_PIN, SCL_PIN);
  // Missing sensor is now treated as FAILED and the monitor retries it.
  if (!mpu.begin(0x68, &Wire)) {
    Serial.println("MPU6050 not found. Check I2C wiring.");
    sensorFailed[SENSOR_IMU] = true;
  }
  if (!bmp.begin(BMP085_ULTRAHIGHRES, &Wire)) {
    Serial.println("BMP180 not found. Check I2C wiring.");
    sensorFailed[SENSOR_BARO] = true;
  }

  if (!sensorFailed[SENSOR_IMU]) configureImu();
  Serial.println("MPU6050 ready. Change each temp in controls to test engine temp alerts.");
  Serial.println("Thresholds: tilt 20/35 deg; X/Y gyro 60/120 deg/s.");
  Serial.println("BMP180 ready. Change pressure in controls to test altitude and descent alerts.");
  Serial.println("Thresholds: altitude 3000 m; descent 2000/5000 mps.");
  sdReady = initSD();
  appendLine("BOOT: black box started");
  dumpLogToSerial(LOG_PATH);
  Serial.printf("Free heap: %u, largest block: %u\n", ESP.getFreeHeap(), ESP.getMaxAllocHeap());

  xTaskCreatePinnedToCore(crashWriterTask, "crashWriter", 8192, nullptr, 2, &writerTask, 1);
  pinMode(PANIC_BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PANIC_BUTTON_PIN), onPanicButton, FALLING);
}

void loop() {
    if (latched) {               // frozen: hold red, skip reading/printing
    handleFaultCommands();
    drawStatus(CRITICAL);
    delay(SAMPLE_PERIOD_MS);
    return;
  }

  static unsigned long nextSampleMs = millis();
  static unsigned long lastPrintMs = 0;
  const bool printNow = (millis() - lastPrintMs >= PRINT_PERIOD_MS);
  if (printNow) lastPrintMs = millis();

  sensors_event_t accel{}, gyro{}, temperature{};  // zeroed: a failed IMU reads 0, not garbage
  if (!sensorFailed[SENSOR_IMU]) mpu.getEvent(&accel, &gyro, &temperature);
  demoOverrideImu(accel, gyro);

  const float axG = accel.acceleration.x / MPS2_PER_G;
  const float ayG = accel.acceleration.y / MPS2_PER_G;
  const float azG = accel.acceleration.z / MPS2_PER_G;

  // Accelerometer-based attitude estimate (most useful when gravity dominates
  // measured acceleration). MPU6050 gyro events are reported in rad/s.
  const float rollDeg = atan2f(ayG, azG) * 180.0f / PI;
  const float pitchDeg = atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * 180.0f / PI;
  const float gyroXDps = gyro.gyro.x * 180.0f / PI;
  const float gyroYDps = gyro.gyro.y * 180.0f / PI;

  const Severity tiltSeverity = imuSeverityFor(rollDeg, pitchDeg, gyroXDps, gyroYDps);

  if (printNow) {
    Serial.printf("Roll:%4.1f deg | Pitch:%4.1f deg | Gyro X/Y:%4.1f / %3.1f deg/s | %s\n",
                  rollDeg, pitchDeg, gyroXDps, gyroYDps, severityName(tiltSeverity));
  }


  //reading and printing engine temps
  const float engine1C = readNtcC(NTC1_PIN);
  const float engine2C = readNtcC(NTC2_PIN);
  const Severity engineSeverity = engineSeverityFor(engine1C, engine2C);
  if (printNow) {
    Serial.printf("Engine1:%5.1f C | Engine2:%5.1f C | %s\n",
                  engine1C, engine2C, severityName(engineSeverity));
  }


  // Read barometric pressure and estimate altitude using standard sea-level
  // pressure. The pressure change over elapsed time gives descent speed.
  // A failed barometer is not read.
  const bool baroOk = !sensorFailed[SENSOR_BARO];
  const int32_t pressurePa = baroOk ? demoPressure(bmp.readPressure()) : 0;
  const float barometerTempC = baroOk ? bmp.readTemperature() : NAN;
  const float altitudeM = baroOk ? 44330.0f * (1.0f - powf((float)pressurePa / SEA_LEVEL_PA, 0.1903f)) : NAN;
  const unsigned long nowMs = millis();
  float descentMps = NAN;
  if (!isnan(previousAltitudeM) && nowMs > previousBarometerMs) {
    const float elapsedSeconds = (nowMs - previousBarometerMs) / 1000.0f;
    descentMps = (previousAltitudeM - altitudeM) / elapsedSeconds;
  }
  previousAltitudeM = altitudeM;
  previousBarometerMs = nowMs;

  const Severity barometerSeverity = barometerSeverityFor(altitudeM, descentMps);
  if (printNow) {
    Serial.printf("Barometer: %ld Pa | %5.1f C | Alt:%6.1f m | Descent:%6.1f m/s | %s\n",
                  (long)pressurePa, barometerTempC, altitudeM, descentMps,
                  severityName(barometerSeverity));

    Serial.printf("\n");
  }
  //take out the worst severity out of given parts
  // ignoring sensors flagged as failed
  const bool ntc1Bad = sensorFailed[SENSOR_NTC1];
  const bool ntc2Bad = sensorFailed[SENSOR_NTC2];
  const Severity tiltEff = sensorFailed[SENSOR_IMU] ? NORMAL : tiltSeverity;
  const Severity baroEff = sensorFailed[SENSOR_BARO] ? NORMAL : barometerSeverity;
  const Severity engineEff = (ntc1Bad && ntc2Bad) ? NORMAL
      : engineSeverityFor(ntc1Bad ? engine2C : engine1C, ntc2Bad ? engine1C : engine2C);
  const Severity severity = (Severity)max(max((int)tiltEff, (int)engineEff), (int)baroEff);
  recordSample(rollDeg, pitchDeg, gyroXDps, gyroYDps, engine1C, engine2C, altitudeM, 
                descentMps, severity);
  
  if (severity == CRITICAL) { triggerCritical(tiltEff == CRITICAL ? "TILT/GYRO" : 
                              engineEff == CRITICAL ? "ENGINE TEMP" : "DESCENT RATE");
  }
  
  if (printNow) reportFailures();
  drawStatus(severity);

  // wait out the rest of this 200 ms slot (replaced direct waitAndMonitor(2000, severity))
  nextSampleMs += SAMPLE_PERIOD_MS;
  const long remainingMs = (long)(nextSampleMs - millis());
  if (remainingMs > 0) {
    waitAndMonitor((unsigned long)remainingMs, severity);
  } else {
    nextSampleMs = millis();  // fell behind: restart the schedule instead of rushing to catch up
  }
}