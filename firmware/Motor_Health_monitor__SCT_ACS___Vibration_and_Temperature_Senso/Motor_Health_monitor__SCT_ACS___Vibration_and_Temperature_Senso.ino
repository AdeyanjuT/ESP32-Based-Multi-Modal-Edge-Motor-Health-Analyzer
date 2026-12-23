#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>
#include <math.h>

#ifndef ILI9341_ORANGE
#define ILI9341_ORANGE 0xFD20
#endif

// ==================== PIN DEFINITIONS ====================
const int BUTTON_PIN      = 16;  // Short = Cycle View | 3s Hold = Learn Normal Motor | Hold at Boot = Clear NVS
const int LED_GREEN_PIN   = 33;
const int LED_AMBER_PIN   = 25;
const int LED_RED_PIN     = 26;
const int BUZZER_PIN      = 32;
const int ACS_PIN         = 36;  // ADC1 (VP / GPIO 36): ACS712 OUT after 10k/20k divider
const int ONE_WIRE_BUS    = 4;

// Shared I2C Bus (MPU-6050 + ADS1115; SCT-013 is on ADS1115 A0)
const int I2C_SDA_PIN     = 21;
const int I2C_SCL_PIN     = 22;

// ADS1115 Configuration (ADD -> GND = 0x48; SCT-013 on A0)
const uint8_t ADS_ADDR    = 0x48;
const uint8_t ADS_SCT_CH  = 0;

// TFT Pins (RST tied to 3V3)
#define TFT_CS   5
#define TFT_DC   14
#define TFT_RST  -1

// ==================== ELECTRICAL & SAMPLING CONSTANTS ====================
const float V_REF = 3.3f;
const float ADC_MAX_VAL = 4095.0f;

const adsGain_t ADS_GAIN = GAIN_ONE;
const float ACS_DIVIDER_GAIN = 3.0f / 2.0f;
const float ACS_SENSITIVITY_V_PER_A = 0.0687f;

const float SCT_CALIBRATION_FACTOR = 11.16f;
const float WIRE_LOOPS = 3.0f;

const float NOMINAL_AC_MAINS_V = 230.0f;

const int SAMPLE_COUNT = 256;
const float SAMPLE_PERIOD_US = 400.0f;
const int ADS_SAMPLE_COUNT = 64;
const unsigned long SERIAL_PRINT_INTERVAL_MS = 500;

// ==================== LOW-CURRENT (~0.30A) & ZERO-NOISE THRESHOLDS ====================
const float ACS_IDLE_FLOOR_A        = 0.26f;  // Suppresses ESP32 ADC idle noise on GPIO 36
const float ACS_TRUST_MIN_A         = 0.35f;  // ACS joins averaging once clearly above ADC noise floor
const float SCT_IDLE_FLOOR_A        = 0.08f;  // Suppresses ADS1115 idle noise on A0 (0V stays 0A, not disconnected)
const float ACTIVE_CURRENT_MIN_A    = 0.20f;  // Supports motors drawing as low as ~0.30A
const float WAVEFORM_EVAL_MIN_AMPS  = 0.25f;  // Evaluates CF/THD down to 0.25A for small motors
const float MOTOR_OFF_VIB_G         = 0.08f;  // Below this vibration -> 0.00G and vibHealth = N/A
const int   STATE_DEBOUNCE_COUNT    = 5;      // 5 consecutive cycles required to latch state
const int   CAL_STABILITY_SAMPLES   = 8;

// Theoretical nominal references before motor baseline is learned
const float THEORETICAL_CF_NOM      = 1.41f;
const float THEORETICAL_THD_NOM     = 5.0f;
const float THEORETICAL_VIB_NOM     = 0.05f;
const float THEORETICAL_TEMP_NOM    = 35.0f;

// Current & sensor agreement rules (scaled safely for low-current ~0.30A motors)
const float RMS_WARN_RATIO          = 1.30f;
const float RMS_FAULT_RATIO         = 1.75f;
const float RMS_MIN_DELTA_WARN_A    = 0.12f;
const float RMS_MIN_DELTA_FAULT_A   = 0.25f;
const float RMS_ABS_FAULT_AMPS      = 25.0f;
const float DUAL_SENSOR_MAX_DIFF_FRAC = 0.35f;

// Waveform distortion thresholds (CF & THD) - tuned so small-motor magnetizing harmonics don't false-trip
const float CF_WARN_HIGH            = 2.90f;
const float CF_FAULT_HIGH           = 4.20f;
const float CF_FAULT_LOW            = 0.70f;
const float THD_WARN_PCT            = 25.0f;
const float THD_FAULT_PCT           = 50.0f;

// Mechanical vibration (balance) & thermal thresholds
const float VIB_WARN_G              = 0.35f;
const float VIB_FAULT_G             = 0.80f;
const float VIB_WARN_RATIO          = 1.80f;
const float VIB_FAULT_RATIO         = 3.20f;

const float TEMP_WARN_C             = 65.0f;
const float TEMP_FAULT_C            = 80.0f;
const float TEMP_DELTA_WARN_C       = 15.0f;
const float TEMP_DELTA_FAULT_C      = 30.0f;

// Pre-calibration healthy gating bounds (allows ~0.30A motors to be learned)
const float SENSOR_BIAS_MIN_V       = 1.50f;
const float SENSOR_BIAS_MAX_V       = 3.50f;
const float MAX_CAL_RMS_DRIFT_A     = 0.25f;
const float MAX_CAL_VIB_DRIFT_G     = 0.12f;
const float MAX_CAL_CF_HIGH         = 3.20f;
const float MAX_CAL_THD_PCT         = 35.0f;
const float MAX_CAL_VIB_G           = 0.35f;
const float MAX_CAL_TEMP_C          = 65.0f;

// ==================== TYPES & ENUMS ====================
enum DisplayMode {
  VIEW_OVERVIEW  = 0,
  VIEW_ACS_WAVE  = 1,
  VIEW_SCT_WAVE  = 2,
  VIEW_VIBRATION = 3,
  VIEW_TEMP      = 4
};

enum MetricHealth {
  M_OK = 0,
  M_WARN,
  M_FAULT,
  M_NA
};

enum MotorState {
  STATE_OFF = 0,
  STATE_HEALTHY,
  STATE_WARNING,
  STATE_BALANCE_FAULT,
  STATE_FAULTY
};

struct MotorBaseline {
  bool calibrated;
  float sensorBiasVolts;
  float nominalRMS;
  float nominalCF;
  float nominalTHD;
  float nominalVibG;
  float nominalTempC;
};

struct TelemetrySnapshot {
  float rms;            // ACS712 RMS current (A)
  float sctRms;         // SCT-013 clamp RMS current (A)
  float effRms;         // Joint current from SCT and/or ACS (A)
  bool acsActive;
  bool sctActive;
  bool sensorMismatch;
  float adsBiasV;
  int16_t adsMinRaw;
  int16_t adsMaxRaw;
  float crestFactor;
  float thdPct;
  float vibG;
  float tempC;
  float apparentVA;
  float avgSensorBiasV;
  float avgPinBiasV;
  int minAdc;
  int maxAdc;
  bool mpuOk;
  bool adsOk;
  bool tempOk;
  MetricHealth rmsHealth;
  MetricHealth cfHealth;
  MetricHealth thdHealth;
  MetricHealth vibHealth;
  MetricHealth tempHealth;
  MotorState overallState;
};

// ==================== OBJECTS & GLOBALS ====================
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
Adafruit_MPU6050 mpu;
Adafruit_ADS1115 ads;
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);
Preferences prefs;

TaskHandle_t SamplingTaskHandle = NULL;
TaskHandle_t ManagementTaskHandle = NULL;
portMUX_TYPE dataMutex = portMUX_INITIALIZER_UNLOCKED;

volatile DisplayMode currentDisplayMode = VIEW_OVERVIEW;

MotorBaseline baseline = {
  false,
  2.50f,
  0.00f,
  THEORETICAL_CF_NOM,
  THEORETICAL_THD_NOM,
  THEORETICAL_VIB_NOM,
  THEORETICAL_TEMP_NOM
};

volatile float g_rms = 0.0f;
volatile float g_sctRms = 0.0f;
volatile float g_adsBiasV = 1.65f;
volatile int16_t g_adsMinRaw = 0;
volatile int16_t g_adsMaxRaw = 0;
volatile float g_acsCf = THEORETICAL_CF_NOM;
volatile float g_sctCf = THEORETICAL_CF_NOM;
volatile float g_acsThd = THEORETICAL_THD_NOM;
volatile float g_sctThd = THEORETICAL_THD_NOM;
volatile float g_cf = THEORETICAL_CF_NOM;
volatile float g_thd = THEORETICAL_THD_NOM;
volatile float g_vib = 0.0f;
volatile float g_temp = 25.0f;
volatile float g_apparentVA = 0.0f;
volatile float g_sensorBiasV = 2.50f;
volatile float g_pinBiasV = 1.67f;
volatile int g_minAdc = 0;
volatile int g_maxAdc = 0;
volatile bool g_mpuConnected = false;
volatile bool g_adsConnected = false;
volatile bool g_tempValid = false;

const int GRAPH_LEN = 120;
float histRMS[GRAPH_LEN] = {0};
float histVib[GRAPH_LEN] = {0};
float histTemp[GRAPH_LEN] = {25.0f};
int histIndex = 0;

const int WAVE_LEN = 128;
float waveACS[WAVE_LEN] = {0};
float waveSCT[WAVE_LEN] = {0};

unsigned long statusBannerUntil = 0;
bool lastCalSuccess = false;
char calStatusMsg[40] = "";

// ==================== FORWARD DECLARATIONS ====================
void samplingTaskCode(void *pvParameters);
void managementTaskCode(void *pvParameters);
void scanI2C();
bool scanVibrationSensor(float &outVibG);
float measureSctRmsFromAds(float &outBiasV, int16_t &outMinRaw, int16_t &outMaxRaw,
                           bool &adsOk, float *outWave, int waveLen,
                           float &outSctCf, float &outSctThd);
void loadBaselineFromNVS();
void saveBaselineToNVS();
void clearBaselineInNVS();
void handleButtonPress();
void attemptMotorCalibration();
float estimateTHDFromSamples(const float *samples, int n, float rms, float samplePeriodUs);
float measureDynamicVibrationG();
float selectJointCurrent(float acsA, float sctA, bool adsOk,
                         bool &acsActive, bool &sctActive, bool &mismatch);
void computeJointCurrentMetrics(float acsA, float sctA, bool adsOk,
                                float acsCf, float sctCf, float acsThd, float sctThd,
                                float &outEffRms, float &outCf, float &outThd, float &outVA,
                                bool &acsActive, bool &sctActive, bool &mismatch);
MetricHealth evaluateVibrationHealth(float vibG, bool mpuOk, const MotorBaseline &baseCopy);
TelemetrySnapshot evaluateTelemetry();
void printSerialTelemetry(const TelemetrySnapshot &snap);
void updateIndicators(MotorState state);
void updateTFT(const TelemetrySnapshot &snap);
void drawOverviewScreen(const TelemetrySnapshot &snap);
void drawWaveformScreen(const char *title, const char *label, float rmsVal, MetricHealth health,
                        const float *wave, int waveLen, float maxAmps, uint16_t lineColor);
void drawGraphScreen(const char *title, const char *metricLabel, float val, const char *unit,
                     MetricHealth health, const float *series, float minScale, float maxScale, uint16_t lineColor);
const char* healthLabel(MetricHealth h);
uint16_t healthColor(MetricHealth h);
const char* stateLabel(MotorState s);
uint16_t stateColor(MotorState s);

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n[INIT] Joint SCT(ADS A0 0x48) + ACS(GPIO36) | Loops=%.1f Cal=%.2f | MinRunI=%.2fA\n",
                WIRE_LOOPS, SCT_CALIBRATION_FACTOR, ACTIVE_CURRENT_MIN_A);

  analogReadResolution(12);
  analogSetPinAttenuation(ACS_PIN, ADC_11db);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_AMBER_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ACS_PIN, INPUT);

  digitalWrite(LED_GREEN_PIN, LOW);
  digitalWrite(LED_AMBER_PIN, LOW);
  digitalWrite(LED_RED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  digitalWrite(LED_GREEN_PIN, HIGH); delay(250); digitalWrite(LED_GREEN_PIN, LOW);
  digitalWrite(LED_AMBER_PIN, HIGH); delay(250); digitalWrite(LED_AMBER_PIN, LOW);
  digitalWrite(LED_RED_PIN, HIGH);   delay(250); digitalWrite(LED_RED_PIN, LOW);

  // Hold D16 during power-on/reset to wipe any stale NVS calibration
  if (digitalRead(BUTTON_PIN) == LOW) {
    clearBaselineInNVS();
    Serial.println("[NVS] Cleared saved baseline (button held at boot).");
  }
  loadBaselineFromNVS();
  if (baseline.calibrated) {
    Serial.printf("[NVS] Loaded learned baseline: I=%.2fA CF=%.2f THD=%.1f%% Vib=%.2fG Temp=%.1fC\n",
                  baseline.nominalRMS, baseline.nominalCF, baseline.nominalTHD,
                  baseline.nominalVibG, baseline.nominalTempC);
  } else {
    Serial.println("[NVS] Using theoretical defaults (uncalibrated).");
  }

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  scanI2C();

  if (mpu.begin(0x68, &Wire) || mpu.begin(0x69, &Wire)) {
    g_mpuConnected = true;
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("[OK] MPU-6050 Initialized.");

    float bootVibG = 0.0f;
    if (scanVibrationSensor(bootVibG)) {
      g_vib = bootVibG;
      Serial.printf("[VIB SCAN] Initial dynamic vibration = %.3f G\n", bootVibG);
    }
  } else {
    g_mpuConnected = false;
    Serial.println("[WARN] MPU-6050 not found -> Vibration marked N/A.");
  }

  if (ads.begin(ADS_ADDR, &Wire)) {
    g_adsConnected = true;
    ads.setGain(ADS_GAIN);
    ads.setDataRate(RATE_ADS1115_860SPS);
    Serial.printf("[OK] ADS1115 Initialized at 0x%02X (SCT on A%u).\n", ADS_ADDR, ADS_SCT_CH);
  } else {
    g_adsConnected = false;
    Serial.printf("[WARN] ADS1115 not found at 0x%02X.\n", ADS_ADDR);
  }

  sensors.begin();
  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();

  tft.begin(10000000);
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_CYAN);
  tft.setTextSize(2);
  tft.setCursor(10, 8);
  tft.print("MOTOR MONITOR");

  updateTFT(evaluateTelemetry());

  xTaskCreatePinnedToCore(samplingTaskCode, "SamplingTask", 6144, NULL, 2, &SamplingTaskHandle, 1);
  xTaskCreatePinnedToCore(managementTaskCode, "ManagementTask", 8192, NULL, 1, &ManagementTaskHandle, 0);
}

void loop() {
  vTaskDelete(NULL);
}

// ==================== NVS PERSISTENCE ====================
void loadBaselineFromNVS() {
  prefs.begin("motor_acs", true);
  baseline.calibrated      = prefs.getBool("cal_ok", false);
  baseline.sensorBiasVolts = prefs.getFloat("bias_v", 2.50f);
  baseline.nominalRMS      = prefs.getFloat("nom_rms", 0.00f);
  baseline.nominalCF       = prefs.getFloat("nom_cf", THEORETICAL_CF_NOM);
  baseline.nominalTHD      = prefs.getFloat("nom_thd", THEORETICAL_THD_NOM);
  baseline.nominalVibG     = prefs.getFloat("nom_vib", THEORETICAL_VIB_NOM);
  baseline.nominalTempC    = prefs.getFloat("nom_tmp", THEORETICAL_TEMP_NOM);
  prefs.end();
}

void saveBaselineToNVS() {
  prefs.begin("motor_acs", false);
  prefs.putBool("cal_ok", true);
  prefs.putFloat("bias_v", baseline.sensorBiasVolts);
  prefs.putFloat("nom_rms", baseline.nominalRMS);
  prefs.putFloat("nom_cf", baseline.nominalCF);
  prefs.putFloat("nom_thd", baseline.nominalTHD);
  prefs.putFloat("nom_vib", baseline.nominalVibG);
  prefs.putFloat("nom_tmp", baseline.nominalTempC);
  prefs.end();
}

void clearBaselineInNVS() {
  prefs.begin("motor_acs", false);
  prefs.clear();
  prefs.end();
}

// ==================== I2C & VIBRATION SCANNER ====================
void scanI2C() {
  Serial.printf("[I2C] Scanning bus on SDA=%d, SCL=%d...\n", I2C_SDA_PIN, I2C_SCL_PIN);
  byte count = 0;
  for (byte address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.print("[I2C] Device found at 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
      count++;
    }
  }
  if (count == 0) {
    Serial.println("[I2C] No I2C devices found!");
  } else {
    Serial.printf("[I2C] Scan complete: %u device(s) found.\n", count);
  }
}

bool scanVibrationSensor(float &outVibG) {
  if (!g_mpuConnected) {
    if (!mpu.begin(0x68, &Wire) && !mpu.begin(0x69, &Wire)) {
      return false;
    }
    g_mpuConnected = true;
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  float rawVib = measureDynamicVibrationG();
  if (rawVib < 0.0f || isnan(rawVib)) {
    g_mpuConnected = false;
    return false;
  }

  outVibG = (rawVib < MOTOR_OFF_VIB_G) ? 0.0f : rawVib;
  return true;
}

// ==================== ADS1115 SCT-013 RMS, METRICS & WAVEFORM READER ====================
float measureSctRmsFromAds(float &outBiasV, int16_t &outMinRaw, int16_t &outMaxRaw,
                           bool &adsOk, float *outWave, int waveLen,
                           float &outSctCf, float &outSctThd) {
  const float loops = (WIRE_LOOPS > 0.1f) ? WIRE_LOOPS : 1.0f;
  float voltsBuf[ADS_SAMPLE_COUNT];
  float sctAmpsBuf[ADS_SAMPLE_COUNT];

  Wire.beginTransmission(ADS_ADDR);
  if (Wire.endTransmission() != 0) {
    adsOk = false;
  } else if (!adsOk) {
    if (ads.begin(ADS_ADDR, &Wire)) {
      ads.setGain(ADS_GAIN);
      ads.setDataRate(RATE_ADS1115_860SPS);
      adsOk = true;
    }
  }

  if (!adsOk) {
    outBiasV = 0.0f;
    outMinRaw = 0;
    outMaxRaw = 0;
    outSctCf = THEORETICAL_CF_NOM;
    outSctThd = THEORETICAL_THD_NOM;
    if (outWave) {
      for (int i = 0; i < waveLen; i++) outWave[i] = 0.0f;
    }
    return 0.0f;
  }

  float sumVolts = 0.0f;
  int16_t minR = 32767;
  int16_t maxR = -32768;
  int validSamples = 0;
  unsigned long tStartUs = micros();

  for (int i = 0; i < ADS_SAMPLE_COUNT; i++) {
    int16_t r = ads.readADC_SingleEnded(ADS_SCT_CH);
    if (r == -1 || r == 32767 || r < -100) {
      continue;
    }
    if (r < minR) minR = r;
    if (r > maxR) maxR = r;
    float v = ads.computeVolts(r);
    voltsBuf[validSamples++] = v;
    sumVolts += v;
  }

  if (validSamples < 16) {
    outBiasV = 0.0f;
    outMinRaw = 0;
    outMaxRaw = 0;
    outSctCf = THEORETICAL_CF_NOM;
    outSctThd = THEORETICAL_THD_NOM;
    if (outWave) {
      for (int i = 0; i < waveLen; i++) outWave[i] = 0.0f;
    }
    return 0.0f;
  }

  unsigned long elapsedUs = micros() - tStartUs;
  float actualPeriodUs = (elapsedUs > 100 && validSamples > 1)
                         ? ((float)elapsedUs / (float)(validSamples - 1))
                         : 1163.0f;

  outMinRaw = minR;
  outMaxRaw = maxR;
  outBiasV = sumVolts / (float)validSamples;

  double sumSqAmps = 0.0;
  float peakAbsA = 0.0f;
  for (int i = 0; i < validSamples; i++) {
    float vAc = voltsBuf[i] - outBiasV;
    float instA = (vAc * SCT_CALIBRATION_FACTOR) / loops;
    sctAmpsBuf[i] = instA;
    sumSqAmps += (double)instA * (double)instA;
    float absA = fabsf(instA);
    if (absA > peakAbsA) peakAbsA = absA;
  }

  float sctRmsVal = sqrtf((float)(sumSqAmps / (double)validSamples));
  if (isnan(sctRmsVal) || sctRmsVal < SCT_IDLE_FLOOR_A) {
    sctRmsVal = 0.0f;
    peakAbsA = 0.0f;
  }

  outSctCf = (sctRmsVal >= WAVEFORM_EVAL_MIN_AMPS) ? (peakAbsA / sctRmsVal) : THEORETICAL_CF_NOM;
  outSctThd = estimateTHDFromSamples(sctAmpsBuf, validSamples, sctRmsVal, actualPeriodUs);

  if (outWave && waveLen > 0) {
    for (int i = 0; i < waveLen; i++) {
      int srcIdx = (i * validSamples) / waveLen;
      outWave[i] = (sctRmsVal > 0.0f) ? sctAmpsBuf[srcIdx] : 0.0f;
    }
  }

  return sctRmsVal;
}

// ==================== HANN-WINDOWED HARMONIC / THD ESTIMATOR ====================
float estimateTHDFromSamples(const float *samples, int n, float rms, float samplePeriodUs) {
  if (rms < WAVEFORM_EVAL_MIN_AMPS || n < 32 || samplePeriodUs <= 1.0f) {
    return THEORETICAL_THD_NOM;
  }

  static float winBuf[SAMPLE_COUNT];
  if (n > SAMPLE_COUNT) return THEORETICAL_THD_NOM;

  double winSumSq = 0.0;
  for (int i = 0; i < n; i++) {
    float w = 0.5f * (1.0f - cosf((2.0f * PI * (float)i) / (float)(n - 1)));
    winBuf[i] = samples[i] * w;
    winSumSq += (double)w * (double)w;
  }
  if (winSumSq < 1e-6) return THEORETICAL_THD_NOM;

  float fs = 1000000.0f / samplePeriodUs;
  float f1 = 50.0f;
  float harmonics[3] = {f1 * 2.0f, f1 * 3.0f, f1 * 5.0f};
  float harmPowerSum = 0.0f;

  float w1 = 2.0f * PI * f1 / fs;
  float coeff1 = 2.0f * cosf(w1);
  float s0 = 0, s1 = 0, s2 = 0;
  for (int i = 0; i < n; i++) {
    s0 = winBuf[i] + coeff1 * s1 - s2;
    s2 = s1;
    s1 = s0;
  }
  float fundMagSq = s1 * s1 + s2 * s2 - coeff1 * s1 * s2;
  if (fundMagSq < 1e-6f) {
    return THEORETICAL_THD_NOM;
  }

  for (int h = 0; h < 3; h++) {
    float wk = 2.0f * PI * harmonics[h] / fs;
    float coeffk = 2.0f * cosf(wk);
    float q0 = 0, q1 = 0, q2 = 0;
    for (int i = 0; i < n; i++) {
      q0 = winBuf[i] + coeffk * q1 - q2;
      q2 = q1;
      q1 = q0;
    }
    float hkMagSq = q1 * q1 + q2 * q2 - coeffk * q1 * q2;
    if (hkMagSq > 0.0f) {
      harmPowerSum += hkMagSq;
    }
  }

  float thdPct = sqrtf(harmPowerSum / fundMagSq) * 100.0f;
  if (thdPct > 99.0f) thdPct = 99.0f;
  if (thdPct < 0.5f) thdPct = 0.5f;
  return thdPct;
}

// ==================== DYNAMIC VIBRATION RMS ====================
float measureDynamicVibrationG() {
  const int VIB_SAMPLES = 24;
  float mags[VIB_SAMPLES];
  float sumMag = 0.0f;
  int validCount = 0;

  for (int i = 0; i < VIB_SAMPLES; i++) {
    sensors_event_t a, g, tempMpu;
    if (mpu.getEvent(&a, &g, &tempMpu)) {
      float magG = sqrtf(sq(a.acceleration.x) + sq(a.acceleration.y) + sq(a.acceleration.z)) / 9.80665f;
      mags[validCount++] = magG;
      sumMag += magG;
    }
    delayMicroseconds(1500);
  }

  if (validCount < 4) {
    return -1.0f;
  }

  float meanMag = sumMag / (float)validCount;
  float sumSqDiff = 0.0f;
  for (int i = 0; i < validCount; i++) {
    float diff = mags[i] - meanMag;
    sumSqDiff += diff * diff;
  }

  return sqrtf(sumSqDiff / (float)validCount);
}

// ==================== CORE 1: ACS712 (VP / GPIO 36) SAMPLING TASK ====================
void samplingTaskCode(void *pvParameters) {
  static int acsRawBuf[SAMPLE_COUNT];
  static float acCurrentBuf[SAMPLE_COUNT];

  while (true) {
    long acsSum = 0;
    int minRaw = 4095;
    int maxRaw = 0;
    unsigned long tStartUs = micros();

    for (int i = 0; i < SAMPLE_COUNT; i++) {
      int aRaw = analogRead(ACS_PIN);
      acsRawBuf[i] = aRaw;
      acsSum += aRaw;
      if (aRaw < minRaw) minRaw = aRaw;
      if (aRaw > maxRaw) maxRaw = aRaw;

      delayMicroseconds((uint32_t)SAMPLE_PERIOD_US);
    }

    unsigned long elapsedUs = micros() - tStartUs;
    float actualPeriodUs = (elapsedUs > 100 && SAMPLE_COUNT > 1)
                           ? ((float)elapsedUs / (float)(SAMPLE_COUNT - 1))
                           : SAMPLE_PERIOD_US;

    float meanRaw = (float)acsSum / (float)SAMPLE_COUNT;
    float avgPinBiasV = (meanRaw * V_REF) / ADC_MAX_VAL;
    float avgSensorBiasV = avgPinBiasV * ACS_DIVIDER_GAIN;

    double sumSqAmps = 0.0;
    float peakAbsA = 0.0f;

    for (int i = 0; i < SAMPLE_COUNT; i++) {
      float vAcPin = (((float)acsRawBuf[i] - meanRaw) * V_REF) / ADC_MAX_VAL;
      float vAcSensor = vAcPin * ACS_DIVIDER_GAIN;
      float instA = vAcSensor / ACS_SENSITIVITY_V_PER_A;
      acCurrentBuf[i] = instA;

      sumSqAmps += (double)instA * (double)instA;
      float absA = fabsf(instA);
      if (absA > peakAbsA) {
        peakAbsA = absA;
      }
    }

    float rmsVal = sqrtf((float)(sumSqAmps / (double)SAMPLE_COUNT));
    if (isnan(rmsVal) || rmsVal < ACS_IDLE_FLOOR_A) {
      rmsVal = 0.0f;
      peakAbsA = 0.0f;
    }

    float cfVal = (rmsVal >= WAVEFORM_EVAL_MIN_AMPS) ? (peakAbsA / rmsVal) : THEORETICAL_CF_NOM;
    float thdVal = estimateTHDFromSamples(acCurrentBuf, SAMPLE_COUNT, rmsVal, actualPeriodUs);

    portENTER_CRITICAL(&dataMutex);
    g_sensorBiasV = avgSensorBiasV;
    g_pinBiasV = avgPinBiasV;
    g_minAdc = minRaw;
    g_maxAdc = maxRaw;
    g_rms = rmsVal;
    g_acsCf = cfVal;
    g_acsThd = thdVal;
    for (int i = 0; i < WAVE_LEN; i++) {
      int srcIdx = (i * SAMPLE_COUNT) / WAVE_LEN;
      waveACS[i] = (rmsVal > 0.0f) ? acCurrentBuf[srcIdx] : 0.0f;
    }
    portEXIT_CRITICAL(&dataMutex);

    vTaskDelay(pdMS_TO_TICKS(60));
  }
}

// ==================== CORE 0: MANAGEMENT, SENSORS & UI TASK ====================
void managementTaskCode(void *pvParameters) {
  unsigned long lastTempReq = 0;
  unsigned long lastSerialPrint = 0;
  static float cachedTemp = 25.0f;
  static bool cachedTempOk = false;
  static float localWaveSct[WAVE_LEN] = {0};

  while (true) {
    handleButtonPress();

    if (millis() - lastTempReq >= 1000) {
      float tRead = sensors.getTempCByIndex(0);
      // Reject DS18B20 disconnect (-127C) and power-on reset glitch (85.0C)
      if (tRead != DEVICE_DISCONNECTED_C && fabsf(tRead - 85.0f) > 0.05f &&
          tRead > -40.0f && tRead < 150.0f) {
        cachedTemp = tRead;
        cachedTempOk = true;
      } else {
        cachedTempOk = false;
      }
      sensors.requestTemperatures();
      lastTempReq = millis();
    }

    float dynVibG = 0.0f;
    bool mpuOk = scanVibrationSensor(dynVibG);

    bool adsOk = false;
    portENTER_CRITICAL(&dataMutex);
    adsOk = g_adsConnected;
    portEXIT_CRITICAL(&dataMutex);

    float adsBiasV = 0.0f;
    int16_t adsMinR = 0, adsMaxR = 0;
    float sctCfVal = THEORETICAL_CF_NOM;
    float sctThdVal = THEORETICAL_THD_NOM;
    float sctRmsVal = measureSctRmsFromAds(adsBiasV, adsMinR, adsMaxR, adsOk,
                                           localWaveSct, WAVE_LEN, sctCfVal, sctThdVal);

    portENTER_CRITICAL(&dataMutex);
    g_mpuConnected = mpuOk;
    g_adsConnected = adsOk;
    g_sctRms = sctRmsVal;
    g_sctCf = sctCfVal;
    g_sctThd = sctThdVal;
    g_adsBiasV = adsBiasV;
    g_adsMinRaw = adsMinR;
    g_adsMaxRaw = adsMaxR;
    g_temp = cachedTemp;
    g_tempValid = cachedTempOk;
    g_vib = mpuOk ? dynVibG : 0.0f;
    for (int i = 0; i < WAVE_LEN; i++) {
      waveSCT[i] = localWaveSct[i];
    }

    bool aAct = false, sAct = false, mis = false;
    float effNow = 0.0f, jointCf = THEORETICAL_CF_NOM, jointThd = THEORETICAL_THD_NOM, jointVA = 0.0f;
    computeJointCurrentMetrics(g_rms, g_sctRms, g_adsConnected,
                               g_acsCf, g_sctCf, g_acsThd, g_sctThd,
                               effNow, jointCf, jointThd, jointVA, aAct, sAct, mis);
    g_cf = jointCf;
    g_thd = jointThd;
    g_apparentVA = jointVA;

    histRMS[histIndex] = effNow;
    histVib[histIndex] = mpuOk ? dynVibG : 0.0f;
    histTemp[histIndex] = cachedTemp;
    histIndex = (histIndex + 1) % GRAPH_LEN;
    portEXIT_CRITICAL(&dataMutex);

    TelemetrySnapshot snap = evaluateTelemetry();
    updateIndicators(snap.overallState);
    updateTFT(snap);

    if (millis() - lastSerialPrint >= SERIAL_PRINT_INTERVAL_MS) {
      printSerialTelemetry(snap);
      lastSerialPrint = millis();
    }

    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

void printSerialTelemetry(const TelemetrySnapshot &snap) {
  int p2pAdc = snap.maxAdc - snap.minAdc;
  int adsP2p = (int)snap.adsMaxRaw - (int)snap.adsMinRaw;
  Serial.printf("[ADS_SCT] A0=%.3fV Raw=%d..%d(P2P=%d) I=%.3fA | [ACS36] Pin=%.3fV Sens=%.3fV ADC=%d..%d(P2P=%d) I=%.3fA | JointI=%.3fA(%s) CF=%.2f(%s) THD=%.1f%%(%s) Vib=%.3fG(%s) Temp=%.1fC(%s) | %s\n",
                snap.adsBiasV, snap.adsMinRaw, snap.adsMaxRaw, adsP2p, snap.sctRms,
                snap.avgPinBiasV, snap.avgSensorBiasV, snap.minAdc, snap.maxAdc, p2pAdc, snap.rms,
                snap.effRms, healthLabel(snap.rmsHealth),
                snap.crestFactor, healthLabel(snap.cfHealth),
                snap.thdPct, healthLabel(snap.thdHealth),
                snap.mpuOk ? snap.vibG : 0.0f, healthLabel(snap.vibHealth),
                snap.tempC, healthLabel(snap.tempHealth),
                stateLabel(snap.overallState));
}

// ==================== BUTTON HANDLER (GPIO 16) ====================
void handleButtonPress() {
  static bool lastState = HIGH;
  static unsigned long pressStart = 0;
  static bool calTriggeredThisHold = false;

  bool nowState = digitalRead(BUTTON_PIN);

  if (lastState == HIGH && nowState == LOW) {
    delay(20);
    if (digitalRead(BUTTON_PIN) == LOW) {
      lastState = LOW;
      pressStart = millis();
      calTriggeredThisHold = false;
    }
  } else if (lastState == LOW && nowState == LOW) {
    if (!calTriggeredThisHold && (millis() - pressStart >= 3000)) {
      calTriggeredThisHold = true;
      attemptMotorCalibration();
    }
  } else if (lastState == LOW && nowState == HIGH) {
    delay(20);
    if (digitalRead(BUTTON_PIN) == HIGH) {
      lastState = HIGH;
      if (!calTriggeredThisHold) {
        currentDisplayMode = (DisplayMode)(((int)currentDisplayMode + 1) % 5);
      }
    }
  }
}

// ==================== PRE-CALIBRATION CHECK & BASELINE LEARNING ====================
void attemptMotorCalibration() {
  float sensorBiasNow, acsNow, sctNow, cfNow, thdNow, vibNow, tempNow;
  bool mpuNow, adsNow, tempOkNow;

  portENTER_CRITICAL(&dataMutex);
  sensorBiasNow = g_sensorBiasV;
  acsNow = g_rms;
  sctNow = g_sctRms;
  cfNow = g_cf;
  thdNow = g_thd;
  vibNow = g_vib;
  tempNow = g_temp;
  mpuNow = g_mpuConnected;
  adsNow = g_adsConnected;
  tempOkNow = g_tempValid;
  portEXIT_CRITICAL(&dataMutex);

  bool aAct = false, sAct = false, mis = false;
  float effNow = selectJointCurrent(acsNow, sctNow, adsNow, aAct, sAct, mis);

  auto failCal = [&](const char *msg) {
    snprintf(calStatusMsg, sizeof(calStatusMsg), "%s", msg);
    lastCalSuccess = false;
    statusBannerUntil = millis() + 2500;
  };

  if (aAct && !sAct && (isnan(sensorBiasNow) || sensorBiasNow < SENSOR_BIAS_MIN_V || sensorBiasNow > SENSOR_BIAS_MAX_V)) {
    failCal("BAD ACS BIAS");
    return;
  }
  if (effNow < ACTIVE_CURRENT_MIN_A) {
    failCal("NO MOTOR CURRENT");
    return;
  }
  if (isnan(effNow) || effNow >= RMS_ABS_FAULT_AMPS || mis) {
    failCal("CURRENT UNHEALTHY");
    return;
  }
  if (cfNow > MAX_CAL_CF_HIGH || cfNow < CF_FAULT_LOW || thdNow >= MAX_CAL_THD_PCT) {
    failCal("WAVEFORM DISTORTED");
    return;
  }
  if ((mpuNow && vibNow >= MAX_CAL_VIB_G) || (tempOkNow && tempNow >= MAX_CAL_TEMP_C)) {
    failCal("VIB/TEMP TOO HIGH");
    return;
  }

  float minRms = 1e9f, maxRms = -1e9f;
  float minVib = 1e9f, maxVib = -1e9f;
  portENTER_CRITICAL(&dataMutex);
  for (int i = 0; i < CAL_STABILITY_SAMPLES; i++) {
    int idx = (histIndex - 1 - i + GRAPH_LEN) % GRAPH_LEN;
    float r = histRMS[idx];
    float v = histVib[idx];
    if (r < minRms) minRms = r;
    if (r > maxRms) maxRms = r;
    if (v < minVib) minVib = v;
    if (v > maxVib) maxVib = v;
  }
  portEXIT_CRITICAL(&dataMutex);

  if ((maxRms - minRms) > MAX_CAL_RMS_DRIFT_A) {
    failCal("CURRENT UNSTABLE");
    return;
  }
  if (mpuNow && (maxVib - minVib) > MAX_CAL_VIB_DRIFT_G) {
    failCal("VIB UNSTABLE");
    return;
  }

  portENTER_CRITICAL(&dataMutex);
  baseline.calibrated = true;
  baseline.sensorBiasVolts = aAct ? sensorBiasNow : baseline.sensorBiasVolts;
  baseline.nominalRMS = effNow;
  baseline.nominalCF = (cfNow > 0.8f && cfNow < 5.0f) ? cfNow : THEORETICAL_CF_NOM;
  baseline.nominalTHD = (thdNow >= 0.5f && thdNow < 50.0f) ? thdNow : THEORETICAL_THD_NOM;
  baseline.nominalVibG = mpuNow ? vibNow : THEORETICAL_VIB_NOM;
  baseline.nominalTempC = tempOkNow ? tempNow : THEORETICAL_TEMP_NOM;
  portEXIT_CRITICAL(&dataMutex);

  saveBaselineToNVS();

  snprintf(calStatusMsg, sizeof(calStatusMsg), "BASE I=%.2fA", baseline.nominalRMS);
  lastCalSuccess = true;
  statusBannerUntil = millis() + 2500;

  digitalWrite(LED_AMBER_PIN, HIGH);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(LED_AMBER_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
}

// ==================== JOINT SCT + ACS CURRENT DECISION ====================
float selectJointCurrent(float acsA, float sctA, bool adsOk,
                         bool &acsActive, bool &sctActive, bool &mismatch) {
  acsActive = (!isnan(acsA) && acsA >= ACS_IDLE_FLOOR_A);
  sctActive = (adsOk && !isnan(sctA) && sctA >= SCT_IDLE_FLOOR_A);
  mismatch = false;

  // When both are clearly active above ADC noise, average them;
  // for very low currents (~0.25A-0.35A) where SCT is clean and ACS is near noise floor, use SCT cleanly.
  if (sctActive && acsActive && acsA >= ACS_TRUST_MIN_A) {
    float avgA = 0.5f * (sctA + acsA);
    float diffFrac = fabsf(sctA - acsA) / fmaxf(avgA, 0.01f);
    if (avgA >= 0.50f && diffFrac > DUAL_SENSOR_MAX_DIFF_FRAC) {
      mismatch = true;
    }
    return avgA;
  }
  if (sctActive) {
    return sctA;
  }
  if (acsActive) {
    return acsA;
  }
  return 0.0f;
}

void computeJointCurrentMetrics(float acsA, float sctA, bool adsOk,
                                float acsCf, float sctCf, float acsThd, float sctThd,
                                float &outEffRms, float &outCf, float &outThd, float &outVA,
                                bool &acsActive, bool &sctActive, bool &mismatch) {
  outEffRms = selectJointCurrent(acsA, sctA, adsOk, acsActive, sctActive, mismatch);
  outVA = (outEffRms >= ACTIVE_CURRENT_MIN_A) ? (NOMINAL_AC_MAINS_V * outEffRms) : 0.0f;

  if (outEffRms < WAVEFORM_EVAL_MIN_AMPS) {
    outCf = THEORETICAL_CF_NOM;
    outThd = THEORETICAL_THD_NOM;
    return;
  }

  if (sctActive && acsActive && acsA >= ACS_TRUST_MIN_A) {
    outCf = 0.5f * (sctCf + acsCf);
    outThd = 0.5f * (sctThd + acsThd);
  } else if (sctActive) {
    outCf = sctCf;
    outThd = sctThd;
  } else if (acsActive) {
    outCf = acsCf;
    outThd = acsThd;
  } else {
    outCf = THEORETICAL_CF_NOM;
    outThd = THEORETICAL_THD_NOM;
  }
}

MetricHealth evaluateVibrationHealth(float vibG, bool mpuOk, const MotorBaseline &baseCopy) {
  if (!mpuOk || vibG < MOTOR_OFF_VIB_G) {
    return M_NA;
  }
  float vibNom = (baseCopy.calibrated && baseCopy.nominalVibG > 0.01f) ? baseCopy.nominalVibG : THEORETICAL_VIB_NOM;
  float vibFaultCut = fmaxf(VIB_FAULT_G, vibNom * VIB_FAULT_RATIO);
  float vibWarnCut  = fmaxf(VIB_WARN_G,  vibNom * VIB_WARN_RATIO);
  if (vibG >= vibFaultCut) {
    return M_FAULT;
  }
  if (vibG >= vibWarnCut) {
    return M_WARN;
  }
  return M_OK;
}

// ==================== FAULT & HEALTH EVALUATION (5-CYCLE DEBOUNCE) ====================
TelemetrySnapshot evaluateTelemetry() {
  static int faultStreak = 0;
  static int balanceFaultStreak = 0;
  static int warnStreak = 0;
  static int healthyStreak = 0;
  static MotorState latchedState = STATE_OFF;

  TelemetrySnapshot s;
  MotorBaseline baseCopy;
  float rawAcsCf, rawSctCf, rawAcsThd, rawSctThd;

  portENTER_CRITICAL(&dataMutex);
  s.rms = g_rms;
  s.sctRms = g_sctRms;
  rawAcsCf = g_acsCf;
  rawSctCf = g_sctCf;
  rawAcsThd = g_acsThd;
  rawSctThd = g_sctThd;
  s.adsBiasV = g_adsBiasV;
  s.adsMinRaw = g_adsMinRaw;
  s.adsMaxRaw = g_adsMaxRaw;
  s.vibG = g_vib;
  s.tempC = g_temp;
  s.avgSensorBiasV = g_sensorBiasV;
  s.avgPinBiasV = g_pinBiasV;
  s.minAdc = g_minAdc;
  s.maxAdc = g_maxAdc;
  s.mpuOk = g_mpuConnected;
  s.adsOk = g_adsConnected;
  s.tempOk = g_tempValid;
  baseCopy = baseline;
  portEXIT_CRITICAL(&dataMutex);

  computeJointCurrentMetrics(s.rms, s.sctRms, s.adsOk,
                             rawAcsCf, rawSctCf, rawAcsThd, rawSctThd,
                             s.effRms, s.crestFactor, s.thdPct, s.apparentVA,
                             s.acsActive, s.sctActive, s.sensorMismatch);

  s.vibHealth = evaluateVibrationHealth(s.vibG, s.mpuOk, baseCopy);

  bool hasCurrent = (s.effRms >= ACTIVE_CURRENT_MIN_A);
  bool hasMpuSignal = s.mpuOk;

  if (!hasCurrent) {
    faultStreak = 0;
    balanceFaultStreak = 0;
    warnStreak = 0;
    healthyStreak = 0;
    s.rmsHealth = M_NA;
    s.cfHealth = M_NA;
    s.thdHealth = M_NA;
    s.tempHealth = !s.tempOk ? M_NA :
                   (s.tempC >= TEMP_FAULT_C) ? M_FAULT :
                   (s.tempC >= TEMP_WARN_C)  ? M_WARN  : M_OK;
    latchedState = (s.tempHealth == M_FAULT) ? STATE_FAULTY : STATE_OFF;
    s.overallState = latchedState;
    return s;
  }

  // 1. RMS Current evaluation (supports motors down to ~0.30A)
  if (s.effRms >= RMS_ABS_FAULT_AMPS) {
    s.rmsHealth = M_FAULT;
  } else if (baseCopy.calibrated && baseCopy.nominalRMS >= ACTIVE_CURRENT_MIN_A) {
    float faultCutoff = fmaxf(baseCopy.nominalRMS * RMS_FAULT_RATIO, baseCopy.nominalRMS + RMS_MIN_DELTA_FAULT_A);
    float warnCutoff  = fmaxf(baseCopy.nominalRMS * RMS_WARN_RATIO,  baseCopy.nominalRMS + RMS_MIN_DELTA_WARN_A);
    if (s.effRms >= faultCutoff) {
      s.rmsHealth = M_FAULT;
    } else if (s.effRms >= warnCutoff) {
      s.rmsHealth = M_WARN;
    } else {
      s.rmsHealth = M_OK;
    }
  } else {
    s.rmsHealth = (s.effRms >= 10.0f) ? M_WARN : M_OK;
  }

  // 2. Crest Factor & THD evaluation (active down to 0.25A)
  if (s.effRms < WAVEFORM_EVAL_MIN_AMPS) {
    s.cfHealth = M_OK;
    s.thdHealth = M_OK;
  } else {
    float cfNom = baseCopy.calibrated ? baseCopy.nominalCF : THEORETICAL_CF_NOM;
    float cfWarnHigh = fmaxf(CF_WARN_HIGH, cfNom * 1.65f);
    if (s.crestFactor > CF_FAULT_HIGH || s.crestFactor < CF_FAULT_LOW) {
      s.cfHealth = M_FAULT;
    } else if (s.crestFactor > cfWarnHigh || s.crestFactor < 0.95f) {
      s.cfHealth = M_WARN;
    } else {
      s.cfHealth = M_OK;
    }

    float thdNom = baseCopy.calibrated ? baseCopy.nominalTHD : THEORETICAL_THD_NOM;
    float thdWarnCut = fmaxf(THD_WARN_PCT, thdNom + 15.0f);
    if (s.thdPct >= THD_FAULT_PCT) {
      s.thdHealth = M_FAULT;
    } else if (s.thdPct >= thdWarnCut) {
      s.thdHealth = M_WARN;
    } else {
      s.thdHealth = M_OK;
    }
  }

  // 3. Temperature evaluation
  if (!s.tempOk) {
    s.tempHealth = M_NA;
  } else {
    float tempNom = baseCopy.calibrated ? baseCopy.nominalTempC : THEORETICAL_TEMP_NOM;
    float tempRise = baseCopy.calibrated ? (s.tempC - tempNom) : 0.0f;
    if (s.tempC >= TEMP_FAULT_C || (baseCopy.calibrated && tempRise >= TEMP_DELTA_FAULT_C)) {
      s.tempHealth = M_FAULT;
    } else if (s.tempC >= TEMP_WARN_C || (baseCopy.calibrated && tempRise >= TEMP_DELTA_WARN_C)) {
      s.tempHealth = M_WARN;
    } else {
      s.tempHealth = M_OK;
    }
  }

  bool balanceFaultCond = (hasMpuSignal && s.vibHealth == M_FAULT);
  bool generalFaultCond = (s.rmsHealth == M_FAULT || s.cfHealth == M_FAULT ||
                           s.thdHealth == M_FAULT || s.tempHealth == M_FAULT);
  bool warnCond         = (s.rmsHealth == M_WARN || s.cfHealth == M_WARN ||
                           s.thdHealth == M_WARN || (hasMpuSignal && s.vibHealth == M_WARN) ||
                           s.tempHealth == M_WARN || s.sensorMismatch);

  if (balanceFaultCond) {
    balanceFaultStreak++;
  } else {
    balanceFaultStreak = 0;
  }

  if (generalFaultCond) {
    faultStreak++;
  } else {
    faultStreak = 0;
  }

  if (!balanceFaultCond && !generalFaultCond && warnCond) {
    warnStreak++;
  } else {
    warnStreak = 0;
  }

  bool hasActiveVib = (hasMpuSignal && s.vibG >= MOTOR_OFF_VIB_G);
  bool sensorsReady = hasCurrent && (!hasMpuSignal || hasActiveVib);
  if (sensorsReady && !balanceFaultCond && !generalFaultCond && !warnCond) {
    healthyStreak++;
  } else {
    healthyStreak = 0;
  }

  if (balanceFaultStreak >= STATE_DEBOUNCE_COUNT) {
    latchedState = STATE_BALANCE_FAULT;
  } else if (faultStreak >= STATE_DEBOUNCE_COUNT) {
    latchedState = STATE_FAULTY;
  } else if (warnStreak >= STATE_DEBOUNCE_COUNT) {
    latchedState = STATE_WARNING;
  } else if (healthyStreak >= STATE_DEBOUNCE_COUNT || latchedState == STATE_OFF) {
    latchedState = STATE_HEALTHY;
  }

  s.overallState = latchedState;
  return s;
}

void updateIndicators(MotorState state) {
  switch (state) {
    case STATE_OFF:
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_AMBER_PIN, LOW);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
      break;
    case STATE_HEALTHY:
      digitalWrite(LED_GREEN_PIN, HIGH);
      digitalWrite(LED_AMBER_PIN, LOW);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
      break;
    case STATE_WARNING:
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_AMBER_PIN, HIGH);
      digitalWrite(LED_RED_PIN, LOW);
      digitalWrite(BUZZER_PIN, LOW);
      break;
    case STATE_BALANCE_FAULT:
    case STATE_FAULTY:
      digitalWrite(LED_GREEN_PIN, LOW);
      digitalWrite(LED_AMBER_PIN, LOW);
      digitalWrite(LED_RED_PIN, HIGH);
      digitalWrite(BUZZER_PIN, HIGH);
      break;
  }
}

// ==================== TFT RENDERING ====================
const char* healthLabel(MetricHealth h) {
  switch (h) {
    case M_OK:    return "OK";
    case M_WARN:  return "WARN";
    case M_FAULT: return "FLT";
    default:      return "N/A";
  }
}

uint16_t healthColor(MetricHealth h) {
  switch (h) {
    case M_OK:    return ILI9341_GREEN;
    case M_WARN:  return ILI9341_YELLOW;
    case M_FAULT: return ILI9341_RED;
    default:      return ILI9341_LIGHTGREY;
  }
}

const char* stateLabel(MotorState s) {
  switch (s) {
    case STATE_OFF:           return "NO MOTOR";
    case STATE_HEALTHY:       return "HEALTHY";
    case STATE_WARNING:       return "WARNING";
    case STATE_BALANCE_FAULT: return "BALANCE FLT";
    default:                  return "FAULTY";
  }
}

uint16_t stateColor(MotorState s) {
  switch (s) {
    case STATE_OFF:           return ILI9341_LIGHTGREY;
    case STATE_HEALTHY:       return ILI9341_GREEN;
    case STATE_WARNING:       return ILI9341_YELLOW;
    case STATE_BALANCE_FAULT: return ILI9341_ORANGE;
    default:                  return ILI9341_RED;
  }
}

void updateTFT(const TelemetrySnapshot &snap) {
  static DisplayMode prevMode = (DisplayMode)-1;
  static bool prevBanner = false;
  static bool hb = false;

  hb = !hb;
  tft.fillCircle(306, 15, 6, hb ? ILI9341_GREEN : ILI9341_BLACK);

  bool bannerActive = (millis() < statusBannerUntil);
  if (currentDisplayMode != prevMode || bannerActive != prevBanner) {
    tft.fillRect(0, 30, 320, 210, ILI9341_BLACK);
    prevMode = currentDisplayMode;
    prevBanner = bannerActive;
  }

  if (bannerActive) {
    tft.setTextSize(2);
    tft.setTextColor(lastCalSuccess ? ILI9341_GREEN : ILI9341_RED, ILI9341_BLACK);
    tft.setCursor(12, 65);
    tft.print(lastCalSuccess ? "NORMAL LEARNED!" : "CAL BLOCKED!");
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
    tft.setCursor(12, 105);
    tft.print(calStatusMsg);
    tft.setTextSize(1);
    tft.setCursor(12, 145);
    tft.print(lastCalSuccess ? "Saved to NVS flash." : "Check load/stability & retry.");
    return;
  }

  float rmsCopy[GRAPH_LEN], vibCopy[GRAPH_LEN], tempCopy[GRAPH_LEN];
  float wAcsCopy[WAVE_LEN], wSctCopy[WAVE_LEN];
  portENTER_CRITICAL(&dataMutex);
  for (int i = 0; i < GRAPH_LEN; i++) {
    int idx = (histIndex + i) % GRAPH_LEN;
    rmsCopy[i] = histRMS[idx];
    vibCopy[i] = histVib[idx];
    tempCopy[i] = histTemp[idx];
  }
  for (int i = 0; i < WAVE_LEN; i++) {
    wAcsCopy[i] = waveACS[i];
    wSctCopy[i] = waveSCT[i];
  }
  portEXIT_CRITICAL(&dataMutex);

  switch (currentDisplayMode) {
    case VIEW_OVERVIEW:
      drawOverviewScreen(snap);
      break;
    case VIEW_ACS_WAVE:
      drawWaveformScreen("ACS WAVEFORM", "I_ACS", snap.rms, snap.rmsHealth, wAcsCopy, WAVE_LEN, 15.0f, ILI9341_CYAN);
      break;
    case VIEW_SCT_WAVE:
      drawWaveformScreen("SCT WAVEFORM", "I_SCT", snap.sctRms, snap.rmsHealth, wSctCopy, WAVE_LEN, 15.0f, ILI9341_GREEN);
      break;
    case VIEW_VIBRATION:
      drawGraphScreen("VIBRATION / BALANCE", "VIB", snap.vibG, "G", snap.vibHealth, vibCopy, 0.0f, 1.5f, ILI9341_MAGENTA);
      break;
    case VIEW_TEMP:
      drawGraphScreen("TEMPERATURE", "TMP", snap.tempC, "C", snap.tempHealth, tempCopy, 0.0f, 100.0f, ILI9341_YELLOW);
      break;
  }
}

void drawOverviewScreen(const TelemetrySnapshot &snap) {
  tft.drawFastVLine(160, 32, 206, ILI9341_DARKGREY);

  tft.setTextSize(1); tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK); tft.setCursor(8, 34);
  tft.print("JOINT CURRENT (SCT+ACS)");

  tft.setTextSize(2); tft.setCursor(8, 47); tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(snap.effRms, 2); tft.print("A ");
  tft.setTextColor(healthColor(snap.rmsHealth), ILI9341_BLACK); tft.print(healthLabel(snap.rmsHealth)); tft.print("  ");

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(8, 70);
  tft.print("Crest Factor:");
  tft.setTextSize(2); tft.setCursor(8, 81); tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(snap.crestFactor, 2); tft.print(" ");
  tft.setTextColor(healthColor(snap.cfHealth), ILI9341_BLACK); tft.print(healthLabel(snap.cfHealth)); tft.print("  ");

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(8, 106);
  tft.print("Est. THD:");
  tft.setTextSize(2); tft.setCursor(8, 117); tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(snap.thdPct, 1); tft.print("% ");
  tft.setTextColor(healthColor(snap.thdHealth), ILI9341_BLACK); tft.print(healthLabel(snap.thdHealth)); tft.print("  ");

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(8, 145);
  tft.print("SCT & ACS READINGS:");

  tft.setTextSize(2); tft.setCursor(8, 158);
  tft.setTextColor(ILI9341_GREEN, ILI9341_BLACK);
  tft.print("S:"); tft.print(snap.sctRms, 2); tft.print(" ");
  tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tft.print("A:"); tft.print(snap.rms, 2); tft.print(" ");

  tft.setTextSize(1);
  tft.setTextColor(baseline.calibrated ? ILI9341_GREEN : ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(8, 222);
  tft.print(baseline.calibrated ? "BASE: LEARNED" : "BASE: THEORETICAL");

  tft.setTextSize(1); tft.setTextColor(ILI9341_MAGENTA, ILI9341_BLACK); tft.setCursor(168, 34);
  tft.print("BALANCE / THERMAL");

  tft.setTextSize(2); tft.setCursor(168, 48);
  if (snap.mpuOk && snap.vibG >= MOTOR_OFF_VIB_G) {
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK); tft.print(snap.vibG, 2); tft.print("G ");
  } else {
    tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.print("0.00G ");
  }
  tft.setTextColor(healthColor(snap.vibHealth), ILI9341_BLACK); tft.print(healthLabel(snap.vibHealth)); tft.print("  ");

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(168, 82);
  tft.print("Temperature:");
  tft.setTextSize(2); tft.setCursor(168, 95); tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(snap.tempC, 1); tft.print("C ");
  tft.setTextColor(healthColor(snap.tempHealth), ILI9341_BLACK); tft.print(healthLabel(snap.tempHealth)); tft.print("  ");

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(168, 128);
  tft.print("MOTOR STATE:");
  tft.setTextSize(2); tft.setCursor(168, 144); tft.setTextColor(stateColor(snap.overallState), ILI9341_BLACK);
  tft.print(stateLabel(snap.overallState)); tft.print("    ");

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(168, 222);
  tft.print("D16:View / 3s:Cal");
}

void drawWaveformScreen(const char *title, const char *label, float rmsVal, MetricHealth health,
                        const float *wave, int waveLen, float maxAmps, uint16_t lineColor) {
  tft.setTextSize(1); tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK); tft.setCursor(10, 34);
  tft.print(title); tft.print("          ");

  tft.setTextSize(2); tft.setCursor(10, 48); tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(label); tft.print(" RMS: "); tft.print(rmsVal, 2); tft.print("A ");
  tft.setTextColor(healthColor(health), ILI9341_BLACK); tft.print(healthLabel(health)); tft.print("  ");

  int gx = 10, gy = 78, gw = 300, gh = 148;
  tft.drawRect(gx, gy, gw, gh, ILI9341_DARKGREY);
  tft.fillRect(gx + 1, gy + 1, gw - 2, gh - 2, ILI9341_BLACK);

  int midY = gy + gh / 2;
  tft.drawFastHLine(gx + 2, midY, gw - 4, ILI9341_DARKGREY);

  float peakScale = (maxAmps < 0.5f) ? 0.5f : maxAmps;
  int prevX = -1, prevY = -1;
  for (int i = 0; i < waveLen; i++) {
    float norm = wave[i] / peakScale;
    if (norm < -1.0f) norm = -1.0f;
    if (norm > 1.0f) norm = 1.0f;
    int x = gx + 2 + (i * (gw - 4)) / (waveLen - 1);
    int y = midY - (int)(norm * ((gh - 8) / 2));
    if (prevX >= 0) tft.drawLine(prevX, prevY, x, y, lineColor);
    prevX = x; prevY = y;
  }

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(10, 230);
  tft.print("+/-"); tft.print(peakScale, 1); tft.print("A  | D16: Next View");
}

void drawGraphScreen(const char *title, const char *metricLabel, float val, const char *unit,
                     MetricHealth health, const float *series, float minScale, float maxScale, uint16_t lineColor) {
  tft.setTextSize(1); tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK); tft.setCursor(10, 34);
  tft.print(title); tft.print("          ");

  tft.setTextSize(2); tft.setCursor(10, 48); tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.print(metricLabel); tft.print(": ");
  tft.print(val, 2); tft.print(" "); tft.print(unit); tft.print("  ");
  tft.setTextColor(healthColor(health), ILI9341_BLACK); tft.print(healthLabel(health)); tft.print("  ");

  int gx = 10, gy = 78, gw = 300, gh = 148;
  tft.drawRect(gx, gy, gw, gh, ILI9341_DARKGREY);
  tft.fillRect(gx + 1, gy + 1, gw - 2, gh - 2, ILI9341_BLACK);

  float span = (maxScale - minScale);
  if (span < 0.001f) span = 1.0f;

  int prevX = -1, prevY = -1;
  for (int i = 0; i < GRAPH_LEN; i++) {
    float norm = (series[i] - minScale) / span;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    int x = gx + 2 + (i * (gw - 4)) / (GRAPH_LEN - 1);
    int y = gy + gh - 3 - (int)(norm * (gh - 6));
    if (prevX >= 0) tft.drawLine(prevX, prevY, x, y, lineColor);
    prevX = x; prevY = y;
  }

  tft.setTextSize(1); tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK); tft.setCursor(10, 230);
  tft.print("Min:"); tft.print(minScale, 1); tft.print(" Max:"); tft.print(maxScale, 1); tft.print("  | D16: Next View");
}
