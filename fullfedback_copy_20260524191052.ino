
// =============================================================
// TWO-TANK SYSTEM
// FULL STATE FEEDBACK + INTEGRAL CONTROL
// REAL-TIME IMPLEMENTATION ON ARDUINO UNO
// =============================================================
//
// Project:
// Real-Time Water Level Control for a Coupled Two-Tank System
//
// Controller Type:
// Full State Feedback with Integral Action
//
// Main Objective:
// Regulate the water level inside Tank 2 around:
//
//      h2_ref = 10 cm
//
// using a modern state-space controller implemented
// directly on the real physical system.
//
// =============================================================
// CONTROL PRINCIPLE
// =============================================================
//
// The controller uses:
//
// 1) Full State Feedback
//    -> Both tank levels are used as system states
//
//           x = [h1  h2]^T
//
// 2) Integral Action
//    -> Added to eliminate steady-state error
//
// 3) Operating Point Control
//    -> Control is performed around:
//
//           U*  = Operating PWM
//           H1* = Tank 1 equilibrium level
//           H2* = Tank 2 equilibrium level
//
// The final control law is:
//
//    u = U*
//        - K1*x1
//        - K2*x2
//        - KI*z
//
// where:
//
//    x1 = h1 - H1*
//    x2 = h2 - H2*
//    z  = integral(error)
//
// =============================================================
// GENERAL ALGORITHM
// =============================================================
//
// STEP 1:
// Initialize sensors, ADC modules, serial communication,
// pump output, and controller variables.
//
// STEP 2:
// Wait for user command:
//      'r' -> start experiment
//
// STEP 3:
// Start filling mode:
//
//      Pump runs with high PWM
//
// until:
//
//      h2 >= 9.90 cm
//
// STEP 4:
// Switch to closed-loop control mode.
//
// STEP 5:
// Read pressure sensors using TM7711 ADC.
//
// STEP 6:
// Convert raw ADC values to water levels using
// calibration equations.
//
// STEP 7:
// Apply low-pass digital filtering to reduce noise.
//
// STEP 8:
// Compute:
//
//      error
//      state deviations
//      integral term
//
// STEP 9:
// Calculate control signal using:
//
//      Full State Feedback
//      + Integral Action
//
// STEP 10:
// Apply PWM saturation limits and anti-windup protection.
//
// STEP 11:
// Send live experimental data to MATLAB.
//
// STEP 12:
// Stop experiment automatically after test duration.
//
// =============================================================
// FEATURES OF THIS IMPLEMENTATION
// =============================================================
//
// - Real-Time Control
// - Full State Feedback
// - Integral Compensation
// - Sensor Noise Filtering
// - PWM Saturation Protection
// - Integral Anti-Windup
// - Automatic Filling Procedure
// - Real-Time Serial Monitoring
// - Safety Protection for Tank Overflow
//
// =============================================================#include <math.h>

// ===================== PINS =====================
const int DT1_PIN  = 3;
const int SCK1_PIN = 2;

const int DT2_PIN  = 4;
const int SCK2_PIN = 5;

const int PUMP_PIN = 9;

// ===================== FINAL CALIBRATION =====================
const double CAL1_A = 0.000020760200;
const double CAL1_B = -8.045666080185;

const double CAL2_A = 0.000016943839;
const double CAL2_B = 3.257779372020;

// ===================== UPDATED OPERATING POINT =====================
const double U_STAR  = 110.0;

// مهم جداً بعد المعايرة الجديدة
const double H1_STAR = 11.25;
const double H2_STAR = 10.00;

// ===================== CONTROLLER GAINS =====================
const double K1 = 178.310591;
const double K2 = 492.029601;
const double KI = -20.728288;

// ===================== REFERENCE =====================
const double H2_REF = 10.000;

// ===================== PWM SETTINGS =====================
const int PWM_FILL = 160;

const int PWM_MIN = 100;
const int PWM_MAX = 170;

// ===================== TIMING =====================
const unsigned long TEST_DURATION_MS = 70000UL;
const unsigned long PRINT_INTERVAL_MS = 250UL;

// ===================== FILTER =====================
// فلترة أنعم قليلاً
const double FILTER_ALPHA = 0.40;

// ===================== ADC SETTINGS =====================
const int RAW_AVG_SAMPLES = 3;
const unsigned long READY_TIMEOUT_MS = 500;

// ===================== SAFETY =====================
const double MAX_H1_CM = 18.0;
const double MAX_H2_CM = 16.0;

// ===================== MODES =====================
enum Mode {
  IDLE,
  FILLING,
  CONTROL
};

Mode mode = IDLE;

// ===================== VARIABLES =====================
double h1_f = 0.0;
double h2_f = 0.0;

bool filterInitialized = false;

double z_int = 0.0;
double pwm_cmd = 0.0;

unsigned long testStartMs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastControlMs = 0;

// ======================================================
// FUNCTIONS
// ======================================================

void setPumpPWM(int pwm) {

  if (pwm < 0)
    pwm = 0;

  if (pwm > 255)
    pwm = 255;

  analogWrite(PUMP_PIN, pwm);
}

void stopPump() {
  analogWrite(PUMP_PIN, 0);
}

bool readTM7711(int dtPin,
                int sckPin,
                long &valueOut) {

  unsigned long count = 0;

  unsigned long tStart = millis();

  while (digitalRead(dtPin) == HIGH) {

    if (millis() - tStart >
        READY_TIMEOUT_MS)
      return false;
  }

  for (int i = 0; i < 24; i++) {

    digitalWrite(sckPin, HIGH);
    delayMicroseconds(3);

    count <<= 1;

    digitalWrite(sckPin, LOW);
    delayMicroseconds(3);

    if (digitalRead(dtPin))
      count++;
  }

  digitalWrite(sckPin, HIGH);
  delayMicroseconds(3);

  digitalWrite(sckPin, LOW);
  delayMicroseconds(3);

  if (count & 0x800000UL)
    count |= 0xFF000000UL;

  valueOut = (long)count;

  return true;
}

bool readAveragedRaw(int dtPin,
                     int sckPin,
                     int nSamples,
                     long &rawMean) {

  double sum = 0.0;
  int valid = 0;

  for (int i = 0; i < nSamples; i++) {

    long x = 0;

    if (readTM7711(dtPin,
                   sckPin,
                   x)) {

      sum += (double)x;
      valid++;
    }
  }

  if (valid == 0)
    return false;

  rawMean =
    (long)round(sum / valid);

  return true;
}

double rawToCm1(long raw1) {
  return CAL1_A *
         (double)raw1 +
         CAL1_B;
}

double rawToCm2(long raw2) {
  return CAL2_A *
         (double)raw2 +
         CAL2_B;
}

void updateFilter(double h1,
                  double h2) {

  if (!filterInitialized) {

    h1_f = h1;
    h2_f = h2;

    filterInitialized = true;
  }
  else {

    h1_f =
      FILTER_ALPHA * h1 +
      (1.0 - FILTER_ALPHA) * h1_f;

    h2_f =
      FILTER_ALPHA * h2 +
      (1.0 - FILTER_ALPHA) * h2_f;
  }
}

void startTest() {

  filterInitialized = false;

  z_int = 0.0;
  pwm_cmd = 0.0;

  mode = FILLING;

  setPumpPWM(PWM_FILL);

  Serial.println();
  Serial.println("FSF_INTEGRAL_TEST_START");
  Serial.println("FILLING_TO_TARGET");
}

void stopAll() {

  stopPump();

  mode = IDLE;

  Serial.println("STOPPED");
}

void printData(unsigned long t_ms,
               long raw1,
               long raw2,
               double h1,
               double h2,
               double ref,
               double err,
               double z,
               double pwm) {

  Serial.print(t_ms);
  Serial.print(",");

  Serial.print(raw1);
  Serial.print(",");

  Serial.print(raw2);
  Serial.print(",");

  Serial.print(h1, 3);
  Serial.print(",");

  Serial.print(h2, 3);
  Serial.print(",");

  Serial.print(ref, 3);
  Serial.print(",");

  Serial.print(err, 3);
  Serial.print(",");

  Serial.print(z, 4);
  Serial.print(",");

  Serial.println(pwm, 2);
}

void handleCommands() {

  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == 'r' || c == 'R') {

      if (mode == IDLE)
        startTest();
    }

    if (c == 'e' || c == 'E') {
      stopAll();
    }
  }
}

// ======================================================
// SETUP
// ======================================================

void setup() {

  Serial.begin(115200);

  pinMode(DT1_PIN, INPUT);
  pinMode(SCK1_PIN, OUTPUT);

  pinMode(DT2_PIN, INPUT);
  pinMode(SCK2_PIN, OUTPUT);

  pinMode(PUMP_PIN, OUTPUT);

  digitalWrite(SCK1_PIN, LOW);
  digitalWrite(SCK2_PIN, LOW);

  stopPump();

  Serial.println();
  Serial.println("=== FULL STATE FEEDBACK + INTEGRAL CONTROL ===");
  Serial.println("r -> start test");
  Serial.println("e -> emergency stop");
}

// ======================================================
// LOOP
// ======================================================

void loop() {

  handleCommands();

  if (mode == IDLE)
    return;

  long raw1 = 0;
  long raw2 = 0;

  bool ok1 =
    readAveragedRaw(
      DT1_PIN,
      SCK1_PIN,
      RAW_AVG_SAMPLES,
      raw1);

  bool ok2 =
    readAveragedRaw(
      DT2_PIN,
      SCK2_PIN,
      RAW_AVG_SAMPLES,
      raw2);

  if (!(ok1 && ok2))
    return;

  double h1 = rawToCm1(raw1);
  double h2 = rawToCm2(raw2);

  updateFilter(h1, h2);

  if (h1_f >= MAX_H1_CM ||
      h2_f >= MAX_H2_CM) {

    Serial.println("SAFETY_STOP");

    stopAll();

    return;
  }

  unsigned long now = millis();

  // ===================== FILLING =====================
  if (mode == FILLING) {

    setPumpPWM(PWM_FILL);

    // بدء التحكم قريب جداً من المرجع
    if (h2_f >= 9.90) {

      mode = CONTROL;

      testStartMs = now;

      lastPrintMs = 0;
      lastControlMs = now;

      z_int = 0.0;

      setPumpPWM((int)round(U_STAR));

      Serial.println("CONTROL_BEGIN");

      Serial.println(
        "t_ms,raw1,raw2,h1_cm,h2_cm,ref_h2,error,z_int,pwm");
    }

    return;
  }

  // ===================== CONTROL =====================
  if (mode == CONTROL) {

    double dt =
      (now - lastControlMs) / 1000.0;

    if (dt <= 0.0)
      dt = 0.001;

    if (dt > 1.0)
      dt = 1.0;

    lastControlMs = now;

    // =====================
    // CONTROL ERROR
    // =====================

    double e =
      H2_REF - h2_f;

    // =====================
    // STATE DEVIATIONS
    // =====================

    double x1 =
      h1_f - H1_STAR;

    double x2 =
      h2_f - H2_STAR;

    // =====================
    // INTEGRAL CANDIDATE
    // =====================

    double z_candidate =
      z_int + e * dt;

    // =====================
    // UNSATURATED CONTROL
    // =====================

    double u_unsat =
      U_STAR
      - K1 * x1
      - K2 * x2
      - KI * z_candidate;

    // =====================
    // SATURATION
    // =====================

    double u_sat = u_unsat;

    if (u_sat > PWM_MAX)
      u_sat = PWM_MAX;

    if (u_sat < PWM_MIN)
      u_sat = PWM_MIN;

    // =====================
    // ANTI-WINDUP
    // =====================

    bool saturatedHigh =
      (u_unsat > PWM_MAX);

    bool saturatedLow =
      (u_unsat < PWM_MIN);

    if (!saturatedHigh &&
        !saturatedLow) {

      z_int = z_candidate;
    }
    else {

      if (saturatedHigh && e < 0)
        z_int = z_candidate;

      if (saturatedLow && e > 0)
        z_int = z_candidate;
    }

    // =====================
    // FINAL CONTROL SIGNAL
    // =====================

    pwm_cmd =
      U_STAR
      - K1 * x1
      - K2 * x2
      - KI * z_int;

    if (pwm_cmd > PWM_MAX)
      pwm_cmd = PWM_MAX;

    if (pwm_cmd < PWM_MIN)
      pwm_cmd = PWM_MIN;

    setPumpPWM(
      (int)round(pwm_cmd));

    unsigned long elapsed =
      now - testStartMs;

    // =====================
    // SERIAL PRINT
    // =====================

    if (now - lastPrintMs >=
        PRINT_INTERVAL_MS) {

      lastPrintMs = now;

      printData(elapsed,
                raw1,
                raw2,
                h1_f,
                h2_f,
                H2_REF,
                e,
                z_int,
                pwm_cmd);
    }

    // =====================
    // TEST END
    // =====================

    if (elapsed >=
        TEST_DURATION_MS) {

      stopPump();

      mode = IDLE;

      Serial.println(
        "TEST_COMPLETE");

      return;
    }
  }
}