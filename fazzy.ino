#include <math.h>
#include <avr/pgmspace.h>

// =====================================================
// PINS
// =====================================================
const int DT1_PIN  = 3;
const int SCK1_PIN = 2;

const int DT2_PIN  = 4;
const int SCK2_PIN = 5;

const int PUMP_PIN = 9;

// =====================================================
// FINAL CALIBRATION
// =====================================================
const double CAL1_A = 0.000020760200;
const double CAL1_B = -8.045666080185;

const double CAL2_A = 0.000016943839;
const double CAL2_B = 3.257779372020;

// لا نستخدم offset الآن إلا إذا أثبت التحقق عند 10 cm أنه ضروري
const double CAL2_OFFSET = 0.0;

// =====================================================
// REFERENCE
// =====================================================
const double REF_H2 = 10.0;
const double START_CONTROL_LEVEL = 9.80;

// =====================================================
// FUZZY TABLE SETTINGS
// =====================================================
const double E_MIN  = -1.5;
const double E_MAX  =  1.5;

const double DE_MIN = -0.3;
const double DE_MAX =  0.3;

const int N_E  = 21;
const int N_DE = 21;

// =====================================================
// PWM SETTINGS
// =====================================================
const int PWM_MIN   = 100;
const int PWM_MAX   = 170;

const int PWM_FILL  = 160;
const int PWM_START = 110;

// =====================================================
// FILTER
// =====================================================
const double ALPHA = 0.55;

// =====================================================
// SAFETY
// =====================================================
const double MAX_H1 = 18.0;
const double MAX_H2 = 16.0;

// =====================================================
// TIMING
// =====================================================
const unsigned long PRINT_DT  = 250;
const unsigned long TEST_TIME = 70000UL;
const unsigned long READY_TIMEOUT_MS = 500;

// =====================================================
// MODES
// =====================================================
enum Mode {
  IDLE,
  FILLING,
  FUZZY_CONTROL
};

Mode mode = IDLE;

// =====================================================
// VARIABLES
// =====================================================
double h1_f = 0.0;
double h2_f = 0.0;

bool filterInit = false;

double e_prev = 0.0;
double pwm = PWM_START;

unsigned long t0 = 0;
unsigned long lastPrint = 0;
unsigned long lastControl = 0;

// =====================================================
// FUZZY TABLE: dPWM
// =====================================================
const float FUZZY_TABLE[21][21] PROGMEM = {
{-18.79,-18.79,-18.79,-18.79,-18.79,-18.23,-18.02,-18.61,-18.33,-17.53,-18.79,-12.17,-8.00,-7.65,-6.45,-4.99,-0.00,-0.00,-0.00,-0.00,-0.00},
{-18.79,-18.79,-18.79,-18.79,-18.79,-18.23,-18.02,-18.61,-18.33,-17.53,-18.79,-12.17,-8.00,-7.65,-6.45,-4.99,-0.00,-0.00,-0.00,-0.00,-0.00},
{-18.79,-18.79,-18.79,-18.79,-18.79,-18.23,-18.02,-18.61,-18.33,-17.53,-18.79,-12.17,-8.00,-7.65,-6.45,-4.99,-0.00,-0.00,-0.00,-0.00,-0.00},
{-18.79,-18.79,-18.79,-18.79,-18.79,-18.23,-18.02,-18.61,-18.33,-17.53,-18.79,-12.17,-8.00,-7.65,-6.45,-4.99,-0.00,-0.00,-0.00,-0.00,-0.00},
{-18.79,-18.79,-18.79,-18.79,-18.79,-18.23,-18.02,-18.61,-18.33,-17.53,-18.79,-12.17,-8.00,-7.65,-6.45,-4.99,-0.00,-0.00,-0.00,-0.00,-0.00},
{-18.16,-18.16,-18.16,-18.16,-18.16,-15.46,-14.96,-15.25,-15.25,-13.63,-15.25,-10.32,-6.71,-4.60,-1.48,0.28,5.19,5.19,5.19,5.19,5.19},
{-18.16,-18.16,-18.16,-18.16,-18.16,-15.46,-12.63,-11.96,-11.96,-13.01,-11.96,-10.26,-5.19,-2.89,0.48,2.01,6.71,6.71,6.71,6.71,6.71},
{-18.79,-18.79,-18.79,-18.79,-18.79,-15.59,-12.63,-9.35,-8.00,-8.00,-8.00,-5.56,-0.00,2.77,5.57,6.85,8.00,8.00,8.00,8.00,8.00},
{-18.16,-18.16,-18.16,-18.16,-18.16,-15.46,-12.63,-9.49,-8.00,-8.00,-8.00,-5.56,-0.00,2.97,5.57,6.83,8.00,8.00,8.00,8.00,8.00},
{-13.94,-13.94,-13.94,-13.94,-13.94,-13.52,-13.28,-10.22,-8.00,-6.53,-6.53,-0.00,5.73,5.73,6.10,6.26,8.00,8.00,8.00,8.00,8.00},
{-8.00,-8.00,-8.00,-8.00,-8.00,-8.00,-8.00,-8.00,-8.00,-6.64,-0.00,6.64,8.00,8.00,8.00,8.00,8.00,8.00,8.00,8.00,8.00},
{-8.00,-8.00,-8.00,-8.00,-8.00,-6.26,-6.10,-5.73,-5.73,-0.00,6.53,6.53,8.00,10.22,13.28,13.52,13.94,13.94,13.94,13.94,13.94},
{-8.00,-8.00,-8.00,-8.00,-8.00,-6.83,-5.57,-2.97,-0.00,5.56,8.00,8.00,8.00,9.49,12.63,15.46,18.16,18.16,18.16,18.16,18.16},
{-8.00,-8.00,-8.00,-8.00,-8.00,-6.85,-5.57,-2.77,-0.00,5.56,8.00,8.00,8.00,9.35,12.63,15.59,18.79,18.79,18.79,18.79,18.79},
{-6.71,-6.71,-6.71,-6.71,-6.71,-2.01,-0.48,2.89,5.19,10.26,11.96,13.01,11.96,11.96,12.63,15.46,18.16,18.16,18.16,18.16,18.16},
{-5.19,-5.19,-5.19,-5.19,-5.19,-0.28,1.48,4.60,6.71,10.32,15.25,13.63,15.25,15.25,14.96,15.46,18.16,18.16,18.16,18.16,18.16},
{-0.00,-0.00,-0.00,-0.00,-0.00,4.99,6.45,7.65,8.00,12.17,18.79,17.53,18.33,18.61,18.02,18.23,18.79,18.79,18.79,18.79,18.79},
{-0.00,-0.00,-0.00,-0.00,-0.00,4.99,6.45,7.65,8.00,12.17,18.79,17.53,18.33,18.61,18.02,18.23,18.79,18.79,18.79,18.79,18.79},
{-0.00,-0.00,-0.00,-0.00,-0.00,4.99,6.45,7.65,8.00,12.17,18.79,17.53,18.33,18.61,18.02,18.23,18.79,18.79,18.79,18.79,18.79},
{-0.00,-0.00,-0.00,-0.00,-0.00,4.99,6.45,7.65,8.00,12.17,18.79,17.53,18.33,18.61,18.02,18.23,18.79,18.79,18.79,18.79,18.79},
{-0.00,-0.00,-0.00,-0.00,-0.00,4.99,6.45,7.65,8.00,12.17,18.79,17.53,18.33,18.61,18.02,18.23,18.79,18.79,18.79,18.79,18.79}
};

// =====================================================
// BASIC FUNCTIONS
// =====================================================
void setPWM(double u) {
  if (u < PWM_MIN) u = PWM_MIN;
  if (u > PWM_MAX) u = PWM_MAX;

  analogWrite(PUMP_PIN, (int)round(u));
}

void stopPump() {
  analogWrite(PUMP_PIN, 0);
}

double rawToCm1(long raw) {
  return CAL1_A * (double)raw + CAL1_B;
}

double rawToCm2(long raw) {
  return CAL2_A * (double)raw + CAL2_B + CAL2_OFFSET;
}

bool readTM7711(int dtPin, int sckPin, long &valueOut) {
  unsigned long count = 0;
  unsigned long tStart = millis();

  while (digitalRead(dtPin) == HIGH) {
    if (millis() - tStart > READY_TIMEOUT_MS) {
      return false;
    }
  }

  for (int i = 0; i < 24; i++) {
    digitalWrite(sckPin, HIGH);
    delayMicroseconds(3);

    count <<= 1;

    digitalWrite(sckPin, LOW);
    delayMicroseconds(3);

    if (digitalRead(dtPin)) {
      count++;
    }
  }

  digitalWrite(sckPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(sckPin, LOW);
  delayMicroseconds(3);

  if (count & 0x800000UL) {
    count |= 0xFF000000UL;
  }

  valueOut = (long)count;
  return true;
}

bool readAverageRaw(int dtPin, int sckPin, int samples, long &rawMean) {
  double sum = 0.0;
  int valid = 0;

  for (int i = 0; i < samples; i++) {
    long r = 0;

    if (readTM7711(dtPin, sckPin, r)) {
      sum += (double)r;
      valid++;
    }

    delay(2);
  }

  if (valid == 0) return false;

  rawMean = (long)round(sum / valid);
  return true;
}

void updateFilter(double h1, double h2) {
  if (!filterInit) {
    h1_f = h1;
    h2_f = h2;
    filterInit = true;
  } else {
    h1_f = ALPHA * h1 + (1.0 - ALPHA) * h1_f;
    h2_f = ALPHA * h2 + (1.0 - ALPHA) * h2_f;
  }
}

float fuzzyLookup(double e, double de) {
  e  = constrain(e,  E_MIN,  E_MAX);
  de = constrain(de, DE_MIN, DE_MAX);

  double e_pos  = (e  - E_MIN)  / (E_MAX  - E_MIN)  * (N_E  - 1);
  double de_pos = (de - DE_MIN) / (DE_MAX - DE_MIN) * (N_DE - 1);

  int i0 = floor(e_pos);
  int j0 = floor(de_pos);

  int i1 = i0 + 1;
  int j1 = j0 + 1;

  if (i1 >= N_E)  i1 = N_E - 1;
  if (j1 >= N_DE) j1 = N_DE - 1;

  double fi = e_pos  - i0;
  double fj = de_pos - j0;

  double q11 = pgm_read_float(&(FUZZY_TABLE[i0][j0]));
  double q21 = pgm_read_float(&(FUZZY_TABLE[i1][j0]));
  double q12 = pgm_read_float(&(FUZZY_TABLE[i0][j1]));
  double q22 = pgm_read_float(&(FUZZY_TABLE[i1][j1]));

  double q1 = q11 * (1.0 - fi) + q21 * fi;
  double q2 = q12 * (1.0 - fi) + q22 * fi;

  return q1 * (1.0 - fj) + q2 * fj;
}

void printData(unsigned long t_ms,
               double h1,
               double h2,
               double e,
               double de,
               double dpwm,
               double pwmOut) {
  Serial.print(t_ms);
  Serial.print(",");

  Serial.print(h1, 3);
  Serial.print(",");

  Serial.print(h2, 3);
  Serial.print(",");

  Serial.print(e, 3);
  Serial.print(",");

  Serial.print(de, 4);
  Serial.print(",");

  Serial.print(dpwm, 3);
  Serial.print(",");

  Serial.println(pwmOut, 2);
}

void startTest() {
  mode = FILLING;

  filterInit = false;
  e_prev = 0.0;
  pwm = PWM_FILL;

  t0 = millis();
  lastPrint = 0;
  lastControl = millis();

  setPWM(PWM_FILL);

  Serial.println("FILLING_MODE");
}

// =====================================================
// SETUP
// =====================================================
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

  Serial.println("=== HYBRID INCREMENTAL FUZZY CONTROLLER ===");
  Serial.println("SEND r TO START");
  Serial.println("SEND e TO STOP");
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  // =========================
  // COMMANDS
  // =========================
  if (Serial.available()) {
    char c = Serial.read();

    if (c == 'r' || c == 'R') {
      if (mode == IDLE) {
        startTest();
      }
    }

    if (c == 'e' || c == 'E') {
      stopPump();
      mode = IDLE;
      Serial.println("STOPPED");
    }
  }

  if (mode == IDLE) return;

  // =========================
  // READ SENSORS
  // =========================
  long raw1 = 0;
  long raw2 = 0;

  bool ok1 = readAverageRaw(DT1_PIN, SCK1_PIN, 3, raw1);
  bool ok2 = readAverageRaw(DT2_PIN, SCK2_PIN, 3, raw2);

  if (!(ok1 && ok2)) return;

  double h1 = rawToCm1(raw1);
  double h2 = rawToCm2(raw2);

  updateFilter(h1, h2);

  // =========================
  // SAFETY
  // =========================
  if (h1_f >= MAX_H1 || h2_f >= MAX_H2) {
    stopPump();
    mode = IDLE;
    Serial.println("SAFETY_STOP");
    return;
  }

  unsigned long now = millis();

  // =========================
  // FILLING MODE
  // =========================
  if (mode == FILLING) {
    setPWM(PWM_FILL);

    if (h2_f >= START_CONTROL_LEVEL) {
      mode = FUZZY_CONTROL;

      pwm = PWM_START;
      e_prev = REF_H2 - h2_f;

      t0 = millis();
      lastPrint = 0;
      lastControl = millis();

      setPWM(pwm);

      Serial.println("FUZZY_CONTROL_BEGIN");
      Serial.println("t,h1,h2,e,de,dpwm,pwm");
    }

    return;
  }

  // =========================
  // FUZZY CONTROL MODE
  // =========================
  if (mode == FUZZY_CONTROL) {
    double e = REF_H2 - h2_f;

    double dt = (now - lastControl) / 1000.0;
    if (dt <= 0.0) dt = 0.001;
    if (dt > 1.0) dt = 1.0;

    double de = (e - e_prev);
    e_prev = e;
    lastControl = now;

    double dpwm = fuzzyLookup(e, de);

    // Incremental fuzzy action
    pwm += dpwm * 0.08;

    // Small stabilizing correction near reference
    if (h2_f > 10.15) pwm -= 0.30;
    if (h2_f < 9.85)  pwm += 0.20;

    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < PWM_MIN) pwm = PWM_MIN;

    setPWM(pwm);

    unsigned long elapsed = millis() - t0;

    if (now - lastPrint >= PRINT_DT) {
      lastPrint = now;
      printData(elapsed, h1_f, h2_f, e, de, dpwm, pwm);
    }

    if (elapsed >= TEST_TIME) {
      stopPump();
      mode = IDLE;
      Serial.println("TEST_COMPLETE");
      return;
    }
  }
}