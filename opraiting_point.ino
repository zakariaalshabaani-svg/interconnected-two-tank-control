#include <math.h>

// ===================== PINS =====================
const int DT1_PIN  = 3;
const int SCK1_PIN = 2;
const int DT2_PIN  = 4;
const int SCK2_PIN = 5;
const int PUMP_PIN = 9;

// ===================== CALIBRATION =====================
const double CAL1_A = 0.000018166098;
const double CAL1_B = 3.662016974106;

const double CAL2_A = 0.000020337814;
const double CAL2_B = -7.195050218115;

// ===================== TARGET =====================
const double H2_REF = 10.0;

// ===================== PWM SETTINGS =====================
const int PWM_FILL = 160;
const int PWM_MIN  = 60;
const int PWM_MAX  = 180;
const int PWM_INITIAL = 110;

// ===================== TEST TIMES =====================
const unsigned long FILL_STOP_H2_CM_x1000 = 9700; // 9.7 cm
const unsigned long PI_SETTLE_MS    = 30000UL;   // 30 s
const unsigned long PI_AVERAGE_MS   = 30000UL;   // 30 s
const unsigned long OPEN_LOOP_MS    = 30000UL;   // 30 s

// ===================== READING SETTINGS =====================
const int RAW_AVG_SAMPLES = 3;
const unsigned long READY_TIMEOUT_MS = 500;
const unsigned long PRINT_INTERVAL_MS = 150;
const double FILTER_ALPHA = 0.55;

// ===================== PI GAINS FOR BIAS SEARCH =====================
const double KP = 18.0;
const double KI = 0.25;

// ===================== SAFETY =====================
const double MAX_H1_CM = 18.0;
const double MAX_H2_CM = 16.0;

// ===================== STATES =====================
enum Mode {
  IDLE,
  FILLING,
  PI_SETTLE,
  PI_AVERAGE,
  OPEN_LOOP_VALIDATE
};

Mode mode = IDLE;

double h1_f = 0, h2_f = 0;
bool filterInitialized = false;

double integral = 0.0;
double currentPWM = 0.0;
double u_star = 0.0;

double sumH1 = 0, sumH2 = 0, sumU = 0;
unsigned long sampleCount = 0;

unsigned long modeStartMs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastControlMs = 0;

// ===================== FUNCTIONS =====================
void setPumpPWM(int pwm) {
  if (pwm < 0) pwm = 0;
  if (pwm > 255) pwm = 255;
  analogWrite(PUMP_PIN, pwm);
}

void stopPump() {
  analogWrite(PUMP_PIN, 0);
}

bool readTM7711(int dtPin, int sckPin, long &valueOut) {
  unsigned long count = 0;
  unsigned long tStart = millis();

  while (digitalRead(dtPin) == HIGH) {
    if (millis() - tStart > READY_TIMEOUT_MS) return false;
  }

  for (int i = 0; i < 24; i++) {
    digitalWrite(sckPin, HIGH);
    delayMicroseconds(3);
    count <<= 1;
    digitalWrite(sckPin, LOW);
    delayMicroseconds(3);
    if (digitalRead(dtPin)) count++;
  }

  digitalWrite(sckPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(sckPin, LOW);
  delayMicroseconds(3);

  if (count & 0x800000UL) count |= 0xFF000000UL;
  valueOut = (long)count;
  return true;
}

bool readAveragedRaw(int dtPin, int sckPin, int nSamples, long &rawMean) {
  double sum = 0;
  int valid = 0;

  for (int i = 0; i < nSamples; i++) {
    long x;
    if (readTM7711(dtPin, sckPin, x)) {
      sum += x;
      valid++;
    }
  }

  if (valid == 0) return false;
  rawMean = (long)round(sum / valid);
  return true;
}

double rawToCm1(long raw1) {
  return CAL1_A * raw1 + CAL1_B;
}

double rawToCm2(long raw2) {
  return CAL2_A * raw2 + CAL2_B;
}

void updateFilter(double h1, double h2) {
  if (!filterInitialized) {
    h1_f = h1;
    h2_f = h2;
    filterInitialized = true;
  } else {
    h1_f = FILTER_ALPHA * h1 + (1.0 - FILTER_ALPHA) * h1_f;
    h2_f = FILTER_ALPHA * h2 + (1.0 - FILTER_ALPHA) * h2_f;
  }
}

void resetAverages() {
  sumH1 = 0;
  sumH2 = 0;
  sumU = 0;
  sampleCount = 0;
}

void printData(unsigned long t, long raw1, long raw2, double h1, double h2, int pwm, const char* phase) {
  Serial.print(t);
  Serial.print(",");
  Serial.print(raw1);
  Serial.print(",");
  Serial.print(raw2);
  Serial.print(",");
  Serial.print(h1, 3);
  Serial.print(",");
  Serial.print(h2, 3);
  Serial.print(",");
  Serial.print(pwm);
  Serial.print(",");
  Serial.println(phase);
}

void startTest() {
  filterInitialized = false;
  integral = 0;
  currentPWM = PWM_INITIAL;
  resetAverages();

  mode = FILLING;
  modeStartMs = millis();
  lastPrintMs = 0;
  lastControlMs = millis();

  setPumpPWM(PWM_FILL);

  Serial.println();
  Serial.println("OPERATING_POINT_SEARCH_START");
  Serial.println("t_ms,raw1,raw2,h1_cm,h2_cm,pwm,phase");
}

void stopAll() {
  stopPump();
  mode = IDLE;
  Serial.println("STOPPED");
}

void finishTest() {
  stopPump();

  double h1_star = sumH1 / sampleCount;
  double h2_star = sumH2 / sampleCount;
  double u_open  = sumU  / sampleCount;

  Serial.println();
  Serial.println("=== FINAL OPERATING POINT ===");
  Serial.print("u_star_pwm = ");
  Serial.println(u_open, 4);
  Serial.print("h1_star_cm = ");
  Serial.println(h1_star, 4);
  Serial.print("h2_star_cm = ");
  Serial.println(h2_star, 4);
  Serial.print("sample_count = ");
  Serial.println(sampleCount);
  Serial.println("RESULT_READY");

  mode = IDLE;
}

void handleCommands() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == 'r' || c == 'R') {
      if (mode == IDLE) startTest();
    }

    if (c == 'e' || c == 'E') {
      stopAll();
    }
  }
}

// ===================== SETUP =====================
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

  Serial.println("=== PROFESSIONAL OPERATING POINT SEARCH ===");
  Serial.println("r -> start");
  Serial.println("e -> emergency stop");
}

// ===================== LOOP =====================
void loop() {
  handleCommands();

  if (mode == IDLE) return;

  long raw1, raw2;
  bool ok1 = readAveragedRaw(DT1_PIN, SCK1_PIN, RAW_AVG_SAMPLES, raw1);
  bool ok2 = readAveragedRaw(DT2_PIN, SCK2_PIN, RAW_AVG_SAMPLES, raw2);

  if (!(ok1 && ok2)) return;

  double h1 = rawToCm1(raw1);
  double h2 = rawToCm2(raw2);
  updateFilter(h1, h2);

  if (h1_f >= MAX_H1_CM || h2_f >= MAX_H2_CM) {
    Serial.println("SAFETY_STOP");
    stopAll();
    return;
  }

  unsigned long now = millis();

  // ===================== FILL =====================
  if (mode == FILLING) {
    setPumpPWM(PWM_FILL);

    if (h2_f >= 9.7) {
      currentPWM = PWM_INITIAL;
      setPumpPWM((int)currentPWM);

      mode = PI_SETTLE;
      modeStartMs = now;
      lastControlMs = now;

      Serial.println("MODE,PI_SETTLE");
    }
  }

  // ===================== PI SETTLE =====================
  else if (mode == PI_SETTLE || mode == PI_AVERAGE) {
    double dt = (now - lastControlMs) / 1000.0;
    if (dt <= 0) dt = 0.001;
    lastControlMs = now;

    double error = H2_REF - h2_f;

    integral += error * dt;
    if (integral > 80) integral = 80;
    if (integral < -80) integral = -80;

    currentPWM = PWM_INITIAL + KP * error + KI * integral;

    if (currentPWM > PWM_MAX) currentPWM = PWM_MAX;
    if (currentPWM < PWM_MIN) currentPWM = PWM_MIN;

    setPumpPWM((int)round(currentPWM));

    if (mode == PI_SETTLE && (now - modeStartMs >= PI_SETTLE_MS)) {
      mode = PI_AVERAGE;
      modeStartMs = now;
      resetAverages();
      Serial.println("MODE,PI_AVERAGE");
    }

    if (mode == PI_AVERAGE) {
      sumH1 += h1_f;
      sumH2 += h2_f;
      sumU  += currentPWM;
      sampleCount++;

      if (now - modeStartMs >= PI_AVERAGE_MS) {
        u_star = sumU / sampleCount;

        mode = OPEN_LOOP_VALIDATE;
        modeStartMs = now;
        resetAverages();

        setPumpPWM((int)round(u_star));

        Serial.print("ESTIMATED_U_STAR,");
        Serial.println(u_star, 4);
        Serial.println("MODE,OPEN_LOOP_VALIDATE");
      }
    }
  }

  // ===================== OPEN LOOP VALIDATION =====================
  else if (mode == OPEN_LOOP_VALIDATE) {
    setPumpPWM((int)round(u_star));

    sumH1 += h1_f;
    sumH2 += h2_f;
    sumU  += u_star;
    sampleCount++;

    if (now - modeStartMs >= OPEN_LOOP_MS) {
      finishTest();
      return;
    }
  }

  // ===================== PRINT =====================
  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;

    const char* phase = "UNKNOWN";
    if (mode == FILLING) phase = "FILLING";
    else if (mode == PI_SETTLE) phase = "PI_SETTLE";
    else if (mode == PI_AVERAGE) phase = "PI_AVERAGE";
    else if (mode == OPEN_LOOP_VALIDATE) phase = "OPEN_LOOP";

    printData(now - modeStartMs, raw1, raw2, h1_f, h2_f, (int)round(currentPWM), phase);
  }
}