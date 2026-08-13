#include <math.h>

// ==========================================================
// TM7711 Dual-Sensor RAW Reference Logger
// Arduino Uno
//
// Sensor 1:
//   SCK -> pin 2
//   OUT -> pin 3
//
// Sensor 2:
//   SCK -> pin 5
//   OUT -> pin 4
//
// الهدف:
// - جمع بيانات خام نظيفة للحساسين معًا
// - إدخال وسم النقطة المرجعية من Serial Monitor (مثل 0 أو 4 أو 8 أو 12)
// - انتظار استقرار الماء
// - تجاهل عدة قراءات أولية
// - أخذ عينات متبادلة من الحساسين
// - طباعة ملخص CSV خام فقط جاهز للتحليل في MATLAB
//
// الإعدادات في Serial Monitor:
// - Baud: 115200
// - Line ending: Newline أو Both NL & CR
// ==========================================================

// ------------------------- Pins ---------------------------
const int DT1_PIN = 3;
const int SCK1_PIN = 2;

const int DT2_PIN = 4;
const int SCK2_PIN = 5;

// ------------------- Acquisition setup --------------------
const int TARGET_SAMPLES        = 25;
const int DISCARD_SAMPLES       = 8;
const int MAX_ATTEMPTS_PER_READ = 3;
const int INTER_SAMPLE_DELAY_MS = 40;
const int SETTLING_TIME_MS      = 4000;
const unsigned long READY_TIMEOUT_MS = 1000;

// إذا أردت طباعة كل العينات الخام أيضًا
const bool PRINT_RAW_SAMPLES = false;

// ---------------------- Statistics ------------------------
struct Stats {
  long minVal;
  long maxVal;
  double mean;
  double stddev;
  int n;
  bool valid;
};

// ---------------------- Utilities -------------------------
void flushSerialLine() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

bool readTM7711(int dtPin, int sckPin, long &valueOut) {
  unsigned long count = 0;
  unsigned long t0 = millis();

  while (digitalRead(dtPin) == HIGH) {
    if (millis() - t0 > READY_TIMEOUT_MS) {
      return false;
    }
  }

  for (int i = 0; i < 24; i++) {
    digitalWrite(sckPin, HIGH);
    delayMicroseconds(5);

    count <<= 1;

    digitalWrite(sckPin, LOW);
    delayMicroseconds(5);

    if (digitalRead(dtPin)) {
      count++;
    }
  }

  digitalWrite(sckPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(sckPin, LOW);
  delayMicroseconds(5);

  if (count & 0x800000UL) {
    count |= 0xFF000000UL;
  }

  valueOut = (long)count;
  return true;
}

bool readWithRetries(int dtPin, int sckPin, long &valueOut) {
  for (int k = 0; k < MAX_ATTEMPTS_PER_READ; k++) {
    if (readTM7711(dtPin, sckPin, valueOut)) {
      return true;
    }
    delay(10);
  }
  return false;
}

Stats computeStats(long *data, int n) {
  Stats s;
  s.n = n;
  s.valid = false;
  s.minVal = 0;
  s.maxVal = 0;
  s.mean = 0.0;
  s.stddev = 0.0;

  if (n <= 0) return s;

  long minV = data[0];
  long maxV = data[0];
  double sum = 0.0;

  for (int i = 0; i < n; i++) {
    if (data[i] < minV) minV = data[i];
    if (data[i] > maxV) maxV = data[i];
    sum += data[i];
  }

  double mean = sum / n;

  double var = 0.0;
  for (int i = 0; i < n; i++) {
    double d = data[i] - mean;
    var += d * d;
  }

  double stddev = (n > 1) ? sqrt(var / (n - 1)) : 0.0;

  s.minVal = minV;
  s.maxVal = maxV;
  s.mean = mean;
  s.stddev = stddev;
  s.valid = true;

  return s;
}

bool isNumericString(String line) {
  line.trim();
  if (line.length() == 0) return false;

  bool hasDigit = false;
  for (unsigned int i = 0; i < line.length(); i++) {
    char c = line.charAt(i);

    if (c >= '0' && c <= '9') {
      hasDigit = true;
      continue;
    }

    if (c == '.' || c == '-' || c == '+' || c == ' ') {
      continue;
    }

    return false;
  }

  return hasDigit;
}

// قراءة وسم النقطة المرجعية من الـ Serial
bool readPointTagFromSerial(float &pointTag) {
  if (!Serial.available()) return false;

  String line = Serial.readStringUntil('\n');
  line.trim();

  if (!isNumericString(line)) {
    Serial.print("Invalid input: ");
    Serial.println(line);
    Serial.println("Please enter a numeric point tag, e.g. 0, 4, 8, 12");
    return false;
  }

  pointTag = line.toFloat();
  return true;
}

void discardInitialReads() {
  long dummy;

  for (int i = 0; i < DISCARD_SAMPLES; i++) {
    readWithRetries(DT1_PIN, SCK1_PIN, dummy);
    readWithRetries(DT2_PIN, SCK2_PIN, dummy);
    delay(INTER_SAMPLE_DELAY_MS);
  }
}

void collectAlternatingSamples(long *samples1, int &n1, long *samples2, int &n2) {
  n1 = 0;
  n2 = 0;

  int safetyCounter = 0;
  const int MAX_TOTAL_LOOPS = 300;

  while ((n1 < TARGET_SAMPLES || n2 < TARGET_SAMPLES) && safetyCounter < MAX_TOTAL_LOOPS) {
    long x1, x2;

    if (n1 < TARGET_SAMPLES) {
      if (readWithRetries(DT1_PIN, SCK1_PIN, x1)) {
        samples1[n1++] = x1;
      }
    }

    if (n2 < TARGET_SAMPLES) {
      if (readWithRetries(DT2_PIN, SCK2_PIN, x2)) {
        samples2[n2++] = x2;
      }
    }

    safetyCounter++;
    delay(INTER_SAMPLE_DELAY_MS);
  }
}

void printRawArray(const char *label, long *data, int n) {
  Serial.print(label);
  Serial.print(",");

  for (int i = 0; i < n; i++) {
    Serial.print(data[i]);
    if (i < n - 1) Serial.print(",");
  }
  Serial.println();
}

// ------------------------- Setup --------------------------
void setup() {
  Serial.begin(115200);

  pinMode(DT1_PIN, INPUT);
  pinMode(SCK1_PIN, OUTPUT);

  pinMode(DT2_PIN, INPUT);
  pinMode(SCK2_PIN, OUTPUT);

  digitalWrite(SCK1_PIN, LOW);
  digitalWrite(SCK2_PIN, LOW);

  Serial.println();
  Serial.println("=== TM7711 Dual-Sensor RAW Reference Logger ===");
  Serial.println("Sensor 1: DT=3, SCK=2");
  Serial.println("Sensor 2: DT=4, SCK=5");
  Serial.println();
  Serial.println("Enter the reference point tag, then press Enter.");
  Serial.println("Examples: 0, 4, 8, 12");
  Serial.println();
  Serial.println("CSV_HEADER:");
  Serial.println("run_id,point_tag,n1,mean1,std1,min1,max1,n2,mean2,std2,min2,max2");
  if (PRINT_RAW_SAMPLES) {
    Serial.println("RAW_HEADER:");
    Serial.println("RAW1,<25 raw values>");
    Serial.println("RAW2,<25 raw values>");
  }
  Serial.println();
}

// -------------------------- Loop --------------------------
void loop() {
  static unsigned long runId = 1;

  float pointTag;
  if (!readPointTagFromSerial(pointTag)) {
    return;
  }

  long samples1[TARGET_SAMPLES];
  long samples2[TARGET_SAMPLES];
  int n1 = 0;
  int n2 = 0;

  Serial.println();
  Serial.print("Reference point tag = ");
  Serial.println(pointTag, 3);

  Serial.print("Waiting for settling: ");
  Serial.print(SETTLING_TIME_MS / 1000.0, 1);
  Serial.println(" s");

  delay(SETTLING_TIME_MS);

  Serial.println("Discarding initial reads...");
  discardInitialReads();

  Serial.println("Collecting raw samples...");
  collectAlternatingSamples(samples1, n1, samples2, n2);

  Stats s1 = computeStats(samples1, n1);
  Stats s2 = computeStats(samples2, n2);

  if (n1 < TARGET_SAMPLES) {
    Serial.print("WARNING: Sensor 1 collected only ");
    Serial.print(n1);
    Serial.print(" / ");
    Serial.println(TARGET_SAMPLES);
  }

  if (n2 < TARGET_SAMPLES) {
    Serial.print("WARNING: Sensor 2 collected only ");
    Serial.print(n2);
    Serial.print(" / ");
    Serial.println(TARGET_SAMPLES);
  }

  // CSV summary
  Serial.print(runId);
  Serial.print(",");
  Serial.print(pointTag, 3);
  Serial.print(",");

  Serial.print(s1.n);
  Serial.print(",");
  Serial.print(s1.mean, 3);
  Serial.print(",");
  Serial.print(s1.stddev, 3);
  Serial.print(",");
  Serial.print(s1.minVal);
  Serial.print(",");
  Serial.print(s1.maxVal);
  Serial.print(",");

  Serial.print(s2.n);
  Serial.print(",");
  Serial.print(s2.mean, 3);
  Serial.print(",");
  Serial.print(s2.stddev, 3);
  Serial.print(",");
  Serial.print(s2.minVal);
  Serial.print(",");
  Serial.println(s2.maxVal);

  if (PRINT_RAW_SAMPLES) {
    printRawArray("RAW1", samples1, n1);
    printRawArray("RAW2", samples2, n2);
  }

  Serial.println("Done.");
  Serial.println();

  runId++;
  flushSerialLine();
}