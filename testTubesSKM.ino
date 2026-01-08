#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

Servo tutup;
LiquidCrystal_I2C lcd(0x27, 16, 2);

int trigPin = 9;
int echoPin = 8;
long duration;
float distance;
float filteredDistance = 0;

/* ===================== FILTER JARAK (NO PID) ===================== */
const float ALPHA = 0.30f;      // 0.1 halus, 0.3 sedang, 0.5 cepat
bool filterInitialized = false;

/* ===================== PID SERVO ===================== */
float currentAngle = 0;        // disamakan dengan posisi awal servo
float targetAngle  = 90;

float Kp_servo = 0.28;
float Ki_servo = 0.9;
float Kd_servo = 0.18;
float servoErrorSum = 0;
float lastServoError = 0;

/* ======================= STEP RESPONSE METRICS ======================= */
bool stepActive = false;
float stepY0 = 0;
float stepYf = 0;
float stepAmp = 0;
unsigned long stepT0 = 0;

bool gotT10 = false, gotT50 = false, gotT90 = false;
unsigned long t10 = 0, t50 = 0, t90 = 0;

float peakY = 0;
unsigned long tPeak = 0;

bool inBand = false;
unsigned long bandEnterTime = 0;

unsigned long Td_ms = 0, Tr_ms = 0, Tp_ms = 0, Ts_ms = 0;
float OS_percent = 0;

const float SETTLE_BAND_RATIO = 0.02;        // ±2%
const unsigned long SETTLE_HOLD_MS = 300;    // harus stabil 300 ms
const unsigned long STEP_TIMEOUT_MS = 5000;

static inline bool crossed(float y, float threshold, float amp) {
  // step naik: y >= threshold
  // step turun: y <= threshold
  return (amp >= 0) ? (y >= threshold) : (y <= threshold);
}

void startStepMeasurement(float newTarget) {
  stepActive = true;

  stepY0 = currentAngle;
  stepYf = newTarget;
  stepAmp = stepYf - stepY0;
  stepT0 = millis();

  gotT10 = gotT50 = gotT90 = false;
  t10 = t50 = t90 = 0;

  peakY = currentAngle;         // step naik => cari max, step turun => cari min
  tPeak = stepT0;

  inBand = false;
  bandEnterTime = 0;

  Serial.println("\n================ STEP START ================");
  Serial.print("y0="); Serial.print(stepY0);
  Serial.print("  yf="); Serial.print(stepYf);
  Serial.print("  amp="); Serial.println(stepAmp);
}

void printMetricsTable() {
  Serial.println("\n============== STEP METRICS (TABLE) ==============");
  Serial.println("Metric\tValue\tUnit\tNotes");
  Serial.print("Td\t"); Serial.print(Td_ms); Serial.println("\tms\t(50%)");
  Serial.print("Tr\t"); Serial.print(Tr_ms); Serial.println("\tms\t(10%-90%)");
  Serial.print("Tp\t"); Serial.print(Tp_ms); Serial.println("\tms\t(peak)");
  Serial.print("Ts\t"); Serial.print(Ts_ms); Serial.println("\tms\t(±2% band hold)");
  Serial.print("OS\t"); Serial.print(OS_percent, 2); Serial.println("\t%\t(overshoot)");
  Serial.println("==================================================\n");
}

void updateStepMetrics() {
  if (!stepActive) return;

  unsigned long now = millis();

  // kalau step terlalu kecil, stop
  if (abs(stepAmp) < 1e-3) { stepActive = false; return; }

  float y = currentAngle;

  // 10/50/90% threshold
  float y10 = stepY0 + 0.10f * stepAmp;
  float y50 = stepY0 + 0.50f * stepAmp;
  float y90 = stepY0 + 0.90f * stepAmp;

  if (!gotT10 && crossed(y, y10, stepAmp)) { gotT10 = true; t10 = now - stepT0; }
  if (!gotT50 && crossed(y, y50, stepAmp)) { gotT50 = true; t50 = now - stepT0; }
  if (!gotT90 && crossed(y, y90, stepAmp)) { gotT90 = true; t90 = now - stepT0; }

  // Peak tracking: step naik => max, step turun => min
  if (stepAmp >= 0) {
    if (y > peakY) { peakY = y; tPeak = now; }
  } else {
    if (y < peakY) { peakY = y; tPeak = now; }
  }

  // settling band
  float band = SETTLE_BAND_RATIO * abs(stepAmp);
  if (band < 0.5f) band = 0.5f;

  if (abs(y - stepYf) <= band) {
    if (!inBand) { inBand = true; bandEnterTime = now; }
  } else {
    inBand = false;
    bandEnterTime = 0;
  }

  bool settled = inBand && (now - bandEnterTime >= SETTLE_HOLD_MS);
  bool timeout = (now - stepT0 >= STEP_TIMEOUT_MS);

  if (settled || timeout) {
    Td_ms = gotT50 ? t50 : 0;
    Tr_ms = (gotT10 && gotT90) ? (t90 - t10) : 0;
    Tp_ms = tPeak - stepT0;

    // Overshoot magnitude (selalu positif)
    float os_mag = (stepAmp >= 0) ? (peakY - stepYf) : (stepYf - peakY);
    if (os_mag < 0) os_mag = 0;
    OS_percent = (os_mag / abs(stepAmp)) * 100.0f;

    Ts_ms = settled ? (bandEnterTime - stepT0) : 0;

    printMetricsTable();  // <<< OUTPUT MODEL TABEL

    stepActive = false;
  }
}

void setup() {
  Serial.begin(9600);

  // Setup Servo
  tutup.attach(6);
  currentAngle = 90;
  targetAngle  = 90;
  tutup.write((int)currentAngle);

  // Setup Ultrasonic
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  // Setup LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Initializing...");
  delay(1000);
  lcd.clear();

  Serial.println("System Ready");
}

void loop() {
  // ===== BACA ULTRASONIC =====
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  duration = pulseIn(echoPin, HIGH, 25000);
  distance = (duration * 0.034f) / 2.0f;

  bool valid = (duration > 0 && distance >= 2 && distance <= 400);

  // ===== FILTER JARAK (EMA) =====
  if (!filterInitialized) {
    filteredDistance = valid ? distance : 0;
    filterInitialized = true;
  } else {
    if (valid) {
      filteredDistance = (ALPHA * distance) + ((1.0f - ALPHA) * filteredDistance);
    }
    // kalau invalid: tahan nilai filteredDistance
  }

  // ===== LOGIKA KONTROL SERVO =====
  float prevTarget = targetAngle;

  if (filteredDistance > 0 && filteredDistance < 30) {
    targetAngle = 0;   // BUKA
  } else {
    targetAngle = 90;  // TUTUP
  }

  // start step metrics saat target berubah signifikan
  if (targetAngle != prevTarget) {
    if (abs(targetAngle - currentAngle) >= 5) {
      startStepMeasurement(targetAngle);
    }
  }

  // ===== PID KONTROL SERVO (simple version seperti punyamu) =====
  float servoError = targetAngle - currentAngle;
  servoErrorSum += servoError;

  // Anti-windup
  if (servoErrorSum > 30) servoErrorSum = 30;
  if (servoErrorSum < -30) servoErrorSum = -30;

  float servoDError = servoError - lastServoError;

  float servoPidOutput = (Kp_servo * servoError) + (Ki_servo * servoErrorSum) + (Kd_servo * servoDError);
  currentAngle += servoPidOutput;

  if(currentAngle > 90) currentAngle = 90;
  if(currentAngle < 0)  currentAngle = 0;


  lastServoError = servoError;

  tutup.write((int)currentAngle);

  // ===== UPDATE METRICS =====
  updateStepMetrics();

  // ===== LCD =====
  lcd.setCursor(0, 0);
  lcd.print("Jarak:");
  lcd.print((int)filteredDistance);
  lcd.print("cm    ");

  lcd.setCursor(0, 1);
  if (targetAngle == 0) lcd.print("Status:BUKA    ");
  else                 lcd.print("Status:TUTUP   ");

  // ===== DEBUG =====
  Serial.print("Raw:");
  Serial.print(valid ? distance : filteredDistance);
  Serial.print(" Filt:");
  Serial.print(filteredDistance);
  Serial.print(" Ang:");
  Serial.print(currentAngle);
  Serial.print(" Tgt:");
  Serial.print(targetAngle);

  Serial.print(" | Td:");
  Serial.print(Td_ms);
  Serial.print(" Tr:");
  Serial.print(Tr_ms);
  Serial.print(" Tp:");
  Serial.print(Tp_ms);
  Serial.print(" Ts:");
  Serial.print(Ts_ms);
  Serial.print(" OS%:");
  Serial.println(OS_percent, 2);

  delay(50);
}
