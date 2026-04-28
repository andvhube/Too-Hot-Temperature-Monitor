#include <Wire.h>
#include <Adafruit_MLX90614.h>

// =================== Pin defs ===================
#define LED_PIN 4

// =================== TEMP THRESHOLDS (Celsius) ===================
// NOTE: 35°C is only slightly above body temp. If you want a "cooled
// enough to comfortably sip" coffee/tea, 50–58 is more typical.
// Using a higher target also makes the cooling-rate fit much more stable
// because (T - T_ambient) is larger and noise matters less.
const float READY_LOW  = 30.0;   // below this = too cold
const float READY_HIGH = 55.0;   // above this = too hot
const float READY_HYSTERESIS = 1.0; // °C — prevents flicker at the boundary

// =================== Dynamic Delay (ms) ===================
const unsigned long DELAY_HOT   = 5000;
const unsigned long DELAY_WARM  = 2000;
const unsigned long DELAY_READY = 500;

// =================== Cooling Estimator ===================
const int   BUFFER_SIZE   = 36;     // ~3 min @ 5s/sample when hot
const int   MIN_SAMPLES   = 8;      // need this many before estimating
const float MIN_EXCESS    = 3.0;    // °C above ambient required for log()
const float MIN_DROP      = 1.5;    // °C — buffer must show this much cooling
const unsigned long MIN_SPAN_MS = 60000UL; // need 60s of data minimum
const float ETA_SMOOTHING = 0.25;   // lower = smoother, slower to react
const float MAX_R2_GATE   = 0.85;   // only trust fits with R² above this

float tempBuffer[BUFFER_SIZE];
unsigned long timeBuffer[BUFFER_SIZE];
int bufCount = 0;
int bufHead  = 0;
float smoothedEta = -1;

// =================== Ambient handling ===================
// The MLX90614's "ambient" reading is the SENSOR DIE temperature, which
// rises when the sensor sits in a warm enclosure near a hot drink.
// We calibrate it once at startup, before any hot object is present.
float ambientTemp = 22.0;          // fallback default
const int AMBIENT_CAL_SAMPLES = 20;

// =================== Sensor ===================
Adafruit_MLX90614 mlx = Adafruit_MLX90614();

// =================== LED state ===================
unsigned long lastBlink = 0;
bool ledState = false;
bool wasReady = false;             // for hysteresis

// =================== Buffer helpers ===================
void addSample(unsigned long t, float temp) {
  tempBuffer[bufHead] = temp;
  timeBuffer[bufHead] = t;
  bufHead = (bufHead + 1) % BUFFER_SIZE;
  if (bufCount < BUFFER_SIZE) bufCount++;
}

void resetBuffer() {
  bufCount = 0;
  bufHead  = 0;
  smoothedEta = -1;
}

int oldestIdx() {
  return (bufHead - bufCount + BUFFER_SIZE) % BUFFER_SIZE;
}

// =================== Cooling fit ===================
// Returns cooling constant k (1/sec), or -1 if not trustworthy.
// Also writes R² to *r2Out so the caller can gate on quality.
float estimateK(float tAmb, float *r2Out) {
  *r2Out = 0;
  if (bufCount < MIN_SAMPLES) return -1;

  int oldest = oldestIdx();
  unsigned long t0 = timeBuffer[oldest];
  unsigned long tLast = timeBuffer[(bufHead - 1 + BUFFER_SIZE) % BUFFER_SIZE];

  // Need a minimum time span of data
  if ((tLast - t0) < MIN_SPAN_MS) return -1;

  // Need a minimum amount of actual cooling in the buffer
  float tempOldest = tempBuffer[oldest];
  float tempLatest = tempBuffer[(bufHead - 1 + BUFFER_SIZE) % BUFFER_SIZE];
  if ((tempOldest - tempLatest) < MIN_DROP) return -1;

  // Least-squares fit of y = ln(T - T_amb) vs x = seconds
  float sumX = 0, sumY = 0, sumXY = 0, sumXX = 0;
  int n = 0;

  // First pass: linear regression
  for (int i = 0; i < bufCount; i++) {
    int idx = (oldest + i) % BUFFER_SIZE;
    float excess = tempBuffer[idx] - tAmb;
    if (excess < MIN_EXCESS) continue;
    float x = (timeBuffer[idx] - t0) / 1000.0;
    float y = log(excess);
    sumX += x; sumY += y; sumXY += x * y; sumXX += x * x;
    n++;
  }
  if (n < MIN_SAMPLES) return -1;

  float meanX = sumX / n;
  float meanY = sumY / n;
  float denom = n * sumXX - sumX * sumX;
  if (fabs(denom) < 1e-6) return -1;

  float slope = (n * sumXY - sumX * sumY) / denom;
  float intercept = meanY - slope * meanX;
  float k = -slope;

  // Second pass: compute R²
  float ssRes = 0, ssTot = 0;
  for (int i = 0; i < bufCount; i++) {
    int idx = (oldest + i) % BUFFER_SIZE;
    float excess = tempBuffer[idx] - tAmb;
    if (excess < MIN_EXCESS) continue;
    float x = (timeBuffer[idx] - t0) / 1000.0;
    float y = log(excess);
    float yHat = slope * x + intercept;
    ssRes += (y - yHat) * (y - yHat);
    ssTot += (y - meanY) * (y - meanY);
  }
  float r2 = (ssTot > 1e-9) ? (1.0 - ssRes / ssTot) : 0;
  *r2Out = r2;

  // Sanity gates
  if (k <= 0 || k > 0.05) return -1;   // cooling rate must be physical
  if (r2 < MAX_R2_GATE)   return -1;   // fit must be reasonably linear

  return k;
}

float estimateEta(float tempNow, float tAmb, float k) {
  float excessNow    = tempNow - tAmb;
  float excessTarget = READY_HIGH - tAmb;
  if (excessNow <= excessTarget) return 0;
  if (excessTarget <= 0) return -1;     // target unreachable at this ambient
  return log(excessNow / excessTarget) / k;
}

// =================== Setup ===================
void setup() {
  Serial.begin(9600);
  delay(2000);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin();
  Wire.setClock(100000);
  delay(500);

  if (!mlx.begin()) {
    Serial.println("SENSOR NOT FOUND");
    while (1);
  }

  // ---- Ambient calibration ----
  // Hold sensor pointed at empty room (no hot drink in front) during boot.
  Serial.println("Calibrating ambient... keep sensor away from hot objects.");
  float sum = 0;
  int valid = 0;
  for (int i = 0; i < AMBIENT_CAL_SAMPLES; i++) {
    float a = mlx.readAmbientTempC();
    if (!isnan(a)) { sum += a; valid++; }
    delay(200);
  }
  if (valid > 0) ambientTemp = sum / valid;
  Serial.print("Calibrated ambient: ");
  Serial.print(ambientTemp, 2);
  Serial.println(" °C");

  Serial.println("Drink Temperature Monitor Ready!");
  Serial.println("=========================");
}

// =================== Loop ===================
void loop() {
  unsigned long now = millis();
  float temp = mlx.readObjectTempC();

  if (isnan(temp)) {
    Serial.println("Error: Bad reading from sensor.");
    delay(1000);
    return;
  }

  Serial.print("Temperature: ");
  Serial.print(temp, 2);
  Serial.print(" °C | Ambient (cal): ");
  Serial.print(ambientTemp, 2);
  Serial.println(" °C");

  addSample(now, temp);

  // ---- Estimate ETA only while above READY_HIGH ----
  if (temp > READY_HIGH) {
    float r2 = 0;
    float k = estimateK(ambientTemp, &r2);
    if (k > 0) {
      float eta = estimateEta(temp, ambientTemp, k);
      if (eta > 0) {
        if (smoothedEta < 0) smoothedEta = eta;
        else smoothedEta = ETA_SMOOTHING * eta + (1 - ETA_SMOOTHING) * smoothedEta;

        int total = (int) smoothedEta;
        Serial.print("Estimated time until ready: ");
        Serial.print(total / 60);
        Serial.print(" min ");
        Serial.print(total % 60);
        Serial.print(" sec  (R²=");
        Serial.print(r2, 2);
        Serial.println(")");
      } else {
        Serial.println("Estimating... (target unreachable; check ambient)");
      }
    } else {
      // Tell the user WHY we're not estimating yet
      if (bufCount < MIN_SAMPLES) {
        Serial.print("Estimating... (");
        Serial.print(bufCount);
        Serial.print("/");
        Serial.print(MIN_SAMPLES);
        Serial.println(" samples)");
      } else {
        Serial.println("Estimating... (waiting for measurable cooling)");
      }
    }
  } else {
    smoothedEta = -1;
  }

  // ---- Status + LED with hysteresis ----
  bool isReady;
  if (wasReady) {
    // already ready — only leave when we drop well below READY_LOW
    // or rise well above READY_HIGH
    isReady = (temp >= (READY_LOW - READY_HYSTERESIS)) &&
              (temp <= (READY_HIGH + READY_HYSTERESIS));
  } else {
    isReady = (temp >= READY_LOW) && (temp <= READY_HIGH);
  }

  if (temp > READY_HIGH + (wasReady ? READY_HYSTERESIS : 0)) {
    wasReady = false;
    digitalWrite(LED_PIN, LOW);
    ledState = false;
    Serial.println("Status: Drink is too hot, not ready to drink.");
    Serial.println();
    delay(DELAY_HOT);
  } else if (isReady) {
    wasReady = true;
    Serial.println("Status: Ready to drink!");
    Serial.println();
    unsigned long blinkStart = millis();
    while (millis() - blinkStart < 3000) {
      if (millis() - lastBlink >= 300) {
        ledState = !ledState;
        digitalWrite(LED_PIN, ledState);
        lastBlink = millis();
      }
    }
    delay(DELAY_READY);
  } else {
    wasReady = false;
    digitalWrite(LED_PIN, LOW);
    Serial.println("Status: Drink is too cold.");
    Serial.println();
    delay(DELAY_WARM);
  }
}
