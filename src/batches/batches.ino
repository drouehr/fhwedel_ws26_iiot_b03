
#include <Arduino.h>
#include <math.h>

// =====================================================
// 1. PIN DEFINITIONS
// =====================================================

const int TRIG_PIN = 5;
const int ECHO_PIN = 34;

const int LED_PASS = 27;
const int LED_FAIL = 14;
const int LED_STATUS = 12;
const int LED_ERROR = 13;

const int BUTTON_PIN = 25;

// =====================================================
// 2. MEASUREMENT CONFIGURATION
// =====================================================

// Accepted product height range (mm)
const float PASS_LOWER_MM = 55.0;
const float PASS_UPPER_MM = 65.0;

// Reference heights (mm)
// Replace with independently measured actual heights.
const float REFERENCE_HEIGHTS_MM[] = {
    10.0, 30.0, 60.0, 80.0, 100.0};

const int OBJECT_COUNT = 5;
const int BATCHES_PER_OBJECT = 10;
const int SAMPLES_PER_BATCH = 10;

// Sensor polling
const unsigned long POLL_INTERVAL_MS = 100;

// Stability detection
const unsigned long STABLE_DWELL_MS = 500;
const float STABILITY_TOLERANCE_MM = 2.0;

// Object detection
const float MIN_OBJECT_HEIGHT_MM = 7.0;
const float MAX_OBJECT_HEIGHT_MM = 105.0;

// Object removal confirmation
const float REMOVAL_THRESHOLD_MM = 5.0;
const int REMOVAL_CONFIRM_SAMPLES = 3;

// Calibration limits
const float DEADZONE_CM = 2.0;
const float MAX_TABLE_RANGE_CM = 30.0;

// =====================================================
// 3. SYSTEM STATE
// =====================================================

enum SystemMode
{
  WAIT_OBJECT,
  WAIT_REMOVE,
  WAIT_NEXT,
  FINISHED
};

SystemMode mode = WAIT_OBJECT;

float groundBaselineCM = 0.0;
bool isCalibrated = false;

// Object and batch counters
int currentObjectIndex = 0;
int batchInObject = 0;
int totalBatchCounter = 0;

// Timing
unsigned long lastPollTime = 0;
unsigned long lastErrorLogTime = 0;

// Stability tracking
bool stabilityStarted = false;
unsigned long stableStartTime = 0;
float stableReferenceMM = 0.0;

// Batch accumulation
bool collectingBatch = false;
float batchSumMM = 0.0;
int batchSampleCount = 0;

// Object removal tracking
int removalCount = 0;

// =====================================================
// 4. LED HELPERS
// =====================================================

void clearAllLEDs()
{
  digitalWrite(LED_PASS, LOW);
  digitalWrite(LED_FAIL, LOW);
  digitalWrite(LED_STATUS, LOW);
  digitalWrite(LED_ERROR, LOW);
}

void clearInspectionLEDs()
{
  digitalWrite(LED_PASS, LOW);
  digitalWrite(LED_FAIL, LOW);
}

void startupLEDSequence()
{
  const int pins[] = {
      LED_PASS,
      LED_FAIL,
      LED_STATUS,
      LED_ERROR};

  for (int i = 0; i < 4; i++)
  {
    digitalWrite(pins[i], HIGH);
    delay(150);
    digitalWrite(pins[i], LOW);
  }
}

void blinkErrorState()
{
  digitalWrite(LED_STATUS, HIGH);
  digitalWrite(LED_ERROR, LOW);
  delay(250);

  digitalWrite(LED_STATUS, LOW);
  digitalWrite(LED_ERROR, HIGH);
  delay(250);
}

// =====================================================
// 5. RESET MEASUREMENT STATE
// =====================================================

void resetStability()
{
  stabilityStarted = false;
  collectingBatch = false;

  stableStartTime = 0;
  stableReferenceMM = 0.0;

  batchSumMM = 0.0;
  batchSampleCount = 0;
}

// =====================================================
// 6. ULTRASONIC DISTANCE MEASUREMENT
// =====================================================

float measureDistanceCM()
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);

  if (duration == 0)
  {
    return -1.0;
  }

  // Distance = time * speed of sound / 2
  return (duration * 0.0343f) / 2.0f;
}

float measureHeightMM()
{
  float distanceCM = measureDistanceCM();

  if (distanceCM <= 0.0 || distanceCM > 400.0)
  {
    return NAN;
  }

  // Object height = table distance - object distance
  return (groundBaselineCM - distanceCM) * 10.0f;
}

// =====================================================
// 7. CALIBRATION
// =====================================================

void runCalibration()
{
  clearAllLEDs();
  resetStability();

  isCalibrated = false;

  Serial.println();
  Serial.println("[DEBUG] Starting empty-table calibration");

  const int MAX_SAMPLES = 40;

  float samples[MAX_SAMPLES];
  int validSamples = 0;

  unsigned long startTime = millis();

  while (millis() - startTime < 1000)
  {
    float distanceCM = measureDistanceCM();

    if (distanceCM > 0 &&
        validSamples < MAX_SAMPLES)
    {
      samples[validSamples] = distanceCM;
      validSamples++;
    }

    // Blink blue LED while calibrating
    digitalWrite(
        LED_STATUS,
        ((millis() / 150) % 2) ? HIGH : LOW);

    delay(30);
  }

  Serial.printf(
      "[DEBUG] Valid calibration samples: %d\n",
      validSamples);

  if (validSamples < 5)
  {
    Serial.println(
        "[ERROR] Calibration failed: not enough samples");
    return;
  }

  // Sort measurements using bubble sort
  for (int i = 0; i < validSamples - 1; i++)
  {
    for (int j = 0; j < validSamples - i - 1; j++)
    {
      if (samples[j] > samples[j + 1])
      {
        float temp = samples[j];
        samples[j] = samples[j + 1];
        samples[j + 1] = temp;
      }
    }
  }

  float minValue = samples[0];
  float maxValue = samples[validSamples - 1];

  float varianceSpan = maxValue - minValue;

  Serial.printf(
      "[DEBUG] Calibration spread: %.2f cm\n",
      varianceSpan);

  // Reject unstable calibration
  if (varianceSpan > 0.5f)
  {
    Serial.println(
        "[ERROR] Calibration failed: readings unstable");
    return;
  }

  // Remove lowest and highest sample
  float sum = 0.0;

  for (int i = 1; i < validSamples - 1; i++)
  {
    sum += samples[i];
  }

  float averageCM = sum / (validSamples - 2);

  if (averageCM <= DEADZONE_CM ||
      averageCM > MAX_TABLE_RANGE_CM)
  {
    Serial.println(
        "[ERROR] Calibration failed: table out of range");
    return;
  }

  groundBaselineCM = averageCM;
  isCalibrated = true;

  digitalWrite(LED_STATUS, HIGH);
  digitalWrite(LED_ERROR, LOW);

  Serial.printf(
      "[DEBUG] Calibration successful: %.2f cm\n",
      groundBaselineCM);

  Serial.printf(
      "[READY] Object %d | Reference %.2f mm\n",
      currentObjectIndex + 1,
      REFERENCE_HEIGHTS_MM[currentObjectIndex]);
}

// =====================================================
// 8. COMPLETE ONE MEASUREMENT BATCH
// =====================================================

void completeBatch(const float sampleHeightsMM[])
{
  float averageMM =
      batchSumMM / SAMPLES_PER_BATCH;

  float referenceMM =
      REFERENCE_HEIGHTS_MM[currentObjectIndex];

  float errorMM =
      averageMM - referenceMM;

  bool isPass =
      averageMM >= PASS_LOWER_MM &&
      averageMM <= PASS_UPPER_MM;

  // Increase counters
  totalBatchCounter++;
  batchInObject++;

  // Update PASS / FAIL LEDs
  digitalWrite(
      LED_PASS,
      isPass ? HIGH : LOW);

  digitalWrite(
      LED_FAIL,
      isPass ? LOW : HIGH);

  // CSV output for Python
  // CSV,batch_id,object_id,batch_index,
  // reference,average,error,sample_count,status

  for (int i = 0; i < batchSampleCount; i++)
  {
    float measuredMM = sampleHeightsMM[i];
    float sampleErrorMM = measuredMM - referenceMM;

    Serial.printf(
        "CSV,%d,%d,%d,%.2f,%.2f,%.2f,%d,%s\n",
        totalBatchCounter,
        currentObjectIndex + 1,
        batchInObject,
        referenceMM,
        measuredMM,
        sampleErrorMM,
        i + 1,
        isPass ? "PASS" : "FAIL");
  }

  Serial.printf(
      "[SAVED] Object %d | Batch %d/%d | "
      "Average %.2f mm | Error %+.2f mm\n",
      currentObjectIndex + 1,
      batchInObject,
      BATCHES_PER_OBJECT,
      averageMM,
      errorMM);

  if (batchInObject >= BATCHES_PER_OBJECT)
  {
    Serial.printf(
        "[DONE_OBJECT] Object %d completed all 10 batches\n",
        currentObjectIndex + 1);
  }
  else
  {
    Serial.println(
        "[ACTION] Remove object before next placement");
  }

  // Wait for confirmed removal
  mode = WAIT_REMOVE;
  removalCount = 0;

  resetStability();
}

// =====================================================
// 9. DETECT STABLE OBJECT AND COLLECT SAMPLES
// =====================================================

void processPlacement(float heightMM)
{
  bool objectPresent =
      heightMM >= MIN_OBJECT_HEIGHT_MM &&
      heightMM <= MAX_OBJECT_HEIGHT_MM;

  // No valid object detected
  if (!objectPresent)
  {
    if (stabilityStarted || collectingBatch)
    {
      Serial.println(
          "[DEBUG] Object missing or invalid; reset stability");
    }

    resetStability();
    clearInspectionLEDs();
    return;
  }

  // First valid reading starts stability tracking
  if (!stabilityStarted)
  {
    stabilityStarted = true;
    stableStartTime = millis();
    stableReferenceMM = heightMM;
    return;
  }

  // Detect movement relative to initial reference
  float difference =
      fabsf(heightMM - stableReferenceMM);

  if (difference > STABILITY_TOLERANCE_MM)
  {
    if (collectingBatch)
    {
      Serial.println(
          "[DEBUG] Movement detected; discarding partial batch");
    }

    resetStability();

    // Begin new stability window
    stabilityStarted = true;
    stableStartTime = millis();
    stableReferenceMM = heightMM;

    return;
  }

  // Wait until object remains stable for 500 ms
  if (!collectingBatch)
  {
    if (millis() - stableStartTime <
        STABLE_DWELL_MS)
    {
      return;
    }

    collectingBatch = true;

    batchSumMM = 0.0;
    batchSampleCount = 0;

    Serial.println(
        "[STABLE] Object stable for 500 ms");

    Serial.println(
        "[MEASURE] Collecting 10 measurements");

    return;
  }

  // Collect one measurement
  static float sampleHeightsMM[SAMPLES_PER_BATCH];

  sampleHeightsMM[batchSampleCount] = heightMM;
  batchSumMM += heightMM;
  batchSampleCount++;

  if (batchSampleCount >= SAMPLES_PER_BATCH)
  {
    completeBatch(sampleHeightsMM);
  }
}

// =====================================================
// 10. CONFIRM OBJECT REMOVAL
// =====================================================

void processRemoval(float heightMM)
{
  if (heightMM <= REMOVAL_THRESHOLD_MM)
  {
    removalCount++;
  }
  else
  {
    removalCount = 0;
  }

  // Require 3 consecutive empty-table readings
  if (removalCount < REMOVAL_CONFIRM_SAMPLES)
  {
    return;
  }

  removalCount = 0;

  clearInspectionLEDs();
  resetStability();

  Serial.println(
      "[REMOVED] Empty table confirmed");

  // Completed 10 batches for this object
  if (batchInObject >= BATCHES_PER_OBJECT)
  {
    // All five objects completed
    if (currentObjectIndex >= OBJECT_COUNT - 1)
    {
      mode = FINISHED;

      Serial.println(
          "[DONE_ALL] All 50 batches completed");
    }
    else
    {
      mode = WAIT_NEXT;

      Serial.println(
          "[ACTION] Send NEXT to start the next object");
    }

    return;
  }

  // Ready for another placement
  mode = WAIT_OBJECT;

  Serial.printf(
      "[READY] Object %d | Batch %d/%d\n",
      currentObjectIndex + 1,
      batchInObject + 1,
      BATCHES_PER_OBJECT);
}

// =====================================================
// 11. HANDLE SERIAL COMMANDS
// =====================================================

void handleSerialCommands()
{
  if (!Serial.available())
  {
    return;
  }

  String command = Serial.readStringUntil('\n');
  command.trim();
  command.toUpperCase();

  if (command == "NEXT")
  {
    // Only allow next object after 10 batches
    if (mode != WAIT_NEXT)
    {
      Serial.println(
          "[ERROR] NEXT rejected: complete 10 batches "
          "and remove the object first");
      return;
    }

    currentObjectIndex++;
    batchInObject = 0;

    mode = WAIT_OBJECT;

    resetStability();
    clearInspectionLEDs();

    Serial.printf(
        "[READY] Object %d | Reference %.2f mm "
        "| Batch 1/10\n",
        currentObjectIndex + 1,
        REFERENCE_HEIGHTS_MM[currentObjectIndex]);

    return;
  }

  Serial.println(
      "[ERROR] Unknown command");
}

// =====================================================
// 12. SETUP
// =====================================================

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(50);

  // Sensor pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // LED pins
  pinMode(LED_PASS, OUTPUT);
  pinMode(LED_FAIL, OUTPUT);
  pinMode(LED_STATUS, OUTPUT);
  pinMode(LED_ERROR, OUTPUT);

  // Button uses internal pull-up resistor
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  startupLEDSequence();

  delay(200);

  // Calibrate empty table
  runCalibration();
}

// =====================================================
// 13. MAIN LOOP
// =====================================================

void loop()
{
  // Check for NEXT command
  handleSerialCommands();

  // Calibration failure
  if (!isCalibrated)
  {
    blinkErrorState();

    // Allow calibration retry
    if (digitalRead(BUTTON_PIN) == LOW)
    {
      delay(50);

      runCalibration();

      while (digitalRead(BUTTON_PIN) == LOW)
      {
        delay(10);
      }
    }

    return;
  }

  // Manual calibration
  if (digitalRead(BUTTON_PIN) == LOW)
  {
    if (totalBatchCounter == 0 &&
        mode == WAIT_OBJECT)
    {

      Serial.println(
          "[DEBUG] Manual calibration requested");

      runCalibration();
    }
    else
    {
      Serial.println(
          "[WARN] Calibration locked during verification");
    }

    while (digitalRead(BUTTON_PIN) == LOW)
    {
      delay(10);
    }
  }

  // Stop inspection after completion
  if (mode == FINISHED || mode == WAIT_NEXT)
  {
    return;
  }

  unsigned long currentMillis = millis();

  // Poll sensor every 100 ms
  if (currentMillis - lastPollTime <
      POLL_INTERVAL_MS)
  {
    return;
  }

  lastPollTime = currentMillis;

  float heightMM = measureHeightMM();

  // Handle invalid sensor reading
  if (isnan(heightMM))
  {
    if (currentMillis - lastErrorLogTime >= 2000)
    {
      Serial.println(
          "[ERROR] Invalid ultrasonic reading");

      lastErrorLogTime = currentMillis;
    }

    if (mode == WAIT_OBJECT)
    {
      resetStability();
      clearInspectionLEDs();
    }

    return;
  }

  // Detect and inspect object
  if (mode == WAIT_OBJECT)
  {
    processPlacement(heightMM);
  }

  // Wait for object removal
  else if (mode == WAIT_REMOVE)
  {
    processRemoval(heightMM);
  }
}
