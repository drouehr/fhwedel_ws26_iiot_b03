// pin definition
const int TRIG_PIN = 5; // HC-SR04 trig
const int ECHO_PIN = 34; // HC-SR04 echo (via 1k resistor)

const int LED_PASS = 27; // green for pass (45-55 mm)
const int LED_FAIL = 14; // red for fail (outside acceptable range)
const int LED_STATUS = 12; // blue for standby (constant status led)
const int LED_ERROR = 13; // yellow led for errors (out of range)

const int BUTTON_PIN = 25; // push button (connected to gnd when pressed)

const int PASS_LOWER_BOUND = 55.0; // lower boundary of allowed height range
const int PASS_UPPER_BOUND = 65.0; // upper boundary of allowed height range

// persistent variables
float groundBaselineCM = 0.0;
bool isCalibrated = false;

// timing
unsigned long lastPollTime = 0;
const unsigned long POLL_INTERVAL_MS = 100; //ms

// logging (stationary for 500ms)
float lastMeasuredHeight = -1.0;
unsigned long stableStartTime = 0;
const unsigned long STABLE_DWELL_MS = 500; 
int measurementCounter = 0;
bool itemLogged = false;

// limits (cm)
const float DEADZONE_CM = 2.0;         // 20mm deadzone directly under sensor
const float MAX_TABLE_RANGE_CM = 30.0; // assume measurement surface within 30cm

void setup() {
  Serial.begin(115200);

  // configure pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(LED_PASS, OUTPUT);
  pinMode(LED_FAIL, OUTPUT);
  pinMode(LED_STATUS, OUTPUT);
  pinMode(LED_ERROR, OUTPUT);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // startup indicator
  startupLEDSequence();

  // auto calibration on boot
  delay(200);
  runCalibration();
}

void loop() {
  // if manual calibration button is pressed
  if (digitalRead(BUTTON_PIN) == LOW) {
    Serial.println("\nmanual calibration triggered!");
    delay(50);
    runCalibration();
    while (digitalRead(BUTTON_PIN) == LOW); //until button release
  }

  // if table out of range, stay in error blink loop
  if (!isCalibrated) {
    blinkErrorState();
    return;
  }

  // poll every (interval)
  unsigned long currentMillis = millis();
  if (currentMillis - lastPollTime >= POLL_INTERVAL_MS) {
    lastPollTime = currentMillis;
    processInspectionCycle();
  }
}

// helpers
void startupLEDSequence() {
  digitalWrite(LED_PASS, HIGH); delay(150); digitalWrite(LED_PASS, LOW);
  digitalWrite(LED_FAIL, HIGH); delay(150); digitalWrite(LED_FAIL, LOW);
  digitalWrite(LED_STATUS, HIGH); delay(150); digitalWrite(LED_STATUS, LOW);
  digitalWrite(LED_ERROR, HIGH); delay(150); digitalWrite(LED_ERROR, LOW);
}

void runCalibration() {
  clearAllLEDs();
  Serial.println("\n[DEBUG] --- starting calibration ---");
  
  const int MAX_SAMPLES = 40;
  float samples[MAX_SAMPLES];
  int validSamples = 0;

  unsigned long startTime = millis();
  unsigned long lastFlashTime = 0;
  bool statusFlashState = false;

  while (millis() - startTime < 1000) {
    // blink status led every 150ms during calibration
    if (millis() - lastFlashTime >= 150) {
      lastFlashTime = millis();
      statusFlashState = !statusFlashState;
      digitalWrite(LED_STATUS, statusFlashState ? HIGH : LOW);
    }

    float d = measureDistanceCM();
    Serial.printf("[DEBUG] calibration sample read: %.2f cm\n", d);
    if (d > 0 && validSamples < MAX_SAMPLES) {
      samples[validSamples] = d;
      validSamples++;
    }
    delay(30); // sample interval
  }

  Serial.printf("[DEBUG] calibration complete, valid samples: %d\n", validSamples);

  if (validSamples >= 5) {
    // bubble sort samples for pruning
    for (int i = 0; i < validSamples - 1; i++) {
      for (int j = 0; j < validSamples - i - 1; j++) {
        if (samples[j] > samples[j + 1]) {
          float temp = samples[j];
          samples[j] = samples[j + 1];
          samples[j + 1] = temp;
        }
      }
    }
    
    float minVal = samples[0];
    float maxVal = samples[validSamples-1];

    float varianceSpan = maxVal - minVal; // cm
    Serial.printf("[DEBUG] sample variance span (max - min): %.2f cm (%.1f mm)\n", varianceSpan, varianceSpan * 10.0);

    // reject if sample variance is too high (>5mm)
    if (varianceSpan > 0.5) {
      Serial.println("[DEBUG] >> calibration failed: sample variance too high (>5mm).");
      isCalibrated = false;
      digitalWrite(LED_STATUS, LOW);
      return;
    }


    // prune outliers (remove lowest and highest extreme samples)
    int startIndex = 1; // skip lowest
    int endIndex = validSamples - 2; // skip highest

    Serial.print("[DEBUG] pruned samples list: [ ");
    for (int i = startIndex; i <= endIndex; i++) {
      Serial.printf("%.2f ", samples[i]);
    }
    Serial.println("cm]");

    // average pruned samples
    float sum = 0;
    int prunedCount = (endIndex - startIndex + 1);
    for (int i = startIndex; i <= endIndex; i++) {
      sum += samples[i];
    }

    float avgGround = sum / prunedCount;
    Serial.printf("[DEBUG] average ground distance (pruned): %.2f cm\n", avgGround);
    
    if (avgGround <= MAX_TABLE_RANGE_CM && avgGround > DEADZONE_CM) {
      groundBaselineCM = avgGround;
      isCalibrated = true;
      digitalWrite(LED_STATUS, HIGH); // status stays on while active
      Serial.printf("[DEBUG] >> calibration successful, ground baseline: %.2f cm\n\n", groundBaselineCM);
      return;
    } else {
      Serial.println("[DEBUG] >> calibration failed: average ground distance out of bounds.");
    }
  } else {
    Serial.println("[DEBUG] >> calibration failed: not enough valid samples.");
  }

  isCalibrated = false;
  digitalWrite(LED_STATUS, LOW); // fallback to error blink loop
}

void blinkErrorState() {
  // flash yellow and blue in succession every 250ms
  digitalWrite(LED_STATUS, HIGH);
  digitalWrite(LED_ERROR, LOW);
  delay(250);
  digitalWrite(LED_STATUS, LOW);
  digitalWrite(LED_ERROR, HIGH);
  delay(250);
}

void processInspectionCycle() {
  float currentDist = measureDistanceCM();

  // handle sensor read errors
  if (currentDist <= 0 || currentDist > 400) {
    digitalWrite(LED_PASS, LOW);
    digitalWrite(LED_FAIL, LOW);
    resetLoggingState();
    return;
  }

  // calculate object height above table: h = dist_gnd - dist_curr
  float objectHeightMM = (groundBaselineCM - currentDist) * 10.0;

  // check if an object is present (disregard empty platform)
  if (objectHeightMM < DEADZONE_CM * 10.0 || currentDist >= (groundBaselineCM - 0.5)) {
    // object is below threshold OR platform empty
    digitalWrite(LED_PASS, LOW);
    digitalWrite(LED_FAIL, LOW);
    resetLoggingState();
    return;
  }

  // check pass criteria (45-55 mm inclusive)
  bool isPass = (objectHeightMM >= PASS_LOWER_BOUND && objectHeightMM <= PASS_UPPER_BOUND);

  if (isPass) {
    digitalWrite(LED_PASS, HIGH);
    digitalWrite(LED_FAIL, LOW);
  } else {
    digitalWrite(LED_PASS, LOW);
    digitalWrite(LED_FAIL, HIGH);
  }

  // stationary check & logging (hold 500ms)
  handleLoggingAndStability(objectHeightMM, isPass);
}

void handleLoggingAndStability(float heightMM, bool isPass) {
  // check if height is within 2mm from previous poll
  if (abs(heightMM - lastMeasuredHeight) <= 2.0) {
    if (!itemLogged) {
      if (millis() - stableStartTime >= STABLE_DWELL_MS) {
        // 500ms has passed with a stationary item, issue log
        measurementCounter++;
        Serial.printf("[LOG] id: %03d | status: %s | height: %.1f mm\n", 
                    measurementCounter, 
                    isPass ? "PASS" : "FAIL", 
                    heightMM);
        itemLogged = true; // prevent duplicate logs while item is still there
      }
    }
  } else {
    // height changed or object moved, reset timer
    lastMeasuredHeight = heightMM;
    stableStartTime = millis();
    itemLogged = false;
  }
}

void resetLoggingState() {
  lastMeasuredHeight = -1.0;
  stableStartTime = millis();
  itemLogged = false;
}

float measureDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000); // 25ms timeout
  if (duration == 0) return -1;
  
  return (duration * 0.0343) / 2.0;
}

void clearAllLEDs() {
  digitalWrite(LED_PASS, LOW);
  digitalWrite(LED_FAIL, LOW);
  digitalWrite(LED_STATUS, LOW);
  digitalWrite(LED_ERROR, LOW);
}