# FH Wedel WS26 IIoT Project Group B03 — Ultrasonic Object Height Inspection System

Firmware and serial data-logging tools for an automated object height inspection subsystem built on the **ESP32-PICO-KIT V3** and an **HC-SR04** ultrasonic distance sensor.

Mounted facing downward above an inspection platform, the system calibrates against the empty surface, measures placed objects, evaluates them against a defined passing tolerance window (`55.0 mm – 65.0 mm`), and provides immediate visual feedback via four status LEDs alongside UART telemetry.

---

## Repository Structure

```text
fhwedel_iiot_b03/
├── src/
│   ├── measure/
│   │   └── measure.ino       # Standalone continuous inspection firmware
│   ├── batches/
│   │   └── batches.ino       # Structured 5-object × 10-batch verification firmware
│   └── record.py             # Host-side UART serial logger and CSV exporter
└── measurements/             # Auto-generated timestamped CSV test logs

```

---

## Hardware Setup & Pinout

* **Microcontroller:** ESP32-PICO-KIT V3
* **Sensor:** HC-SR04 Ultrasonic Distance Sensor (downward-facing)
* **Indicators:** 4 discrete LEDs (Green, Red, Blue, Yellow) with $1\text{ k}\Omega$ current-limiting resistors
* **Input:** Tactile push-button wired to `GND` (uses internal `INPUT_PULLUP`)

| Component | Pin / Signal | ESP32 GPIO | Notes |
| --- | --- | --- | --- |
| **HC-SR04** | `TRIG` | `GPIO 5` | Output trigger pulse ($10\text{ }\mu\text{s}$) |
| **HC-SR04** | `ECHO` | `GPIO 34` | Connected via $1\text{ k}\Omega$ series resistor |
| **Green LED** | Anode (`+`) | `GPIO 27` | `PASS` ($55.0\text{ mm} \le h \le 65.0\text{ mm}$) |
| **Red LED** | Anode (`+`) | `GPIO 14` | `FAIL` (valid object outside passing window) |
| **Blue LED** | Anode (`+`) | `GPIO 12` | System status (blinks on calibration, solid when active) |
| **Yellow LED** | Anode (`+`) | `GPIO 13` | Out-of-range object or calibration error |
| **Push-Button** | Signal | `GPIO 25` | Active `LOW`; triggers empty-platform calibration |

---

## Firmware Modes

### 1. Standalone Inspection (`src/measure/measure.ino`)

Designed for continuous operation on the workbench:

* **Startup Calibration:** Collects up to 40 samples over $1\text{ s}$, prunes the minimum and maximum outliers, and verifies that the sample spread is $\le 5.0\text{ mm}$ and the baseline distance lies within $2.0\text{ cm} – 30.0\text{ cm}$.
* **Noise Filtering:** Uses a 5-sample median filter (`measureDistanceMedianCM()`) on every $100\text{ ms}$ polling cycle.
* **Stability Dwell & Logging:** Waits until consecutive readings remain within $\pm 2.0\text{ mm}$ for $500\text{ ms}$ before lighting the corresponding status LED and emitting a single UART log line (`115200 baud`). Suppresses duplicate logs until the object is removed.

### 2. Batch Accuracy Verification (`src/batches/batches.ino`)

Designed for structured characterization across 5 reference heights (`10.0`, `30.0`, `60.0`, `80.0`, and `100.0 mm`):

* **State Machine:** Cycles through `WAIT_OBJECT` $\rightarrow$ `WAIT_REMOVE` $\rightarrow$ `WAIT_NEXT` $\rightarrow$ `FINISHED`.
* **Batch Capture:** After a $500\text{ ms}$ stability dwell, captures 10 consecutive height samples per placement, computes the batch mean to drive the `PASS`/`FAIL` LEDs, and streams all 10 samples as `CSV,`-prefixed records over UART.
* **Removal Confirmation:** Requires 3 consecutive empty-platform readings ($\le 5.0\text{ mm}$) before accepting the next placement (10 batches per object, 500 total samples).

---

## Data Collection (`src/record.py`)

A Python script using `pyserial` records batch verification runs directly to timestamped CSV files under `measurements/iiot_req02_<YYYYMMDD_HHMMSS>.csv`.

### Prerequisites

```bash
pip install pyserial
```

### Usage

1. Flash `src/batches/batches.ino` to the ESP32 via the Arduino IDE.
2. Update `PORT` in `src/record.py` if needed (default: `/dev/cu.usbserial-210`, `115200 baud`).
3. Run the logger from the repository root:
```bash
python src/record.py
```


4. Place and remove each reference object 10 times as prompted in the terminal.
5. Interactive terminal commands:
* `next` — Advance the firmware state machine to the next reference object after 10 completed batches.
* `quit` — Close the serial connection and stop logging.



### CSV Schema

```text
batch_id,object_id,batch_index,reference_height_mm,measured_height_mm,error_mm,sample_index,batch_status
```

