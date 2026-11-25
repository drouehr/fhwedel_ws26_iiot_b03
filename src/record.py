
import csv
import threading
from datetime import datetime
from pathlib import Path

import serial

# ==========================================
# CONFIGURATION
# ==========================================

PORT = "/dev/cu.usbserial-210"
BAUD_RATE = 115200

OUTPUT_DIR = Path("measurements")
OUTPUT_DIR.mkdir(exist_ok=True)

timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
CSV_FILE = OUTPUT_DIR / f"iiot_req02_{timestamp}.csv"

CSV_COLUMNS = [
    "batch_id",
    "object_id",
    "batch_index",
    "reference_height_mm",
    "measured_height_mm",
    "error_mm",
    "sample_index",
    "batch_status",
]

stop_event = threading.Event()


# ==========================================
# KEYBOARD COMMANDS
# ==========================================

def command_listener(esp32):
    print("\nCommands:")
    print("  next  - Start the next reference object")
    print("  quit  - Stop recording\n")

    while not stop_event.is_set():
        try:
            command = input().strip().lower()

            if command == "next":
                esp32.write(b"NEXT\n")
                esp32.flush()

            elif command == "quit":
                stop_event.set()
                break

            elif command:
                print("Unknown command. Use 'next' or 'quit'.")

        except (EOFError, OSError):
            break


# ==========================================
# SERIAL LOGGER
# ==========================================

def main():
    saved_count = 0

    print(f"Connecting to {PORT}...")

    with serial.Serial(PORT, BAUD_RATE, timeout=0.5) as esp32:
        print("Connected to ESP32")
        print(f"Saving measurements to: {CSV_FILE}")

        input_thread = threading.Thread(
            target=command_listener,
            args=(esp32,),
            daemon=True,
        )
        input_thread.start()

        with open(CSV_FILE, "x", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(CSV_COLUMNS)
            file.flush()

            try:
                while not stop_event.is_set():
                    raw = esp32.readline()

                    if not raw:
                        continue

                    line = raw.decode(
                        "utf-8",
                        errors="replace",
                    ).strip()

                    if not line:
                        continue

                    # Display ESP32 debug/status messages
                    if not line.startswith("CSV,"):
                        print(line)

                        if line.startswith("[DONE_ALL]"):
                            stop_event.set()

                        continue

                    fields = line.split(",")

                    # CSV prefix + 8 data fields
                    if len(fields) != 9:
                        print("Invalid CSV record:", line)
                        continue

                    row = fields[1:]

                    try:
                        int(row[0])       # batch ID
                        int(row[1])       # object ID
                        int(row[2])       # batch index
                        float(row[3])     # reference height
                        float(row[4])     # measured height
                        float(row[5])     # error
                        int(row[6])       # sample count
                    except ValueError:
                        print("Invalid measurement:", line)
                        continue

                    writer.writerow(row)
                    file.flush()

                    saved_count += 1

                    print(
                        f"[CSV SAVED] {saved_count}/500 | "
                        f"Object {row[1]} | Batch {row[2]} | "
                        f"Sample {row[6]}/10 | Height {row[4]} mm"
                    )

            except KeyboardInterrupt:
                print("\nRecording interrupted.")

            finally:
                stop_event.set()

    print(f"\nRecording stopped. {saved_count} rows saved.")
    print(f"CSV file: {CSV_FILE}")


if __name__ == "__main__":
    main()
