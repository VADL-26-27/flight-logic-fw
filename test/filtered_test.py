"""Read 48-byte IMURecord structs sent over USART2 and save them to CSV.

Start this reader before resetting the STM32 so the first received byte is
the start of a state. This stream has no header or CRC, so lost bytes or
text/log replies on the same UART require restarting the reader and board.
timestamp_ms is the STM32 sample timestamp; timestamp and elapsed_ms are
computer receive times. Records received in one read share a receive time.
Pressure altitude uses the firmware formula, relative to the first valid
received pressure sample (kPa), with no Kalman filtering.
"""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import math
import struct
import time


PORT = "COM14"
BAUD = 1000000
RECORD = struct.Struct("<I10fI")
PACKET_SIZE = RECORD.size
STATES = ("STANDBY", "LAUNCH", "DESCENT", "DEPLOYMENT", "LANDED")
RECORD_FIELDS = (
    "timestamp_ms", "yaw", "pitch", "roll", "ax", "ay", "az", "pressure_kpa",
    "altitude_ft", "velocity_ft_s", "acceleration_g", "flight_state_id",
)
CSV_FIELDS = (
    "timestamp", "elapsed_ms", *RECORD_FIELDS, "flight_state",
    "reference_pressure_kpa", "pressure_altitude_ft",
)


def extract_packets(pending):
    """Consume complete records; retain partial data for the next read."""
    while len(pending) >= PACKET_SIZE:
        packet = bytes(pending[:PACKET_SIZE])
        del pending[:PACKET_SIZE]
        record = dict(zip(RECORD_FIELDS, RECORD.unpack(packet)))
        state_id = record["flight_state_id"]
        if state_id >= len(STATES):
            raise ValueError("Invalid flight state; restart the reader, then reset the STM32 to align records")
        record["flight_state"] = STATES[state_id]
        yield record


def pressure_altitude_ft(pressure_kpa, reference_kpa):
    """Match src/vn_kalman.c altitude_calculation(), converted to feet."""
    if not all(math.isfinite(p) and p > 0 for p in (pressure_kpa, reference_kpa)):
        return math.nan
    return 44330.0 * (1.0 - (pressure_kpa / reference_kpa) ** 0.190295) * 3.28084


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "output", nargs="?", type=Path,
        default=Path("filtered.csv"),
        help="CSV base filename; a date/time suffix is always added (default: filtered.csv)",
    )
    args = parser.parse_args()
    run_stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    args.output = args.output.with_name(f"{args.output.stem}-{run_stamp}.csv")

    print(f"Listening on {PORT} at {BAUD} baud. Ctrl+C stops.")
    print("Reset the STM32 now to align the raw 48-byte record stream.")
    pending = bytearray()
    received_bytes = 0
    reference_pressure = None
    first_receive_ns = None
    last_status = time.monotonic()
    try:
        with serial.Serial(PORT, BAUD, timeout=0.1) as port, args.output.open(
            "x", encoding="utf-8", newline=""
        ) as output:
            writer = csv.DictWriter(output, fieldnames=CSV_FIELDS)
            writer.writeheader()
            output.flush()
            print(f"Saving CSV to {args.output.resolve()}", flush=True)
            while True:
                incoming = port.read(port.in_waiting or 1)
                if incoming:
                    received_ns = time.monotonic_ns()
                    received_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
                    received_bytes += len(incoming)
                    pending.extend(incoming)
                    for record in extract_packets(pending):
                        if first_receive_ns is None:
                            first_receive_ns = received_ns
                        elapsed_ms = (received_ns - first_receive_ns) / 1_000_000
                        pressure = record["pressure_kpa"]
                        if reference_pressure is None and math.isfinite(pressure) and pressure > 0:
                            reference_pressure = pressure
                        record.update(
                            timestamp=received_at,
                            elapsed_ms=f"{elapsed_ms:.3f}",
                            reference_pressure_kpa=reference_pressure,
                            pressure_altitude_ft=pressure_altitude_ft(pressure, reference_pressure)
                            if reference_pressure is not None else math.nan,
                        )
                        writer.writerow(record)
                        print(
                            f"Alt: {record['altitude_ft']:10.3f} ft | "
                            f"Velo: {record['velocity_ft_s']:10.3f} ft/s | "
                            f"Accel: {record['acceleration_g']:10.4f} g",
                            flush=True,
                        )
                    output.flush()
                now = time.monotonic()
                if now - last_status >= 3:
                    if received_bytes == 0:
                        print("No serial bytes received. Check the connection and reset the STM32.", flush=True)
                    last_status = now
    except KeyboardInterrupt:
        print("\nStopped.")
    except serial.SerialException as error:
        print(f"Serial error: {error}")
        return 1
    except OSError as error:
        print(f"CSV file error: {error}")
        return 1
    except ValueError as error:
        print(f"Decode error: {error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
