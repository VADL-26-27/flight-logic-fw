#!/usr/bin/env python3
"""Replay flight3.csv IMU samples over UART at 100 Hz. Requires pyserial."""

import argparse
import csv
import math
from pathlib import Path
import struct
import time


def vn_crc16(data):
    crc = 0
    for byte in data:
        crc = ((crc >> 8) | (crc << 8)) & 0xFFFF
        crc ^= byte
        crc ^= (crc & 0xFF) >> 4
        crc ^= (crc << 12) & 0xFFFF
        crc ^= ((crc & 0xFF) << 5) & 0xFFFF
    return crc & 0xFFFF


IMU_COLUMNS = ("yaw", "pitch", "roll", "ax", "ay", "az", "pressure")
TRAJECTORY_COLUMNS = ("Altitude", "Vertical_Acceleration")


def trajectory_sample(altitude_ft, vertical_acceleration):
    # Matches the earlier simulator: altitude in ft ASL, pressure in kPa.
    base = 1.0 - altitude_ft / 145366.45
    if base <= 0:
        raise ValueError("Altitude outside the pressure formula's range")
    pressure = 101.325 * base ** (1.0 / 0.190284)
    az = -vertical_acceleration * 0.3048  # ft/s^2 -> m/s^2, reverse sign
    return (0.0, 0.0, 0.0, 0.0, 0.0, az, pressure)


def build_packet(sample, layout):
    packet = bytearray(36)
    packet[:3] = b"\xfa\x01\x05"
    if layout == "flight":
        packet[:6] = b"\xfa\x05\x08\x01\x20\x00"
    offset = 5 if layout == "repo" else 6
    struct.pack_into("<7f", packet, offset, *sample)
    crc_offset = offset + 28
    crc = vn_crc16(packet[1:crc_offset])
    struct.pack_into(">H", packet, crc_offset, crc)
    return bytes(packet)


def load_packets(path, layout):
    packets = []
    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        headers = set(reader.fieldnames or ())
        if headers.issuperset(IMU_COLUMNS):
            columns = IMU_COLUMNS
        elif headers.issuperset(TRAJECTORY_COLUMNS):
            columns = TRAJECTORY_COLUMNS
        else:
            raise ValueError(
                "CSV needs yaw, pitch, roll, ax, ay, az, and pressure columns "
                "or Altitude and Vertical_Acceleration columns"
            )
        for row in reader:
            try:
                values = tuple(float(row[column]) for column in columns)
                if not all(map(math.isfinite, values)):
                    raise ValueError("Non-finite value")
                if columns == TRAJECTORY_COLUMNS:
                    values = trajectory_sample(*values)
                packets.append(build_packet(values, layout))
            except (ValueError, TypeError, OverflowError, struct.error) as exc:
                raise ValueError(f"CSV line {reader.line_num}: {exc}") from exc
    if not packets:
        raise ValueError("CSV contains no data rows")
    return packets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="For example /dev/cu.usbmodem11203 or COM5")
    parser.add_argument("--csv", type=Path,
                        default=Path(__file__).resolve().with_name("flight3.csv"))
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--layout", choices=("requested", "repo", "flight"), default="flight",
                        help="requested: pasted C++; repo: HIL bridge; flight: flight-logic-fw")
    args = parser.parse_args()
    try:
        packets = load_packets(args.csv, args.layout)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    try:
        import serial
    except ImportError:
        parser.error("Install pyserial with: python -m pip install pyserial")

    sent = 0
    overruns = 0
    try:
        with serial.Serial(args.port, args.baud, bytesize=8, parity="N",
                           stopbits=1, timeout=0, write_timeout=1,
                           xonxoff=False, rtscts=False, dsrdtr=False) as uart:
            time.sleep(1.0)  # Allow the board to settle after opening the port.
            print(f"Sending {len(packets)} rows at 100 Hz, {args.baud} baud, "
                  f"layout={args.layout}")
            period = 0.01
            started = time.perf_counter()
            deadline = started
            for packet in packets:
                while True:
                    remaining = deadline - time.perf_counter()
                    if remaining <= 0:
                        break
                    time.sleep(remaining)
                now = time.perf_counter()
                if now - deadline >= period:
                    # Skip missed deadlines, not CSV rows; avoid catch-up bursts.
                    overruns += 1
                    deadline = now
                if uart.write(packet) != len(packet):
                    raise OSError("Incomplete serial write")
                sent += 1
                deadline += period
            uart.flush()
            elapsed = time.perf_counter() - started
            print(f"Done: {sent} packets in {elapsed:.3f} s; "
                  f"missed-period events: {overruns}")
    except KeyboardInterrupt:
        print(f"\nStopped after {sent} packets.")
    except (serial.SerialException, OSError) as exc:
        parser.exit(1, f"Serial error after {sent} packets: {exc}\n")


if __name__ == "__main__":
    main()
