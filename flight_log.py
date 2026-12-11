"""Download a LOG1 flight over USART2 or decode a saved dump to CSV."""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import struct
import sys
import time
import zlib


SECTOR_SIZE = 4096
LOG_START = 0x1000
LOG_SECTORS = (32 * 1024 * 1024 - LOG_START) // SECTOR_SIZE
HEADER = struct.Struct("<4s5I")
RECORD = struct.Struct("<I10fI")
IMU2_RECORD = struct.Struct("<I3h")  # timestamp_ms + raw X/Y/Z (little-endian int16)
CRC = struct.Struct("<I")
FIELDS = (
    "timestamp_ms", "yaw", "pitch", "roll", "ax", "ay", "az", "pressure",
    "altitude", "velocity", "acceleration", "flight_state", "phase",
)
STATES = ("STANDBY", "LAUNCH", "DESCENT", "DEPLOYMENT", "LANDED")

# IMU #2 (H3LIS331DL, +/-100 g): 12-bit left-justified, 49 mg per count.
IMU2_FIELDS = ("timestamp_ms", "x_count", "y_count", "z_count", "ax_g", "ay_g", "az_g", "Flight Phase")
IMU2_G_PER_COUNT = 0.049
IMU2_PRELAUNCH_MAX = 800
IMU2_BLOCK_MAX = 400


def receive_dump(port, output):
    port.reset_input_buffer()
    port.write(b"LOG DUMP\n")
    banner = b"\r\nLOG DUMP 1\r\n"
    refused = b"\r\nLOG DUMP REFUSED\r\n"
    tail = b""
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        tail = (tail + port.read(1))[-len(refused):]
        if tail.endswith(refused):
            raise ValueError("board refused LOG DUMP; check LOG STATUS on the ground")
        if tail.endswith(banner):
            break
    else:
        raise ValueError("timed out waiting for LOG DUMP response")

    sectors = 0
    while True:
        tag = port.read(1)
        if tag == b"E":
            return sectors
        if tag == b"X":
            raise ValueError("board reported a flash read error")
        if tag != b"D" or sectors == LOG_SECTORS:
            raise ValueError(f"invalid or missing frame tag after {sectors} sectors")
        data = port.read(SECTOR_SIZE)
        if len(data) != SECTOR_SIZE:
            raise ValueError(f"serial timeout in sector {sectors}")
        output.write(data)
        sectors += 1
        if sectors % 16 == 0:
            print(f"\r     ... {sectors} sectors", end="", flush=True)


def decode_sector(sector):
    """Validate one block. Returns (kind, index, count, info, payload_end) or raises ValueError."""
    magic, kind, flight_id, index, count, info = HEADER.unpack_from(sector)
    if magic != b"LOG1" or flight_id != LOG_START:
        raise ValueError("invalid header")
    if kind not in (1, 2, 3, 4, 5, 6):
        raise ValueError("unexpected block type")
    data_block, imu2_block = kind in (2, 3), kind in (5, 6)
    if data_block and not 1 <= count <= 80:
        raise ValueError("invalid record count")
    if imu2_block and not 1 <= count <= IMU2_BLOCK_MAX:
        raise ValueError("invalid IMU #2 record count")
    record_size = RECORD.size if data_block else IMU2_RECORD.size if imu2_block else 0
    payload_end = HEADER.size + count * record_size
    expected_crc, = CRC.unpack_from(sector, payload_end)
    if zlib.crc32(sector[:payload_end]) != expected_crc:
        raise ValueError("CRC mismatch")
    return kind, index, count, info, payload_end


def note_rewind(stream, last, first, row, phase, state=""):
    """Report an MCU reset: timestamp_ms counts from boot, so a rewind means the board rebooted."""
    print(f"RESET DETECTED ({stream}): timestamp went {last} -> {first} ms at record {row} "
          f"({phase}{', ' + state if state else ''}); the board rebooted and resumed here.")


def parse_dump(source, output, imu2_output):
    """Write the valid prefix to CSV and return (records, dropped, imu2_records).

    IMU #1 rows go to output, IMU #2 rows to imu2_output.
    A missing or invalid footer raises ValueError after writing that prefix.

    A flight that was interrupted by an MCU reset and resumed is accepted. After a
    resume the log has no second HEADER, block numbers carry on from the last block
    before the reset, and timestamp_ms restarts from the new boot. The pre-launch
    data still in RAM at the reset is lost, so the ground records may be fewer than
    the HEADER promised. A block cut off by the reset (bad CRC) is skipped.
    """
    writer = csv.writer(output)
    writer.writerow(FIELDS)
    imu2_writer = csv.writer(imu2_output)
    imu2_writer.writerow(IMU2_FIELDS)
    sequence = ground_records = total_records = 0
    imu2_ground_records = imu2_records = 0
    expected_ground = expected_imu2_ground = None
    seen_flight = seen_imu2_flight = False
    resumed = False
    torn = None  # (sector number, error, IMU #1 records the firmware counted in it)
    torn_records = 0
    last_ts = last_ts2 = None

    sector_number = -1
    while sector := source.read(SECTOR_SIZE):
        sector_number += 1
        if len(sector) != SECTOR_SIZE:
            raise ValueError(f"truncated sector {sector_number}")
        if sector == b"\xff" * SECTOR_SIZE:
            break
        try:
            kind, index, count, info, payload_end = decode_sector(sector)
        except ValueError as error:
            if torn is not None or sequence == 0:
                raise ValueError(f"{error} in sector {sector_number}") from None
            # Possibly a write cut off by a reset: the firmware skips this sector
            # and carries on, so accept it only if a valid block follows.
            magic, tkind, _, _, tcount, _ = HEADER.unpack_from(sector)
            counted = tcount if magic == b"LOG1" and tkind in (2, 3) and 1 <= tcount <= 80 else 0
            torn = (sector_number, error, counted)
            continue

        if torn is not None:
            # The next valid block follows the skipped one, or its sequence number
            # (if the cut-off block's own header was already unreadable).
            if index not in (sequence, sequence + 1):
                raise ValueError(f"{torn[1]} in sector {torn[0]}")
            print(f"TORN SECTOR {torn[0]} skipped: {torn[1]}; the write was interrupted by a reset.")
            torn_records += torn[2]
            resumed = True
            sequence, torn = index, None
        elif index != sequence:
            raise ValueError(f"invalid header or sequence in sector {sector_number}")
        if (sequence == 0) != (kind == 1):
            raise ValueError(f"unexpected block type in sector {sector_number}")

        if kind == 1:
            # count = IMU #2 pre-launch samples (0 in logs from before IMU #2).
            if count > IMU2_PRELAUNCH_MAX or info > 3000:
                raise ValueError("invalid prelaunch record count")
            expected_ground = info
            expected_imu2_ground = count
        elif kind == 4:
            if count != total_records + torn_records:
                raise ValueError("footer record count does not match the log")
            if not resumed and ground_records != expected_ground:
                raise ValueError("footer record count does not match the log")
            if not resumed and imu2_ground_records != expected_imu2_ground:
                raise ValueError("IMU #2 prelaunch count does not match the header")
            if resumed:
                print(f"Resumed log: {ground_records}/{expected_ground} IMU #1 and "
                      f"{imu2_ground_records}/{expected_imu2_ground} IMU #2 pre-launch records "
                      "survived; the rest were in RAM when the board reset.")
            return total_records, info, imu2_records
        elif kind in (5, 6):
            rows = list(IMU2_RECORD.iter_unpack(sector[HEADER.size:payload_end]))
            phase = "ground" if kind == 5 else "flight"
            for n, row in enumerate(rows):
                if last_ts2 is not None and row[0] < last_ts2:
                    resumed = True
                    note_rewind("IMU #2", last_ts2, row[0], imu2_records + n + 1, phase)
                last_ts2 = row[0]
            if kind == 5:
                if seen_imu2_flight or imu2_ground_records + count > expected_imu2_ground:
                    raise ValueError(f"unexpected IMU #2 ground records in sector {sector_number}")
                imu2_ground_records += count
            else:
                if imu2_ground_records != expected_imu2_ground and not resumed:
                    raise ValueError("IMU #2 flight data starts before all ground records")
                seen_imu2_flight = True
            for timestamp, x, y, z in rows:
                imu2_writer.writerow((
                    timestamp, x, y, z,
                    round((x >> 4) * IMU2_G_PER_COUNT, 3),
                    round((y >> 4) * IMU2_G_PER_COUNT, 3),
                    round((z >> 4) * IMU2_G_PER_COUNT, 3),
                    phase,
                ))
            imu2_records += count
        else:
            records = list(RECORD.iter_unpack(sector[HEADER.size:payload_end]))
            if any(row[-1] >= len(STATES) for row in records):
                raise ValueError(f"invalid flight state in sector {sector_number}")
            phase = "ground" if kind == 2 else "flight"
            for n, (*values, state) in enumerate(records):
                if last_ts is not None and values[0] < last_ts:
                    resumed = True
                    note_rewind("IMU #1", last_ts, values[0], total_records + n + 1, phase, STATES[state])
                last_ts = values[0]
            if kind == 2:
                if seen_flight or ground_records + count > expected_ground:
                    raise ValueError(f"unexpected ground records in sector {sector_number}")
                ground_records += count
            else:
                if ground_records != expected_ground and not resumed:
                    raise ValueError("flight data starts before all ground records")
                seen_flight = True
            for *values, state in records:
                writer.writerow((*values, STATES[state], phase))
            total_records += count
        sequence += 1

    raise ValueError(f"no valid completion footer; recovered {total_records} records")


def run_analyze(args, parser):
    """One step after recovery: latest.bin -> latest.csv + latest_imu2.csv -> plots.

    Every file is overwritten each run; rename the ones you want to keep.
    """
    out = args.dir
    raw, csv1, csv2 = out / "latest.bin", out / "latest.csv", out / "latest_imu2.csv"
    if args.port:
        try:
            import serial
        except ImportError:
            parser.error("download requires pyserial (python -m pip install pyserial)")
        with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
            with raw.open("wb") as output:
                sectors = receive_dump(port, output)
        print(f"Downloaded {sectors} sectors to {raw}.")
    elif not raw.exists():
        parser.error(f"no port given and {raw} does not exist")

    with raw.open("rb") as source, csv1.open("w", encoding="utf-8", newline="") as o1, \
            csv2.open("w", encoding="utf-8", newline="") as o2:
        count, dropped, imu2_count = parse_dump(source, o1, o2)
    print(f"Verified {count} IMU #1 records ({dropped} dropped) -> {csv1}")
    print(f"Verified {imu2_count} IMU #2 samples -> {csv2}")

    import pandas as pd
    import plot_flight
    d1, d2 = pd.read_csv(csv1), pd.read_csv(csv2)
    plot_flight.plot_flight(d1, "Latest flight telemetry (IMU 1)", out / "latest.png",
                            None if d2.empty else d2)
    print(f"Wrote {out / 'latest.png'}")
    if d2.empty:
        print("IMU #2 log is empty; skipping comparison plot.")
    else:
        plot_flight.plot_comparison(d1, d2, "Latest flight: IMU 1 vs IMU 2", out / "latest_compare.png")
        print(f"Wrote {out / 'latest_compare.png'}")
    return 0


def log_command(port, text):
    """Send one LOG command; return (status, imu2) from the board's reply.

    This firmware appends IMU #2 health to LOG STATUS, e.g.
    "LOG READY IMU2 OK 12345", so the reply is split into "LOG READY" and
    "IMU2 OK 12345" (imu2 is "" when the reply has no IMU2 part).
    """
    port.reset_input_buffer()
    port.write(text.encode() + b"\n")
    for _ in range(6):
        line = port.readline().decode(errors="replace").strip()
        if line.startswith("LOG "):
            status, _, imu2 = line.partition(" IMU2")
            return status, ("IMU2" + imu2) if imu2 else ""
    raise ValueError(f"no reply to {text}; check the port and that the board is powered")


def wait_for_status(port, wanted, timeout):
    """Poll LOG STATUS until it equals wanted (or is not a transient status)."""
    deadline = time.monotonic() + timeout
    status, imu2 = log_command(port, "LOG STATUS")  # no reply here is a real error
    while status in ("LOG CHECKING", "LOG CLEARING", "LOG BUSY") and status != wanted:
        if time.monotonic() > deadline:
            raise ValueError(f"timed out waiting for the board ({status})")
        print(".", end="", flush=True)  # still working: show it is not hung
        time.sleep(1)
        try:
            status, imu2 = log_command(port, "LOG STATUS")
        except ValueError:
            # The board can go quiet for several seconds while it erases flash.
            # The erase continues on the board, so keep asking until the deadline.
            print("?", end="", flush=True)
            status = "LOG BUSY"
    if status not in ("LOG CHECKING", "LOG BUSY"):
        print()
    return status, imu2


def preflight(port, backup_dir, force):
    """Save and verify the old log, erase it, and confirm the board is ready to fly."""
    print("1/4  Checking log status ...")
    status, imu2 = wait_for_status(port, None, 30)
    print(f"     {status}   [{imu2 or 'no IMU2 report'}]")
    if status == "LOG RECORDING":
        raise ValueError("board is recording a flight; power-cycle it on the ground and run again")

    if status == "LOG READY":
        print("2/4  Log is already empty - nothing to save.")
    else:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup_dir.mkdir(parents=True, exist_ok=True)
        raw, table = backup_dir / f"{stamp}.bin", backup_dir / f"{stamp}.csv"
        table2 = backup_dir / f"{stamp}_imu2.csv"
        print(f"2/4  Saving the old log to {raw} ...")
        with raw.open("xb") as output:
            sectors = receive_dump(port, output)
        print(f"\r     Saved {sectors} sectors.            \n     Verifying ...")
        time.sleep(0.5)
        try:
            with raw.open("rb") as source, table.open(
                "x", encoding="utf-8", newline=""
            ) as output, table2.open("x", encoding="utf-8", newline="") as output2:
                count, dropped, imu2_count = parse_dump(source, output, output2)
            print(f"     Verified {count} IMU #1 records ({dropped} dropped) -> {table}")
            print(f"     Verified {imu2_count} IMU #2 samples -> {table2}")
        except ValueError as error:
            if not force:
                raise ValueError(
                    f"the saved log did not verify ({error}). NOT erasing. Raw dump kept at {raw}; "
                    "re-run with --force to erase anyway") from None
            print(f"     WARNING: {error}. Erasing anyway because of --force.")

    print("3/4  Erasing the log ...")
    reply, _ = log_command(port, "LOG CLEAR")
    if reply != "LOG CLEARING":
        raise ValueError(f"board refused LOG CLEAR ({reply}); it must be on the ground (STANDBY)")
    wait_for_status(port, "LOG READY", 180)
    print("4/4  Final check ...")
    status, imu2 = log_command(port, "LOG STATUS")
    print(f"     {status}   [{imu2 or 'no IMU2 report'}]")
    if status != "LOG READY":
        raise ValueError(f"NOT READY: board says {status}")
    if not imu2.startswith("IMU2 OK"):
        print(f"\nWARNING: IMU #2 is not healthy ({imu2 or 'no report'}). The log is empty, but "
              "IMU #2 will not be recorded until this is fixed.")
    else:
        print("\nPREFLIGHT OK - log is empty and ready to record (both IMUs reporting).")
    print("Before closing up: power-cycle once and confirm it still reads LOG READY,")
    print("then connect the charges.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    download = commands.add_parser("download", help="save the raw serial dump")
    download.add_argument("port", help="serial port, e.g. COM12")
    download.add_argument("output", type=Path, help="new .bin output file")
    download.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    parse = commands.add_parser("parse", help="decode and verify a saved dump")
    parse.add_argument("input", type=Path)
    parse.add_argument("output", type=Path,
                       help="new .csv output file; IMU #2 goes to <name>_imu2.csv")
    analyze = commands.add_parser(
        "analyze", help="download (or reuse) the dump, rewrite the fixed CSVs and plots")
    analyze.add_argument("port", nargs="?", help="serial port; omit to reuse the existing latest.bin")
    analyze.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    analyze.add_argument("--dir", type=Path, default=Path("."), help="where latest.* are written")
    pre = commands.add_parser(
        "preflight", help="save + verify the old log, erase it, confirm LOG READY")
    pre.add_argument("port", help="serial port, e.g. COM12")
    pre.add_argument("--baud", type=int, choices=(1000000, 500000), default=1000000)
    pre.add_argument("--dir", type=Path, default=Path("flight_backups"),
                     help="where the old log is saved (default: flight_backups/)")
    pre.add_argument("--force", action="store_true",
                     help="erase even if the saved log fails verification")
    args = parser.parse_args()

    try:
        if args.command == "analyze":
            return run_analyze(args, parser)
        if args.command == "preflight":
            try:
                import serial
            except ImportError:
                parser.error("preflight requires pyserial (python -m pip install pyserial)")
            with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
                preflight(port, args.dir, args.force)
            return 0
        if args.command == "download":
            try:
                import serial
            except ImportError:
                parser.error("download requires pyserial (python -m pip install pyserial)")
            with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=2) as port:
                with args.output.open("xb") as output:
                    sectors = receive_dump(port, output)
            print(f"Saved {sectors} sectors to {args.output}. Run parse to verify the log.")
        else:
            imu2_path = args.output.with_name(f"{args.output.stem}_imu2{args.output.suffix}")
            with args.input.open("rb") as source, args.output.open(
                "x", encoding="utf-8", newline=""
            ) as output, imu2_path.open("x", encoding="utf-8", newline="") as imu2_output:
                count, dropped, imu2_count = parse_dump(source, output, imu2_output)
            print(f"Verified {count} records. Firmware reports {dropped} dropped.")
            print(f"Verified {imu2_count} IMU #2 samples in {imu2_path}.")
    except (OSError, ValueError) as error:
        print(f"{error}. Any output already written was preserved.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
