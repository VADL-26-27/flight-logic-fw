"""Download a LOG1 flight over USART2 and save a binary backup, CSVs and PNGs."""

import argparse
import csv
import math
import re
from pathlib import Path
import re
import struct
import sys
import tempfile
import time
import zlib

try:
    import matplotlib
    import numpy as np
    import pandas as pd
    import serial

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError as error:
    sys.exit(f"{error}. Install dependencies with python -m pip install pyserial numpy pandas matplotlib")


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


SURFACE, INK, INK2, MUTED = "#fcfcfb", "#0b0b0b", "#52514e", "#898781"
GRID, AXIS, BAND = "#e1e0d9", "#c3c2b7", "#f0efec"
S1, S2, S3 = "#2a78d6", "#eb6834", "#1baf7a"
PANELS = (
    ("Altitude (ft, filtered)", 2.0),
    ("Vertical velocity (ft/s, filtered)", 1.5),
    ("Vertical acceleration (g, filtered)", 1.3),
    ("Body acceleration (m/s²)", 1.5),
    ("Attitude (deg)", 1.5),
    ("Barometric pressure (kPa)", 1.1),
)
BOOST_WINDOW_S = 5  # the boost peak is searched for before this time
RESET_SETTLE_S = 1.0  # time right after a reset is ignored when picking peak values
LANDING_SPIKE_MIN_G = 2.0  # smaller landing readings are noise, so no callout
LANDING_HEIGHT_FT = 50  # the landing spike is searched for this close to the ground


def break_at_wraps(values):
    """Break the line at +/-180 degree wraps so it doesn't draw vertical streaks."""

    v = values.to_numpy(dtype=float).copy()
    v[np.r_[False, np.abs(np.diff(v)) > 180]] = np.nan
    return v


def end_labels(ax, items, min_sep=0.11):
    """Label series at the right edge, nudged apart so they never collide."""
    lo, hi = ax.get_ylim()
    rows = sorted(((y - lo) / (hi - lo), name, c) for name, y, c in items)
    pos = [r[0] for r in rows]
    for i in range(1, len(pos)):
        pos[i] = max(pos[i], pos[i - 1] + min_sep)
    overflow = pos[-1] - 0.97
    if overflow > 0:
        pos = [p - overflow for p in pos]
    for p, (_, name, c) in zip(pos, rows):
        ax.annotate("", xy=(1.022, p), xytext=(1.006, p), xycoords="axes fraction",
                    arrowprops=dict(arrowstyle="-", color=c, lw=2.5))
        ax.text(1.028, p, name, transform=ax.transAxes, va="center", color=INK2, fontsize=9.5)


def callout(ax, x, y, text, dx, dy, ha="left"):
    ax.annotate(text, xy=(x, y), xytext=(dx, dy), textcoords="offset points", ha=ha,
                va="center", fontsize=9.5, color=INK,
                arrowprops=dict(arrowstyle="-", color=MUTED, lw=0.8, shrinkA=2, shrinkB=2))
    ax.plot([x], [y], "o", ms=6, color=S1, mec=SURFACE, mew=1.5, zorder=5)


def find_resets(timestamps):
    """Row indices where timestamp_ms rewinds, i.e. the MCU reset (it counts from boot)."""

    ts = np.asarray(timestamps, dtype=np.int64)
    return [int(i) for i in np.flatnonzero(np.diff(ts) < 0) + 1]


def stitch_resets(*frames):
    """Make timestamp_ms continuous across MCU resets, for one or both IMU frames.

    After a reset both IMUs restart on the same boot clock, so each reset gets ONE
    offset shared by every frame: the first post-reset sample (of either IMU) lands
    one sample step after the last pre-reset sample (of either IMU). That keeps IMU 1
    and IMU 2 aligned with each other on both sides of the reset. The real power-off
    time is not in the log, so that gap is closed. Frames may be None.
    Returns (stitched frames, stitched times in ms of each reset).
    """
    raws = [None if f is None else f.timestamp_ms.to_numpy(dtype=np.int64) for f in frames]
    breaks = [[] if r is None else find_resets(r) for r in raws]
    outs = [None if r is None else r.copy() for r in raws]
    steps = [int(np.median(np.diff(r)[np.diff(r) > 0])) for r in raws
             if r is not None and (np.diff(r) > 0).any()]
    step = max(steps) if steps else 10
    reset_ms = []
    for k in range(max((len(b) for b in breaks), default=0)):
        have = [i for i, b in enumerate(breaks) if len(b) > k]
        last_before = max(int(outs[i][breaks[i][k] - 1]) for i in have)
        first_after = min(int(raws[i][breaks[i][k]]) for i in have)
        offset = last_before + step - first_after
        for i in have:
            end = breaks[i][k + 1] if len(breaks[i]) > k + 1 else len(raws[i])
            outs[i][breaks[i][k]:end] = raws[i][breaks[i][k]:end] + offset
        reset_ms.append(first_after + offset)
    stitched = tuple(None if f is None else f.reset_index(drop=True).assign(timestamp_ms=o)
                     for f, o in zip(frames, outs))
    return stitched, reset_ms


def plot_flight(d, title, output, d2=None):
    """d2 (IMU #2) is only used so both plots stitch resets with the same offsets."""

    (d, _), reset_ms = stitch_resets(d, d2)
    launch = d.loc[d.flight_state == "LAUNCH", "timestamp_ms"]
    if launch.empty:
        raise ValueError("log never reaches LAUNCH, so it has no T=0 to plot against")
    d = d.assign(t=(d.timestamp_ms - launch.iloc[0]) / 1000.0)
    resets = [(r - launch.iloc[0]) / 1000.0 for r in reset_ms]  # seconds since launch


    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Inter", "Noto Sans", "Liberation Sans", "DejaVu Sans"],
        "font.size": 10,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": INK2,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.facecolor": SURFACE,
        "figure.facecolor": SURFACE,
    })
    fig, axes = plt.subplots(len(PANELS), 1, sharex=True, figsize=(12, 15),
                             gridspec_kw={"height_ratios": [p[1] for p in PANELS], "hspace": 0.26})

    # Flight-state spans, shaded alternately on every panel.
    spans = d.groupby((d.flight_state != d.flight_state.shift()).cumsum()).agg(
        state=("flight_state", "first"), t0=("t", "first"), t1=("t", "last"))
    xmin, xmax = d.t.min(), d.t.max()
    for ax, (panel_title, _) in zip(axes, PANELS):
        for i, s in enumerate(spans.itertuples()):
            if i % 2:
                ax.axvspan(s.t0, s.t1, color=BAND, lw=0, zorder=0)
            if i:
                ax.axvline(s.t0, color=AXIS, lw=0.8, zorder=1)
        ax.set_title(panel_title, loc="left", fontsize=11, color=INK, fontweight="bold", pad=6)
        ax.grid(axis="y", color=GRID, lw=0.7, zorder=1)
        ax.set_axisbelow(True)
        ax.tick_params(length=0)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.set_xlim(xmin, xmax)

    ax_alt, ax_vel, ax_acc, ax_body, ax_att, ax_p = axes

    # Mark each MCU reset (the power-off gap itself is not in the log).
    for t in resets:
        for ax in axes:
            ax.axvline(t, color=S2, lw=1.4, ls="--", zorder=3)
        state = d.flight_state[(d.t - t).abs().idxmin()]
        print(f"Reset at T+{t:.1f} s ({state}): time stitched across the reset; power-off gap not shown.")
    ax_alt.plot(d.t, d.altitude, color=S1, lw=2)
    # Headroom so the apogee callout clears the state names above the panel.
    ax_alt.set_ylim(top=d.altitude.max() + 0.128 * np.ptp(d.altitude))
    ax_vel.plot(d.t, d.velocity, color=S1, lw=1.6)
    ax_acc.plot(d.t, d.acceleration, color=S1, lw=1.1)
    ax_p.plot(d.t, d.pressure, color=S1, lw=1.6)
    for c, col in (("ax", S1), ("ay", S2), ("az", S3)):
        ax_body.plot(d.t, d[c], color=col, lw=0.9, alpha=0.95)
    for c, col in (("yaw", S1), ("pitch", S2), ("roll", S3)):
        ax_att.plot(d.t, break_at_wraps(d[c]), color=col, lw=1.1)
    ax_att.set_yticks([-180, -90, 0, 90, 180])

    # Selective direct labels: the handful of values people read this chart for.
    # Only look after launch, and skip the first moments after each reset, where
    # the restarted filter produces a transient that is not real flight data.
    keep = (d.t >= 0).to_numpy().copy()
    for t in resets:
        keep &= ~((d.t >= t) & (d.t < t + RESET_SETTLE_S)).to_numpy()
    m = d[keep]
    i = m.altitude.idxmax()
    callout(ax_alt, d.t[i], d.altitude[i], f"Apogee {d.altitude[i]:,.0f} ft at T+{d.t[i]:.1f} s", 16, 2)
    i = m.velocity.idxmax()
    callout(ax_vel, d.t[i], d.velocity[i], f"Peak {d.velocity[i]:.0f} ft/s at T+{d.t[i]:.1f} s", 16, -2)
    i = m.velocity.idxmin()
    callout(ax_vel, d.t[i], d.velocity[i], f"Descent peak −{abs(d.velocity[i]):.0f} ft/s", 0, 26, ha="center")
    i = m[m.t < BOOST_WINDOW_S].acceleration.idxmax()
    callout(ax_acc, d.t[i], d.acceleration[i], f"Boost {d.acceleration[i]:.1f} g", -14, 0, ha="right")
    if (d.flight_state == "LANDED").any():  # otherwise the log has no touchdown to label
        landing = m[m.flight_state.isin(("DEPLOYMENT", "LANDED"))
                    & (m.altitude < d.altitude.iloc[-1] + LANDING_HEIGHT_FT)]
        if not landing.empty:
            i = landing.acceleration.idxmax()
            if d.acceleration[i] >= LANDING_SPIKE_MIN_G:  # skip a "spike" that is just noise
                callout(ax_acc, d.t[i], d.acceleration[i], f"Landing spike {d.acceleration[i]:.1f} g", -14, 0, ha="right")

    for ax, cols in ((ax_body, (("ax", S1), ("ay", S2), ("az", S3))),
                     (ax_att, (("yaw", S1), ("pitch", S2), ("roll", S3)))):
        end_labels(ax, [(c, d[c].iloc[-1], col) for c, col in cols])

    # State names in a strip above the first panel, with launch as T=0.
    # Runs of states too short to centre a name in (e.g. DEPLOYMENT then LANDED
    # right at the end) share one label so they cannot print on top of each other.
    rows = list(spans.itertuples())
    labels, k = [], 0
    while k < len(rows):
        s = rows[k]
        if s.t1 - s.t0 >= 1:
            x, ha, text = (s.t0 + s.t1) / 2, "center", s.state
            k += 1
        else:
            run = [s]
            while k + len(run) < len(rows) and rows[k + len(run)].t1 - rows[k + len(run)].t0 < 1:
                run.append(rows[k + len(run)])
            k += len(run)
            text = " / ".join(r.state for r in run)
            if k == len(rows):  # run reaches the end of the log: right-align inside the axes
                x, ha = xmax, "right"
            else:
                x, ha = s.t0, "left"
        labels.append(ax_alt.text(x, 1.17, text, transform=ax_alt.get_xaxis_transform(), ha=ha,
                                  va="bottom", fontsize=9, color=INK2, fontweight="bold"))
    for t in resets:
        labels.append(ax_alt.text(t, 1.17, "RESET", transform=ax_alt.get_xaxis_transform(),
                                  ha="center", va="bottom", fontsize=9, color=S2, fontweight="bold"))
    # Nudge any label that would print on top of another up to a new row.
    renderer = fig.canvas.get_renderer()
    placed = []
    for t in labels:
        y = 1.17
        while any(t.get_window_extent(renderer).expanded(1.05, 1.1).overlaps(b) for b in placed):
            y += 0.13
            t.set_y(y)
        placed.append(t.get_window_extent(renderer))

    ax_p.set_xlabel("Time since launch detection (s)", color=INK2)
    ax_p.set_xticks(np.arange(math.ceil(xmin / 10) * 10, xmax, 10))
    fig.text(0.07, 0.968, title, ha="left", va="center", fontsize=16, fontweight="bold", color=INK)
    fig.subplots_adjust(left=0.07, right=0.93, top=0.91, bottom=0.05)
    fig.savefig(output, dpi=170)
    plt.close(fig)


def imu2_vertical(d2, launch_ms):
    """Return IMU #2's acceleration (g) along the vertical axis vs time since launch.

    The vertical axis is whichever axis reads the largest |mean| on the pad
    (pre-launch samples, ~1 g), signed so that up is positive. The pad mean is subtracted so it
    reads 0 at rest, like IMU 1's vertical acceleration.
    """

    d2 = d2.sort_values("timestamp_ms").reset_index(drop=True)
    ground = d2[d2["Flight Phase"] == "ground"]
    if ground.empty:
        raise ValueError("IMU #2 has no pre-launch samples to pick the vertical axis from")
    means = ground[["ax_g", "ay_g", "az_g"]].mean()
    axis = means.abs().idxmax()
    sign = 1.0 if means[axis] >= 0 else -1.0
    return pd.DataFrame({"t": (d2.timestamp_ms - launch_ms) / 1000.0,
                         "acceleration": sign * (d2[axis] - means[axis])}), axis


def plot_comparison(d1, d2, title, output):
    """IMU 1 altitude and velocity, plus vertical acceleration from both IMUs."""

    (d1, d2), reset_ms = stitch_resets(d1, d2)  # same offsets as plot_flight
    launch = d1.loc[d1.flight_state == "LAUNCH", "timestamp_ms"]
    if launch.empty:
        raise ValueError("log never reaches LAUNCH, so it has no T=0 to plot against")
    t1 = (d1.timestamp_ms - launch.iloc[0]) / 1000.0
    v2, axis = imu2_vertical(d2, launch.iloc[0])

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 10),
                             gridspec_kw={"hspace": 0.28}, facecolor=SURFACE)
    for ax, (name, y1) in zip(axes, (("Altitude (ft, IMU 1)", d1.altitude),
                                     ("Vertical velocity (ft/s, IMU 1)", d1.velocity),
                                     ("Vertical acceleration (g)", d1.acceleration))):
        ax.set_facecolor(SURFACE)
        ax.plot(t1, y1, color=S1, lw=1.6, label="IMU 1 (filtered)")
        ax.set_title(name, loc="left", fontsize=11, color=INK, fontweight="bold")
        ax.grid(axis="y", color=GRID, lw=0.7)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.tick_params(length=0)
    axes[2].plot(v2.t, v2.acceleration, color=S2, lw=1.0, alpha=0.9,
                 label=f"IMU 2 ({axis[:2]} axis, pad offset removed)")
    for r in reset_ms:  # MCU reset: both IMUs restart here (the power-off gap is not in the log)
        for ax in axes:
            ax.axvline((r - launch.iloc[0]) / 1000.0, color=S2, lw=1.4, ls="--", zorder=3)
    if reset_ms:
        axes[0].text((reset_ms[0] - launch.iloc[0]) / 1000.0, 1.02, "RESET",
                     transform=axes[0].get_xaxis_transform(), ha="center", va="bottom",
                     fontsize=9, color=S2, fontweight="bold")
    axes[2].legend(loc="upper right", frameon=False)
    axes[-1].set_xlabel("Time since launch detection (s)", color=INK2)
    # Zoom to the log from just before launch to the end of IMU 1 data.
    axes[-1].set_xlim(max(t1.min(), -5), t1.max())
    fig.suptitle(title, x=0.07, ha="left", fontsize=16, fontweight="bold", color=INK)
    fig.subplots_adjust(left=0.07, right=0.97, top=0.92, bottom=0.07)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def default_title(path):
    match = re.fullmatch(r"flight[ _-]?(\d+)", path.stem, re.IGNORECASE)
    return f"Flight {match[1]} telemetry" if match else f"{path.stem} telemetry"


def write_plots(csv1, output, title=None):

    title = title or default_title(csv1)
    csv2 = csv1.with_name(f"{csv1.stem}_imu2{csv1.suffix}")
    d1 = pd.read_csv(csv1)
    d2 = pd.read_csv(csv2) if csv2.exists() else None
    if d2 is not None and d2.empty:
        d2 = None
    plot_flight(d1, title, output, d2)
    print(f"Wrote {output}")
    if d2 is not None:
        compare = output.with_name(f"{output.stem}_compare{output.suffix}")
        plot_comparison(d1, d2, f"{title}: IMU 1 vs IMU 2", compare)
        print(f"Wrote {compare}")


def export_flight(port_name, base):
    raw = Path(f"{base}.bin")
    csv1, csv2 = Path(f"{base}.csv"), Path(f"{base}_imu2.csv")
    png = Path(f"{base}.png")
    if not base.name or base.is_dir():
        raise ValueError("Provide a flight name, optionally including a directory")
    for path in (raw, csv1, csv2, png, Path(f"{base}_compare.png")):
        if path.exists():
            raise FileExistsError(f"{path} already exists. Choose a different flight name.")
    base.parent.mkdir(parents=True, exist_ok=True)

    with serial.Serial(port_name, 1_000_000, timeout=1.5, write_timeout=2) as port:
        with raw.open("xb") as output:
            sectors = receive_dump(port, output)
    print(f"\nDownloaded {sectors} sectors to {raw}.")

    with (
        raw.open("rb") as source,
        csv1.open("x", encoding="utf-8", newline="") as o1,
        csv2.open("x", encoding="utf-8", newline="") as o2,
    ):
        count, dropped, imu2_count = parse_dump(source, o1, o2)
    print(f"Verified {count} IMU #1 records ({dropped} dropped) -> {csv1}")
    print(f"Verified {imu2_count} IMU #2 samples -> {csv2}")
    write_plots(csv1, png)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="serial port, e.g. COM14")
    parser.add_argument("name", type=Path, help="output name without extension")
    args = parser.parse_args()
    try:
        export_flight(args.port, args.name)
    except (OSError, ValueError) as error:
        print(f"Export failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
