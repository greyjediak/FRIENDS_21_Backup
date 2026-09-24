#!/usr/bin/env python3
"""
live_mag_ble.py  —  **live** magnetometer view over BLE from the FRIENDS21 board.

Subscribes to the P2P notify characteristic, unpacks the 20-byte packet that
p2p_server_app.c sends, and drives the same three-panel layout as
plot_mag_spin.py -- except it updates in real time.

Usage:
    python live_mag_ble.py
    python live_mag_ble.py --list                # just scan and print names
    python live_mag_ble.py --fit sphere          # 3-D tumble instead of flat spin
    python live_mag_ble.py --window 1200         # 60 s of history at 20 Hz
    python live_mag_ble.py --no-csv              # watch without recording

Recording matches the SD card's MAG csv header exactly, so afterwards you can
run the offline script on it unchanged:

    python plot_mag_spin.py live_mag_20260811_143022.csv

Packet layout -- must stay in step with BleMagPacket in p2p_server_app.c:

    uint8  version          1
    uint8  flags            1
    uint16 sequence         2
    uint32 timestamp_ms     4
    int16  s1_x, s1_y, s1_z 6
    int16  s2_x, s2_y, s2_z 6
                           == 20 bytes, little-endian, packed
"""
import argparse
import asyncio
import csv
import struct
import threading
from collections import deque
from datetime import datetime

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from bleak import BleakClient, BleakScanner

# Reuse the fit from the offline script rather than keeping a second copy.
from plot_mag_spin import circle_fit

# ---------------------------------------------------------------- constants

TARGET_NAME = "FRNDS"   # prefix; pass --name FRNDS-XXXX to pick one board when two are on

# From COPY_P2P_NOTIFY_UUID in Middlewares/ST/STM32_WPAN/ble/svc/Src/p2p_stm.c.
# The C array is little-endian; this is the same value written big-endian.
NOTIFY_UUID = "0000fe42-8e22-4541-9d4c-21edae82ed19"

PACKET = struct.Struct("<BBHIhhhhhh")   # 20 bytes: < "little-endian" | BB "version, flags" | H "uint15_t sequence" | I "uint32_t timestamp_ms" | hhhhhhh "int16 * 6 mag sensor data"
assert PACKET.size == 20

# Same columns as the SD card log. The last four are computed here from the
# raw axes: the BLE packet is full (20 bytes) and the board sends only what it
# measures, so the differential is derived on the PC side.
CSV_HEADER = ["date", "time", "ms", "puff_id", "puff_active",
              "s1_x", "s1_y", "s1_z", "s1_mag",
              "s2_x", "s2_y", "s2_z", "s2_mag",
              "d_x", "d_y", "d_z", "d_mag"]

AX = {"x": "#e34948", "y": "#eb6834", "z": "#2a78d6", "mag": "#008300"}
S1C, S2C = "#2a78d6", "#1baf7a"          # sensor identity in the differential row
DIFFC = "#6b6a63"                        # |s1|-|s2|, the board's mag12_diff

# ------------------------------------------------------------ shared state
# samples is append-only from the BLE thread and snapshot-read from the GUI
# thread. deque.append and list(deque) are both atomic under the GIL, so no
# lock is needed.

samples = deque()
stats = {"connected": False, "received": 0, "dropped": 0, "last_seq": None}
csv_writer = None
csv_file = None


# runs on the BLE thread, once per notification
# does 3 things: length check, gap detection, append/record
def on_notify(_sender, data: bytearray):
    """Called on the BLE thread for every notification."""
    if len(data) != PACKET.size:
        return
    if data[0] != 1:
        return

    _ver, _flags, seq, ms, s1x, s1y, s1z, s2x, s2y, s2z = PACKET.unpack(data)

    # sequence is uint16 and wraps; masking makes the gap correct across wrap
    last = stats["last_seq"]
    if last is not None:
        gap = (seq - last - 1) & 0xFFFF
        if gap:
            stats["dropped"] += gap
    stats["last_seq"] = seq
    stats["received"] += 1

    samples.append((ms, s1x, s1y, s1z, s2x, s2y, s2z))

    if csv_writer is not None:
        now = datetime.now()
        # int() truncates, matching LIS2MDL_MagnitudeRaw's (uint32_t)sqrt(...)
        m1 = int(np.hypot(np.hypot(s1x, s1y), s1z))
        m2 = int(np.hypot(np.hypot(s2x, s2y), s2z))
        # vector difference s1 - s2: Earth cancels, offset + nearby source remain
        dx, dy, dz = s1x - s2x, s1y - s2y, s1z - s2z
        dm = int(np.hypot(np.hypot(dx, dy), dz))
        csv_writer.writerow([now.strftime("%Y-%m-%d"), now.strftime("%H:%M:%S.%f")[:-3],
                             ms, 0, _flags & 1, s1x, s1y, s1z, m1, s2x, s2y, s2z, m2,
                             dx, dy, dz, dm])
        csv_file.flush()


# ------------------------------------------------------------------- fits

def sphere_fit(P3):
    """Least-squares sphere through 3-D points P3 (N x 3).

    Same algebra as circle_fit with one more column:
        x^2+y^2+z^2 = 2ax + 2by + 2cz + d
    -> centre (a,b,c), radius sqrt(d + a^2+b^2+c^2).
    """
    x, y, z = P3[:, 0], P3[:, 1], P3[:, 2]
    A = np.column_stack([2 * x, 2 * y, 2 * z, np.ones(len(x))])
    d = x ** 2 + y ** 2 + z ** 2
    a, b, c, e = np.linalg.lstsq(A, d, rcond=None)[0]
    return np.array([a, b, c]), np.sqrt(e + a * a + b * b + c * c)


def fit_window(P, mode):
    """Return (centre_xy, radius, distance-from-centre) for the current window."""
    if mode == "sphere":
        centre, R = sphere_fit(P)
        return centre[:2], R, np.linalg.norm(P - centre, axis=1)
    centre, R = circle_fit(P[:, :2])
    return centre, R, np.hypot(P[:, 0] - centre[0], P[:, 1] - centre[1])


# --------------------------------------------------------------- BLE side

async def ble_main(name, stop_evt):
    """Scan, connect, subscribe. Reconnects until stop_evt is set."""
    while not stop_evt.is_set():
        print(f"scanning for '{name}' ...")
        try:
            devices = await BleakScanner.discover(timeout=5.0)
        except Exception as exc:
            print("scan failed:", exc)
            await asyncio.sleep(2.0)
            continue

        target = next((d for d in devices if d.name and d.name.startswith(name)), None)
        if target is None:
            print("  not found, retrying")
            continue

        try:
            async with BleakClient(target, timeout=25.0) as client:
                stats["connected"] = True
                stats["last_seq"] = None      # sequence restarts each connection
                await client.start_notify(NOTIFY_UUID, on_notify)
                print(f"connected to {target.address} -- subscribe complete")

                while client.is_connected and not stop_evt.is_set():
                    await asyncio.sleep(0.5)
        except Exception as exc:
            print("link error:", exc)
        finally:
            stats["connected"] = False
            print("disconnected")


def start_ble_thread(name, stop_evt):
    t = threading.Thread(target=lambda: asyncio.run(ble_main(name, stop_evt)),
                         daemon=True)
    t.start()
    return t


# -------------------------------------------------------------- plot side

def build_figure(fit_mode):
    fig, axes = plt.subplots(3, 3, figsize=(15, 12.6), squeeze=False)
    art = {}

    for row, s in enumerate(("s1", "s2")):
        a0, a1, a2 = axes[row]
        d = {}

        # panel 1: axes + magnitude over time
        d["lx"], = a0.plot([], [], color=AX["x"], lw=0.8, label="x")
        d["ly"], = a0.plot([], [], color=AX["y"], lw=0.8, label="y")
        d["lz"], = a0.plot([], [], color=AX["z"], lw=0.8, label="z")
        d["lm"], = a0.plot([], [], color=AX["mag"], lw=0.8, label="|m|")
        a0.set_title(f"{s}: readings over time", loc="left", fontweight="bold")
        a0.set_xlabel("time (s, 0 = now)")
        a0.set_ylabel("counts")
        a0.legend(ncol=4, fontsize=8, loc="upper left")

        # panel 2: X vs Y with the live fit
        d["pts"] = a1.scatter([], [], s=4, color="#9ec5f4", alpha=0.5)
        d["circ"], = a1.plot([], [], color="#2a78d6", lw=1.8)
        d["cen"] = a1.scatter([], [], marker="*", s=200, color="#2a78d6",
                              edgecolor="k", lw=0.5)
        a1.scatter(0, 0, marker="+", s=140, color="k")
        a1.annotate("origin", (0, 0), xytext=(6, 4),
                    textcoords="offset points", fontsize=8)
        a1.set_aspect("equal")
        a1.set_title(f"{s}: X vs Y ({fit_mode} fit)", loc="left", fontweight="bold")
        a1.set_xlabel("X (counts)")
        a1.set_ylabel("Y (counts)")

        # panel 3: magnitude raw vs offset-removed
        d["raw"], = a2.plot([], [], color="#e34948", lw=0.9, label="raw |m|")
        d["rec"], = a2.plot([], [], color="#1baf7a", lw=0.9, label="offset removed")
        d["hline"] = a2.axhline(0, color="k", lw=1, ls="--", label="fitted R")
        a2.set_title(f"{s}: is |m| constant?", loc="left", fontweight="bold")
        a2.set_xlabel("time (s, 0 = now)")
        a2.set_ylabel("field magnitude (counts)")
        a2.legend(fontsize=8, loc="upper left")

        d["axes"] = (a0, a1, a2)
        art[s] = d

    # ---- row 3: the differential story, left to right ----
    b0, b1, b2 = axes[2]
    d = {}

    # common mode: the two in-plane axes from both sensors, overlaid.
    # Both chips sit in the same Earth field, so in a flat spin each pair
    # should trace parallel curves with equal swing. Solid = x, dashed = y;
    # colour = sensor. y shows the matched case, x shows the mismatch.
    d["cm1x"], = b0.plot([], [], color=S1C, lw=1.0, label="s1 x")
    d["cm2x"], = b0.plot([], [], color=S2C, lw=1.0, label="s2 x")
    d["cm1y"], = b0.plot([], [], color=S1C, lw=1.0, ls="--", label="s1 y")
    d["cm2y"], = b0.plot([], [], color=S2C, lw=1.0, ls="--", label="s2 y")
    b0.set_title("common mode: x (solid), y (dashed)", loc="left", fontweight="bold")
    b0.set_xlabel("time (s, 0 = now)")
    b0.set_ylabel("counts")
    b0.legend(ncol=4, fontsize=8, loc="upper left")

    # difference per axis: should stay flat under rotation, deflect on a puff
    d["dx"], = b1.plot([], [], color=AX["x"], lw=1.0, label="x")
    d["dy"], = b1.plot([], [], color=AX["y"], lw=1.0, label="y")
    d["dz"], = b1.plot([], [], color=AX["z"], lw=1.0, label="z")
    b1.axhline(0, color="k", lw=0.8)
    b1.set_title("s1 - s2 per axis  (flat = cancelled)", loc="left", fontweight="bold")
    b1.set_xlabel("time (s, 0 = now)")
    b1.set_ylabel("counts")
    b1.legend(ncol=3, fontsize=8, loc="upper left")

    # differential magnitude: the vector difference vs the board's magnitude difference
    d["vd"], = b2.plot([], [], color=S1C, lw=1.2, label="|s1 - s2|  vector")
    d["md"], = b2.plot([], [], color=DIFFC, lw=1.0, label="|s1| - |s2|  (board mag12_diff)")
    b2.axhline(0, color="k", lw=0.8)
    b2.set_title("|s1 - s2|", loc="left", fontweight="bold")
    b2.set_xlabel("time (s, 0 = now)")
    b2.set_ylabel("counts")
    b2.legend(fontsize=8, loc="upper left")

    d["axes"] = (b0, b1, b2)
    art["diff"] = d

    for ax in axes.ravel():
        ax.grid(True, color="#e1e0d9", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    return fig, art


def make_animate(fig, art, fit_mode, window):
    def animate(_frame):
        snap = list(samples)[-window:]

        rate = 0.0
        if len(snap) >= 2:
            span = (snap[-1][0] - snap[0][0]) / 1000.0
            if span > 0:
                rate = (len(snap) - 1) / span

        fig.suptitle(
            f"{'CONNECTED' if stats['connected'] else 'waiting for link'}"
            f"   ---   {stats['received']} packets, {stats['dropped']} dropped,"
            f" {rate:.1f} Hz   ---   {fit_mode} fit over last {len(snap)} samples"
            f"   ---   sigma|s1-s2| = {stats.get('vd_sigma', 0.0):.1f}",
            x=0.01, ha="left", fontsize=13, fontweight="bold")

        if len(snap) < 12:
            return []

        arr = np.asarray(snap, dtype=float)
        t = (arr[:, 0] - arr[-1, 0]) / 1000.0     # seconds, 0 = newest

        # ---- differential row ----
        P1, P2 = arr[:, 1:4], arr[:, 4:7]
        D = P1 - P2
        vd = np.linalg.norm(D, axis=1)
        md = np.linalg.norm(P1, axis=1) - np.linalg.norm(P2, axis=1)
        dd = art["diff"]
        b0, b1, b2 = dd["axes"]
        dd["cm1x"].set_data(t, P1[:, 0]); dd["cm2x"].set_data(t, P2[:, 0])
        dd["cm1y"].set_data(t, P1[:, 1]); dd["cm2y"].set_data(t, P2[:, 1])
        dd["dx"].set_data(t, D[:, 0]);  dd["dy"].set_data(t, D[:, 1]);  dd["dz"].set_data(t, D[:, 2])
        dd["vd"].set_data(t, vd);        dd["md"].set_data(t, md)
        for b in (b0, b1, b2):
            b.relim(); b.autoscale_view()
        stats["vd_sigma"] = float(np.std(vd))

        for s, cols in (("s1", (1, 2, 3)), ("s2", (4, 5, 6))):
            d = art[s]
            a0, a1, a2 = d["axes"]
            P = arr[:, cols]
            raw = np.linalg.norm(P, axis=1)

            d["lx"].set_data(t, P[:, 0])
            d["ly"].set_data(t, P[:, 1])
            d["lz"].set_data(t, P[:, 2])
            d["lm"].set_data(t, raw)
            a0.relim()
            a0.autoscale_view()

            try:
                centre, R, recentred = fit_window(P, fit_mode)
            except np.linalg.LinAlgError:
                continue
            if not np.isfinite(R) or R <= 0:
                continue

            d["pts"].set_offsets(P[:, :2])
            th = np.linspace(0, 2 * np.pi, 200)
            d["circ"].set_data(centre[0] + R * np.cos(th),
                               centre[1] + R * np.sin(th))
            d["cen"].set_offsets([centre])

            pad = 0.15 * R
            a1.set_xlim(min(P[:, 0].min(), centre[0] - R) - pad,
                        max(P[:, 0].max(), centre[0] + R) + pad)
            a1.set_ylim(min(P[:, 1].min(), centre[1] - R) - pad,
                        max(P[:, 1].max(), centre[1] + R) + pad)

            d["raw"].set_data(t, raw)
            d["rec"].set_data(t, recentred)
            d["hline"].set_ydata([R, R])
            a2.relim()
            a2.autoscale_view()

        return []

    return animate


# ------------------------------------------------------------------- main

def main():
    global csv_writer, csv_file, samples

    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default=TARGET_NAME,
                    help=f"advertised device name (default {TARGET_NAME})")
    ap.add_argument("--fit", default="circle", choices=["circle", "sphere"],
                    help="circle = flat spin about one axis; sphere = full 3-D tumble")
    ap.add_argument("--window", type=int, default=600,
                    help="samples kept in view (600 = 30 s at 20 Hz)")
    ap.add_argument("--interval", type=int, default=100,
                    help="redraw period in ms")
    ap.add_argument("--no-csv", action="store_true", help="do not record")
    ap.add_argument("--list", action="store_true",
                    help="scan, print every advertised name, and exit")
    args = ap.parse_args()

    if args.list:
        async def scan():
            for d in await BleakScanner.discover(timeout=6.0):
                print(f"{d.address}   {d.name}")
        asyncio.run(scan())
        return

    # keep a little more than the view so the window is always full.
    # Safe to rebind here: no reader thread exists yet.
    samples = deque(maxlen=max(args.window * 2, 200))

    if not args.no_csv:
        fname = f"live_mag_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        csv_file = open(fname, "w", newline="", buffering=1)
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(CSV_HEADER)
        print(f"recording to {fname}")

    stop_evt = threading.Event()
    start_ble_thread(args.name, stop_evt)

    fig, art = build_figure(args.fit)
    fig.canvas.mpl_connect("close_event", lambda _e: stop_evt.set())

    # held so the animation is not garbage collected
    _anim = FuncAnimation(fig, make_animate(fig, art, args.fit, args.window),
                          interval=args.interval, blit=False,
                          cache_frame_data=False)

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        if csv_file is not None:
            csv_file.close()
            print("csv closed")
        print(f"{stats['received']} packets received, {stats['dropped']} dropped")


if __name__ == "__main__":
    main()
