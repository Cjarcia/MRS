"""
ld19_viewer.py
Live viewer for the LDROBOT LD19 lidar over a USB-serial adapter.

Usage:
    python ld19_viewer.py COM9
    python ld19_viewer.py COM9 --csv scans.csv     (also save every scan)
    python ld19_viewer.py COM9 --text              (no plot, just print stats)

Install once:
    pip install pyserial matplotlib numpy

Author: Cristian Garcia
"""

import argparse
import struct
import sys
import time

from collections import deque

import numpy as np

BAUD_RATE = 230400
HEADER = 0x54
VER_LEN = 0x2C          # 12 points per packet
POINTS_PER_PACKET = 12
PACKET_SIZE = 47

# LD19 CRC8: polynomial 0x4D, init 0x00, MSB first
CRC_TABLE = []
for i in range(256):
    crc = i
    for _ in range(8):
        crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    CRC_TABLE.append(crc)


def crc8(data):
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def parse_packet(pkt):
    """
    Packet layout (47 bytes, little-endian):
      0      header 0x54
      1      ver_len 0x2C
      2-3    speed (deg/s)
      4-5    start angle (0.01 deg)
      6-41   12 x [distance mm (2 bytes), intensity (1 byte)]
      42-43  end angle (0.01 deg)
      44-45  timestamp (ms)
      46     CRC8 of bytes 0..45
    Returns (speed, list of (angle_deg, dist_mm, intensity)) or None if bad.
    """
    if crc8(pkt[:46]) != pkt[46]:
        return None

    speed, start = struct.unpack_from("<HH", pkt, 2)
    end, _timestamp = struct.unpack_from("<HH", pkt, 42)

    # Angle can wrap past 360 inside one packet
    if end < start:
        end += 36000
    step = (end - start) / (POINTS_PER_PACKET - 1)

    points = []
    for i in range(POINTS_PER_PACKET):
        dist, intensity = struct.unpack_from("<HB", pkt, 6 + 3 * i)
        angle = ((start + step * i) % 36000) / 100.0
        points.append((angle, dist, intensity))
    return speed, points


def read_packets(ser, stats):
    """Generator that syncs on the header and yields parsed packets."""
    buf = bytearray()
    while True:
        buf += ser.read(ser.in_waiting or 1)
        while len(buf) >= PACKET_SIZE:
            if buf[0] != HEADER or buf[1] != VER_LEN:
                buf.pop(0)
                continue
            pkt = bytes(buf[:PACKET_SIZE])
            result = parse_packet(pkt)
            if result is None:
                stats["crc_errors"] += 1
                buf.pop(0)          # bad packet, resync one byte later
                continue
            del buf[:PACKET_SIZE]
            stats["packets"] += 1
            yield result


def scans(ser, stats):
    """Groups packets into full 360 degree scans."""
    scan = []
    last_angle = None
    speed = 0
    for speed, points in read_packets(ser, stats):
        for angle, dist, intensity in points:
            if last_angle is not None and angle < last_angle - 180:
                yield speed, scan
                scan = []
            last_angle = angle
            if dist > 0:            # 0 means no return
                scan.append((angle, dist, intensity))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="COM port of the lidar adapter, e.g. COM9")
    parser.add_argument("--csv", help="save scans to this CSV file")
    parser.add_argument("--text", action="store_true", help="print stats only, no plot")
    parser.add_argument("--min-intensity", type=int, default=0,
                        help="drop points weaker than this (0-255)")
    parser.add_argument("--min-dist", type=int, default=150,
                        help="drop points closer than this in mm (default 150)")
    parser.add_argument("--range", type=float, default=3.0,
                        help="plot range in meters (default 3)")
    parser.add_argument("--history", type=int, default=5,
                        help="how many past scans stay on screen, fading out (default 5, 0 = off)")
    parser.add_argument("--offset", type=float, default=0,
                        help="rotate the view by this many degrees, e.g. 180 if front/back are swapped")
    parser.add_argument("--mirror", action="store_true",
                        help="flip left/right if the view looks mirrored")
    args = parser.parse_args()

    import serial
    ser = serial.Serial(args.port, BAUD_RATE, timeout=0.1)
    print(f"Opened {args.port} at {BAUD_RATE} baud. Ctrl+C to stop.")

    csv_file = None
    if args.csv:
        csv_file = open(args.csv, "w")
        csv_file.write("scan,time,angle_deg,distance_mm,intensity\n")

    stats = {"packets": 0, "crc_errors": 0}
    scan_count = 0

    # Sectors for nearest-obstacle readouts: name -> (center angle, half width)
    sectors = {"FRONT": (0, 20), "RIGHT": (90, 20), "BACK": (180, 20), "LEFT": (270, 20)}

    if not args.text:
        import matplotlib.pyplot as plt
        plt.ion()
        fig, ax = plt.subplots(figsize=(8, 8))
        fig.canvas.manager.set_window_title("LD19 lidar - top-down view")
        r = args.range
        ax.set_xlim(-r, r)
        ax.set_ylim(-r, r)
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)   left  <->  right")
        ax.set_ylabel("y (m)   back  <->  front")
        ax.grid(True, alpha=0.3)

        # Distance rings every 0.5 m
        for ring in np.arange(0.5, r + 0.01, 0.5):
            ax.add_patch(plt.Circle((0, 0), ring, fill=False, ls=":", lw=0.6, alpha=0.4))

        # Filter radius and the lidar itself
        ax.add_patch(plt.Circle((0, 0), args.min_dist / 1000, color="0.85", zorder=1))
        ax.plot(0, 0, marker="o", ms=10, color="black", zorder=5)
        ax.annotate("", xy=(0, 0.35), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="-|>", lw=2.5, color="red"), zorder=6)
        ax.text(0, 0.4, "FRONT", ha="center", color="red", fontweight="bold")

        from matplotlib.patches import Polygon
        # Area the lidar can see (open floor)
        free_space = Polygon(np.zeros((1, 2)), closed=True, fc="#c8f0c8",
                             ec="none", alpha=0.6, zorder=0)
        ax.add_patch(free_space)
        # Fading copies of older scans
        history = deque(maxlen=max(args.history, 1))
        ghost = ax.scatter([], [], s=6, color="0.55", zorder=2)
        walls, = ax.plot([], [], "-", lw=1.2, color="0.25", alpha=0.7, zorder=2)
        # Current scan, colored by distance (red = close, blue = far)
        dots = ax.scatter([], [], s=14, c=[], cmap="turbo_r", vmin=0, vmax=r,
                          zorder=3)
        cbar = fig.colorbar(dots, ax=ax, fraction=0.04, pad=0.02)
        cbar.set_label("distance (m)")
        nearest = ax.scatter([], [], s=80, color="red", marker="x", zorder=4)
        title = ax.set_title("", fontsize=10)
        readout = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top",
                          family="monospace", fontsize=11,
                          bbox=dict(boxstyle="round", fc="white", alpha=0.85))

    try:
        for speed, scan in scans(ser, stats):
            # Drop weak returns and anything too close (cable, chassis, laptop)
            scan = [((p[0] + args.offset) % 360, p[1], p[2]) for p in scan
                    if p[2] >= args.min_intensity and p[1] >= args.min_dist]
            scan_count += 1
            now = time.time()
            hz = speed / 360.0      # real scan rate from the lidar's own speed

            if csv_file:
                for angle, dist, inten in scan:
                    csv_file.write(f"{scan_count},{now:.3f},{angle:.2f},{dist},{inten}\n")

            # Nearest obstacle in each sector
            near = {}
            for name, (center, half) in sectors.items():
                ds = [(d, a) for a, d, _ in scan
                      if abs((a - center + 180) % 360 - 180) <= half]
                near[name] = min(ds) if ds else None

            info = (f"scan {scan_count} | {hz:4.1f} Hz | {len(scan)} pts | "
                    f"CRC errors {stats['crc_errors']}")

            if args.text:
                parts = [f"{k} {v[0]} mm" if v else f"{k} --" for k, v in near.items()]
                print(info + " | " + " | ".join(parts))
                continue

            # Skip drawing if we have fallen behind, so the view stays live
            if ser.in_waiting > PACKET_SIZE * 40:
                continue

            if scan:
                a = np.radians([p[0] for p in scan])
                d = np.array([p[1] for p in scan]) / 1000.0
                sign = -1 if args.mirror else 1
                x = sign * d * np.sin(a)      # angles go clockwise from the front
                y = d * np.cos(a)
                xy = np.column_stack([x, y])
                dots.set_offsets(xy)
                dots.set_array(d)

                # Free space: polygon from the lidar out to every point, in angle order
                order = np.argsort(a)
                free_space.set_xy(np.vstack([[0, 0], xy[order], [0, 0]]))

                # Older scans fade out the further back they are
                if args.history > 0:
                    old = list(history)
                    if old:
                        pts = np.vstack(old)
                        alphas = np.concatenate([
                            np.full(len(h), 0.5 * (k + 1) / (len(old) + 1))
                            for k, h in enumerate(old)])
                        ghost.set_offsets(pts)
                        colors = np.zeros((len(pts), 4))
                        colors[:, :3] = 0.45
                        colors[:, 3] = alphas
                        ghost.set_facecolors(colors)
                    history.append(xy)

                # Join neighboring points into wall lines, break on big jumps
                gaps = np.hypot(np.diff(x), np.diff(y)) > 0.15
                lx, ly = [x[0]], [y[0]]
                for i in range(1, len(x)):
                    if gaps[i - 1]:
                        lx.append(np.nan); ly.append(np.nan)
                    lx.append(x[i]); ly.append(y[i])
                walls.set_data(lx, ly)

                # Mark the closest point overall
                i = int(np.argmin(d))
                nearest.set_offsets([[x[i], y[i]]])

            lines = []
            for name in ("FRONT", "LEFT", "RIGHT", "BACK"):
                v = near[name]
                lines.append(f"{name:<5} {v[0]:>5} mm" if v else f"{name:<5}    --")
            readout.set_text("\n".join(lines))
            title.set_text(info)
            plt.pause(0.001)
            if not plt.fignum_exists(fig.number):
                break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if csv_file:
            csv_file.close()
        print(f"\nDone. {scan_count} scans, {stats['packets']} packets, "
              f"{stats['crc_errors']} CRC errors.")


if __name__ == "__main__":
    main()