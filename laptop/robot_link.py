"""
robot_link.py
Laptop side of the AMV robot: live lidar view, keyboard driving, and
training data recording, all over the HC-05 Bluetooth link.

Keys (click the plot window first):
    Up / W        FORWARD
    Down / S      BACKWARD
    Left / A      LEFT
    Right / D     RIGHT
    Space / X     STOP
    R             start / stop recording
    G             RGB LED GREEN (link test)
    Q             quit (sends STOP first)

Usage:
    py robot_link.py COM5

Recordings are saved as drive_YYYYMMDD_HHMMSS.csv in this folder.
Each row: time, command, d0..d71 (mm, bin 0 = front, 5 degrees per bin, clockwise).

Author: Cristian Garcia
"""

import argparse
import time
from datetime import datetime

import numpy as np

FRAME_START = b"\xAA\x55"
FRAME_BINS = 72
FRAME_SIZE = 2 + 1 + FRAME_BINS * 2 + 1      # 148 bytes
DEG_PER_BIN = 360 // FRAME_BINS

KEY_COMMANDS = {
    "up": "FORWARD", "w": "FORWARD",
    "down": "BACKWARD", "s": "BACKWARD",
    "left": "LEFT", "a": "LEFT",
    "right": "RIGHT", "d": "RIGHT",
    " ": "STOP", "x": "STOP",
    "g": "RGB LED GREEN",
}


class FrameReader:
    """Splits the Bluetooth byte stream into lidar frames and text lines."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.bad_frames = 0

    def _take_text(self, data, lines):
        for b in data:
            if b == 0x0A:
                line = self.text.decode(errors="ignore").strip()
                if line:
                    lines.append(line)
                self.text.clear()
            elif 0x20 <= b < 0x7F:
                self.text.append(b)

    def feed(self, data):
        """Returns (list of frames, list of text lines)."""
        self.buf += data
        frames, lines = [], []
        while True:
            i = self.buf.find(FRAME_START)
            if i == -1:
                # Keep the last byte in case it is the first half of 0xAA 0x55
                keep = 1 if self.buf.endswith(b"\xAA") else 0
                self._take_text(self.buf[:len(self.buf) - keep], lines)
                del self.buf[:len(self.buf) - keep]
                break
            if i > 0:
                self._take_text(self.buf[:i], lines)
                del self.buf[:i]
            if len(self.buf) < FRAME_SIZE:
                break
            frame = bytes(self.buf[:FRAME_SIZE])
            if frame[2] == FRAME_BINS and (sum(frame[2:-1]) & 0xFF) == frame[-1]:
                dists = np.frombuffer(frame[3:-1], dtype="<u2").astype(float)
                frames.append(dists)
                del self.buf[:FRAME_SIZE]
            else:
                self.bad_frames += 1
                del self.buf[:1]
        return frames, lines


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="HC-05 outgoing COM port, e.g. COM5")
    parser.add_argument("--range", type=float, default=3.0, help="plot range in meters")
    args = parser.parse_args()

    import serial
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    # Free up keys that matplotlib uses for its own shortcuts
    for key in list(plt.rcParams):
        if key.startswith("keymap."):
            plt.rcParams[key] = []

    # Bluetooth serial ports ignore the baud rate, but pyserial needs one
    ser = serial.Serial(args.port, 115200, timeout=0)
    reader = FrameReader()

    state = {
        "command": "STOP",
        "recording": False,
        "csv": None,
        "rows": 0,
        "frames": 0,
        "last_msg": "",
        "quit": False,
    }

    def send(cmd):
        ser.write((cmd + "\n").encode())
        if cmd != "RGB LED GREEN":
            state["command"] = cmd
        print(f"> {cmd}")

    def toggle_recording():
        if not state["recording"]:
            name = datetime.now().strftime("drive_%Y%m%d_%H%M%S.csv")
            f = open(name, "w")
            f.write("time,command," + ",".join(f"d{i}" for i in range(FRAME_BINS)) + "\n")
            state.update(csv=f, recording=True, rows=0)
            print(f"Recording to {name}")
        else:
            state["csv"].close()
            print(f"Saved {state['rows']} rows")
            state.update(csv=None, recording=False)

    def on_key(event):
        key = (event.key or "").lower()
        if key in KEY_COMMANDS:
            send(KEY_COMMANDS[key])
        elif key == "r":
            toggle_recording()
        elif key == "q":
            state["quit"] = True

    # Plot setup: top-down view, front = up
    plt.ion()
    fig, ax = plt.subplots(figsize=(8, 8))
    fig.canvas.manager.set_window_title("AMV robot link")
    fig.canvas.mpl_connect("key_press_event", on_key)
    r = args.range
    ax.set_xlim(-r, r)
    ax.set_ylim(-r, r)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)   left  <->  right")
    ax.set_ylabel("y (m)   back  <->  front")
    for ring in np.arange(0.5, r + 0.01, 0.5):
        ax.add_patch(plt.Circle((0, 0), ring, fill=False, ls=":", lw=0.6, alpha=0.4))
    free_space = Polygon(np.zeros((1, 2)), closed=True, fc="#c8f0c8", ec="none", alpha=0.6, zorder=0)
    ax.add_patch(free_space)
    ax.add_patch(plt.Rectangle((-0.075, -0.075), 0.15, 0.15, color="0.3", zorder=4))
    ax.annotate("", xy=(0, 0.3), xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", lw=2.5, color="red"), zorder=5)
    walls, = ax.plot([], [], "-", lw=1.2, color="0.25", alpha=0.7, zorder=2)
    dots = ax.scatter([], [], s=30, c=[], cmap="turbo_r", vmin=0, vmax=r, zorder=3)
    fig.colorbar(dots, ax=ax, fraction=0.04, pad=0.02).set_label("distance (m)")
    readout = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", family="monospace",
                      fontsize=11, bbox=dict(boxstyle="round", fc="white", alpha=0.9), zorder=6)
    ax.set_title("Arrows/WASD drive | Space stop | R record | Q quit", fontsize=10)

    angles = np.radians(np.arange(FRAME_BINS) * DEG_PER_BIN)

    print(f"Connected to {args.port}. Click the plot window, then use the keys.")

    try:
        while plt.fignum_exists(fig.number) and not state["quit"]:
            frames, lines = reader.feed(ser.read(ser.in_waiting or 1))

            for line in lines:
                print(f"robot: {line}")
                state["last_msg"] = line

            for dists in frames:
                state["frames"] += 1
                if state["recording"]:
                    state["csv"].write(f"{time.time():.3f},{state['command']},"
                                       + ",".join(str(int(v)) for v in dists) + "\n")
                    state["rows"] += 1

            if frames:
                dists = frames[-1]
                valid = dists > 0
                d = dists[valid] / 1000.0
                a = angles[valid]
                x = d * np.sin(a)
                y = d * np.cos(a)
                xy = np.column_stack([x, y])
                if len(xy):
                    dots.set_offsets(xy)
                    dots.set_array(d)
                    free_space.set_xy(np.vstack([[0, 0], xy, [0, 0]]))
                    walls.set_data(np.append(x, x[0]), np.append(y, y[0]))

                def sector(center):
                    idx = [(center // DEG_PER_BIN + k) % FRAME_BINS for k in range(-4, 5)]
                    vals = [dists[i] for i in idx if dists[i] > 0]
                    return f"{int(min(vals)):>5} mm" if vals else "   -- mm"

                rec = f"REC {state['rows']} rows" if state["recording"] else "not recording"
                readout.set_text(
                    f"FRONT {sector(0)}\nLEFT  {sector(270)}\nRIGHT {sector(90)}\nBACK  {sector(180)}\n"
                    f"\ncmd   {state['command']}\n{rec}\nframes {state['frames']}  bad {reader.bad_frames}\n"
                    f"{state['last_msg'][:28]}")
                readout.get_bbox_patch().set_facecolor("#ffd6d6" if state["recording"] else "white")

            plt.pause(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.write(b"STOP\n")
        except Exception:
            pass
        if state["recording"]:
            toggle_recording()
        ser.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
