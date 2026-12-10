"""
robot_link_3d.py
Laptop side of the AMV robot with an RViz-style 3D view:
live lidar over the HC-05, keyboard driving, and training data recording.

Keys (click the 3D view first):
    Up / W        FORWARD
    Down / S      BACKWARD
    Left / A      LEFT
    Right / D     RIGHT
    Space / X     STOP
    R             start / stop recording
    G             RGB LED GREEN (link test)
    Q             quit (sends STOP first)

Mouse: left drag = orbit, scroll = zoom, middle drag = pan.

Usage:
    py robot_link_3d.py COM5
    py robot_link_3d.py COM5 --no-walls

Install once:
    py -m pip install pyqtgraph PyOpenGL PyQt5 pyserial numpy matplotlib

Recordings are saved as drive_YYYYMMDD_HHMMSS.csv in this folder.
Each row: time, command, d0..d71 (mm, bin 0 = front, 5 degrees per bin, clockwise).

Author: Cristian Garcia
"""

import argparse
import time
from collections import deque
from datetime import datetime

import numpy as np

FRAME_START = b"\xAA\x55"
FRAME_BINS = 72
FRAME_SIZE = 2 + 1 + FRAME_BINS * 2 + 1      # 148 bytes
DEG_PER_BIN = 360 // FRAME_BINS

LIDAR_HEIGHT = 0.12     # m above the floor, for drawing
WALL_TOP = 0.30         # m, top of the drawn walls

KEY_COMMANDS = {
    "w": "FORWARD", "s": "BACKWARD", "a": "LEFT", "d": "RIGHT",
    " ": "STOP", "x": "STOP", "g": "RGB LED GREEN",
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
                frames.append(np.frombuffer(frame[3:-1], dtype="<u2").astype(float))
                del self.buf[:FRAME_SIZE]
            else:
                self.bad_frames += 1
                del self.buf[:1]
        return frames, lines


def frame_to_xyz(dists):
    """
    72 distances (mm) -> points in RViz coordinates (x forward, y left, z up).
    Returns (xyz of valid points, distances in m, bin index of each point).
    """
    idx = np.nonzero(dists > 0)[0]
    d = dists[idx] / 1000.0
    a = np.radians(idx * DEG_PER_BIN)          # clockwise from the front
    x = d * np.cos(a)
    y = -d * np.sin(a)
    z = np.full_like(x, LIDAR_HEIGHT)
    return np.column_stack([x, y, z]), d, idx


def outline_segments(xyz, idx, max_gap=0.4):
    """Line segments joining neighboring bins, skipping big jumps (open doorways etc.)."""
    segs = []
    n = len(xyz)
    for k in range(n):
        j = (k + 1) % n
        neighbors = (idx[j] - idx[k]) % FRAME_BINS == 1
        if neighbors and np.linalg.norm(xyz[j, :2] - xyz[k, :2]) < max_gap:
            segs.append(xyz[k])
            segs.append(xyz[j])
    return np.array(segs) if segs else np.zeros((2, 3))


def sector_min(dists, center_deg, half_bins=4):
    idx = [(center_deg // DEG_PER_BIN + k) % FRAME_BINS for k in range(-half_bins, half_bins + 1)]
    vals = [dists[i] for i in idx if dists[i] > 0]
    return int(min(vals)) if vals else None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="HC-05 outgoing COM port, e.g. COM5")
    parser.add_argument("--no-walls", action="store_true", help="draw points only")
    parser.add_argument("--decay", type=int, default=6, help="past frames kept on screen, fading")
    parser.add_argument("--range", type=float, default=3.0, help="color scale max distance (m)")
    args = parser.parse_args()

    import serial
    import matplotlib
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    from pyqtgraph.Qt import QtCore, QtWidgets

    cmap = matplotlib.colormaps["turbo_r"]
    Qt = QtCore.Qt

    # Bluetooth serial ports ignore the baud rate, but pyserial needs one
    ser = serial.Serial(args.port, 115200, timeout=0)
    reader = FrameReader()

    state = {
        "command": "STOP", "recording": False, "csv": None, "rows": 0,
        "frames": 0, "last_msg": "", "dists": None, "t_last": time.time(), "fps": 0.0,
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

    def handle_key(ev):
        """Returns True if the key was used for driving, so the camera ignores it."""
        if ev.isAutoRepeat():
            return True
        arrows = {Qt.Key_Up: "FORWARD", Qt.Key_Down: "BACKWARD",
                  Qt.Key_Left: "LEFT", Qt.Key_Right: "RIGHT"}
        key = ev.key()
        text = ev.text().lower()
        if key in arrows:
            send(arrows[key])
        elif text in KEY_COMMANDS:
            send(KEY_COMMANDS[text])
        elif text == "r":
            toggle_recording()
        elif text == "q":
            window.close()
        else:
            return False
        return True

    class DriveView(gl.GLViewWidget):
        """3D view that uses the arrow keys for driving instead of moving the camera."""

        def keyPressEvent(self, ev):
            if not handle_key(ev):
                super().keyPressEvent(ev)

        def keyReleaseEvent(self, ev):
            ev.accept()

    app = pg.mkQApp("AMV robot link")

    window = QtWidgets.QWidget()
    window.setWindowTitle("AMV robot link - 3D")
    window.resize(1300, 800)
    layout = QtWidgets.QHBoxLayout(window)
    layout.setContentsMargins(0, 0, 0, 0)

    view = DriveView()
    view.setBackgroundColor((25, 25, 30))
    view.setCameraPosition(distance=4.5, elevation=40, azimuth=180)
    layout.addWidget(view, stretch=1)

    panel = QtWidgets.QLabel()
    panel.setFixedWidth(260)
    panel.setAlignment(Qt.AlignTop | Qt.AlignLeft)
    panel.setTextFormat(Qt.PlainText)
    font = panel.font()
    font.setFamily("Consolas")
    font.setPointSize(12)
    panel.setFont(font)
    layout.addWidget(panel)

    # Floor grid, 0.5 m squares
    grid = gl.GLGridItem()
    grid.setSize(8, 8)
    grid.setSpacing(0.5, 0.5)
    grid.setColor((90, 90, 100, 255))
    view.addItem(grid)

    # Robot body, about the size of the RSLK
    body = gl.GLBoxItem(color=(230, 230, 230, 255))
    body.setSize(0.15, 0.15, LIDAR_HEIGHT)
    body.translate(-0.075, -0.075, 0)
    view.addItem(body)

    # Axes like RViz: red = front (x), green = left (y), blue = up (z)
    h = LIDAR_HEIGHT
    axes = gl.GLLinePlotItem(
        pos=np.array([[0, 0, h], [0.4, 0, h], [0, 0, h], [0, 0.25, h], [0, 0, h], [0, 0, h + 0.25]]),
        color=np.array([[1, 0.2, 0.2, 1]] * 2 + [[0.2, 1, 0.2, 1]] * 2 + [[0.3, 0.5, 1, 1]] * 2),
        width=3, mode="lines", antialias=True)
    view.addItem(axes)
    try:
        view.addItem(gl.GLTextItem(pos=(0.45, 0, h), text="FRONT", color=(255, 80, 80, 255)))
    except AttributeError:
        pass

    ghost = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=0.03, pxMode=False, color=(0.6, 0.6, 0.6, 0))
    ghost.setGLOptions("translucent")
    view.addItem(ghost)

    walls = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=(0.3, 0.7, 1.0, 0.35), width=2, mode="lines")
    walls.setGLOptions("translucent")
    if not args.no_walls:
        view.addItem(walls)

    outline = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=(0.85, 0.85, 0.9, 0.9), width=2, mode="lines")
    view.addItem(outline)

    dots = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=0.06, pxMode=False, color=(1, 1, 1, 0))
    view.addItem(dots)

    history = deque(maxlen=max(args.decay, 1))

    def fmt(v):
        return f"{v:>5} mm" if v is not None else "   -- mm"

    def update_panel():
        d = state["dists"]
        if d is not None:
            dist_txt = (f"FRONT {fmt(sector_min(d, 0))}\n"
                        f"LEFT  {fmt(sector_min(d, 270))}\n"
                        f"RIGHT {fmt(sector_min(d, 90))}\n"
                        f"BACK  {fmt(sector_min(d, 180))}\n")
        else:
            dist_txt = "Waiting for lidar\nframes...\n\n\n"
        rec = f"REC  {state['rows']} rows" if state["recording"] else "not recording"
        panel.setText(
            f"{dist_txt}\n"
            f"command  {state['command']}\n"
            f"{rec}\n\n"
            f"frames   {state['frames']}\n"
            f"rate     {state['fps']:.1f} Hz\n"
            f"bad      {reader.bad_frames}\n\n"
            f"robot:\n{state['last_msg'][:24]}\n\n"
            "Arrows/WASD  drive\n"
            "Space        stop\n"
            "R            record\n"
            "G            LED test\n"
            "Q            quit")
        bg = "#5a1e1e" if state["recording"] else "#202028"
        panel.setStyleSheet(f"background:{bg}; color:#e8e8e8; padding:12px;")

    def update():
        frames, lines = reader.feed(ser.read(ser.in_waiting or 1))

        for line in lines:
            print(f"robot: {line}")
            state["last_msg"] = line
            # The robot stopped itself (lidar safety stop or bumper collision).
            # Record STOP from here on so the training data matches what the robot did.
            if line.startswith("Lidar stop") or line.startswith("Collision"):
                state["command"] = "STOP"

        for dists in frames:
            state["frames"] += 1
            now = time.time()
            dt = now - state["t_last"]
            state["t_last"] = now
            if dt > 0:
                state["fps"] = 0.8 * state["fps"] + 0.2 * (1.0 / dt)
            if state["recording"]:
                state["csv"].write(f"{now:.3f},{state['command']},"
                                   + ",".join(str(int(v)) for v in dists) + "\n")
                state["rows"] += 1
                if state["rows"] % 20 == 0:
                    state["csv"].flush()        # write to disk every ~2 s

        if frames:
            dists = frames[-1]
            state["dists"] = dists
            xyz, d, idx = frame_to_xyz(dists)
            if len(xyz):
                dots.setData(pos=xyz, color=cmap(np.clip(d / args.range, 0, 1)))
                outline.setData(pos=outline_segments(xyz, idx))

                if not args.no_walls:
                    seg = np.empty((len(xyz) * 2, 3))
                    seg[0::2] = xyz * [1, 1, 0]
                    seg[1::2] = xyz * [1, 1, 0] + [0, 0, WALL_TOP]
                    walls.setData(pos=seg)

                if args.decay > 0 and history:
                    old = list(history)
                    pts = np.vstack(old)
                    c = np.zeros((len(pts), 4))
                    c[:, :3] = 0.6
                    c[:, 3] = np.concatenate([np.full(len(p), 0.5 * (k + 1) / (len(old) + 1))
                                              for k, p in enumerate(old)])
                    ghost.setData(pos=pts, color=c)
                history.append(xyz)

        update_panel()

    update_panel()
    window.show()
    view.setFocus()

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(20)

    print(f"Connected to {args.port}. Click the 3D view, then use the keys.")
    try:
        pg.exec()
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
