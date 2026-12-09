"""
ld19_3d.py
RViz-style 3D viewer for the LDROBOT LD19 lidar.

Mouse:
    left drag   = orbit
    right drag  = zoom (or use the scroll wheel)
    middle drag = pan  (or Ctrl + left drag)

Usage:
    py ld19_3d.py COM9
    py ld19_3d.py COM9 --offset 180 --walls --decay 10

Install once:
    py -m pip install pyqtgraph PyOpenGL PyQt5 pyserial numpy matplotlib

Standalone: does not need any other file.

Author: Cristian Garcia
"""

import argparse
from collections import deque

import numpy as np

import struct

BAUD_RATE = 230400
HEADER = 0x54
VER_LEN = 0x2C
POINTS_PER_PACKET = 12
PACKET_SIZE = 47

# LD19 CRC8: polynomial 0x4D, init 0x00, MSB first
CRC_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = ((_c << 1) ^ 0x4D) & 0xFF if _c & 0x80 else (_c << 1) & 0xFF
    CRC_TABLE.append(_c)


def crc8(data):
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def parse_packet(pkt):
    """47-byte LD19 packet -> (speed, [(angle_deg, dist_mm, intensity), ...]) or None."""
    if crc8(pkt[:46]) != pkt[46]:
        return None
    speed, start = struct.unpack_from("<HH", pkt, 2)
    end, _timestamp = struct.unpack_from("<HH", pkt, 42)
    if end < start:
        end += 36000
    step = (end - start) / (POINTS_PER_PACKET - 1)
    points = []
    for i in range(POINTS_PER_PACKET):
        dist, intensity = struct.unpack_from("<HB", pkt, 6 + 3 * i)
        angle = ((start + step * i) % 36000) / 100.0
        points.append((angle, dist, intensity))
    return speed, points


class Scanner:
    """Feeds raw serial bytes in, hands complete 360 degree scans out."""

    def __init__(self):
        self.buf = bytearray()
        self.scan = []
        self.last_angle = None
        self.speed = 0
        self.crc_errors = 0

    def feed(self, data):
        """Returns a list of finished scans (usually 0 or 1)."""
        self.buf += data
        done = []
        while len(self.buf) >= PACKET_SIZE:
            if self.buf[0] != HEADER or self.buf[1] != VER_LEN:
                self.buf.pop(0)
                continue
            result = parse_packet(bytes(self.buf[:PACKET_SIZE]))
            if result is None:
                self.crc_errors += 1
                self.buf.pop(0)
                continue
            del self.buf[:PACKET_SIZE]
            self.speed, points = result
            for angle, dist, intensity in points:
                if self.last_angle is not None and angle < self.last_angle - 180:
                    done.append(self.scan)
                    self.scan = []
                self.last_angle = angle
                if dist > 0:
                    self.scan.append((angle, dist, intensity))
        return done


def scan_to_xyz(scan, args):
    """
    Converts (angle, dist_mm, intensity) to RViz-style coordinates:
    x = forward, y = left, z = up. LD19 angles grow clockwise from the front.
    """
    pts = [((a + args.offset) % 360, d) for a, d, i in scan
           if d >= args.min_dist and i >= args.min_intensity]
    if not pts:
        return np.zeros((0, 3)), np.zeros(0)
    a = np.radians([p[0] for p in pts])
    d = np.array([p[1] for p in pts]) / 1000.0
    sign = 1 if args.mirror else -1
    x = d * np.cos(a)
    y = sign * d * np.sin(a)
    z = np.full_like(x, args.height)
    return np.column_stack([x, y, z]), d


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="COM port of the lidar adapter, e.g. COM9")
    parser.add_argument("--min-dist", type=int, default=150, help="drop points closer than this (mm)")
    parser.add_argument("--min-intensity", type=int, default=0, help="drop weak returns (0-255)")
    parser.add_argument("--offset", type=float, default=0, help="rotate scan by degrees (e.g. 180)")
    parser.add_argument("--mirror", action="store_true", help="flip left/right")
    parser.add_argument("--height", type=float, default=0.12, help="lidar height above floor (m)")
    parser.add_argument("--range", type=float, default=4.0, help="color scale max distance (m)")
    parser.add_argument("--decay", type=int, default=8, help="past scans kept on screen, fading")
    parser.add_argument("--walls", action="store_true", help="draw vertical walls from each point")
    args = parser.parse_args()

    import serial
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    from pyqtgraph.Qt import QtCore
    import matplotlib

    cmap = matplotlib.colormaps["turbo_r"]

    ser = serial.Serial(args.port, BAUD_RATE, timeout=0)
    scanner = Scanner()

    app = pg.mkQApp("LD19 3D")
    view = gl.GLViewWidget()
    view.setWindowTitle("LD19 lidar - 3D view")
    view.resize(1100, 800)
    view.setBackgroundColor((25, 25, 30))
    # Camera behind and above the robot, looking forward (+x)
    view.setCameraPosition(distance=5, elevation=35, azimuth=180)
    view.show()

    # Floor grid, 0.5 m squares
    grid = gl.GLGridItem()
    grid.setSize(10, 10)
    grid.setSpacing(0.5, 0.5)
    grid.setColor((90, 90, 100, 255))
    view.addItem(grid)

    # Robot body: a box roughly the size of the RSLK (about 15 cm across)
    body = gl.GLBoxItem(color=(230, 230, 230, 255))
    body.setSize(0.15, 0.15, args.height)
    body.translate(-0.075, -0.075, 0)
    view.addItem(body)

    # Axes like RViz: red = x (front), green = y (left), blue = z (up)
    axes = gl.GLLinePlotItem(
        pos=np.array([[0, 0, args.height], [0.4, 0, args.height],
                      [0, 0, args.height], [0, 0.25, args.height],
                      [0, 0, args.height], [0, 0, args.height + 0.25]]),
        color=np.array([[1, 0.2, 0.2, 1]] * 2 + [[0.2, 1, 0.2, 1]] * 2 + [[0.3, 0.5, 1, 1]] * 2),
        width=3, mode="lines", antialias=True)
    view.addItem(axes)

    try:
        label = gl.GLTextItem(pos=(0.45, 0, args.height), text="FRONT", color=(255, 80, 80, 255))
        view.addItem(label)
    except AttributeError:
        pass    # older pyqtgraph without GLTextItem

    # Old scans, drawn grey and faded
    ghost = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=0.02, pxMode=False,
                                 color=(0.6, 0.6, 0.6, 0.0))
    ghost.setGLOptions("translucent")
    view.addItem(ghost)

    # Current scan, colored by distance
    dots = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=0.035, pxMode=False,
                                color=(1, 1, 1, 0))
    view.addItem(dots)

    # Optional walls: a vertical line from the floor up through each point
    walls = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=(0.3, 0.7, 1.0, 0.35),
                              width=1, mode="lines")
    walls.setGLOptions("translucent")
    if args.walls:
        view.addItem(walls)

    history = deque(maxlen=max(args.decay, 1))
    state = {"scans": 0}

    def update():
        data = ser.read(ser.in_waiting or 1)
        if not data:
            return
        finished = scanner.feed(data)
        if not finished:
            return
        # If several scans arrived at once, only draw the newest
        for s in finished[:-1]:
            state["scans"] += 1
            history.append(scan_to_xyz(s, args)[0])
        scan = finished[-1]
        state["scans"] += 1

        xyz, d = scan_to_xyz(scan, args)
        if len(xyz) == 0:
            return

        colors = cmap(np.clip(d / args.range, 0, 1))
        dots.setData(pos=xyz, color=colors)

        if args.decay > 0 and history:
            old = list(history)
            pts = np.vstack(old)
            alpha = np.concatenate([np.full(len(h), 0.6 * (k + 1) / (len(old) + 1))
                                    for k, h in enumerate(old)])
            c = np.zeros((len(pts), 4))
            c[:, :3] = 0.6
            c[:, 3] = alpha
            ghost.setData(pos=pts, color=c)
        history.append(xyz)

        if args.walls:
            base = xyz.copy()
            base[:, 2] = 0
            top = xyz.copy()
            top[:, 2] = args.height + 0.15
            seg = np.empty((len(xyz) * 2, 3))
            seg[0::2] = base
            seg[1::2] = top
            walls.setData(pos=seg)

        front = d[(np.abs(((np.degrees(np.arctan2(-xyz[:, 1], xyz[:, 0])) + 180) % 360) - 180) <= 20)]
        front_txt = f"{front.min() * 1000:.0f} mm" if len(front) else "--"
        view.setWindowTitle(
            f"LD19 3D | scan {state['scans']} | {scanner.speed / 360:.1f} Hz | "
            f"{len(xyz)} pts | front {front_txt} | CRC errors {scanner.crc_errors}")

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(20)

    try:
        pg.exec()
    finally:
        ser.close()


if __name__ == "__main__":
    main()
