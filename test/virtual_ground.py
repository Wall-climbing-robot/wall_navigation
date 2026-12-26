"""Independent SC-09 truth model used only in the isolated Linux CI job."""
from collections import deque
import math
import os
import pty
import re
import time

import numpy as np


def footprint_gap(x, y, yaw, box):
    """Signed minimum separating-axis gap (positive is a lower bound)."""
    x0, y0, x1, y1 = box
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - (x0+x1)/2, y - (y0+y1)/2
    w, h = (x1-x0)/2, (y1-y0)/2
    return max(abs(dx) - w - .265*abs(c) - .20*abs(s),
               abs(dy) - h - .265*abs(s) - .20*abs(c),
               abs(dx*c+dy*s) - .265 - w*abs(c) - h*abs(s),
               abs(dy*c-dx*s) - .20 - w*abs(s) - h*abs(c))


class SerialPlant:
    """Read real bridge bytes on a private pseudo-terminal, never a USB port."""
    def __init__(self, skew=.003, delay=.04, braking=.9):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        assert self.port.startswith('/dev/pts/')
        os.set_blocking(self.master, False)
        self.data = b''
        self.pending = deque()
        self.skew, self.delay, self.braking = skew, delay, braking
        self.last_rx = -math.inf
        self.target = (0., 0.)
        self.v = self.w = 0.
        self.frames = 0
        self.reverse = False

    def close(self):
        os.close(self.master)
        os.close(self.slave)

    def update(self, dt):
        now = time.monotonic()
        try:
            self.data += os.read(self.master, 65536)
        except BlockingIOError:
            pass
        while b'\n' in self.data:
            line, self.data = self.data.split(b'\n', 1)
            m = re.fullmatch(rb'L(-?\d+) R(-?\d+)', line)
            assert m, line
            left, right = (int(v)/1000 for v in m.groups())
            assert left == right or left == -right
            self.frames += 1
            self.pending.append((now+self.delay, left, right))
        while self.pending and self.pending[0][0] <= now:
            self.last_rx, a, b = self.pending.popleft()
            self.reverse |= a < 0 and b < 0
            a *= 1-self.skew
            b *= 1+self.skew
            # Fixed wiring model independent of the controller parameter.
            self.target = ((a+b)/2, (a-b)/.30)
        if now - self.last_rx > .5:
            self.target = (0., 0.)
        v, w = self.target
        self.v += np.clip(v-self.v, -self.braking*dt, self.braking*dt)
        self.w += np.clip(w-self.w, -6*dt, 6*dt)
        return float(self.v), float(self.w)


def synthetic_scan(x, y, yaw, boxes, rear_visible=True):
    """Idealized floor and surface samples in base coordinates, not a MID-360 renderer."""
    u, v = np.mgrid[-.65:.66:.03, -.55:.56:.03]
    keep = ((np.abs(u) > .265) | (np.abs(v) > .2))
    if not rear_visible:
        # A small blind zone directly behind the bumper. Preserve farther
        # returns so that only proof of reverse clearance is lost.
        keep &= (u > -.265) | (u < -.46)
    pts = [np.column_stack((u[keep], v[keep], np.zeros(keep.sum())))]
    c, s = math.cos(yaw), math.sin(yaw)
    for a, b, d, e in boxes:
        px, py = np.mgrid[a:d:.035, b:e:.035]
        local_x = (px-x)*c + (py-y)*s
        local_y = (py-y)*c - (px-x)*s
        pts.append(np.column_stack((local_x.ravel(), local_y.ravel(), np.full(px.size, .12))))
    return np.vstack(pts).astype('<f4')
