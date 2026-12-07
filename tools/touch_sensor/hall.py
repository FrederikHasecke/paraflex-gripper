"""Read the XIAO's TMAG5273 stream (see firmware/main.py) in a background thread."""

import threading
import time
from collections import deque

import numpy as np
import serial


class HallStream:
    """Keeps the last few seconds of samples, stamped with the host clock."""

    def __init__(self, port, keep_s=10.0, rate_hz=100):
        self.ser = serial.Serial(port, baudrate=115200, timeout=0.2)
        self.info = []  # (index, bus, addr, version, range_mT)
        self.errors = deque(maxlen=20)
        self._buf = deque(maxlen=int(keep_s * rate_hz * 1.5))
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self.request_info()

    def request_info(self, wait_s=1.5):
        self.info = []
        self.ser.write(b"i\n")
        t_end = time.monotonic() + wait_s
        while time.monotonic() < t_end and not self.info:
            time.sleep(0.05)
        time.sleep(0.1)  # let the second sensor's line arrive
        return self.info

    @property
    def n_sensors(self):
        return len(self.info)

    def _run(self):
        while not self._stop.is_set():
            try:
                raw = self.ser.readline()
            except serial.SerialException as e:
                self.errors.append(str(e))
                break
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            parts = line.split(",")
            if parts[0] == "D" and len(parts) >= 6:
                try:
                    vals = np.array([float(v) for v in parts[2:]])
                except ValueError:
                    continue
                with self._lock:
                    self._buf.append((time.monotonic(), vals.reshape(-1, 4)))
            elif parts[0] == "I" and len(parts) == 6:
                self.info.append((int(parts[1]), parts[2], parts[3], int(parts[4]), float(parts[5])))
            elif parts[0] == "E":
                self.errors.append(line)

    def since(self, t0):
        """Samples newer than host time t0: (t [n], B [n, sensors, 3] mT, temp [n, sensors])."""
        with self._lock:
            rows = [(t, v) for t, v in self._buf if t >= t0]
        if not rows:
            return np.zeros(0), np.zeros((0, max(self.n_sensors, 1), 3)), np.zeros((0, max(self.n_sensors, 1)))
        t = np.array([r[0] for r in rows])
        v = np.stack([r[1] for r in rows])
        return t, v[:, :, :3], v[:, :, 3]

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.ser.close()
