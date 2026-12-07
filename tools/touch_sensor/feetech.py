"""Minimal Feetech STS3215 bus access over pyserial, for the calibration sequence.

Talks to the servos directly instead of through LeRobot, so the script does not
depend on LeRobot's internal API. Close every LeRobot process on the port first.
Register addresses and encodings as in LeRobot's STS/SMS control table.
"""

import serial

PING, READ, WRITE = 0x01, 0x02, 0x03

MAX_TORQUE_LIMIT = (16, 2)
PROTECTION_CURRENT = (28, 2)
PROTECTION_TIME = (35, 1)
OVERLOAD_TORQUE = (36, 1)
TORQUE_ENABLE = (40, 1)
GOAL_POSITION = (42, 2)
TORQUE_LIMIT = (48, 2)
PRESENT_POSITION = (56, 2)
PRESENT_LOAD = (60, 2)
PRESENT_TEMPERATURE = (63, 1)
PRESENT_CURRENT = (69, 2)


class BusError(RuntimeError):
    pass


class FeetechBus:
    def __init__(self, port, baudrate=1_000_000, timeout=0.05):
        self.ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        self.last_error = 0

    def close(self):
        self.ser.close()

    def _txrx(self, motor_id, instr, params, reply_len):
        body = [motor_id, len(params) + 2, instr, *params]
        pkt = bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        # Status packet: FF FF id len err params chk
        resp = self.ser.read(6 + reply_len)
        if len(resp) != 6 + reply_len or resp[:2] != b"\xff\xff" or resp[2] != motor_id:
            raise BusError(f"no or bad reply from servo {motor_id}: {resp.hex()}")
        if (~sum(resp[2:-1])) & 0xFF != resp[-1]:
            raise BusError(f"checksum error from servo {motor_id}")
        # Error flags (voltage, overheat, overload, ...) are kept, not raised: overload
        # is the expected state while the gripper stalls on an object.
        self.last_error = resp[4]
        return resp[5:-1]

    def read(self, motor_id, reg):
        addr, n = reg
        data = self._txrx(motor_id, READ, [addr, n], n)
        return data[0] if n == 1 else data[0] | (data[1] << 8)

    def write(self, motor_id, reg, value):
        addr, n = reg
        params = [addr, value & 0xFF] if n == 1 else [addr, value & 0xFF, (value >> 8) & 0xFF]
        self._txrx(motor_id, WRITE, params, 0)

    def ping(self, motor_id):
        try:
            self._txrx(motor_id, PING, [], 0)
            return True
        except BusError:
            return False

    # --- decoded reads ---------------------------------------------------------

    def position(self, motor_id):
        return self.read(motor_id, PRESENT_POSITION)

    def load(self, motor_id):
        """Present load in 0.1 % of maximum torque; sign bit 10 = direction."""
        raw = self.read(motor_id, PRESENT_LOAD)
        mag = raw & 0x3FF
        return -mag if raw & 0x400 else mag

    def current_ma(self, motor_id):
        """Present current; 6.5 mA per LSB (Feetech STS3215 manual, not verified here)."""
        raw = self.read(motor_id, PRESENT_CURRENT)
        mag = raw & 0x7FFF
        return (-mag if raw & 0x8000 else mag) * 6.5

    def hold(self, motor_id):
        """Enable torque at the present position, so the joint does not jump."""
        self.write(motor_id, GOAL_POSITION, self.position(motor_id))
        self.write(motor_id, TORQUE_ENABLE, 1)

    def release(self, motor_id):
        self.write(motor_id, TORQUE_ENABLE, 0)
